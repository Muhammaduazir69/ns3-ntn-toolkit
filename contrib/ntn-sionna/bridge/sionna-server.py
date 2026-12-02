#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Muhammad Uzair (ns3-ntn-toolkit, Workstream W9)

"""sionna-server.py — UDP path-loss query server backed by Sionna RT.

Wire protocol (JSON lines, one per UDP datagram):

  Request : {"tx":[x,y,z], "rx":[x,y,z], "freq_hz":2.0e9, "id":<int>,
             "los_only":<bool>, "tx_array":{...}, "rx_array":{...}, "ris":{...}}
  Response: {"id":<int>, "path_loss_db":<float>, "n_paths":<int>,
             "compute_ms":<float>, "tx_ports":<int>, "rx_ports":<int>,
             "fspl_fallback":<bool>}
  Error   : {"id":<int>, "error":<str>} plus "ris_applied":false when the
            request carried a "ris" field this Sionna build cannot model.
            The id of the request is echoed whenever it could be parsed.

Meaning of path_loss_db: minus 10 log10 of the sum of |a|^2 over all traced
paths and over all transmit and receive antenna elements (and both
polarizations for a "VH" array). For 1x1 arrays this is the path loss with
the paths added in power. For an Ntx x Nrx array and one path it equals the
single-element path loss minus 10 log10(Ntx Nrx), the ideal matched
beamforming gain; with several paths it is the sum of that ideal gain over
every path, an upper bound that no single precoder reaches. It is not the
output of a codebook or of an SVD precoder.

"fspl_fallback": true means the tracer found NO path (for example a blocked
line of sight with los_only) and path_loss_db is closed-form free space, not a
traced value. Clients must count such a reply as a fallback.

With los_only false the solver runs with max_depth 3, specular reflection,
refraction, first-order diffraction and edge diffraction. Diffuse reflection
(scattering) is not enabled.

A single Mitsuba/Sionna scene (defaults to ``simple_reflector``) is loaded
once at startup and reused for every query. Each query removes the previous
tx/rx pair and re-adds them at the requested positions — Sionna RT's
``PathSolver`` then runs on the GPU.

The fall-back FSPL the ns-3 channel uses on UDP timeout matches what this
server returns for free-space geometry (verified to 0.00 dB at 1413 m,
2 GHz against ``20*log10(d) + 20*log10(f_GHz) + 32.45``).
"""
from __future__ import annotations

import argparse
import json
import logging
import math
import os
import signal
import socket
import sys
import time
from typing import Any

# Quiet TF / Sionna chatter so the JSON wire stays clean if a user pipes us.
os.environ.setdefault("TF_CPP_MIN_LOG_LEVEL", "3")

import numpy as np  # noqa: E402  (after os.environ)

try:
    import sionna  # noqa: E402
    import sionna.rt as rt  # noqa: E402
except ImportError as exc:
    sys.stderr.write(
        "ntn-sionna server: Sionna RT is not installed ({}).\n"
        "Install with:  pip install 'sionna>=2.0,<3'  (tested: 2.0.1; the RT\n"
        "package runs on Mitsuba 3 / Dr.Jit, on a CUDA GPU or on the LLVM\n"
        "CPU backend, and needs neither TensorFlow nor PyTorch). Without\n"
        "Sionna, use the C++ side's replay/caching transports or its FSPL\n"
        "fallback instead of this live server.\n".format(exc)
    )
    sys.exit(1)

_SIONNA_MAJOR = int(getattr(sionna, "__version__", "0").split(".")[0] or 0)
if _SIONNA_MAJOR != 2:
    sys.stderr.write(
        "ntn-sionna server: WARNING — Sionna {} detected; this bridge is "
        "written and tested against Sionna RT 2.x (2.0.1). The request/"
        "response wire format may not match other majors.\n".format(
            getattr(sionna, "__version__", "unknown")
        )
    )

LOG = logging.getLogger("ntn-sionna.server")


def _setup_logger(level: str) -> None:
    logging.basicConfig(
        level=getattr(logging, level.upper(), logging.INFO),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )


class RisUnsupportedError(RuntimeError):
    """The request carries a RIS that this Sionna build cannot model."""


class SionnaPathLossEngine:
    """Wraps a Sionna RT 2.0.1 scene and answers (tx, rx, freq, arrays) -> path_loss_dB.

    Roadmap §4.2.2: per-request tx_array / rx_array reconfiguration. Default
    is SISO isotropic on both sides; clients can override with PlanarArray
    rows / cols / spacing_lambda / pattern / polarization fields.
    """

    DEFAULT_ARRAY = {
        "rows": 1, "cols": 1, "spacing_lambda": 0.5,
        "pattern": "iso", "polarization": "V",
    }

    def __init__(self, scene_xml: str | None = None, freq_hz: float = 2.0e9):
        self._scene_xml = scene_xml or rt.scene.simple_reflector
        self._scene = rt.load_scene(self._scene_xml)
        self._scene.frequency = freq_hz
        # Cache the current array configs; per-request _ensure_array() only
        # rebuilds when the descriptor actually changed (cheap on hot loop).
        self._cur_tx_array = None
        self._cur_rx_array = None
        self._ensure_array("tx", self.DEFAULT_ARRAY)
        self._ensure_array("rx", self.DEFAULT_ARRAY)
        self._solver = rt.PathSolver()
        self._cur_freq_hz = freq_hz
        self._tx_added = False
        self._rx_added = False
        LOG.info("Sionna engine ready: scene=%s, default_freq=%.3f GHz, "
                 "Sionna RT 2.0.1 PlanarArray",
                 self._scene_xml, freq_hz / 1e9)

    def _ensure_array(self, side: str, desc: dict) -> None:
        """Build a PlanarArray on `self._scene.{side}_array` if desc differs."""
        cur = self._cur_tx_array if side == "tx" else self._cur_rx_array
        if cur == desc:
            return
        arr = rt.PlanarArray(
            num_rows=int(desc.get("rows", 1)),
            num_cols=int(desc.get("cols", 1)),
            vertical_spacing=float(desc.get("spacing_lambda", 0.5)),
            horizontal_spacing=float(desc.get("spacing_lambda", 0.5)),
            pattern=str(desc.get("pattern", "iso")),
            polarization=str(desc.get("polarization", "V")),
        )
        if side == "tx":
            self._scene.tx_array = arr
            self._cur_tx_array = dict(desc)
        else:
            self._scene.rx_array = arr
            self._cur_rx_array = dict(desc)

    def _set_freq(self, freq_hz: float) -> None:
        # Sionna re-builds internal radio-material lookups on frequency change,
        # so only update when it actually changes.
        if abs(freq_hz - self._cur_freq_hz) > 1.0:
            self._scene.frequency = freq_hz
            self._cur_freq_hz = freq_hz

    def _replace_endpoints(self, tx_xyz: list[float], rx_xyz: list[float]) -> None:
        if self._tx_added:
            self._scene.remove("tx")
        if self._rx_added:
            self._scene.remove("rx")
        self._scene.add(rt.Transmitter("tx", position=[float(v) for v in tx_xyz]))
        self._scene.add(rt.Receiver("rx",   position=[float(v) for v in rx_xyz]))
        self._tx_added = True
        self._rx_added = True

    def _apply_ris(self, ris: dict | None) -> None:
        """Install/refresh an rt.RIS (Roadmap §4.2.3) on the scene.

        rt.RIS exists in Sionna RT 0.x only. Sionna RT 1.x and 2.x (including
        the pinned 2.0.1) have no RIS class, so a request with a "ris" field
        cannot be honored there. It is refused with RisUnsupportedError and
        the client gets an error reply with "ris_applied": false. It used to
        be ignored with a server-side warning, and the client received an
        ordinary no-RIS path loss that it then reported as a RIS result.
        """
        # Always remove previous instance for deterministic per-query state.
        try:
            self._scene.remove("ris")
        except Exception:
            pass
        if ris is None:
            return
        if not hasattr(rt, "RIS"):
            raise RisUnsupportedError(
                "ris_unsupported: this Sionna RT build has no rt.RIS; the "
                "ris field cannot be applied")
        try:
            self._scene.add(rt.RIS(
                name="ris",
                position=[float(v) for v in ris.get("pos", [0.0, 0.0, 0.0])],
                orientation=[0.0, 0.0, 0.0],  # caller controls via normal; default Z+
                num_rows=int(ris.get("rows", 32)),
                num_cols=int(ris.get("cols", 32)),
                vertical_spacing=float(ris.get("spacing_lambda", 0.5)),
                horizontal_spacing=float(ris.get("spacing_lambda", 0.5)),
            ))
            # Phase profile: focus, flat, random.
            profile = str(ris.get("phase_profile", "focus")).lower()
            focal = ris.get("focal", [0.0, 0.0, 0.0])
            if profile == "focus" and hasattr(rt, "DiscretePhaseProfile"):
                try:
                    self._scene.get("ris").phase_profile = rt.DiscretePhaseProfile(
                        focal_point=[float(v) for v in focal])
                except Exception as ph_exc:  # pragma: no cover
                    LOG.warning("RIS phase_profile=focus install failed: %s", ph_exc)
        except Exception as exc:  # pragma: no cover
            raise RisUnsupportedError("ris_install_failed: {}".format(exc)) from exc

    def query(self, tx_xyz: list[float], rx_xyz: list[float],
              freq_hz: float, los_only: bool = True,
              tx_array: dict | None = None,
              rx_array: dict | None = None,
              ris: dict | None = None) -> dict[str, Any]:
        t0 = time.perf_counter()
        self._set_freq(freq_hz)
        # Wave 2 M3: a request WITHOUT an array descriptor means the SISO
        # default, not "whatever the previous request installed". Before this,
        # a SISO query that followed an 8x8 query was traced with the 8x8 array
        # (mmimo-vs-codebook-leo: delta 5.09 dB on the first sample, 0 dB on
        # every later one because both channels then shared the 8x8 array).
        self._ensure_array("tx", tx_array if tx_array is not None else self.DEFAULT_ARRAY)
        self._ensure_array("rx", rx_array if rx_array is not None else self.DEFAULT_ARRAY)
        self._replace_endpoints(tx_xyz, rx_xyz)
        # Install / refresh RIS on every call so geometry stays consistent
        # with mobile satellites; cheap when ris dict is None.
        self._apply_ris(ris)
        # When RIS is present, force full multipath so the surface contributes.
        if ris is not None:
            los_only = False
        # `los_only=True` is the matched-scenario reference for TR 38.811's
        # closed-form FSPL — no reflections / refractions / diffractions.
        # Set False to trace multipath. The PathSolver defaults (2.0.1) leave
        # diffraction, edge diffraction and diffuse reflection OFF, so they are
        # named here: a street-level receiver whose only path bends over a
        # rooftop needs diffraction. Diffuse reflection stays off.
        if los_only:
            paths = self._solver(self._scene, max_depth=0,
                                 specular_reflection=False,
                                 refraction=False,
                                 diffraction=False)
        else:
            paths = self._solver(self._scene, max_depth=3,
                                 specular_reflection=True,
                                 refraction=True,
                                 diffraction=True,
                                 edge_diffraction=True,
                                 diffuse_reflection=False)
        a, _tau = paths.cir(out_type="numpy")
        # Sum of |a|^2 over paths AND antenna elements (see the module
        # docstring for what that means with arrays).
        a = np.asarray(a)
        gain = float(np.sum(np.abs(a) ** 2))
        fallback = False
        if gain <= 0.0:
            # No paths (Sionna might prune below epsilon). Fall back to FSPL,
            # and SAY so in the reply (P0-4: no silent free-space substitution).
            fallback = True
            LOG.warning("no traced path between %s and %s: answering closed-form FSPL "
                        "(reply field fspl_fallback=true)", tx_xyz, rx_xyz)
            d = math.dist(tx_xyz, rx_xyz)
            f_ghz = freq_hz / 1e9
            pl_db = 20.0 * math.log10(max(d, 1e-3)) + 20.0 * math.log10(f_ghz) + 32.45
            n_paths = 0
        else:
            pl_db = -10.0 * math.log10(gain)
            n_paths = self._count_paths(a)
        # .get() with the same defaults the array builder uses: a descriptor
        # without "rows" is valid there and must not raise here.
        tx_ports = (int(self._cur_tx_array.get("rows", 1)) *
                    int(self._cur_tx_array.get("cols", 1)))
        rx_ports = (int(self._cur_rx_array.get("rows", 1)) *
                    int(self._cur_rx_array.get("cols", 1)))
        # Cross-pol doubles the port count per Sionna's V+H convention.
        if str(self._cur_tx_array.get("polarization", "V")).upper() in ("VH", "X"):
            tx_ports *= 2
        if str(self._cur_rx_array.get("polarization", "V")).upper() in ("VH", "X"):
            rx_ports *= 2
        rsp = {
            "path_loss_db": pl_db,
            "n_paths": n_paths,
            "compute_ms": (time.perf_counter() - t0) * 1e3,
            "tx_ports": tx_ports,
            "rx_ports": rx_ports,
            "fspl_fallback": fallback,
        }
        if ris is not None:
            rsp["ris_applied"] = True
        return rsp

    @staticmethod
    def _count_paths(a: "np.ndarray") -> int:
        """Number of propagation paths that carry power.

        paths.cir() returns [num_rx, num_rx_ant, num_tx, num_tx_ant,
        num_paths, num_time_steps]. The count used to be the product of all
        leading dimensions, that is antennas times paths.
        """
        if a.ndim < 2:
            return int(np.count_nonzero(np.abs(a) > 0.0))
        per_path = np.sum(np.abs(a) ** 2, axis=tuple(i for i in range(a.ndim) if i != a.ndim - 2))
        return int(np.count_nonzero(per_path > 0.0))


class UdpServer:
    def __init__(self, engine: SionnaPathLossEngine, host: str, port: int):
        self._engine = engine
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((host, port))
        self._stop = False
        LOG.info("UDP server listening on %s:%d", host, port)

    def stop(self) -> None:
        self._stop = True
        try:
            self._sock.close()
        except OSError:
            pass

    def serve_forever(self) -> None:
        # 64 KiB request buffer is more than enough for a few floats of JSON.
        while not self._stop:
            try:
                data, peer = self._sock.recvfrom(65536)
            except OSError:
                return
            req_id = -1
            try:
                req = json.loads(data.decode("utf-8"))
                req_id = req.get("id", 0)
                rsp = self._engine.query(
                    tx_xyz=req["tx"], rx_xyz=req["rx"],
                    freq_hz=float(req.get("freq_hz", 2.0e9)),
                    los_only=bool(req.get("los_only", True)),
                    tx_array=req.get("tx_array"),
                    rx_array=req.get("rx_array"),
                    ris=req.get("ris"),
                )
                rsp["id"] = req_id
            except RisUnsupportedError as exc:
                LOG.warning("query refused: %s", exc)
                rsp = {"id": req_id, "error": str(exc), "ris_applied": False}
            except Exception as exc:
                # Echo the request id when it was parsed, so that the client
                # can match the error to its request.
                LOG.warning("query failed: %s", exc)
                rsp = {"id": req_id, "error": str(exc)}
            self._sock.sendto(json.dumps(rsp).encode("utf-8"), peer)


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Sionna RT UDP path-loss server")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--freq-hz", type=float, default=2.0e9,
                   help="default carrier; overridden per-request")
    p.add_argument("--scene-xml", default=None,
                   help="path to a Mitsuba scene XML; default = simple_reflector")
    p.add_argument("--log-level", default="INFO")
    args = p.parse_args(argv)
    _setup_logger(args.log_level)
    engine = SionnaPathLossEngine(scene_xml=args.scene_xml, freq_hz=args.freq_hz)
    server = UdpServer(engine, args.host, args.port)

    def _shutdown(_signo: int, _frame: object) -> None:
        LOG.info("shutdown signal received")
        server.stop()

    signal.signal(signal.SIGTERM, _shutdown)
    signal.signal(signal.SIGINT, _shutdown)
    try:
        server.serve_forever()
    finally:
        server.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
