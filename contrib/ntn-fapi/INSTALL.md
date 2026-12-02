# Install & run: ntn-fapi

<p align="center">
  <a href="README.md">Module README</a>
  &nbsp;·&nbsp;
  <a href="https://github.com/Muhammaduazir69/ns3-ntn-toolkit">Toolkit</a>
  &nbsp;·&nbsp;
  <a href="https://github.com/Muhammaduazir69/ns3-ntn-toolkit/blob/ntn-integration-v4/INSTALL.md">Toolkit install guide</a>
  &nbsp;·&nbsp;
  <a href="https://muhammaduazir69.github.io/ns3-ntn-toolkit/">Docs site</a>
</p>

> **The fastest path is the container.** `docker pull uzairdocker69/ns3-ntn-toolkit:latest`
> ships this module already built alongside the other thirteen and the vendored
> stacks, so nothing below is needed to simply run the examples. Build from source
> when you intend to change the module.

---

`ntn-fapi` is an ns-3.49 contributed module. It provides the **SCF-222 FAPI
L1↔L2 message ABI** (DL_TTI / TX_DATA / RX_DATA / CRC.indication) for NR-NTN:
a header-only set of structs in `namespace ns3::fapi`, plus the
`fapi-helpers` conversions. The recommended way to use it is inside the
[ns3-ntn-toolkit](https://github.com/Muhammaduazir69/ns3-ntn-toolkit) tree
(branch `ntn-integration-v4`), where every dependency below is already
present. `ntn-fapi` ships **bundled inside that tree**, there is no
standalone repository to clone.

The library links ns-3 `core`, `network` and `spectrum`, the toolkit's `lte` fork,
`mmwave` and `ntn-traffic` (`CMakeLists.txt`), so it does not build on a bare
ns-3.49 tree. The **examples** additionally require `ntn-constellation`,
`ntn-cho` and `ntn-observability` (see section 2).

---

## 1. System requirements

| Component | Version |
|---|---|
| OS | Linux (Ubuntu 24.04+ / Fedora 39+ recommended; Ubuntu 22.04 needs CMake ≥ 3.25 from pip or Kitware) |
| C++ compiler | gcc ≥ 11 or clang ≥ 17 (the tree builds as C++23) |
| CMake | ≥ 3.25 |
| Python | ≥ 3.10 |
| ns-3 | **3.49**, with 5G-LENA v5.2 (`contrib/nr`) in the toolkit tree |
| Disk | ~6 GB after build (the examples pull in SNS3 data) |

---

## 2. Dependencies

### 2a. Library: `core`, `network`, `spectrum`, `lte`, `mmwave`, `ntn-traffic`

`ntn-fapi`'s `LIBRARIES_TO_LINK` is `${libcore}`, `${libnetwork}`, `${libspectrum}`,
`${liblte}`, `${libmmwave}` and `${libntn-traffic}` (see `CMakeLists.txt`). The library
and the `./test.py --suite=ntn-fapi` suite therefore need `contrib/mmwave` and
`contrib/ntn-traffic` (and what `ntn-traffic` itself links) in the tree.

### 2b. Toolkit modules `ntn-traffic` + `ntn-constellation` + `ntn-cho` + `ntn-observability` (REQUIRED for the examples)

All three examples link the toolkit's `ntn-traffic`
(`NtnRealStackHelper`, the real mmwave NR NTN cell), `ntn-constellation`
(`Sgp4MobilityModel`, `WalkerConstellation`), and `ntn-cho`
(`NtnTr38811MobilityHelper`, the TR 38.811 UE mobility classes). The
`ntn-fapi-real-stack` example additionally links `ntn-observability`
(`NtnSceneHelper` for the optional NetSimulyzer / Cesium output). These are
**bundled in the toolkit**, so inside `ns3-ntn-toolkit` they are already in
`contrib/`. On a vanilla ns-3.49 tree, obtain them from the toolkit tree
(they have no per-module repositories).

### 2c. SNS3 `satellite` (REQUIRED for the examples, transitively)

The toolkit modules above pull in the SNS3 `satellite` module. On a vanilla
tree:

```bash
# from the ns-3 root
contrib/sns3-patches/fetch-sns3.sh            # code + data (about 2 GB)
contrib/sns3-patches/fetch-sns3.sh --no-data  # code only, enough to build
```

The script checks out the pinned base (sns3-satellite tag 3.48, commit `2c0c6d4d`) and
applies the toolkit patch `contrib/sns3-patches/01-sns3-ntn-toolkit.patch`. Do not clone
upstream `sns3-satellite` HEAD in its place: the patched SNS3 links the toolkit's
`ntn-traffic` module where upstream links its own `traffic` module. The script and the
patch ship in the toolkit tree (`contrib/sns3-patches/`); on another ns-3.49 tree, copy
that directory and `contrib/ntn-traffic` from the toolkit first. See the toolkit
`INSTALL.md`, section 2.4.

> Size note: the SNS3 code and data download is about 2 GB.

### 2d. mmWave NR PHY (REQUIRED for the examples)

The examples run real mmwave NR cells, so `contrib/mmwave` (and its bundled
`lte` dependency) must be present:

`contrib/mmwave` in the toolkit is a patched copy that is tied to the toolkit's `src/lte`
fork. Use that copy (it is part of the toolkit checkout). The upstream
`nyuwireless-unipd/ns3-mmwave` repository has not been test-built against this tree and
is not a drop-in replacement.

---

## 3. Install the module

`ntn-fapi` is **bundled-only**: it has no standalone GitHub repository. Clone
the toolkit and it is already in `contrib/ntn-fapi`:

```bash
git clone -b ntn-integration-v4 https://github.com/Muhammaduazir69/ns3-ntn-toolkit.git
cd ns3-ntn-toolkit
# contrib/ntn-fapi is already present
```

GitLab mirror: `https://gitlab.com/ns3-ntn-toolkit/ns3-ntn-toolkit`.
Or skip the build entirely with the prebuilt image
`uzairdocker69/ns3-ntn-toolkit:latest`.

---

## 4. Configure & build

```bash
./ns3 configure --enable-examples --enable-tests
./ns3 build ntn-fapi
./ns3 show profile | grep ntn-fapi   # expect: ... ntn-fapi ...
```

---

## 5. Run the examples

Every example writes an honest `sim_health.csv` (measured-KPI fidelity gates,
via `NtnRealStackHelper::WriteHealthReport()`) to `--outputDir` in addition to
its stdout summary.

### 5a. ntn-fapi-real-stack: flagship: SCF-222 ABI on a measured radio

```bash
./ns3 run "ntn-fapi-real-stack --duration=20 --numUes=4 --scsKhz=30"
```
The SCF-222 data ABI exercised slot-by-slot on a real mmwave NR NTN cell; the
serving satellite is an SGP4 Walker satellite, TR 38.811 UEs sit under its t=0
sub-point, and CRC pass/fail + HARQ feedback follow the measured TBLER read off
the mmwave `RxPacketTraceUe` trace. Prints a `--- FAPI Summary (SCF-222 ABI on
MEASURED radio) ---` block (measured mean SINR, mean DL TBLER, radio
throughput, FAPI slots sent/crcOk/retx, delivered KB, goodput).
Also writes **`fapi_sap.csv`** to `--outputDir` (alongside `sim_health.csv`)
persisting the measured SCF-222 SAP latency, slot/DL_TTI/CRC counts plus
`sap_latency_mean_us`/`_min_us`/`_max_us` and `sched_pipeline_mean_us`. This
`DL_TTI.request → CRC.indication` latency is the **CI gate-15 KPI**, measured
SFN/slot-aligned off the real mmwave MAC↔PHY SAP.
Args: `duration` (s), `numUes`, `scsKhz` (15/30/60/120),
`altitude` (km), `satEirpDbm`, `radio`, `fapiRnti`, `ueTaPrecomp`, `outputDir`,
`netSim` (NetSimulyzer JSON path), `czml` (Cesium CZML path).

### 5b. ntn-fapi-dl-data-slotloop: original slot loop on the measured radio

```bash
./ns3 run "ntn-fapi-dl-data-slotloop --simSeconds=20 --numUes=4 --scsKhz=30 --tbBytes=1500"
```
Per-slot `TX_DATA.request` → `RX_DATA.indication` / `CRC.indication` with the
CRC outcome drawn from the measured TBLER of UE 0; the elevation descent drops
the measured SINR so CRC failures and HARQ retransmissions appear. Same FAPI
summary block as above.
Args: `simSeconds`, `numUes`, `scsKhz`, `tbBytes`, `altitude` (km),
`satEirpDbm`, `outputDir`.

### 5c. ntn-fapi-leo-pass-slotloop: same FAPI path over a real SGP4 TLE pass

```bash
./ns3 run "ntn-fapi-leo-pass-slotloop --simSeconds=20 --scsKhz=30 --tle=contrib/ntn-rrc/data/iss-zarya.tle"
```
The serving satellite is propagated from a TLE by `ntn-constellation`'s
`Sgp4MobilityModel`; the ground station is auto-placed at the satellite's t=0
sub-point so a real rise→zenith→set pass occurs regardless of TLE epoch. Prints
a `# === ntn-fapi-leo-pass-slotloop summary ===` block.
Args: `simSeconds`, `scsKhz`, `tbBytes`, `numUes`, `satEirpDbm`,
`tle` (path to a 3-line TLE; defaults to `contrib/ntn-rrc/data/iss-zarya.tle`),
`outputDir`.

---

## 6. Run the unit tests

```bash
./test.py --suite=ntn-fapi
```
The `ntn-fapi` suite (17 test cases at the time of writing) covers, among other things, SCF 222.10.02/.04 message-ID
stability and string names, Numerology→SCS mapping against TS 38.211
Table 4.2-1, DMRS bitmap round-trips, DL_TTI PDCCH+PDSCH PDU ordering, and the
UL indication shapes (CRC/SRS/RACH). The suite links the same libraries as the module (section 2a).

---

## 7. Common issues

**`ntn-fapi` examples missing after configure**: the examples need
`ntn-traffic`, `ntn-constellation`, `ntn-cho`, `ntn-observability`, and
`mmwave` in `contrib/` (section 2). The library and the unit suite need `mmwave` and
`ntn-traffic`; the other siblings are needed by the examples only.

**`could not read 3-line TLE from ...`** (ntn-fapi-leo-pass-slotloop): pass an
explicit `--tle=<path>` to a 3-line TLE; the default
`contrib/ntn-rrc/data/iss-zarya.tle` ships with the `ntn-rrc` toolkit module.

**Header-only confusion**: the FAPI types are headers under `model/`
(`fapi-common.h`, `fapi-messages.h`, `fapi-pdu-types.h`, `fapi-helpers.h`); the
compiled units are `fapi-helpers.cc` and the SAP bridge `ntn-fapi-sap-bridge.cc`. Include them via
`ns3/fapi-messages.h` etc. after `./ns3 build` installs the headers.

---

## 8. Uninstall

```bash
rm -rf contrib/ntn-fapi
./ns3 configure --enable-examples
./ns3 build
```