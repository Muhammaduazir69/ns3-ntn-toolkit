# Install & run: ntn-slice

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

`ntn-slice` is an ns-3.49 contributed module. The recommended way to run it is
inside the [ns3-ntn-toolkit](https://github.com/Muhammaduazir69/ns3-ntn-toolkit)
tree (branch `ntn-integration-v4`), where every dependency below is already
present. The library links `nr`, `ntn-traffic` and `ntn-constellation` besides
ns-3 `core`, `mobility` and `network`, so it does not build on a bare ns-3.49
tree; the examples additionally need the sibling toolkit modules listed in
section 2.

---

## 1. System requirements

| Component | Version |
|---|---|
| OS | Linux (Ubuntu 24.04+ / Fedora 39+ recommended; Ubuntu 22.04 needs CMake ≥ 3.25 from pip or Kitware) |
| C++ compiler | gcc ≥ 11 or clang ≥ 17 |
| CMake | ≥ 3.25 |
| Python | ≥ 3.10 |
| ns-3 | **3.49**, with 5G-LENA v5.2 (`contrib/nr`) in the toolkit tree |

---

## 2. Dependencies

### 2a. Library

The module library (`CMakeLists.txt`) links ns-3 `core`, `mobility` and `network`,
5G-LENA `nr` (the toolkit's patched copy in `contrib/nr`), and the toolkit modules
`ntn-traffic` and `ntn-constellation`. All of these must be present for the library
to build and register.

### 2b. Toolkit siblings (REQUIRED for the examples)

The six examples (`ntn-three-slice-leo-geo`, `ntn-slice-isolation-traffic`,
`ntn-slice-real-stack`, `ntn-slice-quota-leo`, `ntn-slice-pass-leo`,
`ntn-slice-tenants-leo`) run real per-slice traffic over a real mmwave NR cell,
so they link the toolkit's **`ntn-traffic`** (`NtnRealStackHelper`, the
standards traffic applications), **`ntn-cho`**, **`ntn-constellation`**
(`Sgp4MobilityModel`), and **`mmwave`** (and its bundled `lte`).
`ntn-slice-real-stack` additionally links **`ntn-observability`**. Inside
`ns3-ntn-toolkit` these are already in `contrib/`; on another tree, copy
`ntn-traffic`, `ntn-cho`, `ntn-constellation` and (if needed)
`ntn-observability` from the toolkit into `contrib/`. For mmwave:

`contrib/mmwave` in the toolkit is a patched copy that is tied to the toolkit's `src/lte`
fork. Use that copy (it is part of the toolkit checkout). The upstream
`nyuwireless-unipd/ns3-mmwave` repository has not been test-built against this tree and
is not a drop-in replacement.

### 2c. `ns3-ai` (OPTIONAL: RL path only)

The orchestrator's `(observation, action)` shape matches the `SliceEnv`
Gymnasium wrapper in `ns3-ai`; that is only needed for the optional RL path,
not for the C++ allocator. The C++ allocator and the examples build and
run **without** `ns3-ai`.

---

## 3. Install the module

### As part of the toolkit (recommended)

```bash
git clone -b ntn-integration-v4 https://github.com/Muhammaduazir69/ns3-ntn-toolkit.git
# ntn-slice is already in contrib/, alongside its sibling modules
```

GitLab mirror: `https://gitlab.com/ns3-ntn-toolkit/ns3-ntn-toolkit`.
Docker: `uzairdocker69/ns3-ntn-toolkit:latest`.

### Standalone repo (into another ns-3.49 tree)

```bash
cd contrib/
git clone -b ntn-slice-v4 https://github.com/Muhammaduazir69/ntn-slice.git
cd ..
```

Then add the modules from section 2 under `contrib/`.

---

## 4. Configure & build

```bash
./ns3 configure --enable-examples --enable-tests
./ns3 build ntn-slice
./ns3 show profile | grep ntn-slice   # expect: ... ntn-slice ...
```

---

## 5. Run the examples

```bash
# Three co-existing slices over LEO + GEO; GEO mode-skip + per-slice KPIs.
./ns3 run "ntn-three-slice-leo-geo --simTime=3600 --numUes=30 --csv=/tmp/three-slice.csv"

# Real per-slice traffic with NtnSliceSelector + SliceIsolationMonitor.
./ns3 run "ntn-slice-isolation-traffic --simSeconds=30 --numUes=12"

# Phase-2 RAN recipe: slices share ONE real mmwave cell; per-slice KPIs measured.
./ns3 run "ntn-slice-real-stack --duration=20 --numUes=12"
```

Example target names: `ntn-three-slice-leo-geo`,
`ntn-slice-isolation-traffic`, `ntn-slice-real-stack`, `ntn-slice-quota-leo`,
`ntn-slice-pass-leo`, `ntn-slice-tenants-leo`. See the README for the
full per-example argument list.

---

## 6. Run the unit tests

```bash
./test.py --suite=ntn-slice
```

Four suites (`ntn-slice`, `ntn-slice-depth`, `ntn-slice-cell-realism`,
`ntn-slice-quota-scheduler`; 31 test cases at the time of writing). The base suite covers (S-NSSAI
pack/unpack round-trip, selector first-match-wins, URLLC min-throughput
preservation under contention, isolation-monitor breach detection, URLLC GEO
mode-skip, three-slice co-existence, RL-shares honored).

---

## 7. Common issues

**Examples missing after configure**: the examples need `ntn-traffic`,
`ntn-cho`, `ntn-constellation` and `mmwave` in `contrib/` (section 2), and
`ntn-slice-real-stack` also needs `ntn-observability`. The library itself needs
`nr`, `ntn-traffic` and `ntn-constellation` (section 2a).

---

## 8. Uninstall

```bash
rm -rf contrib/ntn-slice
./ns3 configure --enable-examples
./ns3 build
```