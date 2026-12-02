# Install & run: ntn-cho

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

`ntn-cho` is an ns-3.49 contributed module. The recommended way to run it is
inside the [ns3-ntn-toolkit](https://github.com/Muhammaduazir69/ns3-ntn-toolkit)
tree (branch `ntn-integration-v4`), where every dependency below is already
present. It can also be added to
another ns-3.49 tree that carries the toolkit's core and `nr` patches, provided you
add the modules listed in section 2 (the library links `satellite` and `ntn-rrc`;
the examples additionally need `ntn-traffic`, `ntn-constellation`, and `mmwave`).

---

## 1. System requirements

| Component | Version |
|---|---|
| OS | Linux (Ubuntu 24.04+ / Fedora 39+ recommended; Ubuntu 22.04 needs CMake ≥ 3.25 from pip or Kitware) |
| C++ compiler | gcc ≥ 11 or clang ≥ 17 |
| CMake | ≥ 3.25 |
| Python | ≥ 3.10 |
| ns-3 | **3.49**, with 5G-LENA v5.2 (`contrib/nr`) in the toolkit tree |
| Disk | ~6 GB after build (incl. SNS3 data) |

---

## 2. Dependencies

### 2a. SNS3 `satellite` (REQUIRED)

`NtnOrbitPredictor` / `NtnTteEstimator` use the SNS3 `satellite` module's
`SatSGP4MobilityModel` and antenna-gain patterns:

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

### 2b. Toolkit modules `ntn-rrc` (REQUIRED) and `ntn-traffic` + `ntn-constellation` (REQUIRED for the examples)

The library links `ntn-rrc` (`CMakeLists.txt`), so `contrib/ntn-rrc` must be present.

Since v2.1 the examples (`ntn-cho-leo-basic`, `ntn-cho-full-constellation`,
`ntn-cho-handover-traffic`, `ntn-cho-real-stack`) link the toolkit's
`ntn-traffic` module (`NtnRealStackHelper`, the standards traffic
applications) and `ntn-constellation` (`Sgp4MobilityModel`,
`WalkerConstellation`). The traffic helper is **no longer vendored** into
this module. Inside `ns3-ntn-toolkit` both modules are already in
`contrib/`; on another ns-3.49 tree, copy `contrib/ntn-traffic` from the toolkit
(it has no repository of its own) and clone `ntn-constellation` and `ntn-rrc`
from their repositories (branches `ntn-constellation-v4`, `ntn-rrc-v4`).

### 2c. mmWave NR PHY (REQUIRED for the examples)

The same examples run real mmwave NR cells, so `contrib/mmwave` (and its
bundled `lte` dependency) must be present:

`contrib/mmwave` in the toolkit is a patched copy that is tied to the toolkit's `src/lte`
fork. Use that copy (it is part of the toolkit checkout). The upstream
`nyuwireless-unipd/ns3-mmwave` repository has not been test-built against this tree and
is not a drop-in replacement.

### 2d. `ns3-ai` (OPTIONAL: learning-based path only)

`NtnAiInterface` bridges to a Python agent via `ns3-ai`. The C++ CHO triggers
(a3 / location / time / tte-aware) build and run **without** it. To enable it:

```bash
cd contrib/
git clone -b ns3-ai-ntn-v4 https://github.com/Muhammaduazir69/ns3-ai.git ns3-ai-ntn
cd ..
```

Use the toolkit's fork (already in `contrib/ns3-ai-ntn` inside the toolkit). The build
tests for the CMake targets `${libns3-ai}` and `${libns3-ai-ntn}` and only then compiles
the bridge (CMake defines `NTN_CHO_HAS_NS3AI`). The bridge has been built and tested
with the fork only; an upstream `hust-diangroup/ns3-ai` clone is not expected to be
detected under these target names.

---

## 3. Install the module

```bash
cd contrib/
git clone -b ntn-cho-v4 https://github.com/Muhammaduazir69/ntn-cho-framework.git ntn-cho
cd ..
```

> GitLab mirror: `git clone -b ntn-cho-v4 https://gitlab.com/ns3-ntn-toolkit/ntn-cho-framework.git ntn-cho`
> (the umbrella toolkit also mirrors to
> [gitlab.com/ns3-ntn-toolkit/ns3-ntn-toolkit](https://gitlab.com/ns3-ntn-toolkit/ns3-ntn-toolkit)).

### Or use the Docker image (all deps preinstalled)

The toolkit image already contains `ntn-cho` and every dependency below:

```bash
docker pull uzairdocker69/ns3-ntn-toolkit:latest
docker run -it uzairdocker69/ns3-ntn-toolkit:latest
```

---

## 4. Configure & build

```bash
./ns3 configure --enable-examples --enable-tests
./ns3 build ntn-cho
./ns3 show profile | grep ntn-cho   # expect: ... ntn-cho ...
```

---

## 5. Run the examples

### 5a. ntn-cho-leo-basic: event-driven smoke test (real UDP traffic)

```bash
./ns3 run "ntn-cho-leo-basic --trigger=tte-aware --simTime=120 --outputDir=/tmp/leo"
```
Writes `sim_health.csv` to `--outputDir`. Args: `simTime`, `trigger`
(a3|location|tte-aware), `tteMinimum`, `numUes`, `satEirpDbm`, `radio`
(nr|mmwave), `outputDir`, `execute`.

### 5b. ntn-cho-full-constellation: Walker constellation, 4 algorithms

```bash
./ns3 run "ntn-cho-full-constellation --algorithm=tte-aware --numUes=50 --rngRun=1 --outputDir=/tmp/full"
```
Writes `handover_events.csv`, `measurements.csv`, `tte_computations.csv`,
`satellite_tracks.csv`, `ue_tracks.csv`, `kpi_timeseries.csv`,
`kpi_summary.txt`, the GeoJSON layers, and `sim_health.csv`.
Args include `algorithm` (a3|location|time|tte-aware), `numUes`, `scenario`,
`numPlanes`, `satsPerPlane`, `rngRun`.

### 5c. ntn-cho-handover-traffic: UDP flow that survives a handover

```bash
./ns3 run "ntn-cho-handover-traffic --simSeconds=120 --tteMinSec=20"
```
Prints per-second serving cell / SINR / goodput; the UDP flow continues across the
handover. Writes `handover_events.csv`, `meas_reports.csv` and `cho_decision_trace.csv`
to `--outputDir`.

### 5d. ntn-realistic-mobility-demo: seven-class UE mobility

```bash
./ns3 run "ntn-realistic-mobility-demo --outputDir=/tmp/mob --simTime=600 --dt=1"
```
Writes `mobility_trace.csv`.

---

## 6. Run the unit tests

```bash
./test.py --suite=ntn-cho
```
Covers the CHO algorithm, the CHO state machine, and the NTN measurement model.

The aggregate KPIs in any associated manuscript come from sweeping
`ntn-cho-full-constellation` over several `--rngRun` seeds and the four
`--algorithm` settings; aggregate them with `tools/analyze_results.py`. They
are not asserted by the unit suite.

---

## 7. Common issues

**`ntn-cho` not registered after configure**: the SNS3 `satellite` module or
`ntn-rrc` is missing; `ntn-cho` will not register without `contrib/satellite/`
and `contrib/ntn-rrc/`.

**Examples missing after configure**: the examples need `ntn-traffic`,
`ntn-constellation`, and `mmwave` in `contrib/` (steps 2b and 2c); the library
builds without them, the examples do not.

**`ns3-ai` build errors**: only `NtnAiInterface` needs it (step 2d). Without
`ns3-ai`, the module still builds and the C++ triggers run.

---

## 8. Uninstall

```bash
rm -rf contrib/ntn-cho
./ns3 configure --enable-examples
./ns3 build
```