# Install & run: ntn-sionna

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

`ntn-sionna` is an ns-3.49 contributed module that bridges NVIDIA Sionna RT
into ns-3 as an opt-in propagation loss model. The recommended way to build it is
as part of the
[ns3-ntn-toolkit](https://github.com/Muhammaduazir69/ns3-ntn-toolkit)
(branch `ntn-integration-v4`); the library links `thz-ntn`, which in turn needs the
SNS3 `satellite` and `mmwave` modules.

The module builds and runs without a GPU or a Sionna install. A live Sionna
GPU server is optional; the tests use a stub server instead.

---

## 1. System requirements

| Component | Version |
|---|---|
| OS | Linux (Ubuntu 24.04+ / Fedora 39+; Ubuntu 22.04 needs CMake ≥ 3.25 from pip or Kitware) |
| C++ compiler | gcc ≥ 11 or clang ≥ 17 |
| CMake | ≥ 3.25 |
| Python | ≥ 3.10 |
| ns-3 | **3.49**, with 5G-LENA v5.2 (`contrib/nr`) in the toolkit tree |

---

## 2. Dependencies

### 2a. ns-3 modules (REQUIRED for the library)

The library links the following ns-3 libraries (see `CMakeLists.txt`):

- `core`
- `network`
- `mobility`
- `propagation`
- `spectrum`
- `thz-ntn`: the sibling contrib module. Clone it under `contrib/thz-ntn`
  (it in turn needs the SNS3 `satellite` and `mmwave` modules; see its own
  `INSTALL.md`):

```bash
cd contrib/
git clone -b thz-ntn-v4 https://github.com/Muhammaduazir69/ns3-thz-ntn.git thz-ntn
cd ..
```

### 2b. Toolkit modules (REQUIRED for the measured-radio examples)

The measured-radio examples (`ntn-sionna-leo-downlink-traffic`,
`ntn-sionna-rain-event-traffic`, `ntn-sionna-ris-relay-traffic`,
`ntn-sionna-mimo-traffic`, `ntn-sionna-constellation-handover-traffic`,
`ntn-sionna-composed-channel-traffic`, `ntn-sionna-cir-real-stack`) run a real
mmwave NR NTN cell via `NtnRealStackHelper` and project SGP4 Walker mobility
into the local ENU frame. They additionally link `ntn-traffic`, `ntn-cho`,
`ntn-constellation`, `ntn-observability`, `oran-ntn`, and the in-tree `mmwave` stack
(with its bundled `lte`). All are already present inside the `ns3-ntn-toolkit` tree.
On another ns-3.49 tree, copy `contrib/mmwave` and the toolkit modules from the toolkit
checkout into `contrib/` (the toolkit's `mmwave` is a patched copy tied to its `src/lte`
fork; the upstream `nyuwireless-unipd/ns3-mmwave` repository has not been test-built
against this tree). The library itself builds without them.

### 2c. Sionna RT GPU server (OPTIONAL)

`SionnaUdpTransport` talks to `bridge/sionna-server.py`, which needs CUDA,
TensorFlow, and Sionna RT. This is only required for live ray-traced figures.
Without it, examples that set `RequireLiveTransport` stop with an error unless
`--allowFallback=1` is passed (the run is then labeled as closed-form free space);
the `SionnaReplayTransport` / `SionnaCachingTransport` paths run fully headless.

### 2d. Stub server (for tests, no Sionna needed)

`test/sionna-stub-server.py` mimics the Sionna wire protocol using closed-form
FSPL, so the C++ test suite and the Python integration tests run without Sionna
RT installed.

---

## 3. Install the module

```bash
cd contrib/
git clone -b ntn-sionna-v4 https://github.com/Muhammaduazir69/ntn-sionna.git ntn-sionna
cd ..
```

> GitLab mirror / Docker: the whole toolkit (with `ntn-sionna` already in
> `contrib/`) is mirrored at
> [gitlab.com/ns3-ntn-toolkit/ns3-ntn-toolkit](https://gitlab.com/ns3-ntn-toolkit/ns3-ntn-toolkit)
> and shipped as `uzairdocker69/ns3-ntn-toolkit:latest`:
>
> ```bash
> docker pull uzairdocker69/ns3-ntn-toolkit:latest
> docker run -it uzairdocker69/ns3-ntn-toolkit:latest
> ```

---

## 4. Configure & build

```bash
./ns3 configure --enable-examples --enable-tests
./ns3 build ntn-sionna
./ns3 show profile | grep ntn-sionna   # expect: ... ntn-sionna ...
```

---

## 5. Run examples

There are **12 examples** in two groups. None needs a GPU: the measured-radio
group runs on the closed-form channel chain, and the physics group either falls
back to closed-form FSPL or, where the example has an `--allowFallback` option
(default 0), stops when no server answers unless `--allowFallback=1` is given or
the stub server (`test/sionna-stub-server.py`) is running.

### 5a. Measured-radio examples (real packet plane)

These drive a real mmwave NR NTN cell through `NtnRealStackHelper`
(SpectrumPhy + MAC + HARQ + RLC/PDCP + RRC + EPC) with the channel physics
chained into the packet path as real `PropagationLossModel`s and
`NtnOranApplication` QoS flows; SINR / TBLER / goodput are measured off the PHY
trace. They need the toolkit/mmwave modules from section 2b.

```bash
./ns3 run "ntn-sionna-leo-downlink-traffic --simSeconds=60 --freqGHz=12 --rainMmH=10 --lms=1 --outputDir=/tmp/dl"
./ns3 run "ntn-sionna-rain-event-traffic --simSeconds=60 --peakRainMmH=40 --outputDir=/tmp/rain"
./ns3 run "ntn-sionna-ris-relay-traffic --risRows=32 --risCols=32 --blockageDb=30 --outputDir=/tmp/ris"
./ns3 run "ntn-sionna-mimo-traffic --rows=4 --cols=4 --outputDir=/tmp/mimo"
./ns3 run "ntn-sionna-constellation-handover-traffic --numSats=8 --hysteresisDb=2 --outputDir=/tmp/cho"
./ns3 run "ntn-sionna-composed-channel-traffic --rainRateMmH=10 --outputDir=/tmp/comp"
./ns3 run "ntn-sionna-cir-real-stack --duration=30 --numUes=2 --altitude=550 --outputDir=/tmp/cir"
```

Each writes per-second trace tables, per-run KPI files, and a `sim_health.csv`
gate report under `--outputDir`.

### 5b. Physics / channel examples (no data plane)

These exercise the channel models, link budget, caching, and calibration
directly. The calibration harness drives the real packet plane only when a
Sionna server answers; otherwise it reports the failure count cleanly.

```bash
./ns3 run "leo-pass-sionna-vs-tr38811 --duration=30 --altKm=550 --freqHz=2e9"
./ns3 run "mmimo-vs-codebook-leo --rows=4 --cols=4 --rainMmH=10 --steps=30 --allowFallback=1"
./ns3 run "ris-assisted-leo-link --rows=32 --cols=32 --duration=30 --allowFallback=1"
./ns3 run "city-block-4ue-cache --steps=60 --spatialResM=50 --timeBucketUs=100000 --allowFallback=1"
./ns3 run "sionna-calibration-harness --host=127.0.0.1 --port=8765 --losOnly=true"
```

See the README for the full per-example argument tables.

---

## 6. Run the tests

```bash
./test.py -s ntn-sionna                 # C++ suite
./test.py -s ntn-sionna-indepth         # in-depth suite (53 test cases in the two suites at the time of writing)
pytest contrib/ntn-sionna/test/         # Python integration tests (3 tests)
```

The Python tests start `test/sionna-stub-server.py` automatically, so no Sionna
RT or GPU is required.

---

## 7. Common issues

**`ntn-sionna` not registered after configure**: the `thz-ntn` module is
missing; clone it under `contrib/thz-ntn` (and its own dependencies).

**Measured-radio examples missing after configure**: the `ntn-sionna-*-traffic`
and `ntn-sionna-cir-real-stack` examples need `ntn-traffic`, `ntn-cho`,
`ntn-constellation`, `ntn-observability`, `oran-ntn`, and `mmwave` in `contrib/` (section 2b).

**`SionnaUdpTransport` times out**: no live Sionna server is answering. This
is expected without a GPU; pass `--allowFallback=1` where the example has it, or start
the stub server. For ray-traced results start
`bridge/sionna-server.py` (or use the replay/caching transports) for ray-traced
results.

---

## 8. Uninstall

```bash
rm -rf contrib/ntn-sionna
./ns3 configure --enable-examples
./ns3 build
```