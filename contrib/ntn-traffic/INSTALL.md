# Install & run: ntn-traffic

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

`ntn-traffic` is an ns-3.49 contributed module, the traffic and measurement
backbone of the toolkit. It provides **`NtnRealStackHelper`** (a real mmwave NR
NTN cell: SpectrumPhy + MAC + HARQ + RLC/PDCP + RRC + EPC under SGP4 satellite
mobility), the **ORAN-NTN application suite** (`NtnOranApplication`,
`NtnOranSink`, `NtnOranPayloadHeader`, `NtnCommandAndControlApp`), the
**`NtnOranAiFlowMonitor`** AI-native KPM layer, and the classic 3GPP
**HTTP / NRTV / CBR** traffic models. It is a **required dependency for most
other toolkit modules' examples** (they compose its real data plane).

The recommended way to use it is inside the
[ns3-ntn-toolkit](https://github.com/Muhammaduazir69/ns3-ntn-toolkit) tree
(branch `ntn-integration-v4`), where every dependency below is already present.
`ntn-traffic` ships **bundled inside that tree**: there is no standalone
repository to clone. To use it in another ns-3.49 tree, copy it together with the
modules in section 2 from the toolkit.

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

### 2a. mmWave, `nr`, `magister-stats`, `ntn-observability`, `ntn-rrc` (REQUIRED for the library)

The library links `mmwave`, the toolkit's `lte` fork and 5G-LENA `nr` for
`NtnRealStackHelper`, `magister-stats` for the application-stats collectors, the
toolkit modules `ntn-observability` and `ntn-rrc`, plus the standard
`network`, `mobility`, `propagation`, `applications`, `flow-monitor`,
`internet`, and `point-to-point` modules (`CMakeLists.txt`). About mmwave:

`contrib/mmwave` in the toolkit is a patched copy that is tied to the toolkit's `src/lte`
fork. Use that copy (it is part of the toolkit checkout). The upstream
`nyuwireless-unipd/ns3-mmwave` repository has not been test-built against this tree and
is not a drop-in replacement.

> `magister-stats` is part of the toolkit tree (`contrib/magister-stats`).

### 2b. Toolkit modules `ntn-cho` + `ntn-constellation` (REQUIRED for the examples)

The real-radio examples (`ntn-oran-qos-flows`, `ntn-tr38821-calibration`,
`ntn-real-stack-smoke`, `nrtv-p2p-example`, `nrtv-variables-plot`) link
`ntn-cho` (`NtnTr38811MobilityHelper` TR 38.811 UE mobility) and
`ntn-constellation` (`Sgp4MobilityModel`, `WalkerConstellation`). Inside
`ns3-ntn-toolkit` they are already in `contrib/`.

### 2c. SNS3 `satellite` (REQUIRED, transitively)

The toolkit siblings (`ntn-cho`, `ntn-constellation`) link the SNS3 `satellite` module:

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

---

## 3. Install the module

`ntn-traffic` is **bundled-only**: it has no standalone GitHub repository.
Clone the toolkit and it is already in `contrib/ntn-traffic`:

```bash
git clone -b ntn-integration-v4 https://github.com/Muhammaduazir69/ns3-ntn-toolkit.git
cd ns3-ntn-toolkit
# contrib/ntn-traffic is already present
```

GitLab mirror: `https://gitlab.com/ns3-ntn-toolkit/ns3-ntn-toolkit`.
Or skip the build entirely with the prebuilt image
`uzairdocker69/ns3-ntn-toolkit:latest`.

---

## 4. Configure & build

```bash
./ns3 configure --enable-examples --enable-tests
./ns3 build ntn-traffic
./ns3 show profile | grep ntn-traffic   # expect: ... ntn-traffic ...
```

---

## 5. Run the examples

### 5a. ntn-oran-qos-flows: flagship ORAN-NTN, four 3GPP QoS flows

```bash
./ns3 run "ntn-oran-qos-flows --simSeconds=40"
```
One real LEO cell (`NtnRealStackHelper`) carries four `NtnOranApplication`
flows side by side, each with its own 5QI / S-NSSAI in real packet bytes
(UE0 5QI 1 voice, UE1 5QI 2 eMBB video, UE2 5QI 82 URLLC, UE3 5QI 9 mMTC),
plus satellite C&C telemetry (5QI 69). UEs move under TR 38.811 mobility; the
KPM layer runs via `EnableAiFlowMonitor("ntn-oran-qos-flows")`.
Outputs: live per-flow delay table + anomaly events and end-of-run per-flow
measured KPIs on stdout; `ntn-oran-qos-flows_kpm_series.csv` / `.lp` in the
working dir; `oran_flow_monitor.xml` and `sim_health.csv` in `--outputDir`
(default `ntn-oran-qos-flows-output`).
Args: `simSeconds`, `leoAltKm`, `freqGHz`,
`satEirpDbm`, `radio`, `outputDir`, `gwDistanceKm`.

### 5b. ntn-tr38821-calibration: measured radio vs. TR 38.821 link budget

```bash
./ns3 run "ntn-tr38821-calibration --simSeconds=120"
```
Calibrates the measured PHY SINR against the TR 38.821 Sec. 6.1.3 closed-form
CNR (Set-1 LEO-600, S-band DL, handheld UE) at the live slant range every 2 s.
Two gates (constant offset across the pass; SINR decay matching FSPL delta);
prints a per-sample table and a `CALIBRATED`/`FAIL` verdict, exit code
non-zero on failure (doubles as a CI check). `sim_health.csv` in `--outputDir`.
Args: `simSeconds`, `radio`, `outputDir`.

### 5c. ntn-real-stack-smoke: minimal NtnRealStackHelper validation

```bash
./ns3 run "ntn-real-stack-smoke --simTime=10 --numUes=4 --altKm=600"
```
A single LEO gNB (SGP4 Walker satellite) over TR 38.811-mobility UEs, eMBB
streaming over the real radio. One-line measured summary and `sim_health.csv`
in `--outputDir` (default `ntn-real-stack-smoke-out`).
Args include `simTime`, `numUes`, `altKm`, `satEirpDbm`, `freqGhz`, `bwMhz`,
`radio`, `outputDir`; `--PrintHelp` lists the rest.

### 5d. ntn-cbr-leo-link: CBR over a LEO P2P link with a real error model

```bash
./ns3 run "ntn-cbr-leo-link --simTime=10 --intervalMs=5 --errorRate=0.01"
```
Drives the module's own `CbrApplication` / `CbrHelper` over a
satellite-representative point-to-point link with a `RateErrorModel` on the rx
NetDevice (loss from a real error model, not a formula); default ~12.9 ms
one-way delay ≈ LEO-600 RTD. KPIs (sent/rx bytes, loss, throughput/delay/jitter
from FlowMonitor) are measured. Needs only `ntn-traffic` + standard modules.
Args: `simTime`, `intervalMs`, `pktSize`, `errorRate`, `delayMs`,
`dataRateMbps`, `radio`, `numUes`, `altitudeKm`, `ueNorthOffsetKm`, `gwDistanceKm`,
`outputDir`.

### 5e. nrtv-p2p-example: NRTV video stream over P2P

```bash
./ns3 run "nrtv-p2p-example --time=10 --protocol=UDP"
```
An NRTV video server streams to a client; a `ClientRxTracePlot` records the Rx
traffic. Writes a gnuplot file `NRTV-<protocol>-client-trace.plt` (render with
`gnuplot NRTV-UDP-client-trace.plt`); no stdout metrics.
Args: `time` (s), `protocol` (`TCP` or `UDP`, upper case), `verbose`.

### 5f. nrtv-variables-plot: NRTV random-variable histograms

```bash
./ns3 run "nrtv-variables-plot --numOfSamples=100000"
```
Draws samples from the NRTV traffic-model distributions and writes gnuplot
`.plt` files in the working dir (`nrtv-num-of-frames.plt`, `nrtv-slice-size.plt`,
`nrtv-slice-encoding-delay.plt`, `nrtv-idle-time.plt`; render with `gnuplot *.plt`).
Args: `numOfSamples` (default 100000).

The next three run on the **5G-LENA (`nr`) FR1 backend** of `NtnRealStackHelper`
(they additionally link `contrib/nr`, see [§2](#2-dependencies)).

### 5g. ntn-nr-fr1-demo: FR1 NR NTN radio spine

```bash
./ns3 run "ntn-nr-fr1-demo --simTime=2 --numerology=1"
```
A real NR data plane at FR1 numerology (30 kHz SCS) on an S-band 2.185 GHz
carrier (band n256 downlink, TS 38.101-5 Table 5.2-1) with 20 MHz bandwidth, the FR1 regime the FR2-locked `mmwave` path cannot reach.
One LEO gNB at ~600 km over a few ground UEs; prints a measured NR summary.
Args: `simTime` (s, def 2), `numUes` (def 3), `altitudeKm` (def 600),
`numerology` (0 = 15 kHz, 1 = 30 kHz; def 1), `satEirpDbm` (def 70),
`freqGhz` (def 2), `bwMhz` (def 20), `outputDir` (def `./`).

### 5h. ntn-nr-deep-integration-demo: the four NR deep-integration enablers

```bash
./ns3 run "ntn-nr-deep-integration-demo"
```
Exercises D (native NR stats + measured MCS/rank/PRB + NTN HARQ), C (QoS slices →
BWPs + OfdmaQos + per-5QI bearers), B (real MIMO), and the armed A (A3/X2
handover). Two gNBs + ground UEs; prints a measured four-enabler summary and the
native NR PDCP/RLC/MAC/PHY stat files. (Handover count is 0 here by design, see
5i for a firing handover.)
Args: `slices` (def true), `simTime` (s, def 10), `numUes` (def 6),
`altitudeKm` (def 600), `satEirpDbm` (def 70), `bwMhz` (def 30), `outputDir`
(def `./nr-deep-demo/`).

### 5i. ntn-nr-handover-pass: a firing NR A3/X2 inter-satellite handover

```bash
./ns3 run "ntn-nr-handover-pass"
```
The dedicated Enabler-A proof: on a realistic 600 km LEO pass the serving
satellite flies off while the neighbor rises overhead, the UE's measured
neighbor RSRP crosses the serving cell by the hysteresis, and an X2 handover
fires (`[A] Handovers done: 1` at the defaults). Keep `numUes=1` (see the module
README note on the vendored multi-UE X2-forwarding limit).
Args: `simTime` (s, def 90), `numUes` (def 1), `altitudeKm` (def 600),
`satEirpDbm`, `hystDb` (A3 hysteresis), `tttMs` (A3 time-to-trigger),
`cellBeam`, `channel`, `fading`, `set1`, `gwDistanceKm`, `outputDir`.

> There is no `three-gpp-http-example` in this tree; the HTTP model is exercised by the
> `ntn-http-satellite` test suite (section 6).

---

## 6. Run the unit tests

The module ships **nine** registered test suites:

```bash
./test.py --suite=ntn-oran-application
./test.py --suite=ntn-oran-ai-flow-monitor
./test.py --suite=ntn-real-stack-helper
./test.py --suite=ntn-real-stack-depth
./test.py --suite=ntn-spectrum-seam
./test.py --suite=ntn-tdl-spectrum
./test.py --suite=ntn-http-satellite            # HTTP model
./test.py --suite=cbr-test
./test.py --suite=nrtv
```
`ntn-oran-application` covers payload-header round-trip, in-band measurement of
a known link delay, sequence-gap loss against a real `RateErrorModel`, and C&C
telemetry round-trip with real mobility + battery state.
`ntn-oran-ai-flow-monitor` covers KPM series vs. sink ground truth, a mid-run
error burst surfacing as KPM loss + an anomaly event, multi-slice flow
classification, and the XML/CSV/Influx exporter round-trips.
`ntn-real-stack-helper` exercises the real mmwave NR NTN cell end to end.

---

## 7. Common issues

**`ntn-traffic` not registered after configure**: one of `mmwave`, `nr`,
`magister-stats`, `ntn-observability` or `ntn-rrc` is missing; the library links
them (section 2a) and will not register without them.

**Real-radio examples missing after configure**: `ntn-oran-qos-flows`,
`ntn-tr38821-calibration`, `ntn-real-stack-smoke`, and the two NRTV examples
need `ntn-cho` and `ntn-constellation` in `contrib/` (section 2b). The library
and the `ntn-cbr-leo-link` example build without them.

**No metrics printed by an NRTV example**: `nrtv-p2p-example` and
`nrtv-variables-plot` emit gnuplot `.plt` files, not stdout numbers; render
them with `gnuplot`.

**HARQ / RLC timers misbehaving over the slant**: `NtnRealStackHelper` keeps
HARQ off by default (terrestrial HARQ timers break over LEO delay); opt into
the NTN-stretched profile with `SetNtnHarqProfile(true)`.

---

## 8. Uninstall

```bash
rm -rf contrib/ntn-traffic
./ns3 configure --enable-examples
./ns3 build
```