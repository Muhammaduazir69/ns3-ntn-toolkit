<!-- hero-banner -->
<p align="center"><a href="https://muhammaduazir69.github.io/ntn-cho-framework/"><img src="doc/figures/ntn-cho-framework-banner.jpg" alt="ntn-cho-framework: LEO conditional handover in ns-3. The banner shows Fig. 1 of the accompanying study; click to open the project page." width="100%"/></a></p>

<h1 align="center">ntn-cho</h1>

<p align="center"><strong>Conditional handover for LEO: time-to-exit estimation from the ephemeris and the full standardized NTN trigger set</strong></p>

<p align="center">
  <a href="https://youtu.be/JNStiBst68I"><img src="https://img.shields.io/badge/YouTube-Watch%20the%205--minute%20demo-red?logo=youtube" alt="Watch on YouTube"/></a>
  <a href="https://6g-ntn.live"><img src="https://img.shields.io/badge/Live-6g--ntn.live-2ea44f?logo=googlechrome&logoColor=white" alt="Open the live NTN Control Center"/></a>
  <a href="https://muhammaduazir69.github.io/ntn-cho-framework/"><img src="https://img.shields.io/badge/Project%20page-ntn--cho--framework-6a10d5?logo=githubpages&logoColor=white" alt="Project page"/></a>
  <a href="https://github.com/Muhammaduazir69/ntn-cho-framework/releases/latest"><img src="https://img.shields.io/github/v/release/Muhammaduazir69/ntn-cho-framework?label=release&color=3424d6" alt="Latest release"/></a>
  <a href="https://www.linkedin.com/in/muhammad-uzair-285331185/"><img src="https://img.shields.io/badge/LinkedIn-Muhammad%20Uzair-0A66C2?logo=linkedin&logoColor=white" alt="LinkedIn"/></a><br/>
  <sub><b>New on 6g-ntn.live:</b> a live ns-3 console, 115 examples with editable parameters, a 3D globe of real constellations, open datasets (CC BY 4.0) and a validation page with 690 test cases in 41 suites.</sub><br/>
</p>

<p align="center">
  <a href="https://www.nsnam.org"><img src="https://img.shields.io/badge/ns--3-3.49-blue.svg" alt="ns-3.49"/></a>
  <a href="https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html"><img src="https://img.shields.io/badge/license-GPL--2.0-green.svg" alt="GPL-2.0"/></a>
  <img src="https://img.shields.io/badge/3GPP-TS%2038.331%20CondEvent-orange.svg" alt="3GPP TS 38.331 CondEvent"/>
  <img src="https://img.shields.io/badge/triggers-A3%20%7C%20D1%20%7C%20D2%20%7C%20T1%20%7C%20elev%20%7C%20TA-purple.svg" alt="trigger classes"/>
  <img src="https://img.shields.io/badge/examples-6-informational.svg" alt="6 examples"/>
</p>

<p align="center">
  <a href="https://github.com/Muhammaduazir69/ns3-ntn-toolkit">Toolkit</a>
  &nbsp;|&nbsp;
  <a href="https://muhammaduazir69.github.io/ns3-ntn-toolkit/modules/ntn-cho/">Docs</a>
  &nbsp;|&nbsp;
  <a href="INSTALL.md">Install</a>
  &nbsp;|&nbsp;
  <a href="#examples">Examples</a>
  &nbsp;|&nbsp;
  <a href="#results">Results</a>
</p>

---

## Why this module

A LEO satellite is a cell that leaves. Terrestrial handover logic asks which neighbor looks best right now, and in orbit that question often answers itself wrongly: the best-looking neighbor is frequently the one about to set. This module estimates **time to exit**, how long a candidate will still be serviceable, from propagated orbits, and conditions the handover decision on it.

The trigger set covers TS 38.331 CondEvent A3, D1, T1 and Rel-18 D2 on a moving ephemeris reference, plus the elevation and timing-advance mechanisms that TR 38.821 studies. Each evaluates its own condition against live geometry, so they fire at different times. Two of them have a standardized form and a fallback, and which one runs depends on the configuration:

- **D1** measures against the two fixed reference locations of TS 38.331 Section 5.5.4.15 when `ChoConfig::d1UseFixedReferenceLocations` is set with `d1ReferenceLocation1` and `d1ReferenceLocation2`. Left unset, it falls back to the live beam center of each cell, which moves with the satellite (the D2 reference under D1 thresholds). `IsD1ReferenceFixed()` reports which is in use.
- **T1** evaluates the absolute window `[t1-Threshold, t1-Threshold + duration]` when `ChoConfig::t1ThresholdEpoch` is non-zero. Left at zero, it falls back to a serving-cell time-to-exit test.

Only `ntn-cho-tte-campaign` configures the absolute T1 epoch. The packet-level examples (`ntn-cho-real-stack`, `ntn-cho-handover-traffic`, `ntn-cho-full-constellation`) run T1 and D1 on their fallbacks, and their option help says so. A3 has an offset and a time-to-trigger but no separate hysteresis term, and D1 and D2 are evaluated without a time-to-trigger; the header of `NtnChoAlgorithm` lists what is not modeled.

In an earlier run of the two-cell pass, D2 and TA fired at 8 s, D1 (moving-reference fallback) at 69 s, A3 at 81 s, T1 (time-to-exit fallback) at 125 s and elevation at 248 s, when the serving satellite reached the 10 degree floor. Those times predate the current example defaults and have not been regenerated.

The CHO algorithm is the only decision maker in the packet-level examples: they keep the X2 interface for `TriggerHandover` and leave the vendored NR A3 algorithm uninstalled (`SetAutonomousHandover(false)`), except `ntn-cho-full-constellation` in its default `--measSource=friis` mode, where A3 stays on for the other UEs. `ntn-cho-handover-traffic` reports trigger-decided handovers apart from those of its opt-in baseline rule (`--fallback=1`), so the CHO layer is never credited with a cell change it did not decide.

## System design

<p align="center">
  <img src="doc/figures/ntn_cho_architecture.png" alt="ntn-cho architecture: orbit predictor, TTE estimator, measurement model, CHO algorithm, NR cell" width="100%"/>
</p>

<p align="center"><em>Figure 1. Classes of ntn-cho. The orbit predictor propagates the (optionally perturbed) ephemeris; the TTE estimator searches for each candidate's beam-exit instant; the measurement model and the measured SINR of a real NR NTN cell feed <code>NtnChoAlgorithm</code>, which executes on the cell and logs every decision. Source: <code>doc/figures/make_architecture.py</code>.</em></p>

| Class | Header | Role |
|---|---|---|
| `NtnChoAlgorithm` | `model/ntn-cho-algorithm.h` | Rel-17 CHO state machine (`CHO_IDLE`, `CHO_PREPARED`, `CHO_CONDITION_MONITORING`, `CHO_EXECUTING`, `CHO_COMPLETED`) with trigger classes `TRIGGER_EVENT_A3`, `TRIGGER_LOCATION_D1` (fixed reference locations when configured, moving beam center otherwise), D2 (moving reference, TS 38.331 Section 5.5.4.15a), `TRIGGER_TIME_T1`, `TRIGGER_ELEVATION`, `TRIGGER_TIMING_ADVANCE`, `TRIGGER_TTE_AWARE`, `TRIGGER_LTM_CONDITIONAL` (Rel-19 conditional LTM), `TRIGGER_TRAJECTORY_PREDICTIVE`. `combineWithA4` adds the A4 leg, timed with `a3TimeToTrigger`, as a second execution condition for T1, D1 and D2. `StartMonitoring()` runs a periodic evaluation that resumes after each handover while candidates remain; the examples call `EvaluateConditions()` on their own cadence instead. Optional RACH-less execution from ephemeris TA pre-compensation. `GetMechanismStats()` reports LTM switches, PCHO triggers, RACH-less and RACH executions, interruption. |
| `NtnTteEstimator` | `model/ntn-tte-estimator.h` | Time to exit per candidate: a coarse forward scan brackets the exit, then a binary search refines it, both propagating the satellite through time (`GetBeamSnapshotAtTime`) rather than freezing it at `Now()`. |
| `NtnOrbitPredictor` | `model/ntn-orbit-predictor.h` | Wraps SNS3 SGP4 mobility and antenna patterns to predict beam positions, coverage and best beams at future times. |
| `NtnMeasurementModel` | `model/ntn-measurement-model.h` | TR 38.811 RSRP and SINR from satellite beams, with signed Doppler. |
| `NtnTr38811MobilityModel` | `model/ntn-tr38811-mobility-model.h` | The TR 38.811 Section 6.1.1.1 UE classes (handheld, pedestrian, vehicular, HST, maritime, aviation, fixed IoT) as an ns-3 `MobilityModel` in ECEF, plus geodetic, elevation and slant utilities. `NtnGeodeticFixedMobilityModel` for fixed sites. |
| `NtnAiInterface` | `model/ntn-ai-interface.h` | ns3-ai shared-memory bridge with a candidate-cell observation and action space (optional; no example or test exercises it, and `SendReward` is a stub). |
| `NtnChoHelper`, `NtnRealisticMobilityHelper` | `helper/` | Wire a CHO scenario and aggregate KPIs; generate UE populations by TR 38.811 class. The helper's carrier, bandwidth and transmit-power setters configure the closed-form `NtnMeasurementModel` only, not a radio built with `NtnRealStackHelper`. |

**Signaling scope.** CHO is modeled at the decision and timing level, on the network side: no conditional reconfiguration is sent, no candidate is prepared at a target, and no UE-side procedure evaluates the condition. A decision is executed as an ordinary network-triggered X2 handover on the radio underneath, which by default is the 5G-LENA `nr` backend of `NtnRealStackHelper` (`--radio=nr`; with `--radio=mmwave` the helper refuses `TriggerHandover` and every execution is counted as a failure). RACH is latency accounting: the modeled interruption is priced as four one-way slant traversals plus the response window and processing (2d/c pre-compensation when RACH-less) and delays no packet. The core network is the one `NtnRealStackHelper` builds for the selected backend; see the `ntn-traffic` documentation. Trigger evaluation and counters are exact; the lower-layer handover protocol is abstracted.

## Results

### Four policies, ten seeds (historical, April 2026)

The four-policy, ten-seed comparison that stood here (handovers per run, success and ping-pong for A3, time-based, location and TTE-aware on a 66-satellite, 30-UE, 600 s scenario) has been withdrawn from this page. It was produced in April 2026 by the earlier self-contained version of `ntn-cho-full-constellation`, which the current example replaced, and the current example cannot produce it: it builds one serving satellite plus `--numCandidates` in-plane neighbors (default 2), only UE 0 runs a CHO, and decisions are taken on a 5 s tick, so a 600 s run makes at most 120 attempts. The old figure files remain under `doc/figures/` (`ntn_cho_ten_seed_kpis.*`, `make_results.py`) for the record and are not current results.

What the current example does with its defaults: 60 s, three TR 38.811 UEs under the serving satellite at 780 km, two approaching in-plane neighbors as real `nr` cells, the `tte-aware` policy without the D1 gate, and a real X2 handover for each CHO decision, written to `handover_events.csv` and `kpi_summary.txt`. A new policy comparison needs a rerun with this code.

### Handover rate of the exit-triggered rule

<p align="center">
  <img src="doc/figures/ntn_cho_rate.png" alt="Handover rate against shell size and latitude, analysis, Monte Carlo and ns-3" width="100%"/>
</p>

<p align="center"><em>Figure 3. Handover rate under line of sight on a 550 km, 53 deg Walker shell (phasing F = 17). (a) Against the number of satellites at 30 deg N; (b) against terminal latitude for 1584 satellites. Lines: analysis; open markers: exact-geometry Monte Carlo; filled markers: ns-3 with <code>ntn-cho-tte-campaign</code>, fresh seeds 11 to 20, 1200 s horizon, 95 % intervals.</em></p>

From the November 2026 campaign of `examples/ntn-cho-tte-campaign.cc` (all runs from one recorded binary and frozen libraries; code and data in the toolkit workspace under `paper/taes-2026-cho-ephemeris/`, `runs_nov/` with `PROVENANCE.txt`, analysis in `analysis_nov/` and `analysis_rate/`): the exit-triggered maximum-service-time rule handed over 0.242 ± 0.004 times per terminal-minute in ns-3 against 0.234 in the exact-geometry Monte Carlo, and the nearest-satellite rule 0.826 against 0.847. The Poisson pass model overstated Walker rates by 4 to 18 percent for shells with enough satellites in view.

## Quick start

Inside the toolkit, where the module is already present and built:

```bash
./ns3 run "ntn-cho-real-stack --duration=60"
./ns3 run "ntn-cho-full-constellation --algorithm=tte-aware --simTime=60"
./test.py -s ntn-cho
```

Standalone, into an existing ns-3.49 tree:

```bash
git clone -b main https://github.com/Muhammaduazir69/ntn-cho-framework.git contrib/ntn-cho
./ns3 configure --enable-examples --enable-tests
./ns3 build
```

`INSTALL.md` lists the dependencies. The real-stack examples build on `ntn-traffic` and `ntn-constellation`, so the toolkit tree is the easiest place to run them.

## Examples

Binaries land in `build/contrib/ntn-cho/examples/`.

| Example | What it shows | Command |
|---|---|---|
| `ntn-cho-real-stack` | Trajectory-predictive CHO by default (or TTE-aware, Rel-19 LTM, or any standardized class) deciding on the measured SINR of a real NR NTN cell while satellites fly SGP4 Walker orbits and UEs move by TR 38.811 class; prints the mechanism counters. | `./ns3 run "ntn-cho-real-stack --duration=60 --trigger=pcho --rachLess=1"` |
| `ntn-cho-handover-traffic` | Real UDP downlink handed over by `NtnChoAlgorithm` as the serving satellite recedes and its in-plane neighbor approaches; every trigger class selectable (default `tte-aware`); trigger-decided handovers reported apart from the opt-in baseline rule. | `./ns3 run "ntn-cho-handover-traffic --simSeconds=60 --trigger=tte-aware"` |
| `ntn-cho-full-constellation` | One serving satellite and `--numCandidates` approaching in-plane neighbors of a Walker shell as real cells, one beam each; UE 0 runs the CHO on a 5 s tick; policies a3, location, d2, time, elevation, tte-aware; CSV and GeoJSON layers per timestep, `kpi_summary.txt`. | `./ns3 run "ntn-cho-full-constellation --algorithm=tte-aware --numUes=3"` |
| `ntn-cho-tte-campaign` | Constellation-scale system-level campaign: every terminal runs its own `NtnChoAlgorithm` against every satellite of a Walker shell, with a configurable ephemeris error. Policies `a3`, `d2`, `t1`, `elev`, `tte-eager`, `mst`, `tte-cho`. | `./ns3 run "ntn-cho-tte-campaign --policy=tte-cho --numUes=100 --simTime=600"` |
| `ntn-cho-leo-basic` | Smoke test: an SGP4 serving satellite and its approaching neighbor, TR 38.811 UEs, real UDP traffic, CHO on a 200 ms cadence with measured SINR; the default `tte-aware` run executes one X2 handover. | `./ns3 run "ntn-cho-leo-basic --trigger=tte-aware --simTime=12 --numUes=4"` |
| `ntn-realistic-mobility-demo` | One UE per TR 38.811 class, trajectories written to `mobility_trace.csv`. | `./ns3 run "ntn-realistic-mobility-demo --simTime=600"` |

## Tests

```bash
./test.py -s ntn-cho
./test.py -s ntn-standards-validation
```

- `ntn-cho` registers 41 test cases: the algorithm and state machine, the monitoring loop across a handover, one execution in flight at a time, D1 on fixed reference locations, D2 trigger, A4 combination and time to trigger, slant-based RACH interruption, RACH-less execution and its timing advance, the standardized triggers, T1 as an absolute window, LTM cadence and report counting, TTE estimation and its sigma propagation under ephemeris error, orbit-predictor time offsets and accuracy, exit-triggered selection, and well-formed handover CSVs.
- `ntn-cho-depth` (`./test.py -s ntn-cho-depth`) registers 8: CondEvent IE conformance, the KPI recorder on a scripted timeline and on a real `nr` handover, measurement-model reference, determinism and geometry sweeps, CondEvents on a moving UE, and visibility from kinematics sources.
- `ntn-standards-validation` registers 4: SGP4 against Kepler theory, the zenith-pass Doppler envelope, ENU pass geometry, and the elevation and slant relation (about 1932 km at 10 deg for LEO-600).

## Dependencies

- **Required:** ns-3.49 and the SNS3 [`satellite`](https://github.com/sns3/sns3-satellite) module (`NtnOrbitPredictor` uses its SGP4 mobility and antenna patterns); toolkit module `ntn-rrc` (linked by `CMakeLists.txt`; the tests use its `NtnRachWindow`, the model sources include none of its headers).
- **Examples:** `ntn-traffic` (`NtnRealStackHelper`, `NtnRealisticTrafficHelper`), `ntn-constellation` (`Sgp4MobilityModel`, `WalkerConstellation`), the toolkit's `nr` (default backend), `mmwave` and `lte`.
- **Optional:** `ns3-ai` or `ns3-ai-ntn`, only for `NtnAiInterface`.

## Scope and limitations

- Decision and timing level CHO on the network side; no over-the-air conditional reconfiguration, no UE-side condition evaluation and no PRACH procedure (see the signaling note above).
- D1 and T1 run on their fallbacks unless the fixed reference locations and the absolute epoch are configured, and the packet-level examples do not configure them. One D1 reference pair is held per algorithm instance, not per candidate.
- The time-to-exit rule compares exit times, so `NtnTteEstimator`'s `MaxPredictionWindow` has to cover the pass; at the 120 s default both cells can tie at the horizon. The examples set 600 s.
- `EnableMultiBandCho` and the THz attributes configure a code path no public method reaches (`PrepareMultiBandCandidates` is private and uncalled).
- `ntn-cho-tte-campaign` is a system-level simulation in the TR 38.821 Section 6.1 sense: link budget per terminal and satellite on the ns-3 event queue, not a packet-level PHY.
- The elevation and TA mechanisms are TR 38.821 study items, not standardized CondEvents.

## Standards

3GPP TS 38.331 (conditional reconfiguration, CondEvent A3, A4, D1, D2, T1), TS 38.300 (handover), TS 38.133 (measurement), TS 38.321 (random access), TR 38.821 (NTN mobility, interruption budget, Set-1), TR 38.811 (UE classes, channel).

## Citation

If you use this module, please cite the toolkit article:

```bibtex
@article{uzair2026ns3ntn,
  author  = {Uzair, Muhammad and others},
  title   = {ns3-ntn-toolkit: An Integrated ns-3 Platform for {6G} Non-Terrestrial Networks},
  journal = {IEEE Open Journal of the Communications Society},
  year    = {2026},
  doi     = {10.1109/OJCOMS.2026.3745010}
}
```

## License

GPL-2.0-only, matching ns-3. See [LICENSE](LICENSE).

## Contact

**Muhammad Uzair**, Independent Researcher
muhammaduzairr69@gmail.com · [ORCID 0009-0002-4104-2680](https://orcid.org/0009-0002-4104-2680)

Part of the [ns3-ntn-toolkit](https://github.com/Muhammaduazir69/ns3-ntn-toolkit), an integrated ns-3.49 platform for 6G non-terrestrial network research. Mirrored on [GitLab](https://gitlab.com/ns3-ntn-toolkit).
