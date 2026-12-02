<!-- hero-banner -->
<p align="center"><a href="https://muhammaduazir69.github.io/oran-ntn/"><img src="doc/figures/oran-ntn-banner.jpg" alt="oran-ntn: O-RAN RIC for satellite NTN in ns-3. The banner shows Fig. 1 of the accompanying study; click to open the project page." width="100%"/></a></p>

<h1 align="center">oran-ntn</h1>

<p align="center"><strong>Space O-RAN for ns-3: E2 and A1 control loops over a measured NR NTN radio, with the RIC placed on board, at a gateway or in the cloud</strong></p>

<p align="center">
  <a href="https://youtu.be/JNStiBst68I"><img src="https://img.shields.io/badge/YouTube-Watch%20the%205--minute%20demo-red?logo=youtube" alt="Watch on YouTube"/></a>
  <a href="https://6g-ntn.live"><img src="https://img.shields.io/badge/Live-6g--ntn.live-2ea44f?logo=googlechrome&logoColor=white" alt="Open the live NTN Control Center"/></a>
  <a href="https://muhammaduazir69.github.io/oran-ntn/"><img src="https://img.shields.io/badge/Project%20page-oran--ntn-6a10d5?logo=githubpages&logoColor=white" alt="Project page"/></a>
  <a href="https://github.com/Muhammaduazir69/oran-ntn/releases/latest"><img src="https://img.shields.io/github/v/release/Muhammaduazir69/oran-ntn?label=release&color=3424d6" alt="Latest release"/></a>
  <a href="https://www.linkedin.com/in/muhammad-uzair-285331185/"><img src="https://img.shields.io/badge/LinkedIn-Muhammad%20Uzair-0A66C2?logo=linkedin&logoColor=white" alt="LinkedIn"/></a><br/>
  <sub><b>New on 6g-ntn.live:</b> a live ns-3 console, 115 examples with editable parameters, a 3D globe of real constellations, open datasets (CC BY 4.0) and a validation page with 690 test cases in 41 suites.</sub><br/>
</p>

<p align="center">
  <a href="https://www.nsnam.org"><img src="https://img.shields.io/badge/ns--3-3.49-blue.svg" alt="ns-3.49"/></a>
  <a href="https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html"><img src="https://img.shields.io/badge/license-GPL--2.0-green.svg" alt="GPL-2.0"/></a>
  <img src="https://img.shields.io/badge/O--RAN-E2AP%20%C2%B7%20KPM%20%C2%B7%20RC%20%C2%B7%20A1-purple.svg" alt="O-RAN E2AP KPM RC A1"/>
  <img src="https://img.shields.io/badge/RIC-on--board%20%C2%B7%20HAPS%20%C2%B7%20gateway%20%C2%B7%20cloud-orange.svg" alt="four RIC placements"/>
  <img src="https://img.shields.io/badge/examples-12-informational.svg" alt="12 examples"/>
  <a href="https://doi.org/10.1109/OJCOMS.2026.3745010"><img src="https://img.shields.io/badge/DOI-10.1109%2FOJCOMS.2026.3745010-00629B.svg" alt="DOI"/></a>
</p>

<p align="center">
  <a href="https://github.com/Muhammaduazir69/ns3-ntn-toolkit">Toolkit</a>
  &nbsp;·&nbsp;
  <a href="https://muhammaduazir69.github.io/ns3-ntn-toolkit/modules/oran-ntn/">Docs</a>
  &nbsp;·&nbsp;
  <a href="INSTALL.md">Install</a>
  &nbsp;·&nbsp;
  <a href="#results">Results</a>
  &nbsp;·&nbsp;
  <a href="#examples">Examples</a>
</p>

---

## Why this module

Putting a RAN Intelligent Controller (RIC) in space is an architecture question
before it is an algorithm question. Where the RIC sits decides how stale its view
is when a decision lands, and whether the satellite can still act when its feeder
link to the ground is down. `oran-ntn` makes those questions measurable in ns-3.
The RIC placement is an experiment variable whose E2 latency comes from live slant
geometry when the scenario binds it (`OranNtnRicPlacement::BindToGeometry` or the
packet transport; otherwise the E2 node keeps a constant feeder delay), the KPIs
the xApps read are measured on a real NR NTN cell when `OranNtnRealStackBinding`
feeds them, and the
helper counts how many decisions changed anything, not only how many were made.
A decision that names a cell with no radio behind it is reported as a decision,
not as a handover.

## System design

<p align="center">
  <img src="doc/figures/oran_ntn_design.png" alt="oran-ntn system design: SMO and Non-RT RIC, Near-RT RIC and RIC placement on the ground; Space RIC, RT RIC, E2 node and payload options on the satellite; A1, E2 and feeder interfaces; a measured NR NTN data plane underneath that produces KPM and receives RC actions" width="960"/>
</p>

<p align="center"><sub>Ground segment, space segment and the measured data plane. A1 intents (red) reach the Near-RT RIC directly and the Space RIC over the feeder with a lease. E2 (green) carries KPM up and RC actions down; on the ground path it crosses the feeder link (blue), whose delay follows the live slant range. Dashed boxes are optional or not on the in-simulation path. O1 is not modeled. Script: <code>doc/figures/make_oran_ntn_design.py</code>.</sub></p>

How a control loop runs:

1. `NtnRealStackHelper` (from `ntn-traffic`) stands up an NR NTN cell on an SGP4
   orbit: SpectrumPhy, MAC with HARQ and AMC, RLC, PDCP, RRC and EPC. UEs move
   under TR 38.811 mobility classes.
2. Per-UE SINR and TBLER are measured on that cell and packed into E2SM-KPM
   indications under TS 28.552 names. Every KPM row carries its provenance
   (`phy-trace` or, for scale-out cells, `geometry-budget`).
3. `OranNtnE2Node` sends each indication one feeder delay up to the Near-RT RIC,
   optionally aligned to the 100 ms RIC tick. During a feeder outage it buffers
   them (store and forward), RC actions from the ground are not delivered to
   that node (they fail and are traced as not executed), and the Space RIC
   takes over on board, applying its decisions to the co-located E2 node
   without a feeder leg.
4. xApps decide; the conflict manager resolves contention; the RC action travels
   one feeder delay back down and reaches a registered actuator, for example
   `NtnRealStackHelper::TriggerHandover` or a beam loss model on the live channel.
5. The next KPM report shows whether the action changed the radio.

## Results

All numbers below come from stored runs. Each figure has a script that reads the
raw files, so the plot can be regenerated and checked.

### Stale A1 intents, lease fallback and control placement under feeder outages

<p align="center">
  <img src="doc/figures/oran_ntn_results.png" alt="Three panels against the number of gateways: (a) share of time the cell falls short of its A1 intent, (b) mean age of the intent an on-board controller enforces, (c) near-RT deadline misses, for six control strategies" width="960"/>
</p>

<p align="center"><sub>Example <code>oran-ntn-feeder-mgmt</code>, 550 km Walker-Delta shell, 1 to 4 gateways, 6 strategies, 10 seeds each, 1 h simulated per run (240 runs, one binary, sha256 prefix <code>3232e23199cd6002</code>). Markers are means, bars are 95 % t-intervals over seeds; on log axes the lower whisker is clipped at 10 % of the mean. Data: <code>paper/tnsm-2026-stale-a1-intents/runs.tar.xz (runs/main/)</code> in the toolkit workspace; per-configuration table: <a href="doc/figures/oran_ntn_results_summary.csv"><code>doc/figures/oran_ntn_results_summary.csv</code></a>; script: <code>doc/figures/make_oran_ntn_results.py</code>.</sub></p>

What the campaign shows, at one gateway unless stated (mean ± 95 % interval over 10 seeds):

| Strategy | Time short of intent | Mean age of enforced intent | Near-RT deadline misses |
|---|---:|---:|---:|
| Ground only | 8.27 % ± 1.26 | about 0 s | 19.57 % ± 1.08 |
| On-board only (intent held without expiry) | 5.71 % ± 1.29 | 6.45 s ± 6.36 | 0.002 % |
| Reactive hybrid (heartbeat failover) | 5.74 % ± 1.26 | 6.45 s ± 6.39 | 0.32 % ± 0.02 |
| On-board + lease | 3.22 % ± 0.40 | 0.031 s ± 0.028 | 0.002 % |
| Reactive + lease | 3.26 % ± 0.39 | 0.031 s ± 0.028 | 0.33 % ± 0.03 |
| PAL (contact-plan prediction + lease) | 3.26 % ± 0.39 | 0.031 s ± 0.028 | 0.18 % ± 0.02 |

- **Stale intents.** A satellite that keeps enforcing an A1 intent it cannot
  refresh holds it for 6.45 s on average at one gateway. Giving the on-board copy
  a lease, after which it falls back to a safe intent, cuts that age to about
  30 ms and the time short of intent from about 5.7 % to about 3.3 %. The lease
  does the work: on-board, reactive and predictive hosts with the same lease land
  within each other's intervals.
- **More gateways close the gap.** With 3 or 4 gateways the feeder is rarely
  down, and every strategy sits between 3.3 % and 3.9 %.
- **Control placement.** Ground-only near-RT control misses about 19 % of its
  deadlines with one or two gateways (the feeder delay alone breaks the budget),
  and still about 2 % with four. Moving near-RT control on board removes almost
  all misses; contact-plan prediction (PAL) roughly halves the misses of the
  reactive hybrid, from 0.32 % to 0.18 %.

> Scope of this campaign. `oran-ntn-feeder-mgmt` has no radio stack: cell demand
> is a stochastic session process and the slice share is a control parameter, not
> scheduled PRBs. Orbits (SGP4 on Walker elements), feeder visibility and the
> control plane are real: every E2, A1, heartbeat and lease message is a UDP
> packet on ns-3 point-to-point links whose delay follows the live slant range.
> E2AP over SCTP is not simulated. The campaign binary was built from this
> example plus the default-off campaign options in
> `paper/tnsm-2026-stale-a1-intents/ns3_patch/`.

### Five concurrent xApps on the full constellation scenario

> This table is from a stored run made when `CreateAllXapps` registered five
> xApps. It registers thirteen now (see [Honest scope](#honest-scope)), so the
> command below no longer reproduces a five-xApp run and its counts will differ.

One run of `oran-ntn-full-scenario --duration=600 --numUes=20` (seed 1), stored in
`papers/sim_runs/oran-ntn/run1/` (`xapp_metrics.csv`, `ric_metrics.txt`): 71 E2
nodes, 5 xApps, 0 conflicts, 0 policy violations.

| xApp | Decisions | Actions recorded | p95 decision latency |
|---|---:|---:|---:|
| ho-predict | 464 | 464 | 0.033 ms |
| beam-hop | 2,994 | 2,994 | 0.026 ms |
| slice-manager | 6 | 18 | 0.033 ms |
| doppler-comp | 4,272 | 68,489 | 0.080 ms |
| tn-ntn-steering | 2 | 2 | 0.005 ms |
| **Total** | **7,738** | **71,967** | |

One decision can fan out to many actions, which is why Doppler compensation
dominates the action count. In this scenario the RC path records actions; it does
not actuate the radio unless the scenario registers an actuator (see
[Honest scope](#honest-scope)). The decision latency is xApp computation only,
not the end-to-end loop.

## Classes

| Area | Classes | Header |
|---|---|---|
| Near-RT RIC | `OranNtnNearRtRic`, `OranNtnE2Termination`, `OranNtnSdl`, `OranNtnConflictManager` | `model/oran-ntn-near-rt-ric.h`, `model/oran-ntn-conflict-manager.h` |
| RT tier and placement | `OranNtnRtRic` (loop period below 10 ms or it refuses to start), `OranNtnRicPlacement` (`OnBoardSatellite`, `Haps`, `GroundGateway`, `GroundCloud`; `ComputeE2Delay()`, `BindToGeometry()`) | `model/oran-ntn-rt-ric.h`, `model/oran-ntn-ric-placement.h` |
| Space RIC | `OranNtnSpaceRic` (`EnterAutonomousMode()` on feeder loss), `OranNtnSpaceRicInference`, `OranNtnIslHeader` | `model/oran-ntn-space-ric.h` |
| E2 and service models | `OranNtnE2Node` (feeder delay each way, store-and-forward buffer, `AlignToControlLoop`), canonical KPM IDs, KPM / RC / CCC / ephemeris models behind `OranNtnServiceModelRegistry`, E2SM-RC Style 3 | `model/oran-ntn-e2-interface.h`, `model/oran-ntn-kpm-canonical-ids.h`, `model/oran-ntn-service-model*.h` |
| A1 and intent leasing | `OranNtnA1PolicyManager`, `OranNtnA1Adapter`, OSC-aligned schema registry (`a1-policies/`), `OranNtnAuthorityLease`, `OranNtnContactPlan` | `model/oran-ntn-a1-interface.h`, `model/oran-ntn-authority-lease.h`, `model/oran-ntn-contact-plan.h` |
| Cross-domain SMO | `OranNtnNwdaf`, `OranNtnTpnController`, `OranNtnCrossDomainSmo` | `model/oran-ntn-cross-domain.h` |
| Payload and platform | `NtnFhSplitModel` (Opt 2, 7.2a, 7.2b, 8; `ChooseBestSplit()`), `NtnPlatformSpec` (UAV, HAP, LEO, MEO, GEO), `OranNtnRoleSwitch` (RU to RU+DU to full gNB) | `model/oran-ntn-fh-split.h`, `model/ntn-platform-spec.h` |
| xApps | `OranNtnXappBase` (serving cell resolved by identity) and 13 catalogue xApps: HO Predict, Beam Hop, Slice Manager, Doppler Comp, TN-NTN Steering, Energy Harvest, Interference Mgmt, Multi Conn, Predictive Alloc, ISAC, THz Spectrum, THz Beam Mgmt, THz RIS | `model/oran-ntn-xapp-*.h` |
| AI inference | `OranNtnOnnxXapp` (ONNX Runtime optional, heuristic fallback), gym environments, `OranNtnFederatedLearning` | `model/oran-ntn-onnx-xapp.h`, `model/oran-ntn-gym-*.h` |
| Digital-twin loop | `OranNtnTwinPredictionConsumer` (loads the twin's `t_s,ueId,recommendedGnbId,confidence` file and fires `HANDOVER_TRIGGER` at `t_s`) | `model/oran-ntn-twin-prediction-consumer.h` |
| Disaggregated gNB | `OranNtnSplitGnbEntity`, `OranNtnF1Interface`, `OranNtnOfhInterface` | `model/oran-ntn-split-gnb.h` |
| Helpers | `OranNtnHelper` (RICs, E2 nodes, A1, xApps, CSV writers, `RegisterBeamLossModel`, `SetHandoverActuator`), `OranNtnSplitGnbHelper` | `helper/` |

## Quick start

Inside the toolkit, where the module is present and built:

```bash
./ns3 run "oran-ntn-full-scenario --duration=90 --numUes=30 --numRealCells=1"
./ns3 run "oran-ntn-ric-controlled-traffic --simSeconds=40 --xapp=1"
for p in onboard gateway cloud; do
  ./ns3 run "oran-ntn-ric-placement-ab --simSeconds=40 --placement=$p"
done
./ns3 run "oran-ntn-feeder-mgmt --strategy=pal --shell=550 --numGw=1 --simSeconds=3600 --run=1"
```

Standalone, into an existing ns-3.49 tree (most examples also need `ntn-traffic`,
so the toolkit tree is the easier path):

```bash
git clone -b oran-ntn-v4 https://github.com/Muhammaduazir69/oran-ntn.git contrib/oran-ntn
./ns3 configure --enable-examples --enable-tests
./ns3 build oran-ntn
```

With Docker, prebuilt:

```bash
docker run --rm uzairdocker69/ns3-ntn-toolkit:latest \
  ./ns3 run "oran-ntn-ric-placement-ab --simSeconds=40 --placement=cloud"
```

## Examples

Binaries land in `build/contrib/oran-ntn/examples/`; run them with
`./ns3 run "<name> [--args]"`.

| Example | What it measures | Actuates the radio |
|---|---|:---:|
| `oran-ntn-full-scenario` | 66-satellite SGP4 constellation, the 13 catalogue xApps on an injected KPM feed, conflict resolution, Space RIC autonomy during a feeder outage | no (records decisions) |
| `oran-ntn-real-stack-scenario` | Near-RT RIC driven by the measured serving SINR of a real cell (`nr` by default, `mmwave` optional) on a real Walker pass; RSRP, TTE and candidate cells are link-budget values | no |
| `oran-ntn-ric-controlled-traffic` | closed loop: a `BEAM_SWITCH` RC action is applied to the live channel as a scalar beam gain (a loss offset of 10 log10 of the element count) and SINR, TBLER and goodput recover; by default the action goes straight to the E2 node, and through the RIC and conflict manager only with `--latencyProbe=1`; compare `--xapp=1` with `--xapp=0` | yes (scalar gain) |
| `oran-ntn-gym-handover-example` | `OranNtnGymHandover` on the measured radio; the action leg travels xApp, RIC, E2, RC | yes |
| `oran-ntn-ric-placement-ab` | reaction time (fade onset to beam actuation) and PHY recovery time per RIC placement; the decision is a threshold function scheduled with `ComputeE2Delay`, with no RIC, E2 or xApp object in the loop | yes (fixed loss offset) |
| `oran-ntn-feeder-mgmt` | A1 intent leasing and control placement under intermittent feeder links; 12 strategies (see Results) | control plane only, no radio |
| `ntn-e2e-full-stack` | one cell feeding the RIC from RAN counters (`OranNtnRealStackBinding`), admitted xApps, the `ntn-slice` SLA monitor and an observability CSV; optional packet E2 transport | yes (handover, slice quota, Tx power) |
| `oran-ntn-cross-domain-slice` | NWDAF, SMO and TPN path switch at the latency crossover between two satellites | example code sets rates and routes |
| `oran-ntn-payload-options-ab` | measured one-way delay for transparent, O-RU, O-RU+O-DU and full gNB payloads | n/a |
| `ntn-platform-latency-validation` | round trip per platform class (UAV, HAP, LEO, MEO, GEO) against its latency band | n/a |
| `oran-ntn-emergency-communication` | gateway failure with a real 0.5 s backhaul outage, role switch to an on-board gNB, measured data-plane restoration, operator-defined emergency slice (SST 128, 5QI 69) | yes (role switch) |
| `oran-ntn-e2-termination` | two-process E2 setup and indications over a real SCTP association (TCP fallback); exits non-zero on failure. The agent side also sends the subscription and control requests, which E2AP defines as RIC-initiated | n/a |

Common outputs (in `--outputDir`): `kpm_feed.csv` with a `provenance` column,
`kpm_canonical.csv`, `action_log.csv`, `conflict_log.csv`, `xapp_metrics.csv`,
`space_ric_metrics.csv`, `ric_metrics.txt` and `sim_health.csv`. An empty
`conflict_log.csv` is correct for the shipped xApp mix, because the active xApps
act on disjoint resources.

`OranNtnE2Node` attributes that shape the E2 loop:

| Attribute | Default | Meaning |
|---|---|---|
| `FeederLinkDelay` | 20 ms (4 ms from `CreateSatelliteE2Nodes`) | one-way delay applied to each direction |
| `MaxBufferSize` | 1000 | on-board store-and-forward buffer during a feeder outage |
| `AlignToControlLoop` | false | queue indications for the next RIC tick instead of running xApps inline |
| `ControlLoopPeriod` | 100 ms | Near-RT RIC tick used by `AlignToControlLoop` |
| `UnixEpochOffset` | 0 | offset added to timestamps for external consumers such as FlexRIC |
| `PeriodicReportMaxAge` | 10 s | with periodic reporting on, a UE not measured for this long is no longer republished |

## Tests

```bash
./test.py -s oran-ntn                  # RIC, service models, A1, Space RIC, actuator wiring, twin loop
./test.py -s oran-ntn-multi-tier-ric   # RT RIC bound, placement geometry, cross-domain loop, ONNX fallback
./test.py -s oran-ntn-ws4              # payload delay ladder, FH-split feasibility, endurance, role switch
./test.py -s oran-ntn-feeder-mgmt      # feeder-management strategies, leases, reconciliation
./test.py -s oran-ntn-indepth          # E2 periodic and event reports, subscription lifecycle, measured flow into KPM
```

`OranNtnHelperActuatorsWiredTest` drives a `BEAM_SWITCH` and a `HANDOVER_TRIGGER`
through RIC, E2 termination, E2 node and RC path to the registered actuators;
`OranNtnRlActionImprovesSinrTest` and `OranNtnTwinConsumerClosesLoopTest` check
the RL action leg and the twin consumer.

## Dependencies

- **Required, linked by the library (`CMakeLists.txt`):** ns-3 `core`, `network`,
  `mobility`, `spectrum`, `propagation`, `internet`, `point-to-point` and
  `applications`; in tree `ntn-traffic` (`NtnRealStackHelper`,
  `NtnOranApplication`, `NtnOranAiFlowMonitor`), `nr`, `mmwave`, `satellite`,
  `ns3-ai-ntn`, `ntn-slice` and `thz-ntn`. Several examples also use
  `ntn-constellation`, `ntn-cho`, `ntn-observability`, `lte` and `flow-monitor`.
- **Optional, detected at configure time:** ONNX Runtime (`OranNtnOnnxXapp`
  inference), SQLite (`OranNtnDataRepository` backend), libsctp (FlexRIC bridge,
  TCP fallback when absent).

See [INSTALL.md](INSTALL.md) and the toolkit [INSTALL.md](../../INSTALL.md).

## Honest scope

- **Transport.** E2 indications and RC actions are delay-modeled simulator events
  (one feeder delay per direction), the same substitution ns-3 mainline makes for
  S1-AP and X2-AP. The in-simulation E2 transport is an ns-3 header with
  toolkit-internal type values, not ASN.1 APER over SCTP.
- **ASN.1 codec.** `asn1/` holds a hand-written PER codec that round-trips against
  itself but is not bit-conformant Aligned-PER, so an asn1c peer would not decode
  it. The FlexRIC listener (`flexric-bridge/e2-listener.cc`) echoes frame types
  and does not decode payloads; neither is on the in-simulation control path.
- **RC control bytes.** `OranNtnServiceModelRc` is toolkit framing of the three
  Style 3 mobility actions, not the E2SM-RC ASN.1: it has no RIC Control Header
  and no RAN Parameter list, and the UE id is not in the bytes. Only
  `HANDOVER_TRIGGER` and `HANDOVER_CANCEL` are encoded; the E2 node decodes them
  and checks the target cell, which catches a codec round-trip error and nothing
  else. A handover control goes to the serving E2 node (`servingGnbId`, as
  E2SM-RC Style 3 does) whenever the xApp fills it (ho-predict, tn-ntn-steering
  and the gym do); only an action without it falls back to the target cell's node.
- **E2 procedures.** Setup, Subscription, Indication and Control exist; Service
  Update, Reset, Error Indication, and Insert and Policy actions do not. The
  subscription reporting period is honored only after
  `OranNtnE2Node::SetPeriodicReporting(true)`; by default an indication is
  produced when the scenario submits a measurement. `E2Subscription::useIslRelay`
  is carried but not acted on by the E2 node.
- **Loop timing.** The Near-RT RIC loop is housekeeping (it restarts failed
  xApps); xApps run on their own timers and no near-RT deadline is enforced in
  the core. `RicMetrics::avgActionLatency` is the simulated time from action
  build to routing, zero in normal use. Loop latency per stage comes from
  `OranNtnLoopLatencyProbe`; deadline-miss figures come from the
  `oran-ntn-feeder-mgmt` example.
- **Feeder geometry.** `BindToGeometry` drives the delay only. It has no
  visibility test, so the scenario gates outages with `SetFeederLinkAvailable`.
- **A1.** `HO_THRESHOLD` policies are applied to every handover whatever their
  `plane:<n>` scope, and `validFrom` is carried but not enforced.
  `A1_GUIDED` conflict resolution falls back to xApp priority unless the scenario
  calls `OranNtnConflictManager::SetA1PolicySource`.
- **Open loop by default.** The default RC handler logs the decision and reports
  `actuated=false` when no actuator is wired for the action type. A scenario
  closes the loop by registering an actuator (`SetRcActionCallback`,
  `RegisterBeamLossModel`, `SetHandoverActuator`, `SetSliceActuator`, or
  `OranNtnRealStackBinding`, which wires handover, slice quota, Tx power and MCS
  on the `nr` backend). No actuator exists for beam-hop, Doppler, dual
  connectivity, interference nulling, compute throttle or the THz action types.
- **xApp inputs.** `CreateAllXapps` starts all 13 catalogue xApps whether or not
  an actuator exists (`CreateAdmittedXapps` filters). The energy, dual
  connectivity and THz fields of `E2KpmReport` are filled by no measured
  producer, so the energy-harvest, multi-conn, isac and THz xApps run on zero
  defaults.
- **AI.** No trained `.onnx` model ships. Without ONNX Runtime or a model,
  `OranNtnOnnxXapp` runs its registered heuristic; `IsModelLoaded()` says which.
- **Experimental classes.** `OranNtnGymBeamHop`, `OranNtnGymPredictive`,
  `OranNtnGymSlice`, `OranNtnGymSteering` and `OranNtnMmWaveBeamforming` are not
  yet exercised by any example.
- **O1** is not modeled.

## Standards

O-RAN Alliance E2AP, E2SM-KPM, E2SM-RC (including Style 3), E2SM-CCC, A1 policy,
WG2 Non-RT RIC and WG3 Near-RT RIC architecture and conflict mitigation, WG4
fronthaul split options. 3GPP TS 28.552, TS 38.331 (reconfiguration with sync),
TS 38.413, TS 38.423, TR 38.821 (transparent and regenerative payloads),
TS 38.214. ETSI EN 302 307-1 (DVB-S2 MODCOD).

## Citation

If this module contributes to a publication, please cite the toolkit article:

> M. Uzair et al., "ns3-ntn-toolkit: An integrated ns-3 platform for 6G
> non-terrestrial networks," *IEEE Open Journal of the Communications Society*,
> 2026, doi: [10.1109/OJCOMS.2026.3745010](https://doi.org/10.1109/OJCOMS.2026.3745010).

```bibtex
@article{uzair2026ns3ntntoolkit,
  author  = {Uzair, Muhammad and others},
  title   = {ns3-ntn-toolkit: An Integrated ns-3 Platform for 6G Non-Terrestrial Networks},
  journal = {IEEE Open Journal of the Communications Society},
  year    = {2026},
  doi     = {10.1109/OJCOMS.2026.3745010}
}
```

## License

GPL-2.0-only, matching ns-3.

## Contact

**Muhammad Uzair**, Independent Researcher.
Email [muhammaduzairr69@gmail.com](mailto:muhammaduzairr69@gmail.com),
ORCID [0009-0002-4104-2680](https://orcid.org/0009-0002-4104-2680).
Part of the [ns3-ntn-toolkit](https://github.com/Muhammaduazir69/ns3-ntn-toolkit),
mirrored on [GitLab](https://gitlab.com/ns3-ntn-toolkit).
