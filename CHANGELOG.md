# Changelog: ns3-ntn-toolkit

All notable changes to the toolkit and its custom modules. Branch `ntn-integration-v4`
(toolkit) and `<module>-v4` (per module) carry the v3 line on ns-3.49 and 5G-LENA v5.2; the
v2 line (ns-3.43) stays on `ntn-integration-v2` and `<module>-v2`. Release notes for v2.0.2, v2.6.1 and
v2.7.1 are on the GitHub and GitLab release pages.

## [Unreleased] (26 Nov 2026)

- **Documentation and packaging audit (29 Nov 2026):** the SNS3 patch
  `contrib/sns3-patches/01-sns3-ntn-toolkit.patch` is shipped (it was hidden by the `*.patch`
  ignore rule) and its base is stated once: sns3-satellite tag 3.48, commit `2c0c6d4d`, checked
  against the `contrib/satellite` tree of this ns-3.49 build. `fetch-sns3.sh` stops when the patch is
  missing. Every module `INSTALL.md` now gives that script as the way to obtain SNS3, states the
  libraries its `CMakeLists.txt` links, and uses run commands whose options exist. Test counts read
  "more than 690 test cases in 42 suites". The Docker image license label names both licenses in the
  image (`GPL-2.0-only AND GPL-3.0-only`, SNS3 ships a GPL-3.0 `LICENSE` file).
- **Datasets:** examples with their own data plane write `ue_kpi.csv` and `cell_kpi.csv`
  through the new header-only `ntnobs::StartFlowKpiSeries` (ntn-observability): per-terminal
  and per-satellite IP throughput, loss, one-way delay and jitter from FlowMonitor every
  second, with the elevation and slant range of the highest satellite in Earth-fixed scenes.
  Used by 14 examples in ns3-ai-ntn, ntn-constellation, ntn-sagin and oran-ntn.
- **mmwave backend:** `NtnRealStackHelper` writes the per-UE and per-cell KPI dataset on
  mmwave too, and fills the per-UE transport-block counters there (KPM `TB.TotNbrDl` and
  `TB.ErrTotNbrDl` were zero on mmwave). PRB usage stays nr-only.
- **ns3-ai lte-cqi:** the LSTM agent now follows the moving UE by the RNTI it receives at RRC
  connection setup. RNTIs follow random-access order, so the old fixed RNTI 1 was a static
  UE with a constant CQI and the agent never trained. The dataset records the CQI range.
- **PDCP discardTimer per SDU (nr ntn-patch 26):** `--NtnRealStackPdcpDiscardTimerMs=<ms>` drops
  each SDU when its own waiting time passes the timer (TS 38.323 5.2.2.1), instead of the v5.2
  rule that drops the arriving SDU while a late head is kept. Default 0 keeps the unbounded
  buffer. The complete nr patch against upstream v5.2 was regenerated and checked against a fresh
  clone (the previous copy had fallen behind three files).
- **Orbit accuracy:** `Sgp4MobilityModel::SetUt1MinusUtc()` / `--NtnUt1MinusUtc=` applies the IERS
  UT1 - UTC to the Earth rotation; against Skyfield ITRS the residual falls from 15-262 m to
  0.02-0.36 m for VLEO, SSO, LEO and GEO element sets (default 0 keeps the previous behavior). The
  ntn-constellation README now states that `SetTle()` runs SGP4 by default.
- 5G-LENA v5.2: the obsolete `NrHelper::UpdateDeviceConfigs` calls are gone (they only
  printed a deprecation warning per device).

## [v3.0.1] (25 Nov 2026)

- ns3-ai a-plus-b examples exchange the two one-way delays of an SGP4 LEO bent pipe instead
  of random integers, and record the pass (globe scene and dataset).
- Docker: the ns3-ai Gym bridge is importable in the image (protobuf runtime, PYTHONPATH).

## [v3.0.0] (25 Nov 2026)

- Ported to ns-3.49 and 5G-LENA v5.2 (`ntn-integration-v4`, `<module>-v4`). The ns-3 core
  carries four documented patches (`contrib/ntn-traffic/patches/ns3/`) and the mmWave LTE
  fork; the nr NTN patch series is in `contrib/nr/ntn-patches/`.
- New nr patch 23 (conjugated direct-path UE weights after ns-3.48 #1314), 24 (all BWPs
  connected) and 25 (CSI subband per BWP); mmwave SVD receive vector for conjugate combining.
- Docker image on Ubuntu 24.04 (CMake >= 3.25, C++23).

## [2026-06] Architecture hardening from the 12 June 2026 deep audit (v2 line)

- **Standards precision:** NTN HO triggers relabeled (Rel-17 CondEvents
  A4/T1/D1, TR 38.821-studied elevation/TA); **Rel-18 CondEventD2**
  implemented in `NtnChoAlgorithm` (moving ephemeris references,
  `--trigger=d2`, gate-enforced); `combineWithA4` enforces the Rel-17
  T1/D1/D2+A4 combination rule; regenerative payloads attributed to Rel-19.
- **CHO execution realism:** slant-dependent RACH cost
  (2·slant/c + processing) replaces the constant 80 ms when geometry is known.
- **E2 loop realism (oran-ntn):** feeder delay now applies to the RIC→node
  return path (`ReceiveRcAction`); opt-in `AlignToControlLoop` dispatches
  indications on the control-loop tick instead of inline; `UnixEpochOffset`
  for external-RIC timestamps; SCTP substitution documented per module.
- **KPM everywhere:** new `NtnRealStackHelper::EnableAiFlowMonitor(prefix)`
  wires `NtnOranAiFlowMonitor` in one call; adopted by 40+ examples across
  all radio modules (auto-exported `*_kpm_series.csv`/`.lp`).
- **Mobility maturation:** thz-ntn satellite geometry bug fixed
  (dband-constellation placed sats at sea level) and 8 thz examples moved to
  SGP4/labeled-parametric; static-UE flagships (`ntn-oran-qos-flows`) moved
  to TR 38.811 mobility; sagin UAV ConstantVelocity → `UavPatrolMobilityModel`;
  sagin-slice LEO under SGP4; v2x leo-relay vehicles ride the common SUMO-FCD
  source with an FSPL fade margin + elevation hysteresis on the gates.
- **Robustness:** contact-graph GSL gate hysteresis (anti-flapping);
  NtnOranApplication FrameRate/DataRate guards; NtnOranSink header-version
  error counter; helper-scoped unique flow srcIds; Influx sink buffer cap;
  RSRP heuristic fallback removed from observability demo; NTN HARQ profile
  option (`SetNtnHarqProfile`).
- **Docs honesty:** `Sgp4MobilityModel` documented as Kepler+J2 (full SGP4
  Q4 2026); ntn-digital-twin scoped as live-TLE mirror (not a sim-output
  consumer); experimental/orphan classes labeled per module; Sionna RT 2.x
  pinned with a graceful import error.
- **Space-RIC autonomy demonstrated (`oran-ntn-full-scenario`):** serving
  selection is now a sticky/hysteretic CHO model; a regional feeder-link
  outage strands UEs on the receding satellite, and as the serving link
  crosses the service elevation (default 30°, a realistic NTN minimum) the
  serving TTE falls below the on-board RIC's 5 s trigger and the Space-RIC
  AUTONOMOUSLY hands over, `space_ric_metrics.csv` now reports hundreds of
  real, geometry-driven autonomous decisions (was 0). `--serviceElev`,
  `--groundHoTteS`, `--measuredWindowS` knobs added.
- **CSV-output accuracy:** `sim_health.csv` wall-clock now measured from
  `Build()` (scenarios that install flows only via `InstallOranFlow` no
  longer report boot time); `satellite_tracks.csv` altitude from the
  propagated state, not the config constant; live per-window throughput in
  `sagin-flight-leo-e2` and a live measured SINR baseline in
  `ntn-v2x-rural-highway` (both columns previously stuck at 0 because they
  read end-of-run aggregates mid-run).

## [v2.1] - 2026-06

This release lands the **AI-Native ORAN-NTN adoption**: a real measured data
plane and O-RAN control plane across the whole toolkit. Synthetic traffic
generators and closed-form KPI shortcuts are gone, every delay, jitter, loss
and throughput figure in every example is now measured in-band on a real
mmWave NR NTN cell with SGP4 satellite mobility.

### Added: NTN/O-RAN application layer (`ntn-traffic`)

- **`NtnOranApplication` suite** replaces `OnOffApplication` toolkit-wide:
  6 traffic profiles with 5QI-correct defaults (conversational voice, eMBB
  video, URLLC periodic, mMTC periodic, Poisson background, CBR saturating),
  a 24-byte in-band **`NtnOranPayloadHeader`** (version, type, sequence,
  TX timestamp, 5QI, S-NSSAI SST/SD, QFI, src/dst id, real wire bytes, so it
  survives GTP tunneling), **`NtnOranSink`** (per-flow one-way delay,
  RFC 3550 jitter, sequence-gap loss, throughput, measured from received
  bytes) and **`NtnCommandAndControlApp`** (real-mobility telemetry +
  battery model, 5QI 69).
- **`NtnOranAiFlowMonitor`**: flow classifier/probe built on ns-3's
  FlowMonitor infrastructure, keyed by srcId+dstId+5QI+S-NSSAI, exporting
  TS 28.552 / E2SM-KPM-named series (`DRB.UEThpDl`, `DRB.RlcSduDelayDl`,
  `DRB.PacketLossRateDl`, `DRB.PdcpSduVolumeDl`, `L1M.RS-SINR`), AI feature
  windows, EWMA z-score anomaly events, and XML/CSV/InfluxDB/E2 exporters.
- **`NtnRealStackHelper`**: one call builds a real mmWave NR NTN cell
  (SpectrumPhy/MAC/RLC/PDCP/RRC/EPC) under an SGP4 satellite, with
  `InstallOranFlow()`, `EnableOranFlowMonitor()`, regenerative-payload
  options and live feeder geometry.

### Added: multi-tier RIC and payload architecture (`oran-ntn`)

- RT-RIC tier with an enforced <10 ms control-loop bound; RIC placement
  model (on-board / gateway / ground-cloud) with E2 latency from live slant
  geometry; NWDAF slice analytics + transport-path controller + cross-domain
  SMO loop; ONNX Runtime xApp inference as an optional CMake-detected
  dependency (heuristic fallback otherwise).
- Payload options A/B (transparent vs regenerative RU / RU+DU / full gNB),
  fronthaul split model (Opt 2 / 7.2a / 7.2b / Opt 8), platform latency
  classes (UAV/HAPS/LEO/MEO/GEO) with endurance enforcement, and
  measured-trigger role switching.
- New examples: `oran-ntn-ric-placement-ab`, `oran-ntn-cross-domain-slice`,
  `oran-ntn-payload-options-ab`, `ntn-platform-latency-validation`,
  `oran-ntn-emergency-communication`.

### Added: standards validation campaign

- **TR 38.821 Set-1 LEO-600 S-band calibration** (`ntn-tr38821-calibration`):
  measured CNR-vs-elevation tracks the study-case link budget (constant
  array-gain offset, FSPL slope within 0.2 dB of theory).
- **Five 3GPP NTN handover trigger classes** in `ntn-cho`: measurement (A3),
  location (D1), time (T1), elevation, and timing-advance, all executing
  handovers on the real radio (`ntn-cho-handover-traffic --trigger=...`).
- Orbital-theory test suite (SGP4 vs Kepler, Doppler envelope, ENU pass
  geometry, slant/elevation relation incl. the TR 38.821 1932 km @ 10° case).
- Repo-wide gates: `tools/check_protocol_fidelity.py` (36 checks) and
  `tools/check_ntn_standards.py` (12 checks) both PASS.

### Added: use-case flagships

- `oran-ntn-emergency-communication`: disaster scenario: payload role-switch
  to full gNB, SST=5 emergency slice, eMBB throttled live.
- `ntn-sagin-remote-coverage`: multi-MNO shared LEO cell with measured
  cost split.
- `ntn-v2x-edge-urllc`: platoon URLLC on a real LEO cell with on-board vs
  ground edge-AI placement and measured decision latency.

### Removed

- `OnOffApplication`-based traffic and every remaining closed-form
  `SnrToPer`-style KPI path in toolkit modules.

## [v2] - 2026-05

This release closes an end-to-end **CSV output-realism audit**: every column of
every example's output was checked against NTN/LEO/THz physics, gaps were fixed,
and each fix was re-verified against freshly regenerated CSVs. All affected
module test suites still PASS. It also lands a set of **cross-module examples**
so the contrib modules compose each other's APIs over a real ns-3 data plane.

### Added: cross-module examples (real data plane)

- **ntn-constellation**: `ntn-constellation-walker-traffic` (Walker-Delta +
  `ContactGraphScheduler` + `NtnRealisticTrafficHelper` UDP data plane) and
  `ntn-constellation-sgp4-mobility-traffic` (single SGP4 LEO; ground station
  auto-placed under the t=0 sub-point so a real GSL up/down pass always occurs).
- **ntn-fapi**: `ntn-fapi-leo-pass-slotloop`: the SCF-222 FAPI L1↔L2 data ABI
  driven by a real SGP4 pass from `ntn-constellation`; per-slot SINR follows the
  live elevation, with HARQ retransmission and Shannon-tracked goodput.
- **ntn-rrc**: `ntn-rrc-from-tle` now ships a bundled ISS TLE
  (`contrib/ntn-rrc/data/iss-zarya.tle`) and runs with zero arguments.

### Fixed: physical correctness (were impossible/wrong CSV values)

- **CHO** Doppler is now signed (flips +→− across a pass) instead of
  magnitude-only; sentinels (`serving_sat=4294967295`, `sinr=-100`, inflated
  `time_of_stay`) no longer leak into `ue_tracks`/`kpi`/`handover` CSVs, and
  `avg_sinr` averages only served UEs.
- **RRC** `ta_drift_rate` is now emitted in µs/s (column renamed
  `*_us_per_s`); the model/SIB19 ABI keep their s/s convention.
- **ORAN** RSRQ is clamped to the 3GPP range [−19.5, −3] dB (was reaching
  +17 dB); `action_log` success now reflects xApp confidence instead of a
  hardcoded `true`.
- **SAGIN** NLOS path loss now applies the TR 36.777 `max(LOS, NLOS)` floor.

### Changed: model realism (coarse → physical)

- **SAGIN** flight-LEO KPM now uses a full Ka-band link budget (EIRP + antenna
  gains → RSRP ≈ −73…−80 dBm), noise-based SINR, Shannon/CQI-driven throughput,
  and relative-velocity Doppler (replaces the affine/binary proxies).
- **ORAN** latency/propagation now derive from the slant range (elevation →
  range); per-slice 5QI (eMBB→9, URLLC→82, mMTC→79); `slice_id` is serialized
  correctly; cell PRB/active-UE/throughput vary with time and cell; the
  Space-RIC is now fed live KPM and the feeder outage scales to the run length,
  so on-board autonomous decisions/handovers are actually exercised.
- **RRC** `ntn-rrc-full-stack` now flies an orbital `SatSGP4MobilityModel`
  (bundled ISS TLE) instead of a straight-line model that climbed out of orbit;
  the UE sits at ground level (Islamabad) and the beam-center reference is
  offset so the UE-specific TA residual is non-zero.
- **V2X** the TraCI bridge now models realistic co-simulation step-timing jitter
  (a few ms, under the W7 100 ms gate) instead of a constant 0.

### Notes (investigated, intentionally unchanged)

- THz atmospheric-window `peakTransmittance` and `maxZenithAttenuation_dB` are
  independent inputs consumed multiplicatively (not inverses); header doc
  clarified.
- ORAN `conflict_log` is legitimately empty for the shipped xApp mix (the active
  xApps contend on disjoint resource keys).

See the v2 release notes below for the column-by-column summary and
the per-module CHANGELOG entries for the example-execution results.
