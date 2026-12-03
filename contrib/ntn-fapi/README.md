<p align="center">
  <img src="doc/figures/ntn-fapi-icon.webp" alt="ntn-fapi module icon" width="96" height="96"/>
</p>

<h1 align="center">ntn-fapi</h1>

<p align="center"><strong>A passive Small Cell Forum FAPI tap on the live mmwave MAC-PHY service access point, with a latency figure that says what it does not contain</strong></p>

<p align="center">
  <a href="https://6g-ntn.live">Live demo</a>
  &nbsp;·&nbsp;
  <a href="https://6g-ntn.live/simulator">Simulator</a>
  &nbsp;·&nbsp;
  <a href="https://github.com/Muhammaduazir69/ns3-ntn-toolkit">Toolkit</a>
  &nbsp;·&nbsp;
  <a href="https://muhammaduazir69.github.io/ns3-ntn-toolkit/modules/ntn-fapi/">Docs</a>
  &nbsp;·&nbsp;
  <a href="INSTALL.md">Install</a>
</p>

<p align="center">
  <a href="https://www.nsnam.org"><img src="https://img.shields.io/badge/ns--3-3.49-0F766E" alt="ns-3.49"/></a>
  <a href="https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html"><img src="https://img.shields.io/badge/license-GPL--2.0-4A5872" alt="GPL-2.0"/></a>
  <a href="https://doi.org/10.1109/OJCOMS.2026.3745010"><img src="https://img.shields.io/badge/DOI-10.1109%2FOJCOMS.2026.3745010-B45309" alt="DOI 10.1109/OJCOMS.2026.3745010"/></a>
</p>

<p align="center"><sub>Part of <a href="https://github.com/Muhammaduazir69/ns3-ntn-toolkit">ns3-ntn-toolkit</a>: ns-3.49 with 5G-LENA v5.2 and 14 NTN modules. Run the examples in the browser at <a href="https://6g-ntn.live">6g-ntn.live</a>.</sub></p>

## What it is

`ntn-fapi` gives ns-3 the Small Cell Forum FAPI (SCF-222) message vocabulary and a passive tap on the live mmwave MAC-PHY service access point: SLOT.indication at the radio's own cadence, DL_TTI.request from real allocations, and CRC.indication from real per-TB decodes. Every SAP call is forwarded unchanged, so the tap cannot affect the radio. The module ships only inside the toolkit tree.

## Standards

Small Cell Forum FAPI 222.10.02 and the 222.10.04 addendum, P7 slot messages only (message IDs 0x80 to 0x89; no P5 configuration messages). 3GPP TS 38.211 and TS 38.213 for the slot and frame timing the messages carry; TR 38.821 for the NTN delay budget the latency gate is anchored to.

## Quick start

Inside the toolkit, where the module is already present and built:

```bash
./ns3 run "ntn-fapi-real-stack --duration=5"
./ns3 run "ntn-fapi-leo-pass-slotloop --simSeconds=5"
```

This module ships only inside the toolkit tree; there is no standalone repository for it. It decorates the mmwave MAC-PHY SAP of the cell that `ntn-traffic` builds (the `mmwave` backend, not `contrib/nr`), so it needs that spine rather than a bare ns-3. Configure with `./ns3 configure --enable-examples --enable-tests` and build as usual. `INSTALL.md` lists the dependencies.

## Examples

| Example | What it shows | Command |
|---|---|---|
| `ntn-fapi-real-stack` | Flagship: the full FAPI data path on a measured mmwave NTN cell over an SGP4 Walker satellite; writes `fapi_sap.csv` (message counts, SAP latency, provenance) and `sim_health.csv` | `./ns3 run "ntn-fapi-real-stack --duration=20 --numUes=4"` |
| `ntn-fapi-dl-data-slotloop` | Per-TB TX_DATA and UE-side decode records (RX_DATA and CRC.indication shaped) with the HARQ retransmissions the MAC schedules after a failed decode; prints the message counts the bridge emitted next to the PHY's TB count | `./ns3 run "ntn-fapi-dl-data-slotloop --simSeconds=20"` |
| `ntn-fapi-leo-pass-slotloop` | Same data path with the satellite propagated from a TLE and the ground station at its t = 0 sub-point, so a real pass occurs | `./ns3 run "ntn-fapi-leo-pass-slotloop --simSeconds=20 --tle=contrib/ntn-rrc/data/iss-zarya.tle"` |

Other arguments, depending on the example (`--help` lists them): `--numUes`, `--altitude` (km), `--satEirpDbm`, `--outputDir`. `--scsKhz` and `--tbBytes` are still accepted so that existing command lines parse, but they are ignored: the mmwave cell keeps its own numerology and the MAC scheduler sizes every transport block. Each example also writes a KPM flow series (`<example>_kpm_series.csv`).

## Tests

```bash
./test.py -s ntn-fapi
```

The `ntn-fapi` suite (`Type::UNIT`, 17 test cases) checks SCF 222.10.02/.04 message IDs and names, numerology to SCS against TS 38.211 Table 4.2-1, DMRS bitmap round trips, DL_TTI PDU ordering, UL indication shapes, the SAP bridge on real mmwave slot timing with a finite gate-15 latency, UL_TTI.request built from real uplink grants, the RACH.indication timing-advance residual as a TS 38.213 TA command index, per-UE HARQ process IDs in CRC.indication, slot cadence, the carrier configuration read from the PHY, multi-cell isolation, link outage and run determinism. The audit run of 6 October 2026 covered the 9 cases that existed then (`t-ntn-fapi/run.log`).

## Results

The figure and table below are built from stored runs of the shipped examples, made during the toolkit audit of 6 October 2026 (`toolkit-audit-2026-10-06/runs/A1-cho-rrc-fapi/` in the author workspace, not shipped in this repository). Each configuration ran once for 5 simulated seconds with 4 UEs on the default 2.185 GHz, 20 MHz mmwave NTN cell. The script that reads them is [`doc/figures/make_results.py`](doc/figures/make_results.py).

<p align="center">
  <img src="doc/figures/ntn-fapi-results.png" alt="Left: scheduler pipeline 552 us and SAP turnaround 644 us against a one-way propagation floor of 1835 us. Right: FAPI data slots per 5 s run split into CRC pass and HARQ retransmission for four runs" width="100%"/>
</p>

*Figure 2. (a) Latency read off the MAC-PHY SAP in `ntn-fapi-real-stack` (4948 SFN/slot-matched pairs of DL_TTI.request and UE PDSCH decode; the range bar spans min to max) against the one-way propagation floor that the link geometry implies. (b) FAPI data slots per run, split by the outcome of the measured UE PDSCH decode, with the measured mean DL SINR and TBLER of each run.*

| Run (5 s, 4 UEs) | Measured SINR (dB) | Measured TBLER | Data slots sent | PDSCH decode pass | Decode fail (printed as retx) | TX_DATA.request | PHY TBs (`phy_rx_tb`) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `ntn-fapi-dl-data-slotloop`, seed 1 | 19.78 | 0.031 | 4948 | 4782 | 166 | 19094 | 19094 |
| `ntn-fapi-dl-data-slotloop`, `--RngRun=2` | 20.26 | 0.044 | 4736 | 4523 | 213 | 19041 | 19041 |
| `ntn-fapi-leo-pass-slotloop`, ISS TLE | 23.99 | 0.010 | 4759 | 4645 | 114 | 18894 | 18894 |
| `ntn-fapi-real-stack`, seed 1 | 19.78 | 0.031 | 4948 | 4782 | 166 | not printed | 19094 |

What the data say:

- TX_DATA.request equals the PHY's own TB count in every run that prints both. A free-running slot loop could not produce that identity; it is the check that the messages come from the SAP.
- The time from DL_TTI.request to the UE PDSCH decode of the same slot (the figure labels it SAP turnaround; it is a scheduling-to-decode time, since FAPI has no request and response relation between DL_TTI.request and CRC.indication) had a mean of 643.8 us, min 535.7 us and max 732.1 us; the scheduler pipeline (DL_TTI.request to SLOT.indication) averaged 552.2 us. Both sit well below the 1834.6 us one-way floor derived from the geometry, which is the arithmetic sign that no air propagation is in them (`fapi_sap.csv`, `air_propagation_present = 0`).
- `ntn-fapi-real-stack` and `ntn-fapi-dl-data-slotloop` at seed 1 produced identical radio numbers: both ride the same cell recipe and differ only in what they print.
- In the stored runs the retx column was the count of transport blocks that followed a failed decode, which equals the failure count by construction. The examples now count transport blocks whose own redundancy version is above zero, so a fresh run can print a different retx value.
- `--scsKhz` changes the FAPI-side slot label only. The 15 kHz audit run (`fapi-dl-scs15`) reproduced the 30 kHz numbers exactly, because the mmwave cell keeps its own numerology.

## Why this module

FAPI is the interface between MAC and PHY that real base stations are built on. The reason to model it in a simulator is to ask what an NTN round trip does to a slot pipeline designed for a terrestrial one, and that question needs messages produced by a real scheduler at real slot timing, not structs filled on a timer.

`ntn-fapi` gives ns-3 the SCF-222 message vocabulary and a bridge that decorates the live mmwave MAC-PHY service access point (SAP). SLOT.indication fires at the radio's own cadence, DL_TTI.request comes from real downlink allocations, and the CRC.indication struct carries the real per-TB decode outcome of the downlink transport block at the UE. The bridge is a tap, not a split: every SAP call is forwarded unchanged and no PHY consumes a FAPI message, so changing or dropping one cannot affect the radio. HARQ state is keyed by frame, subframe, slot and RNTI, because keying by slot alone let two terminals in the same slot overwrite each other.

One point the module states rather than implies: the backend it decorates has no propagation delay model, so the measured interval from DL_TTI.request to the UE decode of that slot is a slot-pipeline time and not an NR-NTN turnaround. The bridge probes the channel and labels the value `measured-no-air-propagation`, and the test gate asserts that the mean stays below the geometric one-way floor of the configured link.

## System design

<p align="center">
  <img src="doc/figures/ntn-fapi-architecture.png" alt="ntn-fapi architecture: NtnFapiSapBridge sits between the mmwave MAC and PHY with a provider decorator recording DL_TTI, UL_TTI and TX_DATA requests and a user decorator recording SLOT.indication; OnPhyRx turns the PHY decode trace into RX_DATA and CRC indications" width="100%"/>
</p>

*Figure 1. `NtnFapiSapBridge` interposes two forwarding decorators between an already-wired `MmWaveEnbMac` and `MmWaveEnbPhy`. Every SAP call is forwarded unchanged; the FAPI struct is recorded as a side effect, so the bridge observes the slot timing without perturbing it. The reverse path (RX_DATA.indication and CRC.indication shaped records) is fed from the UE downlink reception trace, where the mmwave error model has already decided the TB. In SCF FAPI those two messages report PUSCH reception at the gNB and a PDSCH outcome travels as HARQ-ACK in UCI.indication, which this module does not emit; read the CRC counters as UE-side PDSCH decode outcomes. Source: [`doc/figures/make_architecture.py`](doc/figures/make_architecture.py).*

## Architecture and classes

All types live in `namespace ns3::fapi`.

| Class / header | Role |
|---|---|
| `NtnFapiSapBridge` (`model/ntn-fapi-sap-bridge.h`) | Decorates a live `MmWaveEnbMac` / `MmWaveEnbPhy` pair (`InstallEnb()`); records SLOT.indication, DL_TTI.request, UL_TTI.request, TX_DATA.request (stamped with the slot and PDU index of its PDSCH PDU), CRC.indication (UE-side PDSCH decode outcomes) and RACH.indication, and counts RX_DATA.indication without tracing it; measures the DL_TTI.request to UE decode latency and labels its provenance; `SetNtnTimingAdvance()` puts the TA residual into RACH.indication as a TS 38.213 section 4.2 TA command index (units of 16 x 64 T_c / 2^mu, range 0 to 3846; a residual beyond that range is reported as invalid, 0xFFFF, and counted); SLOT.indication is emitted once per slot, although the mmwave PHY calls the SAP once per variable TTI. |
| `fapi-common.h` | `MessageId` codes and names, `Numerology` with `SubCarrierSpacingKhz()`, `CarrierConfig`, `CellConfig`, `BwpInfo`, `DmrsConfig`; tracked spec versions `kScfFapiBase` and `kScfFapiAddendum`. |
| `fapi-messages.h` | Message structs, each with a `static constexpr MessageId kId`: `DlTtiRequest`, `UlTtiRequest`, `SlotIndication`, `UlDciRequest`, `TxDataRequest` (carries the TB bytes), `RxDataIndication`, `CrcIndication`, `SrsIndication`, `RachIndication`. |
| `fapi-pdu-types.h` | PDU descriptors with SCF field names: `PdcchPdu`, `PdschPdu`, `CsiRsPdu`, `PuschPdu`, `PucchPdu`, `SrsPdu`, `PrachPdu`. |
| `fapi-helpers.h` | `DmrsFapiToBitArray()` and its inverse, `GetMessageId<Msg>()`. |

## Dependencies

ns-3.49 core, network and spectrum; the in-tree `mmwave` module (the decorated SAP) and `lte`, which `mmwave` builds on; `ntn-traffic` (linked by the library for the real-stack test, and used by the examples); `ntn-constellation` and `ntn-cho` for the examples.

## Scope and limitations

- The structs are a source-level C++ model with SCF field names. They use `std::vector` and `std::variant`, have no fixed byte layout and are not serialized, so they are not a drop-in ABI for NVIDIA Aerial cuPHY or OAI nFAPI.
- The decorated mmwave channel has no propagation delay model, so the SAP latency excludes the NTN round trip. Read it as a slot-pipeline turnaround.
- In the stored example runs UL_TTI.request carried no grant (20000 requests, 0 with a grant), since those scenarios carry downlink traffic; the uplink path is exercised by the unit test.
- CRC.indication and RX_DATA.indication are filled from the UE downlink decode, not from gNB PUSCH reception, and UCI.indication is not emitted. UL_DCI.request and SRS.indication exist as structs only. RX_DATA.indication is counted, not traced, and carries no payload bytes.
- No P5 message is modeled: there is no CONFIG.request or START.request. `Configure()` stores carrier and cell values that `InstallEnb()` reads from the running PHY.
- The only NTN timing input is the RACH timing-advance residual the scenario sets with `SetNtnTimingAdvance()`. There is no K_offset and UL_TTI.request slots are not shifted.
- CRC `ul_cqi` is the decode SINR in integer dB, not the SCF UL_CQI encoding; `timingAdvance` and `rssi` are reported as invalid (0xFFFF).
- `--scsKhz` and `--tbBytes` do not change the radio; see Results.
- The `--radio=nr` path of `ntn-fapi-real-stack` has no stored output; the bridge is written against the mmwave SAP.

## Citation

If you use this module, please cite the toolkit article:

```bibtex
@article{uzair2026ns3ntntoolkit,
  author  = {Uzair, Muhammad and others},
  title   = {ns3-ntn-toolkit: An Integrated ns-3 Platform for {6G} Non-Terrestrial Networks},
  journal = {IEEE Open Journal of the Communications Society},
  year    = {2026},
  doi     = {10.1109/OJCOMS.2026.3745010}
}
```

## License

GPL-2.0-only, matching ns-3.

## Contact

**Muhammad Uzair**, Independent Researcher. muhammaduzairr69@gmail.com, [ORCID 0009-0002-4104-2680](https://orcid.org/0009-0002-4104-2680).
Part of the [ns3-ntn-toolkit](https://github.com/Muhammaduazir69/ns3-ntn-toolkit); mirrored on [GitLab](https://gitlab.com/ns3-ntn-toolkit).
