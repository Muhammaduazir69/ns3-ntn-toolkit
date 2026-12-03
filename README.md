<p align="center">
  <a href="https://6g-ntn.live">
    <picture>
      <source media="(prefers-color-scheme: dark)" srcset="docs/branding/banner-dark.png"/>
      <source media="(prefers-color-scheme: light)" srcset="docs/branding/banner-light.png"/>
      <img src="docs/branding/banner-light.png" alt="ns3-ntn-toolkit: 6G non-terrestrial network simulation on ns-3, with a browser control center. ns-3.49, 5G-LENA v5.2, 14 modules." width="100%"/>
    </picture>
  </a>
</p>

<p align="center">
  <a href="https://doi.org/10.1109/OJCOMS.2026.3745010"><img src="https://img.shields.io/badge/DOI-10.1109%2FOJCOMS.2026.3745010-B45309" alt="DOI 10.1109/OJCOMS.2026.3745010"/></a>
  <a href="https://hub.docker.com/r/uzairdocker69/ns3-ntn-toolkit"><img src="https://img.shields.io/docker/v/uzairdocker69/ns3-ntn-toolkit?sort=semver&label=docker&logo=docker&logoColor=white&color=0F766E" alt="Docker image version"/></a>
  <a href="https://github.com/Muhammaduazir69/ns3-ntn-toolkit/releases/latest"><img src="https://img.shields.io/github/v/release/Muhammaduazir69/ns3-ntn-toolkit?label=release&color=0F766E" alt="Latest release"/></a>
  <a href="https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html"><img src="https://img.shields.io/badge/license-GPL--2.0-4A5872" alt="GPL-2.0"/></a>
  <a href="https://www.nsnam.org"><img src="https://img.shields.io/badge/ns--3-3.49-0F766E" alt="ns-3.49"/></a>
</p>

<p align="center">
  <a href="https://6g-ntn.live">Live demo</a>
  &nbsp;·&nbsp;
  <a href="https://6g-ntn.live/simulator">Simulator</a>
  &nbsp;·&nbsp;
  <a href="https://muhammaduazir69.github.io/ns3-ntn-toolkit/">Documentation</a>
  &nbsp;·&nbsp;
  <a href="INSTALL.md">Install guide</a>
  &nbsp;·&nbsp;
  <a href="SCOPE_AND_LIMITATIONS.md">What it does not model</a>
  &nbsp;·&nbsp;
  <a href="https://gitlab.com/ns3-ntn-toolkit/ns3-ntn-toolkit">GitLab mirror</a>
  &nbsp;·&nbsp;
  <a href="https://youtu.be/JNStiBst68I">5-minute video</a>
</p>

**ns3-ntn-toolkit** is a pre-integrated ns-3.49 platform for 6G non-terrestrial networks: LEO satellite
constellations, 3GPP NR-NTN protocol stacks, O-RAN control loops, terahertz links and reinforcement-learning
agents, in one tree that clones, builds and runs. It is a fork of ns-3.49 with 5G-LENA v5.2, carrying 14 custom
modules and three vendored upstreams, wired so that a satellite's propagated position drives a real NR spectrum
PHY, a handover decision rides a real Xn interface with a real propagation delay, and every KPI a scenario prints
came off a packet that crossed the air interface. The decision plane and the measurement plane are the same plane:
a handover trigger that fires moves a terminal onto a cell whose SINR is then measured. It is written for
researchers in LEO communications, NR-NTN mobility, satellite O-RAN, sub-terahertz links, space-air-ground
networks and reinforcement learning for satellite radio resource management.

## Try it in the browser

- **[6g-ntn.live](https://6g-ntn.live)** runs the toolkit's examples in the browser, with open datasets
  (CC BY 4.0), a 3D globe of real constellations, a scenario gallery, a validation page and a research forum.
- **[6g-ntn.live/simulator](https://6g-ntn.live/simulator)** starts the examples with editable parameters and
  streams the live ns-3 console.

## Status

| | |
|---|---|
| Base | ns-3.49 with 5G-LENA v5.2 (`contrib/nr`, NTN changes kept as patches in [`contrib/nr/ntn-patches`](contrib/nr/ntn-patches/README.md)) |
| Modules | 14 custom modules, 115 examples |
| Tests | 75 of 75 test suites pass (toolkit, SNS3 and thz-ntn suites, run one at a time on a clean full build, 3 Dec 2026) |
| Examples at defaults | 99 of 104 exit 0 and 83 of 83 `sim_health` gates pass; the other 5 are the 4 Sionna examples, which need a live Sionna RT server by design, and `ntn-scalability-load-regimes`, which needs about 49 minutes at its defaults |
| Validation | A code and claims audit of all 14 modules against their READMEs and cited clauses (29 Nov to 3 Dec 2026) recorded 228 findings, 4 of them critical. All 4 critical findings are fixed, including per-UE uplink timing advance in the `nr` stack. Items that need feature-sized work or change published numbers are deferred, and the module READMEs state them where they apply |
| Scope | [SCOPE_AND_LIMITATIONS.md](SCOPE_AND_LIMITATIONS.md) is the authoritative list of what the toolkit does not model |

## Quick start

### Docker, no build required

The image holds the whole toolkit, prebuilt: ns-3.49, all 14 modules, the SNS3 `satellite` stack, the mmWave and
5G-LENA `nr` stacks, the Python tooling and the digital-twin server.

```bash
docker pull uzairdocker69/ns3-ntn-toolkit:latest

# A LEO conditional-handover pass on a real NR cell under satellite mobility
docker run --rm uzairdocker69/ns3-ntn-toolkit:latest \
  ./ns3 run "ntn-cho-real-stack --trigger=d2 --duration=60"
```

`docker run --rm -it uzairdocker69/ns3-ntn-toolkit:latest bash` opens a shell inside the built tree.

### From source

```bash
git clone --branch ntn-integration-v4 https://github.com/Muhammaduazir69/ns3-ntn-toolkit.git && cd ns3-ntn-toolkit
contrib/sns3-patches/fetch-sns3.sh --no-data   # pinned SNS3 base + toolkit patch; drop --no-data for the 2 GB data set
./ns3 configure --enable-examples --enable-tests
./ns3 build
```

Then `./ns3 run ntn-real-stack-smoke`. The SNS3 `satellite` module is a compile-time dependency that this
repository does not vendor; `fetch-sns3.sh` checks out sns3-satellite tag 3.48 and applies the toolkit patch
([details](contrib/sns3-patches/README.md)). Examples and tests that load SNS3 scenarios need the data set.
Prerequisites, GPU setup for Sionna RT and troubleshooting are in [INSTALL.md](INSTALL.md).

## Modules

Twelve modules are also published as standalone repositories on GitHub and GitLab; `ntn-traffic` and `ntn-fapi`
live only in this repository. A standalone module is not self-contained: every module's examples link
`ntn-traffic`, several libraries link sibling modules, and the patched SNS3 `satellite` module links `ntn-traffic`
too. In practice a module is added to this tree, or to an ns-3.49 tree that already holds the siblings its
`INSTALL.md` lists.

| | Module | What it gives you | Repository |
|---|---|---|---|
| <img src="docs/branding/icons/modules/ntn-constellation-128.webp" alt="" width="48" height="48"/> | [**ntn-constellation**](contrib/ntn-constellation/README.md) | SGP4 from TLEs, Kepler + J2 for generated Walker shells, ISL contact-graph routing, constellation presets | [GitHub](https://github.com/Muhammaduazir69/ntn-constellation) |
| <img src="docs/branding/icons/modules/ntn-sagin-128.webp" alt="" width="48" height="48"/> | [**ntn-sagin**](contrib/ntn-sagin/README.md) | Ground, UAV, HAPS and LEO layers, TR 36.777 air-to-ground channel, store and forward across contact gaps | [GitHub](https://github.com/Muhammaduazir69/ntn-sagin) |
| <img src="docs/branding/icons/modules/ntn-v2x-128.webp" alt="" width="48" height="48"/> | [**ntn-v2x**](contrib/ntn-v2x/README.md) | NR sidelink PC5 Mode 2, SAE J2735 basic safety messages, SUMO traces, a relay decision that gates the flow | [GitHub](https://github.com/Muhammaduazir69/ntn-v2x) |
| <img src="docs/branding/icons/modules/ntn-traffic-128.webp" alt="" width="48" height="48"/> | [**ntn-traffic**](contrib/ntn-traffic/README.md) | `NtnRealStackHelper`: the measured NR NTN data plane (PHY, HARQ, RLC, PDCP, RRC, EPC) every module builds on | toolkit only |
| <img src="docs/branding/icons/modules/ntn-cho-128.webp" alt="" width="48" height="48"/> | [**ntn-cho**](contrib/ntn-cho/README.md) | Conditional handover with time-to-exit and the TS 38.331 NTN trigger set (A3, D1, D2, T1) | [GitHub](https://github.com/Muhammaduazir69/ntn-cho-framework) |
| <img src="docs/branding/icons/modules/ntn-rrc-128.webp" alt="" width="48" height="48"/> | [**ntn-rrc**](contrib/ntn-rrc/README.md) | SIB19 with `cellSpecificKoffset` consumed by the scheduler, payload-aware timing advance, DRX that gates a flow | [GitHub](https://github.com/Muhammaduazir69/ntn-rrc) |
| <img src="docs/branding/icons/modules/ntn-fapi-128.webp" alt="" width="48" height="48"/> | [**ntn-fapi**](contrib/ntn-fapi/README.md) | SCF-222 FAPI tap on a live MAC-PHY SAP with per-UE HARQ state | toolkit only |
| <img src="docs/branding/icons/modules/ntn-slice-128.webp" alt="" width="48" height="48"/> | [**ntn-slice**](contrib/ntn-slice/README.md) | eMBB, URLLC and mMTC with per-5QI bearers and SLA percentiles from a delay histogram | [GitHub](https://github.com/Muhammaduazir69/ntn-slice) |
| <img src="docs/branding/icons/modules/thz-ntn-128.webp" alt="" width="48" height="48"/> | [**thz-ntn**](contrib/thz-ntn/README.md) | 100 GHz to 1 THz on ITU-R P.676-13, P.618-13, P.838-3 and P.840, pointing error, RIS | [GitHub](https://github.com/Muhammaduazir69/ns3-thz-ntn) |
| <img src="docs/branding/icons/modules/ntn-sionna-128.webp" alt="" width="48" height="48"/> | [**ntn-sionna**](contrib/ntn-sionna/README.md) | NVIDIA Sionna RT ray tracing with per-query provenance and a TR 38.811 calibrator | [GitHub](https://github.com/Muhammaduazir69/ntn-sionna) |
| <img src="docs/branding/icons/modules/oran-ntn-128.webp" alt="" width="48" height="48"/> | [**oran-ntn**](contrib/oran-ntn/README.md) | Space O-RAN: E2 and A1 loops on a measured radio, RIC placement from live slant geometry, A1 intent leases | [GitHub](https://github.com/Muhammaduazir69/oran-ntn) |
| <img src="docs/branding/icons/modules/ns3-ai-ntn-128.webp" alt="" width="48" height="48"/> | [**ns3-ai-ntn**](contrib/ns3-ai-ntn/README.md) | ns3-ai fork: Gymnasium 1.0 over versioned shared memory, AI-RAN inference contract | [GitHub](https://github.com/Muhammaduazir69/ns3-ai) |
| <img src="docs/branding/icons/modules/ntn-observability-128.webp" alt="" width="48" height="48"/> | [**ntn-observability**](contrib/ntn-observability/README.md) | One scene recorder feeding InfluxDB, Grafana, NetSimulyzer and Cesium, with a reproducibility manifest | [GitHub](https://github.com/Muhammaduazir69/ntn-observability) |
| <img src="docs/branding/icons/modules/ntn-digital-twin-128.webp" alt="" width="48" height="48"/> | [**ntn-digital-twin**](contrib/ntn-digital-twin/README.md) | FastAPI constellation twin whose handover schedule ns-3 actuates; one shared A3 guard | [GitHub](https://github.com/Muhammaduazir69/ntn-digital-twin) |
| | [**satellite (SNS3)**](contrib/sns3-patches/README.md) | Vendored upstream, fetched at build time: SGP4 mobility, DVB-S2 and RCS2 link results, antenna patterns, TLE corpus | [sns3-satellite](https://github.com/sns3/sns3-satellite) |

Each module README has its project page, release and documentation links.

## Architecture

<p align="center">
  <img src="docs/architecture.png" alt="ns3-ntn-toolkit architecture: orbital and mobility, protocol L1 to L3, physical layer, control and learning, and operations layers over vendored 5G-LENA NR (v5.2), SNS3 satellite and mmWave NR, on an ns-3.49 simulation core with four documented patches and the mmWave LTE fork" width="960"/>
</p>

<p align="center"><sub>Architecture as published in the accompanying article. Amber arrows follow one run left to right: orbit state, beam trigger, THz xApps, KPI export.</sub></p>

The modules sit in five layers over the ns-3.49 core and three upstream stacks: 5G-LENA `nr` v5.2 and mmWave,
both vendored, and SNS3 `satellite`, fetched at build time. The orbital and mobility layer (`ntn-constellation`, `ntn-sagin`, `ntn-v2x`) produces one
ephemeris that every other layer reads. The protocol layer (`ntn-traffic`, `ntn-cho`, `ntn-rrc`, `ntn-fapi`,
`ntn-slice`) runs on the real NR data plane that `NtnRealStackHelper` builds, and the physical layer (`thz-ntn`,
`ntn-sionna`) plugs in as ns-3 propagation-loss models. Control and learning (`oran-ntn`, `ns3-ai-ntn`) read
measured KPIs and act on the radio, and operations (`ntn-observability`, `ntn-digital-twin`) export the run and
feed predictions back into it.

## Results at a glance

Every number below is measured in a stored run and traced, in the module README, to its data path, run count and
the script that draws the figure.

| Module | At a glance | Details |
|---|---|---|
| `oran-ntn` | An A1 intent lease cuts the time a cell falls short of its intent from 5.7 % to 3.3 % at one gateway; on-board near-RT control avoids the 19 % deadline misses ground-only control has with one or two gateways (240 runs, 10 seeds per point). | [results](contrib/oran-ntn/README.md#results) |
| `ns3-ai-ntn` | Gym transfers cost about 18x fewer CPU cycles than ns3-gym (upstream benchmark, 6 seeds); `OranNtnGymHandover` steps on a measured radio. | [results](contrib/ns3-ai-ntn/README.md#results) |
| `ntn-observability` | A 60 s LEO pass read back from the exported line protocol: SINR about 25 dB, 4.7 Mb/s, elevation 89 to 51 degrees. | [results](contrib/ntn-observability/README.md#results) |
| `ntn-digital-twin` | A deterministic 66-satellite twin run exports 5 handovers in 45 min for ns-3 to actuate. | [results](contrib/ntn-digital-twin/README.md#results) |
| `ntn-cho` | Exit-triggered handover rate in ns-3 within a few percent of the exact-geometry Monte Carlo (0.242 against 0.234 per terminal-minute). The older four-policy table is historical; see below. | [results](contrib/ntn-cho/README.md#results) |
| other modules | Each module README carries its measured results with source paths and run counts. | [ntn-constellation](contrib/ntn-constellation/README.md#results), [ntn-sagin](contrib/ntn-sagin/README.md#results), [ntn-v2x](contrib/ntn-v2x/README.md#results), [ntn-traffic](contrib/ntn-traffic/README.md#results), [ntn-rrc](contrib/ntn-rrc/README.md#results), [ntn-fapi](contrib/ntn-fapi/README.md#results), [ntn-slice](contrib/ntn-slice/README.md#results), [thz-ntn](contrib/thz-ntn/README.md#results), [ntn-sionna](contrib/ntn-sionna/README.md#results) |

**Historical: conditional handover over a LEO shell (April 2026).** Ten seeds, a 780 km Walker shell at 86.4
degrees inclination, four algorithms on the same geometry and traffic: A3 RSRP 463.3 ± 66.8 handovers per run
(69.16 % success, 50.23 % ping-pong), time-based 361.7 ± 42.4 (63.14 %, 0.00 %), location-based 199.5 ± 56.0
(98.69 %, 57.07 %) and TTE-aware 134.6 ± 16.3 (83.14 %, 0.00 %), 95 % intervals over the seeds. This table was
produced by the earlier self-contained version of `ntn-cho-full-constellation`. The December 2026 validation
found that the current example cannot produce it (it builds one serving satellite plus its neighbors and runs the
CHO for one UE), so it was withdrawn from the ntn-cho README and is kept here only as a record until it is rerun.

**O-RAN xApp routing (stored run, five xApps).** One 600 s run of `oran-ntn-full-scenario` with five active xApps
and 71 E2 nodes: 7,738 near-real-time decisions producing **71,967** recorded actions and 0 conflicts. One
decision fans out to many actions, and Doppler compensation dominates (4,272 decisions, 68,489 actions), so the
metrics file carries both counts per xApp. The scenario now registers 13 xApps, and the December 2026 fixes
changed TN-NTN steering and handover-control routing, so a rerun will give different counts. In this scenario
the RC path records actions; the examples that actuate the radio are listed in the
[oran-ntn README](contrib/oran-ntn/README.md#examples).

The run outputs behind these two campaigns are in the author's workspace and are not shipped in this repository.

## How the numbers are kept honest

- **Provenance on every metric.** Every scenario built on `NtnRealStackHelper` writes `sim_health.csv`, labeling
  each value as measured in band, modeled from a closed form, or configured. Examples that stand up no radio at
  all (calculators, trace tools, the THz sweeps) have nothing to attest and write none.
- **Gates that can fail.** `tools/check_ntn_standards.py` runs 22 NTN test suites and 12 further gates (TR 38.821
  Set-1 link budget, band conformance, the published latency bands and all six NTN handover trigger classes, each
  asserted on its own firing count). `tools/check_doc_claims.py` fails when a README makes a capability claim the
  code contradicts or quotes a number the committed data does not carry, and `tools/check_dashboard_producers.py`
  walks each dashboard panel back to the code that emits it.
- **A stated boundary.** [SCOPE_AND_LIMITATIONS.md](SCOPE_AND_LIMITATIONS.md) lists what is not modeled, among
  others Rel-19 AI/ML lifecycle management, the multi-tap NTN-TDL, and where propagation delay rides the transport
  leg rather than the air interface.

To reproduce a result:

```bash
./ns3 run "ntn-tr38821-calibration --outputDir=out/"   # TR 38.821 Set-1 LEO-600 link-budget calibration
python3 tools/check_ntn_standards.py                    # the standards gate set
./test.py -s ntn-cho -s oran-ntn -s thz-ntn -s ntn-constellation
```

Not every example takes `--outputDir`; a few hardcode their output directory, so check `--PrintHelp` before
scripting a sweep. The Docker image is the reproducible path, because SNS3 is fetched at build time.

## Documentation

| Where | What is there |
|---|---|
| [Documentation site](https://muhammaduazir69.github.io/ns3-ntn-toolkit/) | Getting started, architecture, per-module pages, papers, citation |
| [INSTALL.md](INSTALL.md) | Prerequisites, source build, Docker, GPU setup, troubleshooting |
| [SCOPE_AND_LIMITATIONS.md](SCOPE_AND_LIMITATIONS.md) | Architectural boundaries, stated explicitly |
| [CHANGELOG.md](CHANGELOG.md) | Release history for the toolkit and each module |
| [CONTRIBUTING.md](CONTRIBUTING.md) | How to add a module or a scenario |
| `contrib/<module>/README.md` | Per-module reference, examples and install notes |

## Standards implemented

**3GPP.** TR 38.811 (NTN channel model, aperture, shadow-fading sigma tables, Rician K-factor, NTN-TDL), TR 38.821
(NTN solutions, Set-1 LEO-600 and GEO reference parameters, handover interruption budget), TS 38.101-5 (NTN FR1
bands n255 and n256, channel bandwidths), TS 38.133, TS 38.211, TS 38.213 (K_offset, timing advance), TS 38.214
(CQI and MCS tables), TS 38.300, TS 38.321, TS 38.331 (SIB19, CondEvent A3/A4/D1/D2/T1, conditional
reconfiguration), TS 38.413, TS 38.423 (Xn), TS 38.885 (V2X sidelink), TS 28.552 (performance measurements),
TR 36.777 (aerial vehicles), TR 37.885, TR 38.901.

**ITU-R.** P.676-13 (gaseous attenuation), P.618-13 (Earth-space propagation), P.838-3 (rain), P.840 (cloud and
fog), P.681-11 (land mobile satellite), P.835-6 (reference atmospheres).

**O-RAN Alliance.** E2AP, E2SM-KPM, E2SM-RC, A1 policy, WG2 and WG3 architecture, non-real-time and near-real-time
RIC.

**Others.** ETSI EN 302 307-1 (DVB-S2 MODCOD), SAE J2735 (basic safety message), Small Cell Forum FAPI 222.10.02.

## Citing this work

If the toolkit contributes to a publication, please cite the article that describes it. Machine-readable metadata
is in [CITATION.cff](CITATION.cff); the [citation page](https://muhammaduazir69.github.io/ns3-ntn-toolkit/cite/)
also has an entry for the software release (v2.6.1 is the version the article describes).

> M. Uzair, B. G. Aldahlan, A. A. Albar, H. Althumali and A. Alghammas,
> "ns3-ntn-toolkit: An integrated ns-3 platform for 6G non-terrestrial networks,"
> *IEEE Open Journal of the Communications Society*, vol. 7, pp. 13440-13467,
> 2026, doi: [10.1109/OJCOMS.2026.3745010](https://doi.org/10.1109/OJCOMS.2026.3745010).

```bibtex
@article{uzair2026ns3ntntoolkit,
  author  = {Uzair, Muhammad and Aldahlan, Bassma G. and Albar, Ali A. and
             Althumali, Huda and Alghammas, Adnan},
  title   = {ns3-ntn-toolkit: An Integrated ns-3 Platform for 6G
             Non-Terrestrial Networks},
  journal = {IEEE Open Journal of the Communications Society},
  volume  = {7},
  pages   = {13440--13467},
  year    = {2026},
  doi     = {10.1109/OJCOMS.2026.3745010}
}
```

## Author and contact

**Muhammad Uzair**, Independent Researcher.
Email [muhammaduzairr69@gmail.com](mailto:muhammaduzairr69@gmail.com),
ORCID [0009-0002-4104-2680](https://orcid.org/0009-0002-4104-2680),
[LinkedIn](https://www.linkedin.com/in/muhammad-uzair-285331185/).
Questions and bug reports are welcome as [GitHub issues](https://github.com/Muhammaduazir69/ns3-ntn-toolkit/issues).

## License

The toolkit's own code is GPL-2.0-only, matching ns-3. Vendored upstreams keep their own licenses: the SNS3
`satellite` module, the `mmwave` module, 5G-LENA `nr`, `netsimulyzer` and the `ns3-ai` fork are each governed by
the license in their own subtree. SNS3 is not in this repository; its `LICENSE` file is GPL-3.0 while most of its
source headers state GPL version 2, so a binary that links it (the Docker image included) is labeled
`GPL-2.0-only AND GPL-3.0-only`. Branding assets and their third-party sources are credited in
[docs/branding/CREDITS.md](docs/branding/CREDITS.md).

<details>
<summary>Keywords</summary>

6G, non-terrestrial network, NTN simulator, ns-3, ns-3.49, LEO satellite constellation, satellite communication,
satellite network simulation, 3GPP Release 17, Release 18, Release 19, NR-NTN, 5G NR, 5G-LENA, mmWave, SGP4,
Walker-Delta, two-line element, orbital propagation, conditional handover, CHO, time-to-exit, TTE, handover
trigger, CondEventD2, SIB19, K_offset, timing advance, Doppler, inter-satellite link, ISL, feeder link,
regenerative payload, transparent payload, on-board processing, link budget, EIRP, beam hopping, O-RAN, RAN
intelligent controller, RIC, xApp, rApp, E2 interface, E2SM-KPM, E2SM-RC, A1 policy, FlexRIC, Space O-RAN,
network slicing, 5QI, S-NSSAI, URLLC, eMBB, mMTC, terahertz communication, THz, sub-THz, molecular absorption,
ITU-R P.676, atmospheric attenuation, rain attenuation, scintillation, reconfigurable intelligent surface, RIS,
Sionna RT, ray tracing, GPU channel modeling, digital twin, network digital twin, reinforcement learning, deep
reinforcement learning, Gymnasium, ns3-ai, multi-agent reinforcement learning, radio resource management,
space-air-ground integrated network, SAGIN, HAPS, UAV communication, V2X, vehicle-to-everything, NR sidelink,
PC5, SAE J2735, SUMO, FAPI, Small Cell Forum, NetSimulyzer, Cesium, InfluxDB, Grafana, reproducible research,
open-source simulator.

</details>
