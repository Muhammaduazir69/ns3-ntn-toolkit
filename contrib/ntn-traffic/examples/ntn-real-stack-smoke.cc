// SPDX-License-Identifier: GPL-2.0-only
//
// ntn-real-stack-smoke — Phase-0 validation of NtnRealStackHelper.
//
// Stands up a single LEO gNB (satellite) over a small set of ground UEs using a
// REAL mmwave NR air interface (SpectrumPhy + MAC + HARQ + RLC/PDCP + EPC),
// runs UDP traffic over the radio, and reports MEASURED SINR/TBLER/throughput
// from PHY trace sources + FlowMonitor. This is the template every NTN module
// adopts in Phase 1+ (see 2026-06 protocol-fidelity audit.md).
//
// Run:
//   ./ns3 run "ntn-real-stack-smoke --simTime=10 --numUes=4 --altKm=600"

#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/ntn-real-stack-helper.h"
#include "ns3/ntn-tr38811-mobility-model.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/walker-constellation.h"

#include <algorithm>
#include <cmath>


using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NtnRealStackSmoke");

int
main(int argc, char* argv[])
{
    bool strictGates = false;
    double simTime = 10.0;
    double channelUpdateMs = -1.0; // -1 = leave the helper default
    bool airDelay = false; // put the slant on the air interface, not the backhaul
    std::string tddPattern = ""; // empty = ns-3 default (all flexible)

    uint32_t numUes = 4;
    double altKm = 600.0;
    double satEirpDbm = -1.0; // sentinel: backend-appropriate default chosen below
    double freqGhz = 2.185; // TS 38.101-5 n256 downlink block (2170-2200 MHz). Was 2.0,
                              // which is n256 UPLINK and never conformant as a DL carrier.
    double bwMhz = 20.0; // TS 38.101-5 Table 5.3.5-1: n256 allows 5/10/15/20 MHz.
                          // 50 MHz is not a legal NTN FR1 channel.
    std::string radio = "nr"; // radio backend: nr (FR1) or mmwave
    std::string outputDir = "ntn-real-stack-smoke-out";
    // NT-07: two TR 38.811 features shipped with no way to reach them from a
    // scenario. SetSatelliteBeam and SetNtnScenario existed on the helper and
    // had zero callers anywhere in the tree, so the 6.4.1 beam pattern never
    // entered any propagation chain and every run in the toolkit silently used
    // the Suburban shadow-fading bins.
    bool satBeam = false;
    double beamwidthDeg = 4.4127; // TR 38.821 Table 6.1.1.1-1 Set-1, LEO-600 S-band
    double beamCenterXKm = 0.0;   // fixed beam centre offset east of the UEs; 0 = track them
    std::string ntnScenario = "suburban";
    // Wave 1: Set-1 terminal/payload by default on the nr S-band carrier (C7),
    // channel model choice (C3), and a real gateway for the feeder (C5).
    bool set1 = true;
    std::string channel = "legacy"; // legacy | ns3ntn
    bool fading = true;
    double gwDistanceKm = 500.0;
    bool excessLoss = true;

    CommandLine cmd;
    cmd.AddValue("strictGates",
                 "WF-07: abort the run if any fidelity gate fails, instead of printing FAIL and "
                 "carrying on. SetStrictGates had no callers anywhere, so every gate the helper "
                 "evaluates could only ever warn.",
                 strictGates);
    cmd.AddValue("simTime", "Simulation time [s]", simTime);
    cmd.AddValue("channelUpdateMs",
                 "3GPP spatial-channel regeneration period [ms]. 0 freezes the "
                 "cluster geometry at t=0 for the whole run; -1 keeps the helper "
                 "default.",
                 channelUpdateMs);
    cmd.AddValue("airDelay",
                 "Put the service-link slant on the AIR INTERFACE via a real "
                 "ConstantSpeedPropagationDelayModel, instead of folding it into "
                 "the backhaul. The UE applies the TS 38.213 4.2 timing advance "
                 "(N_TA = 2 x slant / c, ntn-patch 27); on a TDD carrier its advanced "
                 "uplink costs it the downlink control arriving meanwhile. See "
                 "SCOPE_AND_LIMITATIONS.md A6.",
                 airDelay);
    cmd.AddValue("tddPattern",
                 "gNB TDD slot pattern, e.g. \"DL|DL|DL|F|UL|DL|DL|DL|F|UL|\". "
                 "Empty keeps the ns-3 all-flexible default.",
                 tddPattern);
    cmd.AddValue("numUes", "Number of ground UEs", numUes);
    cmd.AddValue("altKm", "Satellite altitude [km]", altKm);
    cmd.AddValue("satEirpDbm", "Satellite EIRP / gNB Tx power [dBm]; -1 = backend default", satEirpDbm);
    cmd.AddValue("freqGhz", "Carrier frequency [GHz]", freqGhz);
    cmd.AddValue("bwMhz", "Bandwidth [MHz]", bwMhz);
    cmd.AddValue("radio", "Radio backend: nr (FR1) or mmwave", radio);
    cmd.AddValue("outputDir", "Output directory", outputDir);
    cmd.AddValue("satBeam",
                 "NT-07: chain the TR 38.811 6.4.1 satellite beam pattern (off-boresight "
                 "roll-off) onto the measured channel. Off by default: turning it on moves "
                 "every measured SINR in the run.",
                 satBeam);
    cmd.AddValue("beamwidthDeg", "3 dB beamwidth for --satBeam [deg]", beamwidthDeg);
    cmd.AddValue("beamCenterXKm",
                 "Fixed beam-centre offset east of the UE cluster [km] for --satBeam. 0 keeps the beam "
                 "tracking the terminal, which puts theta at 0 and the roll-off at 0 dB - "
                 "that is exactly why a steered-beam calibration reports a constant offset.",
                 beamCenterXKm);
    cmd.AddValue("ntnScenario",
                 "NT-07: TR 38.811 deployment scenario selecting the shadow-fading sigma bins: "
                 "denseurban | urban | suburban | rural. Clutter is 0 dB in LOS per 6.6.2, so "
                 "sigma is what the scenario actually changes.",
                 ntnScenario);
    cmd.AddValue("set1",
                 "With the default --satEirpDbm on the nr S-band carrier: TR 38.821 Set-1 "
                 "handheld terminal (1T2R 0 dBi, NF 7 dB, 23 dBm) and payload (34 dBW/MHz). "
                 "0 = the legacy 70 dBm conducted operating point.",
                 set1);
    cmd.AddValue("channel",
                 "legacy (Friis + TR 38.811 excess + UMi LOS spatial) or ns3ntn (ns-3 mainline "
                 "TR 38.811 NTN path loss, condition and fast fading)",
                 channel);
    cmd.AddValue("fading", "Small-scale fading on the spatial channel (0 = LOS plane wave)", fading);
    cmd.AddValue("gwDistanceKm",
                 "Gateway ground distance north of the UE site (km) for the feeder; <= 0 keeps "
                 "the 5 ms constant backhaul",
                 gwDistanceKm);
    cmd.AddValue("excessLoss",
                 "Legacy channel only: chain the TR 38.811 excess terms (gas, shadow fading, "
                 "scintillation). 0 leaves free space, for a closed-form link-budget check.",
                 excessLoss);
    cmd.Parse(argc, argv);

    // Sentinel: TR 38.821 Set-1 on the nr S-band carrier (C7); otherwise the
    // legacy conducted operating points (nr 70 dBm, mmwave 55 dBm).
    const bool useSet1 = set1 && satEirpDbm < 0.0 && radio != "mmwave" && freqGhz <= 7.125;
    if (satEirpDbm < 0.0)
    {
        satEirpDbm = (radio == "mmwave") ? 55.0 : 70.0;
    }

    // gNB = one LEO satellite directly overhead; UEs spread on the ground.
    NodeContainer satNodes;
    satNodes.Create(1);
    NodeContainer ueNodes;
    ueNodes.Create(numUes);

    // Real NTN mobility: SGP4 Walker serving satellite + TR 38.811 UEs under
    // its t=0 sub-point (UE+sat share the ECEF frame; the pass is genuine).
    ns3::ntncon::WalkerConfig wcfg;
    wcfg.num_planes = 1;
    wcfg.total_sats = 80;
    wcfg.altitude_km = altKm;
    wcfg.inclination_deg = 53.0;
    wcfg.epoch_unix_s = 1735689600.0;
    const auto wElements = ns3::ntncon::WalkerConstellation::BuildDelta(wcfg);
    Ptr<ns3::ntncon::Sgp4MobilityModel> servSatMob =
        CreateObject<ns3::ntncon::Sgp4MobilityModel>();
    servSatMob->SetElementsSgp4(wElements[0]);
    satNodes.Get(0)->AggregateObject(servSatMob);
    double subLat, subLon, subAlt;
    servSatMob->GetGeodetic(subLat, subLon, subAlt);
    NtnTr38811MobilityHelper ueMobility(1);
    auto mobProfile = NtnMobilityScenarios::MixedContinental();
    ueMobility.Install(ueNodes, mobProfile, subLat - 0.03, subLat + 0.03,
                       subLon - 0.03, subLon + 0.03);

    NtnRealStackHelper rs;
    rs.SetRadioBackend(radio == "mmwave" ? NtnRealStackHelper::RadioBackend::Mmwave
                                         : NtnRealStackHelper::RadioBackend::Nr);
    if (radio != "mmwave")
    {
        rs.SetNumerology(1); // FR1 30 kHz SCS
    }
    rs.SetSimTime(Seconds(simTime));
    rs.SetOutputDir(outputDir);
    rs.SetRunTag("smoke");
    if (channelUpdateMs >= 0.0)
    {
        rs.SetChannelUpdatePeriod(MilliSeconds(static_cast<uint64_t>(channelUpdateMs)));
    }
    rs.SetAirInterfaceDelay(airDelay);
    if (!tddPattern.empty())
    {
        rs.SetTddPattern(tddPattern);
    }
    rs.SetCarrierFrequencyHz(freqGhz * 1e9);
    rs.SetBandwidthHz(bwMhz * 1e6);
    // NT-02: declared as CONDUCTED power at the array input. This carrier has
    // no TR 38.821 Set-1 reference in the toolkit, so the EIRP health gate
    // reports "not asserted" rather than certifying an uncalibrated budget.
    if (useSet1)
    {
        rs.ApplyTr38821Set1Defaults();
    }
    else
    {
        rs.SetSatConductedPowerDbm(satEirpDbm);
    }
    NS_ABORT_MSG_IF(channel != "legacy" && channel != "ns3ntn", "unknown --channel " << channel);
    rs.SetChannelModel(channel == "ns3ntn" ? NtnRealStackHelper::ChannelModel::Ns3Tr38811
                                           : NtnRealStackHelper::ChannelModel::Legacy);
    rs.SetSmallScaleFading(fading);
    rs.SetTr38811ExcessLoss(excessLoss);

    // NT-07: apply the two TR 38.811 options before Build(), which is where the
    // helper assembles the propagation chain.
    {
        uint8_t sc = 2; // Suburban
        if (ntnScenario == "denseurban") { sc = 0; }
        else if (ntnScenario == "urban") { sc = 1; }
        else if (ntnScenario == "suburban") { sc = 2; }
        else if (ntnScenario == "rural") { sc = 3; }
        else { NS_ABORT_MSG("unknown --ntnScenario '" << ntnScenario << "'"); }
        rs.SetNtnScenario(sc);
    }
    if (satBeam)
    {
        Ptr<MobilityModel> beamCenter;
        if (beamCenterXKm != 0.0)
        {
            // The scene is ECEF (SGP4 satellite, TR 38.811 UEs), so the beam
            // centre must be a ground point in ECEF too: the UE cluster's
            // sub-point moved beamCenterXKm east on the WGS-84 ellipsoid. It was
            // Vector(beamCenterXKm * 1e3, 0, 0), a flat-frame offset that in
            // ECEF lies near the Earth's centre, so the "fixed beam" pointed
            // almost at nadir whatever offset was asked for.
            const double kmPerDegLon = 111.320 * std::cos(subLat * M_PI / 180.0);
            Ptr<ConstantPositionMobilityModel> c = CreateObject<ConstantPositionMobilityModel>();
            c->SetPosition(ntngeo::GeodeticToEcef(
                subLat, subLon + beamCenterXKm / std::max(1.0, kmPerDegLon), 0.0));
            beamCenter = c;
        }
        rs.SetSatelliteBeam(beamwidthDeg, beamCenter);
    }

    rs.Build(satNodes, ueNodes);
    if (gwDistanceKm > 0.0)
    {
        rs.SetFeederGatewayGeodetic(subLat + gwDistanceKm / 111.195, subLon, 0.0);
    }
    rs.InstallTraffic(NtnRealStackHelper::TrafficProfile::EmbbStreaming,
                      Seconds(1.0),
                      Seconds(simTime - 0.5));

    Simulator::Stop(Seconds(simTime));
    Simulator::Run();
    rs.Collect();
    rs.SetStrictGates(strictGates);
    rs.WriteHealthReport();
    Simulator::Destroy();
    return 0;
}
