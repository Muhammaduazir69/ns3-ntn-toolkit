/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Muhammad Uzair (ns3-ntn-toolkit, W7)
 *
 * ntn-v2x-rural-highway: a fleet of vehicles on a rural highway pulling
 * connectivity from a single LEO satellite. The vehicle mobility is replayed
 * from a SUMO FCD trace (SumoTraciBridge, trace-replay mode, so CI needs no live
 * SUMO). The LEO link quality is MEASURED off a real mmwave NR cell
 * (NtnRealStackHelper) with every vehicle a UE of the cell; each vehicle's
 * direct link quality is its OWN measured PHY SINR (TR 38.811 Rural excess
 * loss and shadowing on the measured channel, no per-vehicle blockage
 * constant), and a vehicle that cannot clear the threshold relays through an
 * in-range peer that can, provided the PC5 hop decodes on the TR 37.885
 * Highway sidelink model. On an open rural highway with a LEO near
 * zenith every vehicle normally clears the threshold, so n_relay = n_orphan = 0
 * is the expected physical outcome, not a defect. The direct/relay/orphan split is therefore
 * driven by the MEASURED radio, not V2xLeoDirect's closed-form budget.
 *
 * Quick test:  --vehicles=16 --simTime=30 (up to 40 vehicles, the size of the FCD trace)
 */
#include "ns3/command-line.h"
#include "ns3/ntn-tr38811-mobility-model.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/walker-constellation.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/constant-velocity-mobility-model.h"
#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/ntn-nr-sidelink.h"
#include "ns3/ntn-real-stack-helper.h"
#include "ns3/ntn-v2x-helper.h"
#include "ns3/sumo-traci-bridge.h"
#include "ns3/v2x-leo-direct.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <string>
#include <vector>

using namespace ns3;
using namespace ns3::ntnv2x;

namespace
{
NtnRealStackHelper* g_rs = nullptr;
Ptr<SumoTraciBridge> g_bridge;
std::vector<Ptr<MobilityModel>> g_vMobs;
std::ofstream g_out;
double g_minDirectSnrDb = 4.0;
double g_maxV2vRangeM = 1500.0;
// Relay hop feasibility. "tr37885" (default): the peer's own measured Uu SINR
// must clear the direct threshold AND the PC5 hop peer -> vehicle must decode
// on the TR 37.885 Highway sidelink model (NtnSlChannel: 5.9 GHz, 23 dBm,
// log-normal shadowing, kTB + 9 dB NF per subchannel, -2 dB decode SINR).
// "penalty" keeps the legacy rule (peer SINR minus a fixed --v2vHopPenaltyDb),
// which ignores the hop length entirely, for regression comparison only.
std::string g_v2vModel = "tr37885";
double g_v2vHopPenaltyDb = 3.0;
Ptr<NtnSlChannel> g_sl;
double g_simTime = 30.0;
double g_dt = 1.0;

double
Dist(const Vector& a, const Vector& b)
{
    const double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void
Step()
{
    const double t = Simulator::Now().GetSeconds();
    if (t >= g_simTime)
    {
        return;
    }
    g_bridge->Step();
    // MEASURED LEO baseline SINR: live mean over the real-cell terminals.
    // GetMeanDlSinrDb() is an end-of-run aggregate (computed in Collect())
    // and reads 0 during the run, which froze every relay-decision column
    // at zero (caught by the regeneration sweep). Use the per-UE recent
    // PHY samples instead and skip the tick until samples exist.
    // V2X-1: each vehicle's OWN measured PHY SINR. No cell-wide mean, and no
    // blockage constant standing in for a measurement that now exists.
    const uint32_t n = static_cast<uint32_t>(g_vMobs.size());
    std::vector<double> directSinr(n, std::numeric_limits<double>::quiet_NaN());
    uint32_t nMeas = 0;
    for (uint32_t v = 0; v < n; ++v)
    {
        directSinr[v] = g_rs->GetUeRecentSinrDb(v);
        if (!std::isnan(directSinr[v]))
        {
            ++nMeas;
        }
    }
    if (nMeas == 0)
    {
        Simulator::Schedule(Seconds(g_dt), &Step);
        return; // no PHY samples yet this early in the run
    }
    // Only vehicles with a PHY sample are classified: one without a
    // measurement is neither direct nor orphaned, it is unmeasured (it used to
    // be counted as an orphan and in the direct_pct denominator).
    uint32_t nDirect = 0, nRelay = 0, nOrphan = 0;
    for (uint32_t v = 0; v < n; ++v)
    {
        if (std::isnan(directSinr[v]))
        {
            continue;
        }
        if (directSinr[v] >= g_minDirectSnrDb)
        {
            ++nDirect;
            continue;
        }
        const Vector pv = g_vMobs[v]->GetPosition();
        bool relayed = false;
        for (uint32_t p = 0; p < n && !relayed; ++p)
        {
            if (p == v || std::isnan(directSinr[p]) ||
                Dist(pv, g_vMobs[p]->GetPosition()) > g_maxV2vRangeM)
            {
                continue;
            }
            if (g_v2vModel == "penalty")
            {
                relayed = directSinr[p] - g_v2vHopPenaltyDb >= g_minDirectSnrDb;
            }
            else
            {
                const double pc5SnrDb =
                    g_sl->SlRsrpDbm(g_vMobs[p], g_vMobs[v]) - g_sl->NoiseFloorDbm();
                relayed = directSinr[p] >= g_minDirectSnrDb && pc5SnrDb >= g_sl->GetDecodeSinrDb();
            }
        }
        if (relayed)
        {
            ++nRelay;
        }
        else
        {
            ++nOrphan;
        }
    }
    const double directPct = 100.0 * nDirect / nMeas; // nMeas > 0 here
    // Mean over the vehicles that actually have a PHY sample this tick. This is
    // now a REPORTED statistic over per-vehicle measurements, not the input the
    // decisions are derived from, which is the change V2X-1 is about.
    double meanSinr = 0.0;
    for (uint32_t v = 0; v < n; ++v)
    {
        if (!std::isnan(directSinr[v]))
        {
            meanSinr += directSinr[v];
        }
    }
    meanSinr = nMeas ? meanSinr / nMeas : 0.0;
    // V2X-1: the spread across vehicles is the evidence that these are genuinely
    // per-vehicle measurements. Under the old baseline-minus-parity scheme the
    // spread was exactly the blockage constant, taking one of two values; a
    // real spread that moves with the geometry cannot be produced that way.
    double minSinr = std::numeric_limits<double>::infinity();
    double maxSinr = -std::numeric_limits<double>::infinity();
    for (uint32_t v = 0; v < n; ++v)
    {
        if (!std::isnan(directSinr[v]))
        {
            minSinr = std::min(minSinr, directSinr[v]);
            maxSinr = std::max(maxSinr, directSinr[v]);
        }
    }
    if (g_out.is_open())
    {
        g_out << std::fixed << std::setprecision(3) << t << "," << nDirect << "," << nRelay << ","
              << nOrphan << "," << directPct << "," << g_bridge->GetLastJitterSec() * 1000.0 << ","
              << meanSinr << "," << minSinr << "," << maxSinr << "," << nMeas << "\n";
    }
    Simulator::Schedule(Seconds(g_dt), &Step);
}
} // namespace

int
main(int argc, char* argv[])
{
    // V2X-1: every vehicle is a real UE of the measured cell. More than 16 used to abort in nr v3.3
    // connection setup ("unexpected event in state IDLE_CONNECTING"); the cause was the gNB MAC's
    // RNTI-to-preamble map keyed by uint8_t plus a double RAR match, fixed by nr patch 12. All 40
    // vehicles of the trace now attach. The default stays 16 to keep the run short.
    std::size_t nVehicles = 16;
    double simTimeSec = 30.0;
    double satEirpDbm = -1.0; // sentinel: backend-appropriate default chosen below
    double dtSec = 1.0;
    std::string radio = "nr"; // radio backend: "nr" (5G-LENA FR1) | "mmwave" (FR2)
    std::string tracePath = "contrib/ntn-v2x/traces/rural-highway-fcd.csv";
    std::string outputDir = "ntn-v2x-rural-highway-output";

    CommandLine cmd(__FILE__);
    cmd.AddValue("vehicles", "Number of vehicles, at most 40 (each is a real UE)",
                 nVehicles);
    cmd.AddValue("simTime", "Simulation duration (s)", simTimeSec);
    cmd.AddValue("satEirpDbm", "Satellite EIRP / gNB Tx power (dBm); -1 = backend default", satEirpDbm);
    cmd.AddValue("radio", "Radio backend: nr (FR1) or mmwave", radio);
    cmd.AddValue("dt", "TraCI tick (s)", dtSec);
    cmd.AddValue("trace",
                 "FCD-format CSV trace path (time,vehid,x,y,z,speed). Defaults to the "
                 "shipped contrib/ntn-v2x/traces/rural-highway-fcd.csv, a synthetic "
                 "constant-speed FCD-format CSV fixture (not a SUMO microsimulation; "
                 "loader reads a CSV dialect, not native fcd-output XML).",
                 tracePath);
    cmd.AddValue("minDirectSnr", "Minimum dB for direct uplink", g_minDirectSnrDb);
    cmd.AddValue("maxV2vRange", "Maximum V2V range (m) for relay", g_maxV2vRangeM);
    cmd.AddValue("v2vModel",
                 "relay hop rule: tr37885 (measured peer Uu SINR + TR 37.885 Highway PC5 decode, "
                 "default) | penalty (legacy fixed --v2vHopPenaltyDb)",
                 g_v2vModel);
    cmd.AddValue("v2vHopPenaltyDb", "legacy --v2vModel=penalty hop penalty (dB)", g_v2vHopPenaltyDb);
    cmd.AddValue("outputDir", "Output directory", outputDir);
    cmd.Parse(argc, argv);
    g_simTime = simTimeSec;
    g_dt = dtSec;
    NS_ABORT_MSG_UNLESS(g_v2vModel == "tr37885" || g_v2vModel == "penalty",
                        "--v2vModel=tr37885|penalty");
    g_sl = CreateObject<NtnSlChannel>(); // TR 37.885 Highway PC5 propagation

    // EIRP default: TR 38.821 Table 6.1.1.1-1 Set-1 S-band density (34 dBW/MHz)
    // for nr, as ntn-v2x-edge-urllc does. It used to put 70 dBm (10 kW) of
    // CONDUCTED power on the array, about 20 dB above that payload once the
    // array gain is added. An explicit --satEirpDbm is honored as conducted power.
    const bool eirpFromTr38821 = (satEirpDbm < 0.0 && radio != "mmwave");
    if (satEirpDbm < 0.0 && radio == "mmwave")
    {
        satEirpDbm = 55.0;
    }

    // FCD-format CSV vehicle mobility (trace replay from a supplied file; the
    // module ships a synthetic constant-speed FCD-format CSV fixture as the
    // default trace, not a SUMO microsimulation, and the loader reads a CSV
    // dialect, not SUMO's native fcd-output XML. Pass --trace for your own CSV,
    // e.g. one converted from a SUMO fcd-export).
    g_bridge = CreateObject<SumoTraciBridge>();
    if (!g_bridge->LoadFcdTrace(tracePath))
    {
        std::cerr << "failed to load FCD trace '" << tracePath
                  << "'. Supply an FCD-format CSV via --trace "
                     "(time,vehid,x,y,z,speed); a CSV converted from SUMO "
                     "fcd-export also works.\n";
        return 1;
    }
    // V2X-1 FIX (2026-08-25): every vehicle is a REAL UE of the measured cell.
    //
    // Before this, the cell carried a handful of separate stand-in terminals at
    // fixed positions, and each vehicle's "measured" SINR was reconstructed as
    // the mean over those stand-ins minus a per-vehicle blockage constant that
    // was assigned by ARRAY INDEX PARITY: `(i % 2 == 1) ? blockageDb : 0.0`,
    // odd-indexed vehicles declared NLOS because they were odd-indexed. So no
    // vehicle had a measurement of its own, and the LOS/NLOS split that drove
    // every relay decision was a property of the loop counter rather than of
    // the road, the traffic or the geometry.
    //
    // Attaching the vehicles themselves to the radio removes both problems at
    // once and needs no substitute model: GetUeRecentSinrDb(v) becomes vehicle
    // v's own PHY measurement, so blockage, shadowing and the elevation change
    // over the pass arrive through the channel that is already there.
    // The bound is the trace: it holds 40 distinct vehicles.
    NS_ABORT_MSG_IF(nVehicles > 40,
                    "vehicles=" << nVehicles << ": the rural-highway FCD trace holds 40 vehicles. "
                                   "Reduce --vehicles.");
    NodeContainer ueNodes;
    ueNodes.Create(static_cast<uint32_t>(nVehicles));
    for (std::size_t i = 0; i < nVehicles; ++i)
    {
        // ConstantVelocity, not ConstantPosition: the FCD bridge pushes each
        // vehicle's velocity (V2X-6), and a constant-position model drops it,
        // so the radio saw parked cars and no Doppler.
        Ptr<ConstantVelocityMobilityModel> mob = CreateObject<ConstantVelocityMobilityModel>();
        mob->SetPosition(Vector(300.0 * i, 0, 1.5));
        g_bridge->RegisterVehicle("veh" + std::to_string(i), mob);
        g_vMobs.push_back(mob);
        // The SAME mobility model the TraCI replay drives, so the UE moves with
        // the vehicle rather than shadowing it.
        ueNodes.Get(static_cast<uint32_t>(i))->AggregateObject(mob);
    }

    // Real mmwave NR cell over representative highway terminals -> MEASURED baseline.
    NodeContainer satNodes;
    satNodes.Create(1);
    MobilityHelper mh;
    mh.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    // Real SGP4 orbit projected into the scenario's local ENU frame: the
    // satellite passes overhead near t=0 and recedes with genuine orbital
    // dynamics (no straight-line placeholder).
    ns3::ntncon::WalkerConfig wcfgSat;
    wcfgSat.num_planes = 1;
    wcfgSat.total_sats = 80;
    wcfgSat.altitude_km = 550.0;
    wcfgSat.inclination_deg = 53.0;
    wcfgSat.epoch_unix_s = 1735689600.0;
    const auto satElements = ns3::ntncon::WalkerConstellation::BuildDelta(wcfgSat);
    Ptr<ns3::ntncon::Sgp4MobilityModel> satSgp4 =
        CreateObject<ns3::ntncon::Sgp4MobilityModel>();
    satSgp4->SetElementsSgp4(satElements[0]);
    double satSubLat, satSubLon, satSubAlt;
    satSgp4->GetGeodetic(satSubLat, satSubLon, satSubAlt);
    Ptr<NtnEnuProjectionMobilityModel> satEnu = CreateObject<NtnEnuProjectionMobilityModel>();
    satEnu->SetSource(satSgp4);
    satEnu->SetReference(satSubLat, satSubLon, 0.0);
    satNodes.Get(0)->AggregateObject(satEnu);

    NtnRealStackHelper rs;
    rs.SetRadioBackend(radio == "mmwave" ? NtnRealStackHelper::RadioBackend::Mmwave
                                         : NtnRealStackHelper::RadioBackend::Nr);
    if (radio != "mmwave")
    {
        rs.SetNumerology(1); // FR1 30 kHz SCS
    }
    rs.SetSimTime(Seconds(simTimeSec));
    rs.SetOutputDir(outputDir);
    rs.SetRunTag("ntn-v2x-rural-highway");
    if (eirpFromTr38821)
    {
        rs.SetSatEirpDensityDbwMhz(NtnRealStackHelper::kTr38821Set1SBandEirpDensityDbwMhz);
    }
    else
    {
        // NT-02: an explicit value is CONDUCTED power at the array input.
        rs.SetSatConductedPowerDbm(satEirpDbm);
    }
    // A rural highway is the TR 38.811 Rural scenario (0=DU,1=U,2=SU,3=Rural);
    // the helper default is Suburban.
    rs.SetNtnScenario(3);
    rs.Build(satNodes, ueNodes);
    rs.InstallTraffic(NtnRealStackHelper::TrafficProfile::MixedBouquet,
                      Seconds(1.0), Seconds(simTimeSec - 0.5));
    // C6 (Wave 1): KPM from the RAN counters (TS 28.552 DRB.RlcSduDelayDl =
    // gNB RLC ingress to UE delivery, TB.TotNbrDl / TB.ErrTotNbrDl counts,
    // RRU.PrbUsedDl) instead of application probes.
    rs.SetKpmFromRanCounters(true);
    rs.EnableAiFlowMonitor("ntn-v2x-rural-highway"); // WS2 KPM series (TS 28.552 names)
    g_rs = &rs;

    std::filesystem::create_directories(outputDir);
    g_out.open(outputDir + "/ntn-v2x-rural-highway.csv");
    g_out << "time_s,n_direct,n_relay,n_orphan,direct_pct,jitter_ms,"
             "measured_mean_sinr_db,measured_min_sinr_db,measured_max_sinr_db,n_measured\n";

    Simulator::Schedule(Seconds(1.0), &Step);
    Simulator::Stop(Seconds(simTimeSec));
    Simulator::Run();
    rs.Collect();
    rs.WriteHealthReport();
    g_out.close();

    // Contrast: the OLD closed-form direct budget for a reference terminal.
    // Same convention as the radio: total EIRP over the cell bandwidth, noise
    // kTB + 7 dB NF (TR 38.821 Table 6.1.1.1-3), instead of conducted power
    // treated as EIRP and a -110 dBm floor below thermal noise.
    const double bwHz = rs.GetBandwidthHz();
    const double eirpTotalDbm =
        eirpFromTr38821
            ? NtnRealStackHelper::kTr38821Set1SBandEirpDensityDbwMhz + 10.0 * std::log10(bwHz / 1e6) +
                  30.0
            : satEirpDbm;
    V2xLinkBudget formula = V2xLeoDirect::ComputeStatic(
        Vector(0, 0, 1.5), Vector(0, 0, 550000.0), rs.GetCarrierFrequencyHz() / 1e9, eirpTotalDbm,
        -174.0 + 10.0 * std::log10(bwHz) + 7.0);
    std::cout << "ntn-v2x-rural-highway done.\n"
              << "  vehicles            : " << nVehicles << "\n"
              << "  measured cell SINR  : " << rs.GetMeanDlSinrDb() << " dB (baseline)\n"
              << "  OLD closed-form SINR: " << formula.snrDb << " dB (V2xLeoDirect, superseded)\n"
              << "  measured throughput : " << rs.GetRxThroughputMbps() << " Mbps\n"
              << "  csv                 : " << outputDir << "/ntn-v2x-rural-highway.csv\n";
    Simulator::Destroy();
    return 0;
}
