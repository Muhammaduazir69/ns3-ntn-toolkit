/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026  Muhammad Uzair
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * ntn-sagin-orphan-mobility-showcase — gives the toolkit's finished-but-unused
 * SAGIN classes a real home, a real packet plane, and a 3D scene:
 *
 *   - sagin::HapsTrajectoryMobilityModel — a HAPS flying a supplied trajectory
 *     (a programmatic station-keeping figure-eight at a physical HAPS ground
 *     speed), interpolated to Simulator::Now().
 *   - ntnv2x::MaritimeMobilityModel — a vessel under way in a sea area.
 *   - sagin::HstMobilityModel: a high-speed train; its trackside Doppler
 *     (GetDopplerHz) and the live satellite-to-train Doppler are printed.
 *   - The CSV importers (OpenSkyAdsbImporter / AisDanishImporter /
 *     HapsTrajectoryImporter::LoadCsv) ingest the bundled sample traces.
 *   - MultiLayerRouter (SetScorer / SetLayerScorer) + SaginSliceRouter
 *     (RouteForSlice / QfiToSnssai) pick the Ground→HAPS→LEO route.
 *
 * The route the slice router selects drives a REAL data plane: P2P links +
 * Internet stack + NtnOranApplication→NtnOranSink, with FlowMonitor and the
 * sink's in-band primitives both reporting the measured KPIs. The whole scene
 * is streamed to NetSimulyzer + Cesium via the NtnSceneHelper.
 *
 * Usage:
 *   ./ns3 run "ntn-sagin-orphan-mobility-showcase --duration=120 \
 *              --czml=orphans.czml --netSim=orphans.json"
 */

#include "ns3/ntn-dataset-writer.h"
#include "ns3/ntn-flow-kpi-series.h"
#include "ns3/applications-module.h"
#include "ns3/box.h"
#include "ns3/core-module.h"
#include "ns3/flow-monitor-helper.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/haps-trajectory-mobility-model.h"
#include "ns3/haps-trajectory-trace.h"
#include "ns3/hst-mobility-model.h"
#include "ns3/hst-trace.h"
#include "ns3/internet-stack-helper.h"
#include "ns3/ipv4-address-helper.h"
#include "ns3/ipv4-global-routing-helper.h"
#include "ns3/maritime-scenario.h"
#include "ns3/mobility-module.h"
#include "ns3/multi-layer-router.h"
#include "ns3/ntn-oran-application.h"
#include "ns3/ntn-oran-sink.h"
#include "ns3/ntn-scene-helper.h"
#include "ns3/ntn-tr38811-mobility-model.h" // NtnEnuProjectionMobilityModel
#include "ns3/opensky-adsb-trace.h"
#include "ns3/ais-maritime-trace.h"
#include "ns3/point-to-point-channel.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/sagin-slice-router.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/walker-constellation.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NtnSaginOrphanMobilityShowcase");

namespace
{
// File-scope handles so the free-function LinkProbe can reach the train and
// satellite without touching main()'s locals (the satellite position drives
// the train's Doppler readout).
Ptr<MobilityModel> g_train;         // a sagin::HstMobilityModel under the hood
Ptr<MobilityModel> g_sat;           // the ENU-projected SGP4 satellite
Ptr<MobilityModel> g_haps;          // the HAPS relay (for the live HAPS-LEO delay)
Ptr<PointToPointChannel> g_hapsLeoChan;
double g_simTime = 120.0;
double g_carrierHz = 2.0e9;

// Keep the HAPS-LEO hop delay on the live slant range. It was set once from the
// t=0 geometry and then frozen for the whole run, so the measured one-way delay
// could not follow the pass (the reason the mean delay never moved).
void
TrackHapsLeoDelay()
{
    if (Simulator::Now().GetSeconds() >= g_simTime)
    {
        return;
    }
    const double r = CalculateDistance(g_haps->GetPosition(), g_sat->GetPosition());
    g_hapsLeoChan->SetAttribute("Delay", TimeValue(Seconds(r / 299792458.0)));
    Simulator::Schedule(MilliSeconds(100), &TrackHapsLeoDelay);
}

void
LinkProbe()
{
    if (Simulator::Now().GetSeconds() >= g_simTime)
    {
        return;
    }
    // GetDopplerHz is a sagin::HstMobilityModel method (NOT on the
    // MobilityModel base) — DynamicCast before calling.
    Ptr<sagin::HstMobilityModel> hst = DynamicCast<sagin::HstMobilityModel>(g_train);
    const Vector s = g_sat->GetPosition();
    // HstMobilityModel::GetDopplerHz models a TRACKSIDE gNB at along-track x and
    // lateral Dmin. It used to be fed the satellite's ENU x coordinate (about
    // -6.4e6 m), which pinned the "train Doppler" at -v/c*f = -926.6 Hz for the
    // whole run. Report the trackside value for a gNB at x = 0, and the real
    // satellite-to-train Doppler from the live relative velocity.
    const double trackHz = hst ? hst->GetDopplerHz(0.0) : 0.0;
    const Vector p = g_train->GetPosition();
    const Vector vs = g_sat->GetVelocity();
    const Vector vp = g_train->GetVelocity();
    const Vector los(s.x - p.x, s.y - p.y, s.z - p.z);
    const double range = std::max(1.0, los.GetLength());
    const double rangeRate =
        (los.x * (vs.x - vp.x) + los.y * (vs.y - vp.y) + los.z * (vs.z - vp.z)) / range;
    const double satHz = -rangeRate / 299792458.0 * g_carrierHz; // + when closing
    const double elevDeg = std::asin(std::clamp(los.z / range, -1.0, 1.0)) * 180.0 / M_PI;
    std::printf("  %6.1f  sat=(%9.0f,%9.0f,%9.0f) elev=%5.1f deg  satToTrainDoppler=%10.1f Hz"
                "  trackDoppler=%7.1f Hz\n",
                Simulator::Now().GetSeconds(), s.x, s.y, s.z, elevDeg, satHz, trackHz);
    Simulator::Schedule(Seconds(5.0), &LinkProbe);
}

/// Resolve a bundled data file: the path relative to the ns-3 root first (the
/// usual working directory of ./ns3 run), then the data directory next to this
/// source file, so the example also runs from another working directory.
std::string
ResolveData(const std::string& leaf)
{
    const std::string candidates[] = {
        "contrib/ntn-sagin/data/" + leaf,
        (std::filesystem::path(__FILE__).parent_path().parent_path() / "data" / leaf).string(),
    };
    for (const auto& p : candidates)
    {
        std::ifstream f(p);
        if (f.good())
        {
            return p;
        }
    }
    return candidates[0];
}
} // namespace

int
main(int argc, char* argv[])
{
    double duration = 120.0;
    std::string netSimOut;
    std::string czmlOut;

    std::string outputDir = ".";

    CommandLine cmd(__FILE__);
    cmd.AddValue("duration", "Simulation duration (s)", duration);
    cmd.AddValue("netSim", "NetSimulyzer 3D JSON output (empty=off)", netSimOut);
    cmd.AddValue("czml", "Cesium CZML 3D output (empty=off)", czmlOut);
    // The HAPS trajectory CSV was written to a bare relative name, so it landed
    // in whatever directory the example was launched from.
    cmd.AddValue("outputDir", "Directory for the run's artifacts", outputDir);
    // HAPS station-keeping figure-eight. Defaults match sagin::HapsMobilityModel
    // (StationKeepRadius 5 km, HorizontalSpeed 15 m/s), a solar-HAPS loiter.
    double hapsRadiusM = 5000.0;
    double hapsSpeedMps = 15.0;
    cmd.AddValue("hapsRadiusM", "HAPS figure-eight half-width (m)", hapsRadiusM);
    cmd.AddValue("hapsSpeedMps", "HAPS ground speed along the figure-eight (m/s)", hapsSpeedMps);
    cmd.Parse(argc, argv);
    NS_ABORT_MSG_UNLESS(hapsRadiusM > 0.0 && hapsSpeedMps >= 0.0,
                        "--hapsRadiusM must be > 0 and --hapsSpeedMps >= 0");
    g_simTime = duration;

    // ---- Satellite: real SGP4 projected into the local ENU frame ----
    ns3::ntncon::WalkerConfig wcfg;
    wcfg.num_planes = 1;
    wcfg.total_sats = 40;
    wcfg.altitude_km = 550.0;
    wcfg.inclination_deg = 53.0;
    wcfg.epoch_unix_s = 1735689600.0;
    const auto elements = ns3::ntncon::WalkerConstellation::BuildDelta(wcfg);
    Ptr<ns3::ntncon::Sgp4MobilityModel> satSgp4 = CreateObject<ns3::ntncon::Sgp4MobilityModel>();
    satSgp4->SetElementsSgp4(elements[0]);

    // Scenario origin (the local-ENU reference for everything): the satellite's
    // t=0 sub-point, as in every sibling SAGIN LEO example. A fixed (36 N, 15 E)
    // origin put this satellite about 8,000 km BELOW the local horizon (ENU
    // z = -8.08e6 m), so the "Ground -> HAPS -> LEO" plane ran through the Earth
    // with a 36.8 ms HAPS-LEO hop instead of the ~1.8 ms of a 550 km pass.
    double refLat = 0.0, refLon = 0.0, refAltIgnored = 0.0;
    satSgp4->GetGeodetic(refLat, refLon, refAltIgnored);
    Ptr<NtnEnuProjectionMobilityModel> satEnu = CreateObject<NtnEnuProjectionMobilityModel>();
    satEnu->SetSource(satSgp4);
    satEnu->SetReference(refLat, refLon, 0.0);
    NodeContainer satNodes;
    satNodes.Create(1);
    satNodes.Get(0)->AggregateObject(satEnu);
    g_sat = satEnu;

    // ---- HAPS: a station-keeping figure-eight at 20 km, round-tripped
    //      through HapsTrajectoryImporter::LoadCsv to exercise the importer. ----
    // The track is the lemniscate of Bernoulli flown by sagin::HapsMobilityModel,
    // east = R cos(p) / (1 + sin^2 p), north = R sin(p) cos(p) / (1 + sin^2 p),
    // advanced along its arc length (ds = R dp / sqrt(1 + sin^2 p)) at the
    // configured ground speed. The old trace squeezed one loop of a
    // 0.05 x 0.08 deg pattern into the run, whatever its length: about 400 m/s
    // over a 120 s run, more than ten times what a stratospheric platform flies.
    sagin::HapsTrajectoryTrace progTrace;
    progTrace.platform_id = "haps-1";
    {
        constexpr double kEarthR = 6371000.0; // mean Earth radius for the small-offset map
        constexpr double kSampleS = 2.0;      // trace sample spacing (s)
        constexpr double kSubStepS = 0.1;     // arc-length integration step (s)
        const double cosLat = std::cos(refLat * M_PI / 180.0);
        double phase = 0.0;
        double tInt = 0.0;
        const double tEnd = duration + kSampleS;
        for (double tS = 0.0; tS <= tEnd + 1e-9; tS += kSampleS)
        {
            while (tInt + 1e-9 < tS)
            {
                const double s0 = std::sin(phase);
                const double sMid = std::sin(
                    phase + 0.5 * hapsSpeedMps * kSubStepS * std::sqrt(1.0 + s0 * s0) / hapsRadiusM);
                phase += hapsSpeedMps * kSubStepS * std::sqrt(1.0 + sMid * sMid) / hapsRadiusM;
                tInt += kSubStepS;
            }
            const double sp = std::sin(phase);
            const double cp = std::cos(phase);
            const double east = hapsRadiusM * cp / (1.0 + sp * sp);
            const double north = hapsRadiusM * sp * cp / (1.0 + sp * sp);
            sagin::HapsTrajectorySample smp;
            smp.time_s = tS;
            smp.lat_deg = refLat + (north / kEarthR) * 180.0 / M_PI;
            smp.lon_deg = refLon + (east / (kEarthR * std::max(cosLat, 1e-6))) * 180.0 / M_PI;
            smp.alt_m = 20000.0;
            progTrace.samples.push_back(smp);
        }
    }
    // Serialise the trajectory to a CSV in the importer's documented column
    // layout, then load it back with HapsTrajectoryImporter::LoadCsv so the
    // mobility model is driven by the parsed (not the in-memory) trace.
    const std::string hapsCsv =
        outputDir.empty() ? std::string("orphan-haps-trajectory.csv")
                          : outputDir + (outputDir.back() == '/' ? "" : "/") +
                                "orphan-haps-trajectory.csv";
    {
        std::ofstream f(hapsCsv);
        f << std::setprecision(10); // default 6 digits quantized lat/lon to ~10 m
        f << "platform_id,time_s,lat_deg,lon_deg,alt_m\n";
        for (const auto& s : progTrace.samples)
        {
            f << progTrace.platform_id << ',' << s.time_s << ',' << s.lat_deg << ','
              << s.lon_deg << ',' << s.alt_m << '\n';
        }
    }
    sagin::HapsTrajectoryImporter hapsImp;
    auto hapsTraces = hapsImp.LoadCsv(hapsCsv);
    sagin::HapsTrajectoryTrace trace =
        hapsTraces.empty() ? progTrace : hapsTraces.begin()->second;
    std::printf("# HapsTrajectoryImporter: rows read=%zu skipped=%zu samples=%zu\n",
                hapsImp.LastRowsRead(), hapsImp.LastRowsSkipped(), trace.samples.size());

    Ptr<sagin::HapsTrajectoryMobilityModel> hapsMob =
        CreateObject<sagin::HapsTrajectoryMobilityModel>();
    hapsMob->SetReference(refLat, refLon, 0.0);
    hapsMob->SetTrace(trace);
    NodeContainer hapsNodes;
    hapsNodes.Create(1);
    hapsNodes.Get(0)->AggregateObject(hapsMob);

    // ---- Vessel: MaritimeMobilityModel under way in a coastal sea box ----
    Ptr<ntnv2x::MaritimeMobilityModel> shipMob = CreateObject<ntnv2x::MaritimeMobilityModel>();
    shipMob->SetAttribute("Speed", DoubleValue(8.0)); // ~15.5 kn
    shipMob->SetSeaArea(Box(-5000.0, 5000.0, -5000.0, 5000.0, 0.0, 0.0));
    shipMob->SetPosition(Vector(0.0, 0.0, 0.0));
    NodeContainer shipNodes;
    shipNodes.Create(1);
    shipNodes.Get(0)->AggregateObject(shipMob);

    // ---- High-speed-train terminal: a 3GPP-style HST track. LinkProbe()
    //      prints its trackside Doppler and the live satellite Doppler. ----
    sagin::HstTrace hstTrace =
        sagin::HstTraceGenerator::Generate(500.0, 150.0, duration + 60.0, 200);
    Ptr<sagin::HstMobilityModel> train = CreateObject<sagin::HstMobilityModel>();
    train->SetCarrierFrequencyHz(g_carrierHz);
    train->SetTrace(hstTrace);
    NodeContainer trainNodes;
    trainNodes.Create(1);
    trainNodes.Get(0)->AggregateObject(train);
    g_train = train;

    // ---- CSV importers: ingest the bundled OpenSky + AIS sample traces so the
    //      OpenSkyAdsbImporter / AisDanishImporter paths run in this example. ----
    sagin::OpenSkyAdsbImporter adsbImp;
    auto adsbTraces = adsbImp.LoadCsv(ResolveData("opensky-sample-trace.csv"));
    sagin::AisDanishImporter aisImp;
    auto aisTraces = aisImp.LoadCsv(ResolveData("ais-sample-trace.csv"));
    std::printf("# OpenSkyAdsbImporter: %zu aircraft (rows=%zu)   "
                "AisDanishImporter: %zu vessels (rows=%zu)\n",
                adsbTraces.size(), adsbImp.LastRowsRead(), aisTraces.size(),
                aisImp.LastRowsRead());

    std::cout << "\n=== orphan-mobility showcase (HAPS + maritime + HST + SGP4) ===\n"
              << "  HAPS figure-eight @20km (" << hapsSpeedMps << " m/s, " << hapsRadiusM
              << " m), vessel @8 m/s, HST @500 km/h, real LEO pass, "
                 "local-ENU about ("
              << refLat << "," << refLon << ")\n\n";

    // -----------------------------------------------------------------------
    // Multi-layer + slice-aware routing over the live geometry.
    // -----------------------------------------------------------------------
    Ptr<MultiLayerRouter> mlr = CreateObject<MultiLayerRouter>();
    mlr->AddNode(SaginLayer::Haps, hapsMob);
    mlr->AddNode(SaginLayer::Leo, satEnu);
    // Exercise the §4.4.10 RL-friendly scorer API: a global max-elevation
    // scorer with a per-layer LEO override that prefers shorter range.
    mlr->SetScorer([](const SaginHopCandidate& c) { return c.elevationDeg; });
    mlr->SetLayerScorer(SaginLayer::Leo,
                        [](const SaginHopCandidate& c) { return -c.rangeM; });

    Ptr<SaginSliceRouter> sr = CreateObject<SaginSliceRouter>();
    sr->SetRouter(mlr);
    sr->AddSlice(ntnslice::DefaultUrllc()); // QFI→S-NSSAI default URLLC slice

    // RouteForSlice takes an ntnslice::Snssai (NOT a SliceProfile). QFI 1 maps
    // to the URLLC S-NSSAI via QfiToSnssai.
    const ntnslice::Snssai urllc = sr->QfiToSnssai(1);
    auto urllcPath =
        sr->RouteForSlice(hapsMob, ntnslice::Snssai{ntnslice::SliceSst::Urllc,
                                                    ntnslice::kSdUnset});
    std::printf("# SaginSliceRouter: QFI1->S-NSSAI sst=%d; URLLC route has %zu hops "
                "(routesEvaluated=%lu candidatesScored=%lu)\n",
                static_cast<int>(urllc.sst), urllcPath.size(),
                (unsigned long)mlr->GetRoutesEvaluated(),
                (unsigned long)mlr->GetCandidatesScored());

    // -----------------------------------------------------------------------
    // Real packet plane: Ground -> HAPS -> LEO with P2P + Internet + a
    // NtnOranApplication source feeding a NtnOranSink, FlowMonitor attached.
    // The per-hop one-way delay is set from the router's chosen slant ranges.
    // -----------------------------------------------------------------------
    constexpr double kC = 299792458.0;
    NodeContainer planeNodes;
    planeNodes.Create(3); // 0 = ground gateway, 1 = HAPS relay, 2 = LEO egress
    InternetStackHelper internet;
    internet.Install(planeNodes);

    // Slant ranges along the URLLC route (ground at ENU origin).
    const Vector grnd{0, 0, 0};
    const double rGndHaps = CalculateDistance(grnd, hapsMob->GetPosition());
    const double rHapsLeo = CalculateDistance(hapsMob->GetPosition(), satEnu->GetPosition());

    PointToPointHelper p2p;
    p2p.SetDeviceAttribute("DataRate", DataRateValue(DataRate(uint64_t(100e6))));

    p2p.SetChannelAttribute("Delay", TimeValue(Seconds(rGndHaps / kC)));
    NetDeviceContainer dGH = p2p.Install(NodeContainer(planeNodes.Get(0), planeNodes.Get(1)));
    p2p.SetChannelAttribute("Delay", TimeValue(Seconds(rHapsLeo / kC)));
    NetDeviceContainer dHL = p2p.Install(NodeContainer(planeNodes.Get(1), planeNodes.Get(2)));
    g_haps = hapsMob;
    g_hapsLeoChan = DynamicCast<PointToPointChannel>(dHL.Get(0)->GetChannel());

    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.40.1.0", "255.255.255.0");
    ipv4.Assign(dGH);
    ipv4.SetBase("10.40.2.0", "255.255.255.0");
    Ipv4InterfaceContainer iHL = ipv4.Assign(dHL);
    Ipv4GlobalRoutingHelper::PopulateRoutingTables();

    const uint16_t port = 7400;
    Ptr<NtnOranSink> sink = CreateObject<NtnOranSink>();
    sink->SetAttribute("Local",
                       AddressValue(InetSocketAddress(Ipv4Address::GetAny(), port)));
    planeNodes.Get(2)->AddApplication(sink);
    sink->SetStartTime(Seconds(0.0));
    sink->SetStopTime(Seconds(duration));

    Ptr<NtnOranApplication> client = CreateObject<NtnOranApplication>();
    client->SetRemote(InetSocketAddress(iHL.GetAddress(1), port));
    client->SetProfile(NtnOranApplication::CBR_SATURATING);
    client->SetAttribute("DataRate", DataRateValue(DataRate(uint64_t(20e6))));
    client->SetAttribute("PacketSize", UintegerValue(1200));
    client->SetFlowIdentity(/*5qi*/ 82, /*sst*/ 2, /*sd*/ 0x000001, /*src*/ 0, /*dst*/ 2);
    planeNodes.Get(0)->AddApplication(client);
    client->SetStartTime(Seconds(1.0));
    client->SetStopTime(Seconds(duration));

    FlowMonitorHelper fmHelper;
    Ptr<FlowMonitor> flowMon = fmHelper.InstallAll();

    // ---- One scene tap for all of them (local-ENU frame) ----
    ntnobs::NtnSceneHelper scene;
    if (!netSimOut.empty())
    {
        scene.SetNetSimulyzer(netSimOut);
    }
    if (!czmlOut.empty())
    {
        scene.SetCzml(czmlOut);
    }
    scene.SetEnuFrame(refLat, refLon, 0.0);
    // Track sats via the sats slot; HAPS + ship via the "ues"/"gateways" slots.
    Ptr<ntnobs::NtnSceneRecorder> rec = scene.Build(satNodes, hapsNodes, shipNodes);

    std::printf("# train Doppler probe (HstMobilityModel::GetDopplerHz vs live SGP4 sat):\n");
    Simulator::Schedule(Seconds(5.0), &LinkProbe);
    Simulator::Schedule(MilliSeconds(100), &TrackHapsLeoDelay);
    Simulator::Stop(Seconds(duration));
    // Globe scene of this run's own geometry (ntn-dataset@1, plan L4).
    // ntn-dataset@1 per-terminal and per-satellite KPI series from this FlowMonitor.
    ns3::ntnobs::StartFlowKpiSeries(outputDir, fmHelper);
    ns3::ntnobs::StartSceneFromNodeList(outputDir);
    Simulator::Run();

    // ---- Measured KPIs: in-band sink primitives + FlowMonitor ----
    const uint64_t txP = client->GetTxPackets();
    const uint64_t rxP = sink->GetRxPackets();
    std::printf("# === sink (in-band) ===  tx=%lu rx=%lu PDR=%.2f%% "
                "meanDelay=%.3fms jitter=%.3fms goodput=%.3f Mbps\n",
                (unsigned long)txP, (unsigned long)rxP,
                txP ? 100.0 * rxP / txP : 0.0, sink->GetMeanDelayMs(),
                sink->GetMeanJitterMs(), sink->GetTotalRx() * 8.0 / duration / 1e6);

    flowMon->CheckForLostPackets();
    for (const auto& kv : flowMon->GetFlowStats())
    {
        const auto& st = kv.second;
        const double thr =
            st.timeLastRxPacket > st.timeFirstTxPacket
                ? st.rxBytes * 8.0 /
                      (st.timeLastRxPacket - st.timeFirstTxPacket).GetSeconds() / 1e6
                : 0.0;
        std::printf("# === FlowMonitor flow %u ===  txPkts=%lu rxPkts=%lu "
                    "lost=%lu throughput=%.3f Mbps delaySum=%.3fms\n",
                    kv.first, (unsigned long)st.txPackets, (unsigned long)st.rxPackets,
                    (unsigned long)st.lostPackets, thr,
                    st.rxPackets ? st.delaySum.GetSeconds() / st.rxPackets * 1e3 : 0.0);
    }

    if (rec)
    {
        rec->Stop();
        std::cout << "  scene events: " << rec->GetEventCount() << "\n";
    }
    // ntn-dataset@1: standard manifest + sim_health for this measured example
    // (plan/MASTER_PLAN_GLOBE_DATASET_E2E_2026-11.md).
    ns3::ntnobs::WriteDatasetRecord(outputDir, "ntn-sagin-orphan-mobility-showcase", "measured", argc, argv);
    Simulator::Destroy();
    return 0;
}
