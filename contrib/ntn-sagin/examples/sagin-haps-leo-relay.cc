/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Muhammad Uzair (ns3-ntn-toolkit, W5)
 *
 * Demo: ground-UE → UAV-relay → HAPS → LEO multi-layer route. The MultiLayer
 * Router selects the layered path every second and logs the per-hop elevation
 * /range, while the ACCESS hop (ground UE <-> UAV relay) is a REAL mmwave NR
 * cell (NtnRealStackHelper) carrying the TR 36.777 air-to-ground channel
 * (SaginA2gPropagationLossModel), so the access SINR/TBLER/throughput are
 * MEASURED off the mmwave PHY trace, not a closed-form formula. The UAV/HAPS/LEO
 * backhaul layers remain ephemeris/geometry context for the router.
 *
 * WHAT THE ROUTER DOES HERE, AND WHAT IT DOES NOT (audit SAGIN-6).
 *
 * MultiLayerRouter::Route() is called once a second and its result is written
 * to the CSV. That is ALL it does in this example: the route is not actuated
 * onto any data plane. The real stack built below is a single UAV-to-ground
 * access cell, and its behaviour does not depend on which relay layer the
 * router picked - so the CSV's route columns cannot be cross-checked against
 * delivered traffic, and no measured KPI here validates the routing decision.
 *
 * Read the route columns as a GEOMETRY TRACE: which layer was visible, at what
 * elevation and range, second by second. That is genuinely useful and it is
 * what this example is for. It is not a demonstration that traffic followed
 * the chosen path.
 *
 * The actuation pattern exists in this same module: sagin-multihop-traffic.cc
 * gates a P2P leg per candidate LEO (ApplyRoute -> SetGatedLink ->
 * RecomputeRoutingTables) so its route column CAN be validated against per-leg
 * MacRx bytes. Use that example when the question is whether the router steers
 * traffic; use this one when the question is what the sky looked like.
 */
#include "ns3/ntn-dataset-writer.h"
#include "ns3/command-line.h"
#include "ns3/ntn-tr38811-mobility-model.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/walker-constellation.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/a2g-channel-tr36777.h"
#include "ns3/haps-mobility-model.h"
#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/multi-layer-router.h"
#include "ns3/network-module.h"
#include "ns3/ntn-real-stack-helper.h"
#include "ns3/sagin-a2g-propagation-loss-model.h"
#include "ns3/sagin-helper.h"
#include "ns3/uav-mobility-models.h"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

using namespace ns3;

int
main(int argc, char* argv[])
{
    double simTimeSec = 30.0;
    uint32_t numUes = 1;
    double uavAltM = 100.0;
    // UAV relay gNB conducted power: TS 38.104 Local Area BS class (24 dBm). The
    // earlier -7 dBm left the A2G access at about 4 dB SINR and 19 % TBLER.
    double gnbTxDbm = 24.0;
    std::string outputDir = "sagin-haps-leo-relay-output";
    std::string csvPath = "sagin-haps-leo-relay.csv";
    std::string radio = "nr"; // radio backend: "nr" (5G-LENA FR1) | "mmwave" (FR2)

    CommandLine cmd(__FILE__);
    cmd.AddValue("simTime", "Simulation duration (s)", simTimeSec);
    cmd.AddValue("numUes", "Number of ground UEs", numUes);
    cmd.AddValue("uavAlt", "UAV relay altitude AGL (m)", uavAltM);
    cmd.AddValue("gnbTxDbm", "UAV relay gNB conducted Tx power (dBm); 24 = TS 38.104 Local Area BS", gnbTxDbm);
    cmd.AddValue("csv", "Output CSV path (router geometry)", csvPath);
    cmd.AddValue("outputDir", "Output directory", outputDir);
    cmd.AddValue("radio", "Radio backend: nr (FR1) or mmwave", radio);
    cmd.Parse(argc, argv);

    // Ground UE(s) = mmwave UE; UAV relay = mmwave gNB at uavAltM AGL.
    NodeContainer ueNodes;
    ueNodes.Create(numUes);
    MobilityHelper mh;
    mh.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    Ptr<ListPositionAllocator> uePos = CreateObject<ListPositionAllocator>();
    for (uint32_t i = 0; i < numUes; ++i)
    {
        uePos->Add(Vector(150.0 + 120.0 * i, 0.0, 1.5));
    }
    mh.SetPositionAllocator(uePos);
    mh.Install(ueNodes);

    NodeContainer satNodes; // the "gNB" here is the UAV relay
    satNodes.Create(1);
    // Deterministic 25 m/s A<->B patrol leg at uavAltM from the module's own
    // UAV mobility catalog (same pattern as sagin-multihop-traffic): the UAV
    // genuinely turns around instead of flying off on a straight line.
    Ptr<UavPatrolMobilityModel> uav = CreateObject<UavPatrolMobilityModel>();
    uav->SetAttribute("Speed", DoubleValue(25.0));
    uav->SetEndpoints(Vector(0.0, 0.0, uavAltM), Vector(750.0, 0.0, uavAltM));
    satNodes.Get(0)->AggregateObject(uav);

    // HAPS + LEO backhaul layers (geometry context for the multi-layer router).
    // The HAPS flies the module's station-keeping model (figure-eight at
    // 20 km, 15 m/s, 5 km radius, bounded altitude walk) instead of a
    // ConstantPosition placeholder pinned over the origin.
    Ptr<HapsMobilityModel> haps = CreateObject<HapsMobilityModel>();
    haps->SetCenter(Vector(0.0, 0.0, 0.0));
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
    Ptr<NtnEnuProjectionMobilityModel> leo = CreateObject<NtnEnuProjectionMobilityModel>();
    leo->SetSource(satSgp4);
    leo->SetReference(satSubLat, satSubLon, 0.0);
    SaginHelper helper;
    Ptr<MultiLayerRouter> router = helper.CreateRouter();
    router->AddNode(SaginLayer::Uav, uav);
    router->AddNode(SaginLayer::Haps, haps);
    router->AddNode(SaginLayer::Leo, leo);

    Ptr<MobilityModel> ueMob = ueNodes.Get(0)->GetObject<MobilityModel>();
    std::filesystem::create_directories(outputDir);
    std::ofstream out(outputDir + "/" + csvPath);
    out << "time_s,n_hops,uav_el_deg,uav_range_km,haps_el_deg,haps_range_km,leo_el_deg,leo_range_km\n";
    for (double t = 0; t < simTimeSec; t += 1.0)
    {
        Simulator::Schedule(Seconds(t), [&out, ueMob, router, t]() {
            auto path = router->Route(ueMob);
            int nHops = static_cast<int>(path.size()) - 1;
            // A layer absent from the route has no measured elevation or range:
            // its two fields stay empty (was a -90 deg / 0 km sentinel).
            std::string cols[3];
            for (auto& h : path)
            {
                const int k = (h.layer == SaginLayer::Uav)    ? 0
                              : (h.layer == SaginLayer::Haps) ? 1
                              : (h.layer == SaginLayer::Leo)  ? 2
                                                              : -1;
                if (k >= 0)
                {
                    std::ostringstream c;
                    c << std::fixed << std::setprecision(3) << h.elevationDeg << ","
                      << h.rangeM / 1000.0;
                    cols[k] = c.str();
                }
            }
            out << std::fixed << std::setprecision(3) << t << "," << nHops;
            for (const auto& c : cols)
            {
                out << "," << (c.empty() ? std::string(",") : c);
            }
            out << "\n";
        });
    }

    // Real mmwave NR access cell UAV<->ground with the TR 36.777 A2G channel.
    NtnRealStackHelper rs;
    rs.SetSimTime(Seconds(simTimeSec));
    rs.SetOutputDir(outputDir);
    rs.SetRunTag("sagin-haps-leo-relay");
    constexpr double kFcHz = 2.185e9; // n256 DL block; ONE value for both models
    rs.SetCarrierFrequencyHz(kFcHz);
    // NT-02: declared as CONDUCTED power at the array input. This carrier has
    // no TR 38.821 Set-1 reference in the toolkit, so the EIRP health gate
    // reports "not asserted" rather than certifying an uncalibrated budget.
    rs.SetSatConductedPowerDbm(gnbTxDbm); // short-range A2G access gNB Tx (not a LEO link)
    rs.SetRadioBackend(radio == "mmwave" ? NtnRealStackHelper::RadioBackend::Mmwave
                                         : NtnRealStackHelper::RadioBackend::Nr);
    if (radio != "mmwave")
    {
        rs.SetNumerology(1); // FR1 30 kHz SCS
    }
    // Globe scene (ntn-dataset@1). Scheduled ahead of the helper's own scene so this one,
    // which also draws the HAPS and LEO context nodes added below, is the recorder of the run.
    ns3::ntnobs::StartSceneFromNodeList(outputDir);
    rs.Build(satNodes, ueNodes);
    Ptr<SaginA2gPropagationLossModel> a2g = CreateObject<SaginA2gPropagationLossModel>();
    // Same carrier as the cell (was 2.0 GHz against a 2.185 GHz cell). The
    // aerial-band excess is fc-independent (both terms scale as 20log10 fc), so
    // this is consistency, not a dB change; below the AV height threshold the
    // TR 38.901 ground formulas (21.3log10 fc for UMi NLOS) do depend on it.
    a2g->SetFrequencyGHz(kFcHz / 1e9);
    a2g->SetScenario(A2gScenario::UMa_AV);
    a2g->SetLink(A2gLink::NLOS);
    a2g->SetUavAltitudeM(uavAltM);
    rs.AddExtraPropagationLoss(a2g);
    rs.InstallTraffic(NtnRealStackHelper::TrafficProfile::EmbbStreaming,
                      Seconds(1.0), Seconds(simTimeSec - 0.5));
    rs.EnableAiFlowMonitor("sagin-haps-leo-relay");

    // Device-less context nodes for the router's backhaul layers, so the scene shows the
    // geometry the route columns describe: the HAPS above the scenario origin and the SGP4
    // LEO in the same ENU frame (its sub-satellite point at t = 0), which also anchors the
    // UE and the UAV on the globe. They carry copies of the models, so the router's own
    // models and the access cell are untouched.
    NodeContainer ctxNodes;
    ctxNodes.Create(2);
    // The router keeps only a pointer to the HAPS model, so the context node can
    // carry the same station-keeping instance (one trajectory, not a frozen copy).
    ctxNodes.Get(0)->AggregateObject(haps);
    Ptr<ns3::ntncon::Sgp4MobilityModel> leoCtxSgp4 = CreateObject<ns3::ntncon::Sgp4MobilityModel>();
    leoCtxSgp4->SetElementsSgp4(satElements[0]);
    Ptr<NtnEnuProjectionMobilityModel> leoCtx = CreateObject<NtnEnuProjectionMobilityModel>();
    leoCtx->SetSource(leoCtxSgp4);
    leoCtx->SetReference(satSubLat, satSubLon, 0.0);
    ctxNodes.Get(1)->AggregateObject(leoCtx);

    Simulator::Stop(Seconds(simTimeSec));
    Simulator::Run();
    rs.Collect();
    rs.WriteHealthReport();
    out.close();

    std::cout << "sagin-haps-leo-relay complete (UAV->ground access on a real mmwave NR cell).\n"
              << "  measured access SINR : " << rs.GetMeanDlSinrDb() << " dB ("
              // SAGIN-8b: do not call an extrapolation a TR 36.777 prediction.
              // This HAPS sits at 20 km and the coefficients are fitted to
              // 1.5-300 m, so the loss behind this SINR is an extrapolation 67x
              // beyond its data. The model has always known
              // (AnyCallAboveValidatedHeight) and the NS_LOG warning that says
              // so is compiled out of the optimized builds every example runs
              // under, so the label was the only thing a reader saw.
              << (A2gChannelTr36777::AnyCallAboveValidatedHeight()
                      ? "TR 36.777 coefficients EXTRAPOLATED above the 300 m validated band"
                      : "TR 36.777 A2G")
              << ")\n"
              << "  measured throughput  : " << rs.GetRxThroughputMbps() << " Mbps\n"
              << "  router geometry csv  : " << outputDir << "/" << csvPath << "\n";
    Simulator::Destroy();
    return 0;
}
