/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026  Muhammad Uzair
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * ntn-slice-real-stack — Phase 2 of 2026-06 protocol-fidelity audit
 * (RAN recipe).
 *
 * The audit found ntn-slice's "isolation" was trivial — each slice was a separate
 * PointToPoint link, so PRB-level isolation was never actually contested. Here all
 * slices share ONE real mmwave NR cell (NtnRealStackHelper). Per-slice SINR and
 * throughput are MEASURED from that shared cell's PHY/PacketSink, and the real
 * SliceIsolationMonitor evaluates SLA breaches against the MEASURED delivery and
 * the MEASURED one-way delay. Note the URLLC 5 ms budget sits below the path's
 * physical floor (altitude/c plus the 5 ms backhaul constant, ~6.8 ms at
 * 550 km), so its latency breach is structural, not an isolation failure; the
 * summary prints that floor so the attribution is explicit.
 *
 * Usage:
 *   ./ns3 run "ntn-slice-real-stack --duration=15 --numUes=9"
 */

#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/ntn-real-stack-helper.h"
#include "ns3/ntn-tr38811-mobility-model.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/walker-constellation.h"

#include "ns3/ntn-slice-helper.h"
#include "ns3/ntn-slice-types.h"
#include "ns3/slice-isolation-monitor.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>

#include "ns3/ntn-scene-helper.h"

using namespace ns3;
using namespace ns3::ntnslice;

NS_LOG_COMPONENT_DEFINE("NtnSliceRealStack");

int
main(int argc, char* argv[])
{
    double duration = 15.0;
    uint32_t numUes = 9;
    double altitudeKm = 550.0;
    double satEirpDbm = -1.0; // -1: TR 38.821 Set-1 (nr) / 55 dBm conducted (mmwave)
    double backhaulMs = 5.0;
    double gwDistanceKm = 500.0;
    std::string radio = "nr"; // radio backend: "nr" (5G-LENA FR1) | "mmwave" (FR2)
    std::string outputDir = "ntn-slice-real-stack-output";

    CommandLine cmd(__FILE__);
    cmd.AddValue("duration", "Simulation duration (s)", duration);
    cmd.AddValue("numUes", "Number of UEs sharing the cell", numUes);
    cmd.AddValue("altitude", "Satellite altitude (km)", altitudeKm);
    cmd.AddValue("satEirpDbm", "Satellite power (dBm): -1 = TR 38.821 Set-1 (nr) or 55 dBm conducted (mmwave); else conducted dBm", satEirpDbm);
    cmd.AddValue("radio", "Radio backend: nr (FR1) or mmwave", radio);
    cmd.AddValue("outputDir", "Output directory", outputDir);
    cmd.AddValue("backhaulMs",
                 "Feeder+core one-way delay (ms), used only when gwDistanceKm <= 0",
                 backhaulMs);
    cmd.AddValue("gwDistanceKm",
                 "Gateway ground distance north of the UE site (km); the feeder delay follows "
                 "the live satellite-gateway range. <= 0 keeps the constant backhaulMs",
                 gwDistanceKm);
    std::string netSimOut;
    std::string czmlOut;
    cmd.AddValue("netSim", "NetSimulyzer 3D JSON output (empty=off)", netSimOut);
    cmd.AddValue("czml", "Cesium CZML 3D output (empty=off)", czmlOut);
    cmd.Parse(argc, argv);

    // Wave 7C: -1 is the TR 38.821 Set-1 handheld + S-band payload on nr (it
    // used to be 70 dBm CONDUCTED, about 83 dBm radiated: handheld SINR above
    // 30 dB). mmwave keeps 55 dBm conducted.

    std::cout << "\n=== ntn-slice REAL-STACK (slices share ONE real " << radio << " cell) ===\n"
              << "  per-slice SINR + throughput MEASURED from the shared cell\n"
              << "  SLA breaches: measured delivery + real geometric NTN latency\n"
              << "  duration: " << duration << " s, UEs: " << numUes << "\n\n";

    NodeContainer satNodes;
    satNodes.Create(1);
    NodeContainer ueNodes;
    ueNodes.Create(numUes);

    // Real NTN mobility: SGP4 Walker serving satellite + TR 38.811 UEs under
    // its t=0 sub-point (UE+sat share the ECEF frame; the pass is genuine).
    ns3::ntncon::WalkerConfig wcfg;
    wcfg.num_planes = 1;
    wcfg.total_sats = 80;
    wcfg.altitude_km = altitudeKm;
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
    rs.SetSimTime(Seconds(duration));
    rs.SetOutputDir(outputDir);
    rs.SetRunTag("ntn-slice-real-stack");
    NtnSliceHelper::ConfigureCellLinkBudget(rs, satEirpDbm, radio == "mmwave");
    rs.SetBackhaulDelay(MilliSeconds(backhaulMs));
    // ---- GAP L1 FIX: request REAL per-slice BWP isolation --------------------
    // Previously this example never called SetSlices(), so all three "slices"
    // shared ONE default BWP under the default TDMA-RR scheduler with one bearer
    // each — the "isolation" verdict was just the outcome of unmanaged
    // contention. SetSlices() splits the NR band into one contiguous BWP per
    // slice, each with its own QoS scheduler, and routes each 5QI to its BWP, so
    // isolation is now enforced by a real PRB/BWP mechanism (nr backend only).
    if (radio != "mmwave")
    {
        rs.SetSlices({{"eMBB", 2}, {"URLLC", 82}, {"mMTC", 9}});
    }
    rs.Build(satNodes, ueNodes);
    const bool liveFeeder = NtnSliceHelper::ConfigureFeeder(rs, subLat, subLon, gwDistanceKm) != nullptr;
    // MixedBouquet spreads UEs across eMBB/URLLC/mMTC traffic; with SetSlices
    // above, each profile's 5QI now lands on its own BWP.
    rs.InstallTraffic(NtnRealStackHelper::TrafficProfile::MixedBouquet,
                      Seconds(1.0), Seconds(duration - 0.5));
    rs.EnableAiFlowMonitor("ntn-slice-real-stack"); // WS2 KPM series (TS 28.552 names)

    Simulator::Stop(Seconds(duration));
    ns3::ntnobs::NtnSceneHelper ntnScene;
    if (!netSimOut.empty()) ntnScene.SetNetSimulyzer(netSimOut);
    if (!czmlOut.empty()) ntnScene.SetCzml(czmlOut);
    Ptr<ns3::ntnobs::NtnSceneRecorder> ntnSceneRec = ntnScene.Build(satNodes, ueNodes);

    Simulator::Run();
    if (ntnSceneRec) ntnSceneRec->Stop();
    rs.Collect();
    rs.WriteHealthReport();

    // ---- Per-slice MEASURED isolation analysis on the shared cell ----
    SliceProfile embb = DefaultEmbb(1);
    SliceProfile urllc = DefaultUrllc(2);
    SliceProfile mmtc = DefaultMmtc(3);
    // Index order MUST match NtnRealStackHelper MixedBouquet (u%3 -> 0:mMTC,
    // 1:eMBB, 2:URLLC), else per-slice KPIs land under the wrong slice label.
    SliceProfile profiles[3] = {mmtc, embb, urllc};

    SliceIsolationMonitor monitor;
    // The histogram replay below is in ascending-delay order. With the default
    // 200-sample rolling window only the LAST 200 replayed samples survive, i.e.
    // the slowest ones, so the "p99" was the p99 of the tail (close to the max)
    // and the latency verdict was biased toward breach. Keep every sample.
    monitor.SetWindow(10000000);
    monitor.RegisterSlice(embb);
    monitor.RegisterSlice(urllc);
    monitor.RegisterSlice(mmtc);

    // ---- GAP L2/L3/M5 FIX: feed the monitor from MEASURED per-slice stats ----
    // The old loop recorded rxBytes/1400 packets (wrong for 128 B mMTC / 256 B
    // URLLC — undercounted ~11x / ~5.5x), stamped every one with a CLOSED-FORM
    // geometric latency (slant/c + backhaul, i.e. the p99 of a constant), and
    // marked every packet delivered=true so a reliability breach could never
    // fire. Now each slice's real in-band flow stats drive the monitor: the
    // actual delivered-packet COUNT with its MEASURED one-way delay, and the
    // real sequence-gap LOSSES marked delivered=false. Per-slice BWP SINR comes
    // from the real PHY trace (GetBwpMeanSinrDb), which only differs per slice
    // because SetSlices() gave each one its own BWP.
    // slice index (profiles[]) -> 5QI carried by that slice's traffic + BWP id.
    const uint8_t sliceFiveQi[3] = {9, 2, 82}; // {mMTC, eMBB, URLLC} (MixedBouquet)
    const uint8_t sliceBwp[3] = {2, 0, 1};     // SetSlices order: eMBB=0,URLLC=1,mMTC=2
    double sliceRxMbps[3] = {0, 0, 0};
    double sliceSinrDb[3] = {0, 0, 0};
    uint64_t sliceRxPkts[3] = {0, 0, 0};

    for (uint32_t s = 0; s < 3; ++s)
    {
        const auto st = rs.GetSliceMeasuredStats(sliceFiveQi[s]);
        sliceRxMbps[s] = st.thrMbps;
        sliceRxPkts[s] = st.rxPackets;
        // Per-slice SINR from the per-BWP measurement (real isolation). NaN when
        // the backend has no BWP breakdown (mmwave) or the BWP decoded no TB:
        // it stays NaN (printed as n/a), never a 0 dB stand-in.
        sliceSinrDb[s] = rs.GetBwpMeanSinrDb(sliceBwp[s]);

        // SLICE-1 FIX (2026-08-24): replay the MEASURED delay DISTRIBUTION, not
        // the mean. Every delivered packet used to be stamped with st.meanOwdMs,
        // so the monitor's p99 was the p99 of a constant and a percentile SLA
        // could never breach however bad the tail was. The sink now retains a
        // 1 ms-resolution histogram, so the samples fed here reproduce the real
        // shape, quantized to the bin width.
        {
            uint64_t replayed = 0;
            for (const auto& [binMs, count] : rs.GetSliceDelayHistogram(sliceFiveQi[s]))
            {
                for (uint64_t k = 0; k < count; ++k)
                {
                    monitor.RecordPacket(profiles[s].snssai, binMs + 0.5, /*delivered=*/true);
                    ++replayed;
                }
            }
            // Anything the histogram overflowed is replayed at the measured max.
            for (uint64_t k = replayed; k < st.rxPackets; ++k)
            {
                monitor.RecordPacket(profiles[s].snssai, st.maxOwdMs, /*delivered=*/true);
            }
        }
        // Lost packets: real sequence-gap losses, marked NOT delivered so the
        // reliability breach can actually be triggered.
        for (uint64_t p = 0; p < st.lostPackets; ++p)
        {
            monitor.RecordPacket(profiles[s].snssai, st.meanOwdMs, /*delivered=*/false);
        }
    }

    auto breaches = monitor.EvaluateAll();

    std::cout << "\n--- Per-slice isolation on REAL per-slice BWPs (MEASURED) ---\n";
    const char* names[3] = {"mMTC ", "eMBB ", "URLLC"};
    for (uint32_t s = 0; s < 3; ++s)
    {
        std::cout << "  " << names[s] << " | rxPkts=" << sliceRxPkts[s]
                  << " | meas throughput=" << std::fixed << std::setprecision(2)
                  << sliceRxMbps[s] << " Mbps | BWP SINR="
                  << (std::isnan(sliceSinrDb[s]) ? std::string("n/a")
                                                 : std::to_string(sliceSinrDb[s]))
                  << " dB | budget=" << profiles[s].latencyBudgetMs << "ms\n";
    }
    std::cout << "\n--- SLA breach evaluation (real SliceIsolationMonitor) ---\n";
    for (const auto& b : breaches)
    {
        std::cout << "  slice " << b.snssai << " p99 latency=" << b.observedLatencyP99Ms
                  << "ms  latencyBreach="
                  << (b.latencyVerdictWithheld ? "withheld" : (b.latencyBreach ? "YES" : "no"))
                  << "  reliabilityBreach="
                  << (b.reliabilityVerdictWithheld ? "withheld"
                                                   : (b.reliabilityBreach ? "YES" : "no"))
                  << "\n";
    }
    // Attribution: a budget below the one-way floor (altitude/c + backhaul)
    // breaches whatever the scheduler does, so it is not evidence about
    // isolation. Floor uses the altitude, a true lower bound for any elevation.
    const double floorMs = NtnSliceHelper::OneWayFloorMs(altitudeKm, liveFeeder, backhaulMs);
    std::cout << "\n  one-way floor (altitude/c + " << (liveFeeder ? "feeder altitude/c" : "backhaul")
              << ") = " << floorMs << " ms\n";
    for (const auto& b : breaches)
    {
        if (b.latencyBreach)
        {
            const bool structural = b.latencyBudgetMs < floorMs;
            std::cout << "  slice " << b.snssai << ": budget " << b.latencyBudgetMs << " ms "
                      << (structural ? "is below the propagation+backhaul floor (structural "
                                       "breach, not an isolation failure)"
                                     : "is above the floor (breach caused by queueing/"
                                       "scheduling on the shared cell)")
                      << "\n";
        }
    }

    Simulator::Destroy();
    return 0;
}
