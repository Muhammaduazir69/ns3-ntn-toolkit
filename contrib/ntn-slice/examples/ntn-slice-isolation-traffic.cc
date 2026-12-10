/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Muhammad Uzair (ns3-ntn-toolkit)
 *
 * ntn-slice-isolation-traffic — three network slices (eMBB / URLLC / mMTC)
 * SHARE one real mmwave NR NTN cell (NtnRealStackHelper: SpectrumPhy + MAC +
 * HARQ + RLC/PDCP + RRC + EPC) on a real SGP4 LEO pass, with TR 38.811 UE
 * mobility. Isolation is genuinely CONTESTED: the eMBB slice saturates the
 * shared cell while URLLC and mMTC must hold their SLAs. Every KPI is MEASURED
 * (per-slice SINR off the per-BWP PHY trace, per-slice delivered packets,
 * sequence-gap losses and one-way delays off the in-band sinks) and fed to
 * the real SliceIsolationMonitor, which flags breaches. A latency breach whose
 * budget is below the one-way floor (altitude/c + backhaul) is reported as
 * structural, not as an isolation violation.
 *
 * Quick test:  --simSeconds=15 --numUes=9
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
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <system_error>

using namespace ns3;
using namespace ns3::ntnslice;

NS_LOG_COMPONENT_DEFINE("NtnSliceIsolationTraffic");

int
main(int argc, char* argv[])
{
    double simSeconds = 15.0;
    uint32_t numUes = 9; // %3 -> mMTC / eMBB / URLLC (MixedBouquet order)
    double satEirpDbm = -1.0; // -1: TR 38.821 Set-1 (nr) / 55 dBm conducted (mmwave)
    double backhaulMs = 5.0;
    double gwDistanceKm = 500.0;
    std::string radio = "nr"; // radio backend: "nr" (5G-LENA FR1) | "mmwave" (FR2)
    std::string outputDir = "ntn-slice-isolation-output";

    CommandLine cmd(__FILE__);
    cmd.AddValue("simSeconds", "Simulation duration (s)", simSeconds);
    cmd.AddValue("numUes", "UEs on the shared cell (slice = ue%3)", numUes);
    cmd.AddValue("satEirpDbm", "Satellite power (dBm): -1 = TR 38.821 Set-1 (nr) or 55 dBm conducted (mmwave); else conducted dBm", satEirpDbm);
    cmd.AddValue("radio", "Radio backend: nr (FR1) or mmwave", radio);
    cmd.AddValue("backhaulMs",
                 "Feeder+core one-way delay (ms), used only when gwDistanceKm <= 0",
                 backhaulMs);
    cmd.AddValue("gwDistanceKm",
                 "Gateway ground distance north of the UE site (km); the feeder delay follows "
                 "the live satellite-gateway range. <= 0 keeps the constant backhaulMs",
                 gwDistanceKm);
    cmd.AddValue("outputDir", "Output directory", outputDir);
    cmd.Parse(argc, argv);

    // Wave 7C: -1 is the TR 38.821 Set-1 handheld + S-band payload on nr (it
    // used to be 70 dBm CONDUCTED, about 83 dBm radiated: handheld SINR above
    // 30 dB and not one packet lost). mmwave keeps 55 dBm conducted.
    std::printf("# ntn-slice-isolation-traffic (3 slices CONTEND on ONE real %s cell)\n"
                "#   eMBB saturates the shared cell; URLLC/mMTC isolation is MEASURED\n",
                radio.c_str());
    if (satEirpDbm == -1.0 && radio != "mmwave")
    {
        std::printf("#   sim=%.0fs UEs=%u payload=TR 38.821 Set-1 (34 dBW/MHz, handheld)\n",
                    simSeconds, numUes);
    }
    else
    {
        std::printf("#   sim=%.0fs UEs=%u conducted Tx=%.1fdBm\n", simSeconds, numUes,
                    satEirpDbm == -1.0 ? 55.0 : satEirpDbm);
    }

    // ---- Real NTN mobility: SGP4 Walker sat + TR 38.811 UEs at sub-point ----
    ns3::ntncon::WalkerConfig wcfg;
    wcfg.num_planes = 1;
    wcfg.total_sats = 80;
    wcfg.altitude_km = 550.0;
    wcfg.inclination_deg = 53.0;
    wcfg.epoch_unix_s = 1735689600.0;
    const auto wElements = ns3::ntncon::WalkerConstellation::BuildDelta(wcfg);
    Ptr<ns3::ntncon::Sgp4MobilityModel> servSat =
        CreateObject<ns3::ntncon::Sgp4MobilityModel>();
    servSat->SetElementsSgp4(wElements[0]);

    NodeContainer satNodes;
    satNodes.Create(1);
    satNodes.Get(0)->AggregateObject(servSat);
    NodeContainer ueNodes;
    ueNodes.Create(numUes);
    double subLat, subLon, subAlt;
    servSat->GetGeodetic(subLat, subLon, subAlt);
    NtnTr38811MobilityHelper ueMobility(1);
    auto mobProfile = NtnMobilityScenarios::MixedContinental();
    auto ueModels = ueMobility.Install(ueNodes, mobProfile, subLat - 0.03, subLat + 0.03,
                                       subLon - 0.03, subLon + 0.03);

    // ---- ONE shared real cell; MixedBouquet = per-UE slice traffic profiles
    //      (u%3 -> mMTC periodic, eMBB saturating stream, URLLC pings) ----
    NtnRealStackHelper rs;
    rs.SetRadioBackend(radio == "mmwave" ? NtnRealStackHelper::RadioBackend::Mmwave
                                         : NtnRealStackHelper::RadioBackend::Nr);
    if (radio != "mmwave")
    {
        rs.SetNumerology(1); // FR1 30 kHz SCS
    }
    rs.SetSimTime(Seconds(simSeconds));
    rs.SetOutputDir(outputDir);
    rs.SetRunTag("ntn-slice-isolation-traffic");
    NtnSliceHelper::ConfigureCellLinkBudget(rs, satEirpDbm, radio == "mmwave");
    rs.SetBackhaulDelay(MilliSeconds(backhaulMs));
    // GAP L1 FIX: real per-slice BWP isolation (see ntn-slice-real-stack). The
    // three 5QIs each get their own BWP + QoS scheduler instead of contending on
    // one default BWP.
    if (radio != "mmwave")
    {
        rs.SetSlices({{"eMBB", 2}, {"URLLC", 82}, {"mMTC", 9}});
    }
    rs.Build(satNodes, ueNodes);
    const bool liveFeeder = NtnSliceHelper::ConfigureFeeder(rs, subLat, subLon, gwDistanceKm) != nullptr;
    rs.InstallTraffic(NtnRealStackHelper::TrafficProfile::MixedBouquet,
                      Seconds(1.0), Seconds(simSeconds - 0.5));
    rs.EnableAiFlowMonitor("ntn-slice-isolation-traffic"); // WS2 KPM series (TS 28.552 names)

    Simulator::Stop(Seconds(simSeconds));
    Simulator::Run();
    rs.Collect();
    rs.WriteHealthReport();

    // ---- Per-slice MEASURED isolation analysis on the contended cell ----
    // Index order MUST match NtnRealStackHelper's MixedBouquet per-UE assignment
    // (u%3 -> 0:mMTC/NB-IoT 5QI9, 1:eMBB 5QI2, 2:URLLC 5QI82), else the per-slice
    // KPIs below are reported under the wrong slice labels.
    SliceProfile profiles[3] = {DefaultMmtc(3), DefaultEmbb(1), DefaultUrllc(2)};
    SliceIsolationMonitor monitor;
    // Keep every replayed sample: the replay is in ascending-delay order, so the
    // default 200-sample window kept only the slowest 200 and turned the p99
    // into a tail maximum (the 630/4047/18078-packet slices all overflowed it).
    monitor.SetWindow(10000000);
    for (auto& p : profiles)
    {
        monitor.RegisterSlice(p);
    }
    const char* names[3] = {"mMTC ", "eMBB ", "URLLC"};
    // GAP L2/L3/M5 FIX: feed the monitor from MEASURED per-slice in-band stats
    // (real delivered COUNT + measured OWD + sequence-gap losses), not
    // rxBytes/1400 with a closed-form geometric latency stamped delivered=true.
    const uint8_t sliceFiveQi[3] = {9, 2, 82}; // {mMTC, eMBB, URLLC}
    const uint8_t sliceBwp[3] = {2, 0, 1};     // SetSlices order eMBB=0,URLLC=1,mMTC=2
    double sliceMbps[3] = {0, 0, 0};
    double sliceSinr[3] = {0, 0, 0};
    uint64_t sliceRxPkts[3] = {0, 0, 0};
    double sliceOwd[3] = {0, 0, 0};
    uint64_t sliceLost[3] = {0, 0, 0};
    for (uint32_t s = 0; s < 3; ++s)
    {
        const auto st = rs.GetSliceMeasuredStats(sliceFiveQi[s]);
        sliceMbps[s] = st.thrMbps;
        sliceRxPkts[s] = st.rxPackets;
        sliceOwd[s] = st.meanOwdMs;
        sliceLost[s] = st.lostPackets;
        const double bwpSinr = rs.GetBwpMeanSinrDb(sliceBwp[s]);
        // NaN when no TB was decoded on the BWP: kept NaN and written as an
        // empty field, never as 0 dB.
        sliceSinr[s] = bwpSinr;
        // SLICE-1 FIX (2026-08-24): replay the MEASURED delay DISTRIBUTION.
        // Stamping every packet with st.meanOwdMs made the monitor's p99 the
        // p99 of a constant, so a percentile SLA could never breach however
        // bad the tail was.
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
            for (uint64_t k = replayed; k < st.rxPackets; ++k)
            {
                monitor.RecordPacket(profiles[s].snssai, st.maxOwdMs, /*delivered=*/true);
            }
        }
        for (uint64_t p = 0; p < st.lostPackets; ++p)
        {
            monitor.RecordPacket(profiles[s].snssai, st.meanOwdMs, /*delivered=*/false);
        }
    }
    auto breaches = monitor.EvaluateAll();

    std::printf("# === isolation summary (MEASURED on the shared contended cell) ===\n"
                "#   cell: measured SINR=%.2f dB  TBLER=%.4f  total throughput=%.3f Mbps\n",
                rs.GetMeanDlSinrDb(), rs.GetMeanDlTbler(), rs.GetRxThroughputMbps());
    for (int s = 0; s < 3; ++s)
    {
        std::printf("#   %s  meas thr=%6.3f Mbps  BWP SINR=%6.2f dB  (rxPkts=%lu)\n", names[s],
                    sliceMbps[s], sliceSinr[s], static_cast<unsigned long>(sliceRxPkts[s]));
    }
    // One-way floor: the shell altitude / c (true lower bound for any
    // elevation) plus altitude / c for the feeder, or the backhaul constant. A budget below it breaches on an
    // empty cell, so it says nothing about isolation (each slice has its own
    // BWP here) and must not be counted as an isolation violation.
    const double floorMs = NtnSliceHelper::OneWayFloorMs(wcfg.altitude_km, liveFeeder, backhaulMs);
    uint32_t nBreach = 0;
    uint32_t nIsolation = 0;
    for (const auto& b : breaches)
    {
        if (b.latencyBreach || b.reliabilityBreach)
        {
            ++nBreach;
            const bool structural =
                b.latencyBreach && !b.reliabilityBreach && b.latencyBudgetMs < floorMs;
            if (!structural)
            {
                ++nIsolation;
            }
            std::printf("#   SLA BREACH sst=%u latencyBreach=%d reliabilityBreach=%d%s\n",
                        static_cast<unsigned>(b.snssai.sst), b.latencyBreach,
                        b.reliabilityBreach,
                        structural ? " (budget below the one-way floor: structural)" : "");
        }
    }
    std::printf("#   one-way floor (altitude/c + %s) = %.2f ms\n",
                liveFeeder ? "feeder altitude/c" : "backhaul", floorMs);
    std::printf("#   SLA breaches: %u/3, of which not explained by the floor: %u "
                "(isolation %s under eMBB saturation)\n",
                nBreach, nIsolation, nIsolation == 0 ? "HELD" : "violated");

    // Persist the PER-SLICE breakdown (the signature of this example): per-BWP
    // SINR, measured throughput, measured one-way delay and delivered/lost counts
    // per slice, plus each slice's SLA breach verdict. URLLC latency conformance
    // is judged against the slice profile's 5 ms SLA budget (TS 22.261), not the
    // 5QI 82 PDB (10 ms, TS 23.501 Table 5.7.4-1); the 5 ms budget is below the
    // one-way floor (about 3.7 ms with a live feeder, 6.8 ms with the 5 ms
    // constant backhaul), so that breach is structural.
    {
        using SstT = decltype(profiles[0].snssai.sst);
        // A verdict the monitor withheld (too few samples for a p99 or for the
        // reliability target) is written as an empty field, not as "no breach".
        auto breachFor = [&](SstT sst, std::string& lat, std::string& rel) {
            lat.clear();
            rel.clear();
            for (const auto& b : breaches)
            {
                if (b.snssai.sst == sst)
                {
                    lat = b.latencyVerdictWithheld ? "" : (b.latencyBreach ? "1" : "0");
                    rel = b.reliabilityVerdictWithheld ? "" : (b.reliabilityBreach ? "1" : "0");
                }
            }
        };
        auto opt = [](double v) {
            if (std::isnan(v))
            {
                return std::string();
            }
            std::ostringstream o;
            o << v;
            return o.str();
        };
        const SstT sliceSst[3] = {profiles[0].snssai.sst, profiles[1].snssai.sst,
                                  profiles[2].snssai.sst};
        std::error_code ec;
        std::filesystem::create_directories(outputDir, ec);
        std::ofstream f(outputDir + "/slices.csv");
        f << "slice,five_qi,sst,bwp,sinr_db,throughput_mbps,mean_owd_ms,rx_pkts,lost_pkts,"
             "latency_breach,reliability_breach,provenance\n";
        for (int s = 0; s < 3; ++s)
        {
            std::string lat;
            std::string rel;
            breachFor(sliceSst[s], lat, rel);
            // mean OWD exists only for a slice that delivered packets.
            const double owd = sliceRxPkts[s] > 0 ? sliceOwd[s] : std::nan("");
            f << names[s] << "," << static_cast<unsigned>(sliceFiveQi[s]) << ","
              << static_cast<unsigned>(sliceSst[s]) << "," << static_cast<unsigned>(sliceBwp[s])
              << "," << opt(sliceSinr[s]) << "," << sliceMbps[s] << "," << opt(owd) << ","
              << static_cast<unsigned long>(sliceRxPkts[s]) << ","
              << static_cast<unsigned long>(sliceLost[s]) << "," << lat << "," << rel
              << ",measured-per-bwp\n";
        }
        f.close();
        std::printf("# wrote %s/slices.csv (per-slice measured KPIs + SLA verdicts)\n",
                    outputDir.c_str());
    }

    Simulator::Destroy();
    return 0;
}
