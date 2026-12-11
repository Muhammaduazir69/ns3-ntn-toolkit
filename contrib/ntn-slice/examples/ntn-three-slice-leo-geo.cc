/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Muhammad Uzair (ns3-ntn-toolkit, W6)
 *
 * ntn-three-slice-leo-geo — three slices (eMBB / URLLC / mMTC) coexisting on a
 * LEO+GEO NTN, with URLLC enforcing GEO mode-skip routing. The slice
 * orchestrator runs at 1 Hz; its PRB allocations and satisfaction ratios are
 * its real control outputs. The radio truth is MEASURED: a real mmwave NR cell
 * (NtnRealStackHelper) on a real SGP4 LEO pass with TR 38.811 UEs provides the
 * measured per-UE TBLER and per-UE delivered bytes (PacketSink), and per-slice
 * latency is the MEASURED LEO one-way delay for LEO-served slices, plus the
 * modeled ~36 000 km GEO service+feeder legs of a transparent payload
 * (>= ~238 ms one-way / ~541 ms RTD at the TR 38.821 reference) for
 * GEO-served ones, so the URLLC GEO-skip decision is checked against real
 * geometry, not a hardcoded 250 ms constant (TR 38.821 Table 4.2-2: GEO 541.46 ms vs LEO
 * 25.77 ms RTD).
 *
 * Provenance note: every per-slice KPI fed to the isolation monitor is
 * MEASURED, not synthesized. After Simulator::Run(), each UE's slice is
 * resolved by NtnSliceSelector::Match() over a 5-tuple FlowDescriptor
 * (DSCP EF=46 -> URLLC, CoAP port 5683 -> mMTC, app-label "embb" -> eMBB,
 * built by ThreeSliceDefault per RFC 4594 / TS 23.501 §5.15.2). Delivered
 * packet count = GetUeRxBytes(ue)/1400 from the real PacketSink; the lost
 * count is derived from the MEASURED per-UE TBLER (GetUeRecentTbler), so the
 * reliability breach is measured, not a coin flip. Per-slice latency is the
 * real LEO or GEO slant range / c + backhaul (GEO chosen per the slice
 * profile's allowGeo / ShouldSkipGeo conformance predicate, never a random
 * draw). The orchestrator's 1 Hz proportional-fair Step() (or the RL hook
 * StepWithShares() under --useRlShares) sets only the PRB/served control
 * outputs. Standard 3GPP load distributions (the operator demand ramp) are
 * the only RNG; no headline KPI is np.random.
 *
 * Demonstrates W2 (RRC) -> W4 (RL env API) -> W6 (orchestrator) -> W3
 * (observability) integration; same (observation, action) shape as SliceEnv.
 */
#include "ns3/command-line.h"
#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/ntn-real-stack-helper.h"
#include "ns3/ntn-tr38811-mobility-model.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/walker-constellation.h"

#include "ns3/ntn-slice-helper.h"
#include "ns3/ntn-slice-selector.h"
#include "ns3/ntn-slice-types.h"
#include "ns3/slice-isolation-monitor.h"
#include "ns3/slice-orchestrator-xapp.h"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <vector>

using namespace ns3;
using namespace ns3::ntnslice;

namespace
{
/// WF-04: set when any slice had no measured OWD samples and fell back to
/// the closed form, so the summary can say the KPI is not fully measured.
bool g_usedClosedFormLatency = false;
} // namespace

int
main(int argc, char* argv[])
{
    double simTimeSec = 30.0;
    uint32_t numUes = 3;
    bool routeUrllcViaGeo = false;
    bool useRlShares = false;
    double satEirpDbm = -1.0; // -1: TR 38.821 Set-1 (nr) / 55 dBm conducted (mmwave)
    double backhaulMs = 5.0;
    double gwDistanceKm = 500.0;
    std::string radio = "nr"; // radio backend: "nr" (5G-LENA FR1) | "mmwave" (FR2)
    std::string csvPath = "ntn-three-slice.csv";
    uint32_t totalPrb = 0; // 0: derive from the measured cell's carrier (see below)
    std::string outputDir = "ntn-three-slice-output";
    // Orchestrator inputs. "measured" (default): each slice's demand is the
    // offered load its own traffic put on the cell in the last second
    // (delivered bytes scaled by delivered+lost over delivered, from the
    // in-band sequence numbers), and the PRB capacity is the cell's measured
    // MAC bits per DL PRB-slot. "ts22261" restores the earlier run: Gaussian
    // TS 22.261 reference demands (400/80/20 Mbps) and a fixed per-PRB rate.
    std::string demandModel = "measured";
    double mbpsPerPrb = 0.0; // 0: measured from the cell; > 0 fixes the per-PRB rate

    CommandLine cmd(__FILE__);
    cmd.AddValue("simTime", "Simulation duration (s)", simTimeSec);
    cmd.AddValue("numUes", "UEs on the measured LEO cell", numUes);
    cmd.AddValue("urllcViaGeo", "Force URLLC over GEO (gates the GEO-skip test)", routeUrllcViaGeo);
    cmd.AddValue("useRlShares",
                 "Drive the orchestrator with StepWithShares(priority shares) instead of Step()",
                 useRlShares);
    cmd.AddValue("totalPrb", "Total PRB budget (0 = the cell's own N_RB)", totalPrb);
    cmd.AddValue("satEirpDbm", "LEO power (dBm): -1 = TR 38.821 Set-1 (nr) or 55 dBm conducted (mmwave); else conducted dBm", satEirpDbm);
    cmd.AddValue("radio", "Radio backend: nr (FR1) or mmwave", radio);
    cmd.AddValue("csv", "Per-slice KPI CSV path", csvPath);
    cmd.AddValue("outputDir", "Output directory", outputDir);
    cmd.AddValue("demand",
                 "Orchestrator demand: measured (offered load of each slice's own traffic) | "
                 "ts22261 (Gaussian reference demands of the earlier run)",
                 demandModel);
    cmd.AddValue("mbpsPerPrb",
                 "Orchestrator per-PRB capacity (Mbps): 0 = measured MAC bits per DL PRB-slot "
                 "of the cell; 0.6 reproduces the earlier run",
                 mbpsPerPrb);
    cmd.AddValue("backhaulMs",
                 "LEO feeder+core one-way delay (ms), used only when gwDistanceKm <= 0",
                 backhaulMs);
    cmd.AddValue("gwDistanceKm",
                 "Gateway ground distance north of the UE site (km); the LEO feeder delay "
                 "follows the live satellite-gateway range. <= 0 keeps the constant backhaulMs",
                 gwDistanceKm);
    cmd.Parse(argc, argv);
    // UE u carries slice u % 3 (mMTC, eMBB, URLLC). Fewer than three UEs leave a slice without
    // traffic, so the orchestrator would split PRBs over an empty slice and the isolation
    // monitor would report on a slice it never measured.
    NS_ABORT_MSG_IF(numUes < 3,
                    "--numUes must be at least 3 (one UE per slice: mMTC, eMBB, URLLC); got "
                        << numUes);

    // Wave 7C: -1 is the TR 38.821 Set-1 handheld + S-band payload on nr (it
    // used to be 70 dBm CONDUCTED, about 83 dBm radiated: handheld SINR above
    // 30 dB). mmwave keeps 55 dBm conducted.

    // ---- Real LEO cell: SGP4 Walker sat + TR 38.811 UEs (measured radio) ----
    ns3::ntncon::WalkerConfig wcfg;
    wcfg.num_planes = 1;
    wcfg.total_sats = 80;
    wcfg.altitude_km = 550.0;
    wcfg.inclination_deg = 53.0;
    wcfg.epoch_unix_s = 1735689600.0;
    const auto wElements = ns3::ntncon::WalkerConstellation::BuildDelta(wcfg);
    Ptr<ns3::ntncon::Sgp4MobilityModel> leoSat =
        CreateObject<ns3::ntncon::Sgp4MobilityModel>();
    leoSat->SetElementsSgp4(wElements[0]);
    NodeContainer satNodes;
    satNodes.Create(1);
    satNodes.Get(0)->AggregateObject(leoSat);
    NodeContainer ueNodes;
    ueNodes.Create(numUes);
    double subLat, subLon, subAlt;
    leoSat->GetGeodetic(subLat, subLon, subAlt);
    NtnTr38811MobilityHelper ueMobility(1);
    auto mobProfile = NtnMobilityScenarios::MixedContinental();
    auto ueModels = ueMobility.Install(ueNodes, mobProfile, subLat - 0.03, subLat + 0.03,
                                       subLon - 0.03, subLon + 0.03);
    // The REAL GEO position serving this region (equatorial, same longitude).
    const Vector geoEcef = ntngeo::GeodeticToEcef(0.0, subLon, 35786000.0);

    NtnRealStackHelper rs;
    rs.SetRadioBackend(radio == "mmwave" ? NtnRealStackHelper::RadioBackend::Mmwave
                                         : NtnRealStackHelper::RadioBackend::Nr);
    if (radio != "mmwave")
    {
        rs.SetNumerology(1); // FR1 30 kHz SCS
    }
    rs.SetSimTime(Seconds(simTimeSec));
    rs.SetOutputDir(outputDir);
    rs.SetRunTag("ntn-three-slice-leo-geo");
    NtnSliceHelper::ConfigureCellLinkBudget(rs, satEirpDbm, radio == "mmwave");
    rs.SetBackhaulDelay(MilliSeconds(backhaulMs));
    // SLICE-3. This example is named for its three slices and never created
    // any: SetSlices() was missing, so nBwp collapsed to 1 and all three
    // "slices" contended on one bandwidth part. Every per-slice KPI it reported
    // was therefore a measurement of unsliced contention, and the isolation the
    // example exists to show could not occur.
    //
    // The two sibling slice examples both call this; only this one did not. The
    // 5QI values match theirs (eMBB 2, URLLC 82, mMTC 9, TS 23.501) so the three
    // examples describe the same slice set.
    rs.SetSlices({{"eMBB", 2}, {"URLLC", 82}, {"mMTC", 9}});
    rs.Build(satNodes, ueNodes);
    NtnSliceHelper::ConfigureFeeder(rs, subLat, subLon, gwDistanceKm);
    rs.InstallTraffic(NtnRealStackHelper::TrafficProfile::MixedBouquet,
                      Seconds(1.0), Seconds(simTimeSec - 0.5));
    rs.EnableAiFlowMonitor("ntn-three-slice-leo-geo"); // WS2 KPM series (TS 28.552 names)

    // The orchestrator's PRB budget must be the cell the radio actually runs.
    // The old default of 273 PRB is a 100 MHz carrier at 30 kHz SCS, five times
    // the 20 MHz NTN cell built above, so every logged "prb" exceeded the grid.
    // TS 38.101-1 Table 5.3.2-1 (reused by TS 38.101-5 for NTN FR1), 30 kHz SCS.
    if (totalPrb == 0)
    {
        const double bwMhz = rs.GetBandwidthHz() / 1e6;
        const std::map<int, uint32_t> nrbMu1 = {{5, 11},  {10, 24}, {15, 38},  {20, 51},
                                                {25, 65}, {30, 78}, {40, 106}, {50, 133}};
        const auto it = nrbMu1.find(static_cast<int>(std::lround(bwMhz)));
        totalPrb = (radio != "mmwave" && it != nrbMu1.end()) ? it->second : 273;
    }
    auto stack = NtnSliceHelper::ThreeSliceDefault();
    stack.orchestrator->SetTotalPrb(totalPrb);
    // The whole run feeds one window; size it so all measured per-UE packets
    // are retained (MixedBouquet eMBB UE delivers thousands of 1400 B TBs).
    stack.monitor->SetWindow(1000000);

    // TS 22.261 reference demand draws, used only with --demand=ts22261 (the
    // earlier run). Created in both modes so every other RNG stream keeps its
    // number.
    Ptr<NormalRandomVariable> demandJitter = CreateObject<NormalRandomVariable>();
    demandJitter->SetAttribute("Mean", DoubleValue(0.0));
    demandJitter->SetAttribute("Variance", DoubleValue(1.0));

    std::ofstream out(csvPath);
    out << "time_s,slice,demand_mbps,served_mbps,prb,satisfaction,p99_latency_ms,"
           "latency_breach,reliability_breach\n";

    // ---- Slice assignment via the (previously dead) NtnSliceSelector ----
    // Each UE carries a representative 5-tuple per its provisioned traffic
    // class; Match() resolves the S-NSSAI from the DSCP/port/app rules that
    // ThreeSliceDefault() populated. The marking MUST match the actual
    // MixedBouquet per-UE traffic (u%3 -> 0:mMTC/NB-IoT, 1:eMBB, 2:URLLC), so:
    // UE 3k -> mMTC (CoAP port 5683), 3k+1 -> eMBB (app-label), 3k+2 -> URLLC
    // (DSCP EF 46, RFC 4594).
    std::vector<Snssai> ueSnssai(numUes);
    for (uint32_t ue = 0; ue < numUes; ++ue)
    {
        FlowDescriptor fd{};
        switch (ue % 3)
        {
        case 0:
            fd.dstPort = 5683; // CoAP -> mMTC
            break;
        case 1:
            fd.appLabel = "embb"; // -> eMBB
            break;
        default:
            fd.dscp = 46; // DSCP EF -> URLLC
            break;
        }
        ueSnssai[ue] = stack.selector->Match(fd);
    }

    int totalLatencyBreach = 0;
    int totalReliabilityBreach = 0;
    double maxUrllcP99 = 0.0;

    // ---- 1 Hz orchestrator control loop (PRB allocation only) ----
    // Writes per-slice control outputs (demand/served/prb/satisfaction) to the
    // CSV each tick. The isolation monitor is NOT touched here — it is fed from
    // the MEASURED PacketSink after the run (see below).
    const bool legacyDemand = (demandModel == "ts22261");
    NS_ABORT_MSG_UNLESS(legacyDemand || demandModel == "measured",
                        "--demand must be measured or ts22261");
    if (legacyDemand && mbpsPerPrb <= 0.0)
    {
        mbpsPerPrb = 0.6; // the earlier run's fixed per-PRB rate
    }
    if (mbpsPerPrb > 0.0)
    {
        stack.orchestrator->SetPrbCapacityMbps(mbpsPerPrb);
    }
    // Per-UE cumulative counters at the previous tick (measured demand).
    std::vector<uint64_t> prevRxBytes(numUes, 0);
    std::vector<uint64_t> prevRxPkts(numUes, 0);
    std::vector<uint64_t> prevLost(numUes, 0);
    double prevOkBits = 0.0;
    double prevPrbSlots = 0.0;
    bool haveCapacity = mbpsPerPrb > 0.0;

    rs.RegisterPeriodicCallback(Seconds(1.0), [&](Time now) {
        const double t = now.GetSeconds();
        if (legacyDemand)
        {
            // Offered load per TS 22.261 reference KPIs (the earlier run).
            double embbDemand = std::max(50.0, 400.0 + 200.0 * demandJitter->GetValue());
            double urllcDemand = std::max(15.0, 80.0 + 25.0 * demandJitter->GetValue());
            double mmtcDemand = std::max(2.0, 20.0 + 5.0 * demandJitter->GetValue());
            stack.orchestrator->SetDemand(stack.embb.snssai, embbDemand);
            stack.orchestrator->SetDemand(stack.urllc.snssai, urllcDemand);
            stack.orchestrator->SetDemand(stack.mmtc.snssai, mmtcDemand);
        }
        else
        {
            // Offered load of each slice in the last second, from the UEs'
            // own in-band counters: delivered bytes, scaled up by the packets
            // the sequence numbers show were sent but lost.
            std::map<Snssai, double> offeredBits;
            offeredBits[stack.embb.snssai] = 0.0;
            offeredBits[stack.urllc.snssai] = 0.0;
            offeredBits[stack.mmtc.snssai] = 0.0;
            for (uint32_t ue = 0; ue < numUes; ++ue)
            {
                const uint64_t b = rs.GetUeRxBytes(ue);
                const uint64_t n = rs.GetUeRxPackets(ue);
                const uint64_t l = rs.GetUeLostPackets(ue);
                const double db = static_cast<double>(b - prevRxBytes[ue]);
                const double dn = static_cast<double>(n - prevRxPkts[ue]);
                const double dl = static_cast<double>(l - prevLost[ue]);
                // mean delivered packet size: this second's, else the run's so far
                const double pktBytes = dn > 0.0 ? db / dn
                                        : n > 0  ? static_cast<double>(b) / n
                                                 : 0.0;
                offeredBits[ueSnssai[ue]] += 8.0 * (db + dl * pktBytes);
                prevRxBytes[ue] = b;
                prevRxPkts[ue] = n;
                prevLost[ue] = l;
            }
            for (const auto& [sn, bits] : offeredBits)
            {
                stack.orchestrator->SetDemand(sn, bits / 1e6);
            }
        }
        if (mbpsPerPrb <= 0.0)
        {
            // Measured capacity of one PRB: MAC bits decoded without error per
            // DL PRB-slot actually scheduled in the last second, over the slot
            // duration. Held from the last second that carried traffic.
            double okBits = 0.0;
            for (uint32_t ue = 0; ue < numUes; ++ue)
            {
                okBits += rs.GetUeRanCounters(ue).okBits;
            }
            const double prbSlots = rs.GetCellDlPrbSlotsUsed(rs.GetServingCellId());
            const double dBits = okBits - prevOkBits;
            const double dPrb = prbSlots - prevPrbSlots;
            prevOkBits = okBits;
            prevPrbSlots = prbSlots;
            if (dPrb > 0.0 && dBits > 0.0)
            {
                stack.orchestrator->SetPrbCapacityMbps(
                    dBits / dPrb / rs.GetSlotDuration().GetSeconds() / 1e6);
                haveCapacity = true;
            }
        }
        if (!haveCapacity)
        {
            // Nothing scheduled yet, so no measured PRB capacity: the
            // allocation is not run and its columns stay empty.
            for (const Snssai& sn : {stack.embb.snssai, stack.urllc.snssai, stack.mmtc.snssai})
            {
                out << std::fixed << std::setprecision(3) << t << "," << SstName(sn.sst) << ","
                    << stack.orchestrator->GetDemand(sn) << ",,,,,,\n";
            }
            return;
        }

        std::vector<SliceTick> ticks;
        if (useRlShares)
        {
            // RL hook: deterministic priority-proportional shares (a stand-in
            // policy, NOT random). StepWithShares renormalises internally.
            std::map<Snssai, double> shares;
            shares[stack.embb.snssai] = static_cast<double>(stack.embb.priority);
            shares[stack.urllc.snssai] = static_cast<double>(stack.urllc.priority);
            shares[stack.mmtc.snssai] = static_cast<double>(stack.mmtc.priority);
            ticks = stack.orchestrator->StepWithShares(shares);
        }
        else
        {
            ticks = stack.orchestrator->Step();
        }

        for (auto& tk : ticks)
        {
            out << std::fixed << std::setprecision(3) << t << "," << SstName(tk.snssai.sst)
                << "," << tk.demandMbps << "," << tk.servedMbps << "," << tk.prbAllocated << ","
                << tk.satisfactionRatio << ",,,\n";
        }
    });

    Simulator::Stop(Seconds(simTimeSec));
    Simulator::Run();
    rs.Collect();
    rs.WriteHealthReport();

    // ---- MEASURED per-slice delivery/reliability/latency (post-run) ----
    // For each UE: delivered packets = GetUeRxBytes/1400 from the real
    // PacketSink; lost packets derived from the MEASURED per-UE TBLER; latency
    // from real LEO or GEO slant geometry per the slice's GEO-skip rule.
    const Vector leoPos = leoSat->GetPosition();
    // SliceProfile lookup keyed by the selector's S-NSSAI.
    std::map<Snssai, SliceProfile> profByS;
    profByS[stack.embb.snssai] = stack.embb;
    profByS[stack.urllc.snssai] = stack.urllc;
    profByS[stack.mmtc.snssai] = stack.mmtc;

    for (uint32_t ue = 0; ue < numUes; ++ue)
    {
        const Snssai s = ueSnssai[ue];
        const SliceProfile& prof = profByS.at(s);

        // GEO routing follows the slice profile, not a coin flip. ShouldSkipGeo
        // forces LEO for URLLC (and any allowGeo==false slice). A CLI override
        // can force URLLC onto GEO to demonstrate the latency breach.
        bool servedByGeo = false;
        if (ShouldSkipGeo(prof))
        {
            servedByGeo = (s.sst == SliceSst::Urllc) ? routeUrllcViaGeo : false;
        }
        else
        {
            // Non-URLLC slices that permit GEO are served by GEO when the GEO
            // satellite is GEO-class (deterministic conformance predicate).
            servedByGeo = IsGeoSatellite(35786.0);
        }

        const Vector uePos = ueModels[ue]->GetPosition();
        const double leoLatMs =
            ntngeo::SlantRangeM(uePos, leoPos) / 299792458.0 * 1e3 + backhaulMs;
        // TR 38.821 Sec. 4.2 / Table 4.2-2: the GEO reference is a TRANSPARENT
        // payload (the 541.46 ms RTD cited above), so a GEO user-plane packet
        // crosses the service link AND the feeder link. The old expression
        // counted the service link only, i.e. the regenerative case (~120 ms),
        // half the transparent one-way delay. The gateway is taken co-located
        // with the UE cluster, so feeder slant = service slant and the result is
        // a lower bound (TR 38.821 nadir minimum ~238 ms one-way).
        const double geoServiceMs = ntngeo::SlantRangeM(uePos, geoEcef) / 299792458.0 * 1e3;
        const double geoLatMs = 2.0 * geoServiceMs + backhaulMs;

        // WF-04: replay the MEASURED one-way-delay distribution.
        //
        // The packet COUNT was already measured (GAP M5) and the losses too
        // (GAP L3), but every one of those packets was then stamped with a
        // single closed-form latencyMs - slant/c plus a backhaul constant. A
        // p99 over N copies of one number is that number, so the URLLC
        // percentile SLA could not be breached by a tail, only by the mean, and
        // the KPI carried no queueing, scheduling or HARQ delay at all.
        //
        // GetSliceDelayHistogram() returns the pooled measured OWD for the
        // slice's 5QI in 1 ms bins - it exists for exactly this and was not
        // being called. The bins are replayed proportionally to this UE's
        // delivered count so the per-UE weighting is preserved.
        //
        // The GEO leg stays modelled, and is labelled: the GEO "satellite" here
        // is a static ECEF Vector, not a second gNB, so no packet ever flew that
        // path and there is nothing measured to replay. What is added is the
        // EXTRA propagation a GEO hop would cost over the LEO one - measured
        // radio plus modelled geometry, rather than geometry alone.
        const double geoExtraMs = servedByGeo ? (geoLatMs - leoLatMs) : 0.0;

        const uint64_t deliveredPkts = rs.GetUeRxPackets(ue);
        const auto hist = rs.GetSliceDelayHistogram(prof.snssai.sst == SliceSst::Urllc ? 82
                                                    : (prof.snssai.sst == SliceSst::Embb ? 2 : 9));
        uint64_t histTotal = 0;
        for (const auto& [bin, count] : hist)
        {
            histTotal += count;
        }
        if (histTotal > 0)
        {
            // Bin b holds delays in [b, b+1) ms; replay at the bin midpoint, the
            // same convention GetSliceMeasuredStats uses for its percentiles.
            uint32_t modalBin = hist.front().first;
            uint64_t modalCount = 0;
            for (const auto& [bin, count] : hist)
            {
                if (count > modalCount)
                {
                    modalBin = bin;
                    modalCount = count;
                }
            }
            uint64_t emitted = 0;
            for (const auto& [bin, count] : hist)
            {
                // Proportional share of this UE's delivered packets.
                uint64_t share = static_cast<uint64_t>(
                    (static_cast<double>(count) / static_cast<double>(histTotal)) *
                    static_cast<double>(deliveredPkts));
                for (uint64_t p = 0; p < share; ++p)
                {
                    stack.monitor->RecordPacket(s, static_cast<double>(bin) + 0.5 + geoExtraMs,
                                                true);
                    ++emitted;
                }
            }
            // Rounding remainder goes to the modal bin so the delivered count
            // is preserved exactly. (It used to go to hist.front(), the LOWEST
            // bin, which biased the replayed distribution toward zero delay.)
            for (uint64_t p = emitted; p < deliveredPkts; ++p)
            {
                stack.monitor->RecordPacket(s, static_cast<double>(modalBin) + 0.5 + geoExtraMs,
                                            true);
            }
        }
        else
        {
            // No measured delay samples for this 5QI. The deliveries still
            // count toward reliability, but they carry no latency sample (the
            // monitor keeps only finite latencies), so the slice's p99 is
            // withheld and written empty instead of a closed-form number.
            g_usedClosedFormLatency = true;
            for (uint64_t p = 0; p < deliveredPkts; ++p)
            {
                stack.monitor->RecordPacket(s, std::nan(""), true);
            }
        }

        // GAP L3 FIX: MEASURED sequence-gap losses, so reliabilityBreach comes
        // from real dropped packets — not delivered*TBLER/(1-TBLER) synthesized
        // from a single last-TB sample.
        const uint64_t lostPkts = rs.GetUeLostPackets(ue);
        for (uint64_t p = 0; p < lostPkts; ++p)
        {
            // Lost packets carry no delay sample (the monitor's loss rate is
            // what they feed).
            stack.monitor->RecordPacket(s, std::nan(""), false);
        }
    }

    // One BreachEvent per registered slice, evaluated over the measured window.
    auto breaches = stack.monitor->EvaluateAll();
    for (const auto& br : breaches)
    {
        if (br.latencyBreach)
            totalLatencyBreach += 1;
        if (br.reliabilityBreach)
            totalReliabilityBreach += 1;
        if (br.snssai.sst == SliceSst::Urllc && br.windowSamples > 0 &&
            br.observedLatencyP99Ms > maxUrllcP99)
            maxUrllcP99 = br.observedLatencyP99Ms;
        // A withheld verdict (too few samples) and a p99 over no delay sample
        // are written as empty fields, not as 0 / "no breach".
        out << std::fixed << std::setprecision(3) << simTimeSec << ","
            << SstName(br.snssai.sst) << ",,,,,";
        if (br.windowSamples > 0)
        {
            out << br.observedLatencyP99Ms;
        }
        out << "," << (br.latencyVerdictWithheld ? "" : (br.latencyBreach ? "1" : "0")) << ","
            << (br.reliabilityVerdictWithheld ? "" : (br.reliabilityBreach ? "1" : "0")) << "\n";
    }
    out.close();

    std::cout << "ntn-three-slice-leo-geo complete (orchestrator on MEASURED radio).\n"
              << "  policy             : "
              << (useRlShares ? "StepWithShares (RL hook)" : "Step (proportional-fair)") << "\n"
              << "  measured LEO SINR  : " << rs.GetMeanDlSinrDb() << " dB\n"
              << "  measured LEO TBLER : " << rs.GetMeanDlTbler() << "\n"
              << "  urllcViaGeo=" << (routeUrllcViaGeo ? "true" : "false")
              << "  max URLLC p99 latency: " << maxUrllcP99 << (routeUrllcViaGeo
                      ? " ms (MEASURED OWD distribution + modelled transparent-GEO service+feeder "
                        "delta, TR 38.821 Sec. 4.2; the "
                        "GEO 'satellite' is a static ECEF point, not a second gNB, so no packet "
                        "flew that path)\n"
                      : " ms (MEASURED one-way-delay distribution)\n")
              << "  orchestrator PRB budget: " << totalPrb << " PRB (shadow allocator, "
                 "logged only; TS 38.101-1 Table 5.3.2-1)\n"
              << "  latency breaches=" << totalLatencyBreach
              << "  reliability breaches=" << totalReliabilityBreach << "\n"
              << "  csv: " << csvPath << "\n";
    if (g_usedClosedFormLatency)
    {
        std::cout << "  NOTE: at least one slice had no measured OWD samples; its p99 latency "
                     "is withheld (empty in the CSV)\n";
    }
    Simulator::Destroy();
    return 0;
}
