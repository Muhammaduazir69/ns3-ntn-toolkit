/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Muhammad Uzair (ns3-ntn-toolkit, Roadmap §4.2.12)
 *
 * mmimo-vs-codebook-leo — compares a SISO baseline against an 8x8 cross-pol
 * mMIMO planar array at the satellite end as a LEO pass sweeps across the
 * UE. Both runs share the same geometry trace and the same Sionna RT server
 * — the only differences are the `tx_array` descriptor sent on each query
 * and the ground side's matching rx_array configuration. The example also
 * applies the full atmospheric cascade (P.676 gaseous + P.618/P.838 rain)
 * so the printed Rx values are comparable to a published TR 38.821 link
 * budget rather than free-space.
 *
 * Run:
 *   # terminal 1 (required unless --allowFallback=1: RequireLiveTransport aborts without it)
 *   python3 contrib/ntn-sionna/bridge/sionna-server.py --port 8765
 *   # terminal 2
 *   ./ns3 run "mmimo-vs-codebook-leo --rainMmH=25 --rows=8 --cols=8"
 *
 * What delta_db is: the server returns minus 10 log10 of the sum of |a|^2 over
 * all antenna element pairs. On this line-of-sight query (one path) that is the
 * ideal matched beamforming gain 10 log10(Ntx Nrx) of the full array, with both
 * polarizations added for a "VH" array. No codebook and no precoder is
 * evaluated, despite the file name, and the value is an upper bound for any
 * real beamformer.
 *
 * Output: per-sample table of (t, elevation, PL_siso, PL_mmimo, delta_db,
 * rain_db, gas_db) followed by aggregate min/max/mean of each column.
 */
#include "ns3/ntn-dataset-writer.h"
#include "ns3/command-line.h"
#include "ns3/ntn-tr38811-mobility-model.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/walker-constellation.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/constant-velocity-mobility-model.h"
#include "ns3/core-module.h"
#include "ns3/node-container.h"

#include <iostream>
#include "ns3/simulator.h"

#include "ns3/ns3-sionna-channel.h"
#include "ns3/ntn-atmospheric-loss-chain.h"
#include "ns3/ntn-sionna-cascade-channel.h"
#include "ns3/sionna-caching-transport.h"
#include "ns3/sionna-udp-transport.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <numeric>
#include <string>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("MmimoVsCodebookLeo");

namespace
{

struct Sample
{
    double t_s;
    double elev_deg;
    double pl_siso;
    double pl_mmimo;
    double rain_db;
    double gas_db;
};

void
TakeSample(double t,
            Ptr<NtnSionnaCascadeChannel> chSiso,
            Ptr<NtnSionnaCascadeChannel> chMmimo,
            Ptr<MobilityModel> sat,
            Ptr<MobilityModel> ue,
            std::vector<Sample>* out)
{
    const double txDbm = 30.0;
    const double rxSiso = chSiso->CalcRxPower(txDbm, sat, ue);
    const double rxMmimo = chMmimo->CalcRxPower(txDbm, sat, ue);
    auto comps = chMmimo->GetLastComponents();
    out->push_back({t,
                     comps.elevationDeg,
                     txDbm - rxSiso,
                     txDbm - rxMmimo,
                     comps.rainDb,
                     comps.gaseousDb});
}

void
PrintAggregate(const char* label, const std::vector<double>& v)
{
    if (v.empty())
    {
        return;
    }
    const double minv = *std::min_element(v.begin(), v.end());
    const double maxv = *std::max_element(v.begin(), v.end());
    const double mean = std::accumulate(v.begin(), v.end(), 0.0) / v.size();
    std::printf("  %-12s  min=%8.3f  max=%8.3f  mean=%8.3f  (n=%zu)\n",
                label, minv, maxv, mean, v.size());
}

} // namespace

int
main(int argc, char* argv[])
{
    std::printf("[analytic-tool] SISO-vs-MIMO LINK-BUDGET PROBE — intrinsically a full-PL\n"
                "Sionna delta. The array gain is EMBEDDED in the RT path_loss_db (the only\n"
                "difference between the two queries is the tx_array/rx_array descriptor), so\n"
                "it cannot be carried onto the real Friis plane without re-introducing a\n"
                "double-counted ~169 dB FSPL. It therefore stays an analytic comparison and\n"
                "does NOT simulate a packet data plane. For the MEASURED-radio MIMO example\n"
                "(SISO vs NxN array gain on ONE real mmwave NR cell), see\n"
                "ntn-sionna-mimo-traffic.cc.\n\n");
    std::string host = "127.0.0.1";
    uint16_t port = 8765;
    double freqHz = 12.0e9;     // Ku band
    double altKm = 550.0;        // Starlink altitude
    double rainMmH = 0.0;
    uint32_t steps = 30;
    uint32_t rows = 8;
    uint32_t cols = 8;
    uint32_t timeoutMs = 200;
    bool allowFallback = false;

    CommandLine cmd(__FILE__);
    cmd.AddValue("host", "Sionna server host", host);
    cmd.AddValue("port", "Sionna server UDP port", port);
    cmd.AddValue("freqHz", "Carrier frequency (Hz)", freqHz);
    cmd.AddValue("altKm", "Satellite altitude (km)", altKm);
    cmd.AddValue("rainMmH", "Rain rate (mm/h, 0 disables)", rainMmH);
    cmd.AddValue("steps", "Geometry steps in pass", steps);
    cmd.AddValue("rows", "PlanarArray rows", rows);
    cmd.AddValue("cols", "PlanarArray cols", cols);
    cmd.AddValue("timeoutMs", "Per-query timeout (ms)", timeoutMs);
    cmd.AddValue("allowFallback", "1 = run free space (labeled) when no Sionna server answers; default 0 aborts (RequireLiveTransport)", allowFallback);
    cmd.Parse(argc, argv);
    // P0-4 (Wave 2 M3): no silent free-space fallback for a ray-traced
    // headline. RequireLiveTransport is ON unless --allowFallback=1; without
    // a Sionna RT server the first query aborts the run (non-zero exit).
    if (!allowFallback)
    {
        std::printf("# RequireLiveTransport=1: the run aborts if the Sionna RT server at "
                    "the configured host:port does not answer (start "
                    "bridge/sionna-server.py or test/sionna-stub-server.py); "
                    "--allowFallback=1 runs closed-form free space, labeled as such\n");
    }

    // --- Build SISO channel (cascade + base, no MIMO) ---
    Ptr<NtnSionnaChannel> baseSiso = CreateObject<NtnSionnaChannel>();
    baseSiso->SetServer(host, port);
    baseSiso->SetFrequencyHz(freqHz);
    baseSiso->SetTimeoutMs(timeoutMs);
    baseSiso->SetRequireLiveTransport(!allowFallback);

    Ptr<NtnAtmosphericLossChain> chainSiso =
        CreateObject<NtnAtmosphericLossChain>();
    chainSiso->SetFrequencyHz(freqHz);
    chainSiso->SetRainRateMmH(rainMmH);

    Ptr<NtnSionnaCascadeChannel> chSiso =
        CreateObject<NtnSionnaCascadeChannel>();
    chSiso->SetSionnaChannel(baseSiso);
    chSiso->SetAtmosphericChain(chainSiso);

    // --- Build mMIMO channel (cascade + base + 8x8 cross-pol PlanarArray) ---
    Ptr<NtnSionnaChannel> baseMmimo = CreateObject<NtnSionnaChannel>();
    baseMmimo->SetServer(host, port);
    baseMmimo->SetFrequencyHz(freqHz);
    baseMmimo->SetTimeoutMs(timeoutMs);
    baseMmimo->SetRequireLiveTransport(!allowFallback);
    MimoArrayConfig txArr;
    txArr.rows = static_cast<uint8_t>(rows);
    txArr.cols = static_cast<uint8_t>(cols);
    txArr.spacing_lambda = 0.5;
    txArr.pattern = "tr38901";
    txArr.polarization = "VH";
    baseMmimo->SetTxArray(txArr);
    MimoArrayConfig rxArr;
    rxArr.rows = 2;
    rxArr.cols = 2;
    rxArr.spacing_lambda = 0.5;
    rxArr.pattern = "iso";
    rxArr.polarization = "VH";
    baseMmimo->SetRxArray(rxArr);

    Ptr<NtnAtmosphericLossChain> chainMmimo =
        CreateObject<NtnAtmosphericLossChain>();
    chainMmimo->SetFrequencyHz(freqHz);
    chainMmimo->SetRainRateMmH(rainMmH);

    Ptr<NtnSionnaCascadeChannel> chMmimo =
        CreateObject<NtnSionnaCascadeChannel>();
    chMmimo->SetSionnaChannel(baseMmimo);
    chMmimo->SetAtmosphericChain(chainMmimo);

    // --- Mobility: UE static at origin, sat sweeps overhead ---
    Ptr<ConstantPositionMobilityModel> ue =
        CreateObject<ConstantPositionMobilityModel>();
    ue->SetPosition(Vector(0, 0, 0));
    // Real SGP4 orbit projected into the local ENU frame (genuine pass).
    ns3::ntncon::WalkerConfig wcfgSat;
    wcfgSat.num_planes = 1;
    wcfgSat.total_sats = 80;
    wcfgSat.altitude_km = altKm;
    wcfgSat.inclination_deg = 53.0;
    wcfgSat.epoch_unix_s = 1735689600.0;
    const auto satElements = ns3::ntncon::WalkerConstellation::BuildDelta(wcfgSat);
    Ptr<ns3::ntncon::Sgp4MobilityModel> satSgp4 =
        CreateObject<ns3::ntncon::Sgp4MobilityModel>();
    satSgp4->SetElementsSgp4(satElements[0]);
    double satSubLat, satSubLon, satSubAlt;
    satSgp4->GetGeodetic(satSubLat, satSubLon, satSubAlt);
    Ptr<NtnEnuProjectionMobilityModel> sat = CreateObject<NtnEnuProjectionMobilityModel>();
    sat->SetSource(satSgp4);
    sat->SetReference(satSubLat, satSubLon, 0.0);

    std::vector<Sample> samples;
    const Time totalSpan = Seconds(30);
    const Time dt = totalSpan / steps;
    for (uint32_t i = 1; i <= steps; ++i)
    {
        const Time when = dt * i;
        Simulator::Schedule(when,
                            &TakeSample,
                            when.GetSeconds(),
                            chSiso,
                            chMmimo,
                            Ptr<MobilityModel>(sat),
                            Ptr<MobilityModel>(ue),
                            &samples);
    }
    // Globe scene (ntn-dataset@1): the channel queries take bare mobility models, so
    // device-less context nodes carry copies of them in the scenario's ENU frame (the LEO's
    // sub-satellite point at t = 0): the UE at the origin and the SGP4 satellite. The copies
    // leave the queried models, and so the path losses, untouched.
    NodeContainer ctxNodes;
    ctxNodes.Create(2);
    Ptr<ConstantPositionMobilityModel> ueCtx = CreateObject<ConstantPositionMobilityModel>();
    ueCtx->SetPosition(ue->GetPosition());
    ctxNodes.Get(0)->AggregateObject(ueCtx);
    Ptr<ns3::ntncon::Sgp4MobilityModel> satCtxSgp4 = CreateObject<ns3::ntncon::Sgp4MobilityModel>();
    satCtxSgp4->SetElementsSgp4(satElements[0]);
    Ptr<NtnEnuProjectionMobilityModel> satCtx = CreateObject<NtnEnuProjectionMobilityModel>();
    satCtx->SetSource(satCtxSgp4);
    satCtx->SetReference(satSubLat, satSubLon, 0.0);
    ctxNodes.Get(1)->AggregateObject(satCtx);
    ns3::ntnobs::StartSceneFromNodeList(".");
    Simulator::Stop(totalSpan + Seconds(1));
    Simulator::Run();
    // ntn-dataset@1: standard manifest + sim_health for this analytic example
    // (plan/MASTER_PLAN_GLOBE_DATASET_E2E_2026-11.md).
    // The per-sample table as a dataset and the pass means as metrics, so the
    // run's results follow its parameters.
    std::ofstream sampleCsv("mmimo-vs-codebook-leo.csv");
    sampleCsv << "i,t_s,elevation_deg,pl_siso_db,pl_mimo_db,delta_db,rain_db,gas_db\n";
    double sumElev = 0.0;
    double sumSiso = 0.0;
    double sumMimo = 0.0;
    double sumRain = 0.0;
    double sumGas = 0.0;
    std::vector<double> deltaRecord;
    // A fallback that could not model the patterned array returns array-less free space: the
    // MIMO column would equal SISO and the delta read a measured 0 dB. Such runs leave both
    // MIMO columns empty (the console names the reason).
    const bool mimoUnmodeled = baseMmimo->GetFallbacksArrayUnmodeled() > 0;
    if (mimoUnmodeled)
    {
        std::printf("# MIMO array not evaluated: %llu fallback evaluations could not represent "
                    "the patterned array in closed form; pl_mimo_db and delta_db are left "
                    "empty. Start the Sionna server for the array result.\n",
                    static_cast<unsigned long long>(baseMmimo->GetFallbacksArrayUnmodeled()));
    }
    for (size_t i = 0; i < samples.size(); ++i)
    {
        const auto& s = samples[i];
        const double d = s.pl_siso - s.pl_mmimo;
        sampleCsv << (i + 1) << "," << s.t_s << "," << s.elev_deg << "," << s.pl_siso << ",";
        if (!mimoUnmodeled)
        {
            sampleCsv << s.pl_mmimo << "," << d;
        }
        else
        {
            sampleCsv << ",";
        }
        sampleCsv << "," << s.rain_db << "," << s.gas_db << "\n";
        sumElev += s.elev_deg;
        sumSiso += s.pl_siso;
        sumMimo += s.pl_mmimo;
        sumRain += s.rain_db;
        sumGas += s.gas_db;
        deltaRecord.push_back(d);
    }
    sampleCsv.close();
    // No sample means nothing was computed: every statistic is an empty cell, not 0.
    const bool have = !samples.empty();
    const double n = have ? static_cast<double>(samples.size()) : 1.0;
    const double nan = std::nan("");
    const double deltaMin =
        have ? *std::min_element(deltaRecord.begin(), deltaRecord.end()) : nan;
    const double deltaMax =
        have ? *std::max_element(deltaRecord.begin(), deltaRecord.end()) : nan;
    const double deltaMean =
        have ? std::accumulate(deltaRecord.begin(), deltaRecord.end(), 0.0) / n : nan;
    using ns3::ntnobs::MeasuredOrEmpty;
    ns3::ntnobs::WriteDatasetRecord(
        ".",
        "mmimo-vs-codebook-leo",
        "analytic",
        argc,
        argv,
        {{"samples", std::to_string(samples.size()), "analytic"},
         {"mean_elevation_deg", MeasuredOrEmpty(sumElev / n, have), "analytic"},
         {"mean_pl_siso_db", MeasuredOrEmpty(sumSiso / n, have), "analytic"},
         {"mean_pl_mimo_db", MeasuredOrEmpty(sumMimo / n, have && !mimoUnmodeled), "analytic"},
         {"mean_delta_db", MeasuredOrEmpty(deltaMean, have && !mimoUnmodeled), "analytic"},
         {"min_delta_db", MeasuredOrEmpty(deltaMin, have && !mimoUnmodeled), "analytic"},
         {"max_delta_db", MeasuredOrEmpty(deltaMax, have && !mimoUnmodeled), "analytic"},
         {"mean_rain_db", MeasuredOrEmpty(sumRain / n, have), "analytic"},
         {"mean_gas_db", MeasuredOrEmpty(sumGas / n, have), "analytic"},
         // Ray-traced only if a query was made and none fell back to free space.
         {"raytrace_live",
          have ? (baseSiso->GetFallbacks() > 0 ? "0" : "1") : "",
          "analytic"}});
    Simulator::Destroy();

    std::printf("# mmimo-vs-codebook-leo: freq=%.3f GHz alt=%.0f km rain=%.1f mm/h "
                "MIMO=%ux%u (VH cross-pol)\n",
                freqHz / 1e9, altKm, rainMmH, rows, cols);
    std::printf("# %-3s %-7s %-8s %-10s %-10s %-8s %-8s %-8s\n",
                "i", "t_s", "elev", "PL_SISO", "PL_MIMO", "delta", "rain", "gas");

    std::vector<double> delta, rain, gas;
    for (size_t i = 0; i < samples.size(); ++i)
    {
        const auto& s = samples[i];
        const double d = s.pl_siso - s.pl_mmimo;
        delta.push_back(d);
        rain.push_back(s.rain_db);
        gas.push_back(s.gas_db);
        std::printf("  %-3zu %-7.2f %-8.2f %-10.3f %-10.3f %-8.3f %-8.3f %-8.3f\n",
                    i + 1, s.t_s, s.elev_deg,
                    s.pl_siso, s.pl_mmimo, d,
                    s.rain_db, s.gas_db);
    }

    std::printf("# aggregate:\n");
    PrintAggregate("delta_dB", delta);
    PrintAggregate("rain_dB", rain);
    PrintAggregate("gas_dB", gas);

    // WF-12: say what produced these numbers. GetFallbacks() existed and no
    // example read it, so on a host without Sionna every run here printed
    // Sionna framing over pure free-space results with nothing to show it.
    std::cout << baseSiso->ProvenanceLine() << std::endl;
    // P0-4: label the headline by what produced it.
    if (baseSiso->GetFallbacks() > 0)
    {
        std::printf("# headline: free space (no ray tracing)\nraytrace_live=0\n");
    }
    else
    {
        std::printf("raytrace_live=1\n");
    }
    return 0;
}
