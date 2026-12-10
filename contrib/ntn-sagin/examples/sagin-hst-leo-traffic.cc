/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Muhammad Uzair (ns3-ntn-toolkit)
 *
 * sagin-hst-leo-traffic — a high-speed-train terminal (HstMobilityModel, a
 * 3GPP-style HST track (TS 38.101-4 Annex B geometry)) is served by a passing LEO satellite over a REAL
 * mmwave NR NTN cell (NtnRealStackHelper: SpectrumPhy + MAC + HARQ + RLC/PDCP +
 * RRC + EPC). The DL SINR/TBLER/throughput are MEASURED off the mmwave PHY trace
 * as the train races along the track and the satellite crosses overhead — no
 * closed-form FSPL->SINR, no sigmoid error model.
 *
 * Covers the HstMobilityModel / HstTraceGenerator classes with a real measured
 * data plane. Quick test:  --simSeconds=30 --trainSpeedKmh=500
 */
#include "ns3/constant-velocity-mobility-model.h"
#include "ns3/ntn-tr38811-mobility-model.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/walker-constellation.h"
#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/ntn-real-stack-helper.h"

#include "ns3/hst-mobility-model.h"
#include "ns3/hst-trace.h"

#include <cmath>
#include <cstdio>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("SaginHstLeoTraffic");

namespace
{
NtnRealStackHelper* g_rs = nullptr;
Ptr<MobilityModel> g_train;
double g_simTime = 30.0;

void
LinkProbe()
{
    if (Simulator::Now().GetSeconds() >= g_simTime)
    {
        return;
    }
    const Vector u = g_train->GetPosition();
    const double sinr = g_rs->GetUeRecentSinrDb(0);
    // No PHY sample yet prints "n/a", not a 0 dB reading.
    char sinrTxt[24] = "n/a";
    if (!std::isnan(sinr))
    {
        std::snprintf(sinrTxt, sizeof(sinrTxt), "%7.2f dB", sinr);
    }
    std::printf("  %6.1f  train=(%9.0f,%6.0f)  measSINR=%s\n",
                Simulator::Now().GetSeconds(), u.x, u.z, sinrTxt);
    Simulator::Schedule(Seconds(2.0), &LinkProbe);
}
} // namespace

int
main(int argc, char* argv[])
{
    double simSeconds = 30.0;
    double leoAltKm = 550.0;
    double satSpeed = 7500.0;
    double freqGHz = 2.185; // TS 38.101-5 n256 DOWNLINK block (2170-2200 MHz).
    double satEirpDbm = -1.0; // sentinel: backend-appropriate default chosen below
    double trainSpeedKmh = 500.0;
    std::string outputDir = "sagin-hst-leo-output";
    std::string radio = "nr"; // radio backend: "nr" (5G-LENA FR1) | "mmwave" (FR2)

    CommandLine cmd(__FILE__);
    cmd.AddValue("simSeconds", "Simulation duration (s)", simSeconds);
    cmd.AddValue("leoAltKm", "LEO altitude (km)", leoAltKm);
    cmd.AddValue("satSpeed", "IGNORED: SGP4 sets the orbital speed from the altitude (m/s)", satSpeed);
    cmd.AddValue("freqGHz", "Carrier frequency (GHz)", freqGHz);
    cmd.AddValue("satEirpDbm", "Satellite conducted Tx power (dBm); -1 = TR 38.821 Set-1 EIRP density",
                 satEirpDbm);
    cmd.AddValue("radio", "Radio backend: nr (FR1) or mmwave", radio);
    cmd.AddValue("trainSpeedKmh", "Train speed (km/h)", trainSpeedKmh);
    cmd.AddValue("outputDir", "Output directory", outputDir);
    cmd.Parse(argc, argv);

    // satEirpDbm < 0 keeps the TR 38.821 Set-1 EIRP density below. It used to be
    // overwritten here with 70/55 dBm that no call consumed (the density call
    // always won) while the banner printed it as the satellite power, and an
    // explicit --satEirpDbm was silently ignored. A value >= 0 now takes effect
    // as conducted power, exactly as in the sibling SAGIN LEO examples.
    g_simTime = simSeconds;

    // Generate a 3GPP-style HST track (TS 38.101-4 Annex B geometry) at the requested speed.
    sagin::HstTrace trace =
        sagin::HstTraceGenerator::Generate(trainSpeedKmh, 150.0, simSeconds + 60.0, 200);

    // Train terminal = UE (real HST mobility); LEO satellite = mmwave gNB.
    NodeContainer ueNodes;
    ueNodes.Create(1);
    Ptr<sagin::HstMobilityModel> train = CreateObject<sagin::HstMobilityModel>();
    train->SetCarrierFrequencyHz(freqGHz * 1e9);
    train->SetTrace(trace);
    ueNodes.Get(0)->AggregateObject(train);
    g_train = train;

    NodeContainer satNodes;
    satNodes.Create(1);
    // Real SGP4 orbit projected into the scenario's local ENU frame: the
    // satellite passes overhead near t=0 and recedes with genuine orbital
    // dynamics (no straight-line placeholder).
    ns3::ntncon::WalkerConfig wcfgSat;
    wcfgSat.num_planes = 1;
    wcfgSat.total_sats = 80;
    wcfgSat.altitude_km = leoAltKm;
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
    satNodes.Get(0)->AggregateObject(sat);

    NtnRealStackHelper rs;
    rs.SetSimTime(Seconds(simSeconds));
    rs.SetOutputDir(outputDir);
    rs.SetRunTag("sagin-hst-leo-traffic");
    rs.SetCarrierFrequencyHz(freqGHz * 1e9);
    // NT-02: TR 38.821 Table 6.1.1.1-1 Set-1 downlink EIRP density for the
    // S-band LEO reference payload. Declared as a DENSITY so the helper
    // back-computes conducted power against the array gain instead of the
    // antenna being counted twice.
    if (satEirpDbm >= 0.0)
    {
        rs.SetSatConductedPowerDbm(satEirpDbm);
    }
    else
    {
        rs.SetSatEirpDensityDbwMhz(
            NtnRealStackHelper::kTr38821Set1SBandEirpDensityDbwMhz);
    }
    rs.SetRadioBackend(radio == "mmwave" ? NtnRealStackHelper::RadioBackend::Mmwave
                                         : NtnRealStackHelper::RadioBackend::Nr);
    if (radio != "mmwave")
    {
        rs.SetNumerology(1); // FR1 30 kHz SCS
    }
    rs.Build(satNodes, ueNodes);
    rs.InstallTraffic(NtnRealStackHelper::TrafficProfile::EmbbStreaming,
                      Seconds(1.0), Seconds(simSeconds - 0.5));
    rs.EnableAiFlowMonitor("sagin-hst-leo-traffic"); // WS2 KPM series (TS 28.552 names)
    g_rs = &rs;

    std::printf("# sagin-hst-leo-traffic (HST terminal on a real mmwave NR cell)\n"
                "#   sim=%.0fs leoAlt=%.0fkm freq=%.1fGHz satPower=%s trainSpeed=%.0fkm/h\n",
                simSeconds, leoAltKm, freqGHz,
                satEirpDbm >= 0.0
                    ? (std::to_string(satEirpDbm) + " dBm conducted").c_str()
                    : "TR 38.821 Set-1 34 dBW/MHz EIRP density",
                trainSpeedKmh);

    Simulator::Schedule(Seconds(2.0), &LinkProbe);
    Simulator::Stop(Seconds(simSeconds));
    Simulator::Run();
    rs.Collect();
    rs.WriteHealthReport();

    std::printf("# === summary ===  measured SINR=%.2f dB  measured TBLER=%.4f  "
                "measured throughput=%.3f Mbps\n",
                rs.GetMeanDlSinrDb(), rs.GetMeanDlTbler(), rs.GetRxThroughputMbps());
    Simulator::Destroy();
    return 0;
}
