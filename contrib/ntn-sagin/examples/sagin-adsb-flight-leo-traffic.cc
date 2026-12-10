/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Muhammad Uzair (ns3-ntn-toolkit)
 *
 * sagin-adsb-flight-leo-traffic — an in-flight-connectivity terminal aboard a
 * commercial aircraft whose motion is replayed from an ADS-B trace
 * (OpenSkyMobilityModel) is served by a passing LEO satellite over a REAL mmwave
 * NR NTN cell (NtnRealStackHelper: SpectrumPhy + MAC + HARQ + RLC/PDCP + RRC +
 * EPC). The aircraft cruises along the ADS-B trace while the satellite crosses
 * overhead; the DL SINR/TBLER/throughput are MEASURED off the mmwave PHY trace
 * as the geometry evolves — no closed-form FSPL->SINR, no sigmoid error model.
 *
 * Covers the OpenSkyMobilityModel / OpenSkyAdsbTrace classes with a real
 * measured data plane. Quick test:  --simSeconds=30 --numUes=1
 */
#include "ns3/constant-velocity-mobility-model.h"
#include "ns3/ntn-tr38811-mobility-model.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/walker-constellation.h"
#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/ntn-real-stack-helper.h"

#include "ns3/opensky-adsb-trace.h"
#include "ns3/opensky-mobility-model.h"

#include <cmath>
#include <cstdio>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("SaginAdsbFlightLeoTraffic");

namespace
{
NtnRealStackHelper* g_rs = nullptr;
Ptr<MobilityModel> g_ac;
double g_simTime = 30.0;

void
LinkProbe()
{
    if (Simulator::Now().GetSeconds() >= g_simTime)
    {
        return;
    }
    const Vector u = g_ac->GetPosition();
    const double sinr = g_rs->GetUeRecentSinrDb(0);
    // No PHY sample yet prints "n/a", not a 0 dB reading.
    char sinrTxt[24] = "n/a";
    if (!std::isnan(sinr))
    {
        std::snprintf(sinrTxt, sizeof(sinrTxt), "%7.2f dB", sinr);
    }
    std::printf("  %6.1f  ac=(%9.0f,%6.0f)  measSINR=%s\n",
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
    double freqGHz = 12.0;
    double satEirpDbm = 70.0; // Ku-band budget so the measured SINR lands realistically
    double cruiseAltM = 11000.0;
    double cruiseSpeedMps = 250.0;
    std::string outputDir = "sagin-adsb-flight-leo-output";
    std::string radio = "nr"; // radio backend: "nr" (5G-LENA FR1) | "mmwave" (FR2)

    CommandLine cmd(__FILE__);
    cmd.AddValue("simSeconds", "Simulation duration (s)", simSeconds);
    cmd.AddValue("leoAltKm", "LEO altitude (km)", leoAltKm);
    cmd.AddValue("satSpeed", "IGNORED: SGP4 sets the orbital speed from the altitude (m/s)", satSpeed);
    cmd.AddValue("freqGHz", "Carrier frequency (GHz)", freqGHz);
    cmd.AddValue("satEirpDbm", "Satellite EIRP / gNB Tx power (dBm)", satEirpDbm);
    cmd.AddValue("cruiseAltM", "Aircraft cruise altitude (m)", cruiseAltM);
    cmd.AddValue("cruiseSpeedMps", "Aircraft cruise speed (m/s)", cruiseSpeedMps);
    cmd.AddValue("outputDir", "Output directory", outputDir);
    cmd.AddValue("radio", "Radio backend: nr (FR1) or mmwave", radio);
    cmd.Parse(argc, argv);
    g_simTime = simSeconds;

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

    // Build an ADS-B trace inline: a constant-heading (090, rhumb-line) cruise
    // leg; over a 30 s run it departs from the great circle by centimeters.
    sagin::OpenSkyAdsbTrace trace;
    trace.icao24 = "abcdef";
    // ONE local ENU frame for both endpoints. The trace was anchored at
    // (50 N, 8 E) in its own frame while the satellite was projected about its
    // own sub-satellite point, so two unrelated origins were mixed and the
    // aircraft only appeared under the pass. The leg is now flown under the
    // satellite's t=0 sub-point, in one frame.
    const double refLat = satSubLat, refLon = satSubLon;
    for (double t = 0.0; t <= simSeconds + 20.0; t += 10.0)
    {
        sagin::OpenSkySample smp;
        smp.time_s = t;
        const double mEast = cruiseSpeedMps * t;
        smp.lat_deg = refLat;
        smp.lon_deg = refLon + mEast / (111320.0 * std::cos(refLat * M_PI / 180.0));
        smp.alt_m = cruiseAltM;
        smp.velocity_mps = cruiseSpeedMps;
        smp.heading_deg = 90.0;
        trace.samples.push_back(smp);
    }

    // Aircraft terminal = UE (real ADS-B mobility); LEO satellite = mmwave gNB.
    NodeContainer ueNodes;
    ueNodes.Create(1);
    Ptr<sagin::OpenSkyMobilityModel> ac = CreateObject<sagin::OpenSkyMobilityModel>();
    ac->SetReference(refLat, refLon, 0.0);
    ac->SetTrace(trace);
    ueNodes.Get(0)->AggregateObject(ac);
    g_ac = ac;


    NtnRealStackHelper rs;
    rs.SetSimTime(Seconds(simSeconds));
    rs.SetOutputDir(outputDir);
    rs.SetRunTag("sagin-adsb-flight-leo-traffic");
    rs.SetCarrierFrequencyHz(freqGHz * 1e9);
    // NT-02: declared as CONDUCTED power at the array input. This carrier has
    // no TR 38.821 Set-1 reference in the toolkit, so the EIRP health gate
    // reports "not asserted" rather than certifying an uncalibrated budget.
    rs.SetSatConductedPowerDbm(satEirpDbm); // 70 dBm Ku-band budget — healthy for the nr LEO link too
    rs.SetRadioBackend(radio == "mmwave" ? NtnRealStackHelper::RadioBackend::Mmwave
                                         : NtnRealStackHelper::RadioBackend::Nr);
    if (radio != "mmwave")
    {
        rs.SetNumerology(1); // FR1 30 kHz SCS
    }
    rs.Build(satNodes, ueNodes);
    rs.InstallTraffic(NtnRealStackHelper::TrafficProfile::EmbbStreaming,
                      Seconds(1.0), Seconds(simSeconds - 0.5));
    rs.EnableAiFlowMonitor("sagin-adsb-flight-leo-traffic"); // WS2 KPM series (TS 28.552 names)
    g_rs = &rs;

    std::printf("# sagin-adsb-flight-leo-traffic (ADS-B aircraft terminal on a real mmwave NR cell)\n"
                "#   sim=%.0fs leoAlt=%.0fkm freq=%.0fGHz EIRP=%.1fdBm cruise=%.0fm/%.0fm/s\n",
                simSeconds, leoAltKm, freqGHz, satEirpDbm, cruiseAltM, cruiseSpeedMps);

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
