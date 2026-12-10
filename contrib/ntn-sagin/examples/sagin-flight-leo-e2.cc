/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Muhammad Uzair (ns3-ntn-toolkit, Roadmap §4.4.9)
 *
 * sagin-flight-leo-e2 — commercial long-haul flight served by a passing LEO
 * satellite over a REAL mmwave NR NTN cell (NtnRealStackHelper), with OAI-style
 * O-RAN E2-KPM indications emitted from the satellite gNB to a Near-RT RIC. Each
 * reporting period the E2KpmReport is filled with the MEASURED DL SINR / TBLER /
 * throughput off the mmwave PHY trace (not a closed-form FSPL->SINR or Shannon
 * bound); the elevation/Doppler/delay geometry remains real. In-service follows
 * the measured SINR (> 0 dB) above --minElevDeg. With the default 30 s run the
 * satellite starts at zenith and stays above ~65 deg, so any RELEASE logged is a
 * measured-SINR dip, not an elevation descent; the in-service rule has no
 * hysteresis, so a link near 0 dB can toggle (one CSV row per toggle).
 *
 * Run:
 *   ./ns3 run "sagin-flight-leo-e2 --simSeconds=30 --reportMs=500"
 */
#include "ns3/command-line.h"
#include "ns3/ntn-tr38811-mobility-model.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/walker-constellation.h"
#include "ns3/constant-velocity-mobility-model.h"
#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/ntn-real-stack-helper.h"

#include "ns3/aeronautical-scenario.h"
#include "ns3/oran-ntn-e2-interface.h"
#include "ns3/oran-ntn-types.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>

using namespace ns3;

// SAGIN-4: where the RSRP / RSRQ written into each KPM row came from. Recorded
// per report (keyed by its timestamp) where the report is built and read where
// the CSV row is written, so the provenance column cannot drift from the value
// it describes even when an indication is delivered after the next report.
struct RadioProvenance
{
    const char* rsrp{"no-measurement"};
    const char* rsrq{"no-measurement"};
    const char* cqi{"no-measurement"};
};
static std::map<double, RadioProvenance> g_provenance;

NS_LOG_COMPONENT_DEFINE("SaginFlightLeoE2");

namespace
{
constexpr double kC = 299792458.0;
constexpr double kFreqHz = 20.0e9; // Ka-band downlink

double
Distance(const Vector& a, const Vector& b)
{
    const double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double
ElevDeg(const Vector& ue, const Vector& sat)
{
    const Vector d(sat.x - ue.x, sat.y - ue.y, sat.z - ue.z);
    const double horiz = std::sqrt(d.x * d.x + d.y * d.y);
    return std::atan2(d.z, std::max(horiz, 1e-3)) * 180.0 / M_PI;
}

// Wideband CQI from a measured SINR with the 5G-LENA NrAmc ShannonModel rule:
// spectral efficiency SE = log2(1 + SINR / Gamma), Gamma = -ln(5 BER) / 1.5,
// BER = 1e-5 (NrAmc::GetBer for the NR error models), then the highest CQI of
// TS 38.214 Table 5.2.2.1-2 whose efficiency does not exceed SE (CQI 0 = out of
// range). Replaces the former heuristic CQI = SINR / 2 + 7.
uint8_t
CqiFromSinrTs38214(double sinrDb)
{
    static const double kSeTable1[16] = {0.0,    0.1523, 0.2344, 0.3770, 0.6016, 0.8770,
                                         1.1758, 1.4766, 1.9141, 2.4063, 2.7305, 3.3223,
                                         3.9023, 4.5234, 5.1152, 5.5547};
    const double gamma = -std::log(5.0 * 1e-5) / 1.5;
    const double se = std::log2(1.0 + std::pow(10.0, sinrDb / 10.0) / gamma);
    uint8_t cqi = 0;
    while (cqi < 15 && kSeTable1[cqi + 1] <= se)
    {
        ++cqi;
    }
    return cqi;
}

double
DopplerHz(const Vector& uePos, const Vector& satPos, const Vector& satVel, double fHz)
{
    Vector los(satPos.x - uePos.x, satPos.y - uePos.y, satPos.z - uePos.z);
    const double n = std::max(1e-3, Distance(satPos, uePos));
    los.x /= n; los.y /= n; los.z /= n;
    const double vRadial = satVel.x * los.x + satVel.y * los.y + satVel.z * los.z;
    return -(vRadial / kC) * fHz;
}

struct Context
{
    NtnRealStackHelper* rs;
    Ptr<MobilityModel> aircraft;
    Ptr<MobilityModel> sat;
    Ptr<OranNtnE2Node> e2node;
    double minElevDeg;
    bool inService;
    uint32_t handovers;
    std::ofstream* hoLog;
    uint8_t sliceId;
    uint64_t* indicationCount;
    double simTime;
    uint64_t lastRxBytes = 0; //!< for live per-window throughput measurement
};

void
EmitKpm(Context* ctx, Time reportPeriod)
{
    if (Simulator::Now().GetSeconds() >= ctx->simTime)
    {
        return;
    }
    const Vector ue = ctx->aircraft->GetPosition();
    const Vector ueVel = ctx->aircraft->GetVelocity();
    const Vector sat = ctx->sat->GetPosition();
    const Vector satVel = ctx->sat->GetVelocity();
    const double range = Distance(ue, sat);
    const double elev = ElevDeg(ue, sat);

    // MEASURED radio off the real mmwave PHY (UE 0).
    const double measSinr = ctx->rs->GetUeRecentSinrDb(0);
    const double measTbler = ctx->rs->GetUeRecentTbler(0);
    const bool haveMeas = !std::isnan(measSinr);

    // Handover-style event: in-service follows BOTH visibility and a decodable
    // measured link (SINR above the floor while above min elevation).
    const bool nowInService = (elev >= ctx->minElevDeg) && (haveMeas && measSinr > 0.0);
    if (nowInService != ctx->inService)
    {
        ++ctx->handovers;
        if (ctx->hoLog && ctx->hoLog->is_open())
        {
            (*ctx->hoLog) << Simulator::Now().GetSeconds() << ","
                          << (nowInService ? "ACQUIRE" : "RELEASE") << "," << elev << "," << range
                          << "\n";
        }
        ctx->inService = nowInService;
    }

    // E2-KPM report filled with MEASURED radio + real geometry.
    E2KpmReport r{};
    r.timestamp = Simulator::Now().GetSeconds();
    r.gnbId = ctx->e2node->GetNodeId();
    r.isNtn = true;
    r.ueId = 1;
    // Before the first PHY measurement the report says so (radioValid=false, NaN radio fields)
    // instead of carrying a -100 dB sentinel that the RIC would read as a measurement.
    r.radioValid = haveMeas;
    r.sinr_dB = haveMeas ? measSinr : std::nan("");

    // SAGIN-4. RSRP, RSRQ and CQI were derived algebraically from the SINR -
    // `sinr - 95`, an erfc-free RSRQ identity, and `sinr/2 + 7` - and written
    // into an E2SM-KPM report beside a genuinely measured SINR, with nothing
    // distinguishing them. A consumer reading the CSV or the KPM stream saw
    // four measured radio quantities where there was one.
    //
    // `sinr - 95` is the same heuristic OBS-09 removed from the observability
    // demo: it is neither an RSSI nor a TS 38.215 SS-RSRP, just an offset that
    // lands in a plausible range.
    //
    // Prefer the UE's own reported RSRP where the backend produces one. It is
    // the TS 38.331 measResultPCell value mapped by TS 38.133, quantized to
    // 1 dB exactly as a real UE reports it.
    // GetUeRsrpDbmOrDerived returns the UE's own measResultPCell RSRP when a
    // report arrived in the last second, else the TS 38.215 5.1.1 per-RE
    // reconstruction from the measured SINR with the live PHY noise figure
    // (NaN when neither exists; the old 5 dB noise-figure fallback is gone).
    RadioProvenance prov;
    bool rsrpFromReport = false;
    r.rsrp_dBm = ctx->rs->GetUeRsrpDbmOrDerived(0, &rsrpFromReport);
    if (std::isfinite(r.rsrp_dBm))
    {
        prov.rsrp = rsrpFromReport ? "rrc-meas-report" : "derived-per-re";
    }
    // RSRQ: only the UE's reported serving-cell RSRQ (TS 38.215 5.1.3 via the
    // TS 38.331 periodical report). The former value was the algebraic
    // SINR / (1 + SINR), which omits the N_RB / RSSI normalization of RSRQ; a
    // quantity with no measurement behind it is now left empty.
    const Time rsrqAge = ctx->rs->GetUeMeasReportAge(0, ctx->rs->GetUeServingCellId(0));
    r.rsrq_dB = (rsrqAge >= Seconds(0) && rsrqAge <= Seconds(1))
                    ? ctx->rs->GetUeServingRsrqDb(0)
                    : std::nan("");
    if (std::isfinite(r.rsrq_dB))
    {
        prov.rsrq = "rrc-meas-report";
    }
    if (haveMeas)
    {
        r.cqi = CqiFromSinrTs38214(r.sinr_dB);
        prov.cqi = "ts38214-table1-shannon-from-sinr";
    }
    else
    {
        r.cqi = 0; // TS 38.214 CQI 0 = "out of range"; radioValid=false marks it as no information
    }
    g_provenance[r.timestamp] = prov;
    // LIVE measured throughput over the report window: GetRxThroughputMbps()
    // is an end-of-run aggregate (computed in Collect()) and reads 0 during
    // the run — the regeneration sweep caught this column stuck at zero.
    const uint64_t rxNow = ctx->rs->GetUeRxBytes(0);
    const double winS = reportPeriod.GetSeconds();
    r.throughput_Mbps =
        (winS > 0.0) ? (rxNow - ctx->lastRxBytes) * 8.0 / winS / 1e6 : 0.0;
    ctx->lastRxBytes = rxNow;
    r.latency_ms = (range / kC) * 1000.0;
    r.elevation_deg = elev;
    const Vector relVel(satVel.x - ueVel.x, satVel.y - ueVel.y, satVel.z - ueVel.z);
    r.doppler_Hz = DopplerHz(ue, sat, relVel, kFreqHz);
    r.propagationDelay_ms = (range / kC) * 1000.0;
    r.beamId = 1;
    r.sliceId = ctx->sliceId;
    r.sliceThroughput_Mbps = r.throughput_Mbps;
    r.sliceLatency_ms = r.latency_ms;
    r.sliceReliability = nowInService ? (1.0 - measTbler) : 0.0;

    ctx->e2node->SubmitKpmMeasurement(r);
    ++(*ctx->indicationCount);

    Simulator::Schedule(reportPeriod, &EmitKpm, ctx, reportPeriod);
}
} // namespace

int
main(int argc, char* argv[])
{
    double simSeconds = 30.0;
    uint32_t reportMs = 500;
    double minElevDeg = 10.0;
    double cruiseAltM = 11000.0;
    double cruiseSpeed = 250.0;
    double satAltM = 550000.0;
    double satSpeed = 7500.0;
    double satEirpDbm = 80.0; // Ka-band budget
    bool measReports = true;
    uint8_t sliceId = 0;
    std::string outputDir = "sagin-flight-leo-e2-output";
    std::string radio = "nr"; // radio backend: "nr" (5G-LENA FR1) | "mmwave" (FR2)

    CommandLine cmd(__FILE__);
    cmd.AddValue("simSeconds", "Simulation duration (s)", simSeconds);
    cmd.AddValue("reportMs", "E2-KPM reporting period (ms)", reportMs);
    cmd.AddValue("minElevDeg", "Min elevation for in-service (deg)", minElevDeg);
    cmd.AddValue("cruiseAltM", "Aircraft cruise altitude (m)", cruiseAltM);
    cmd.AddValue("cruiseSpeed", "Aircraft cruise speed (m/s)", cruiseSpeed);
    cmd.AddValue("satAltM", "Satellite altitude (m)", satAltM);
    cmd.AddValue("satSpeed", "IGNORED: SGP4 sets the orbital speed from the altitude (m/s)", satSpeed);
    cmd.AddValue("satEirpDbm", "Satellite EIRP / gNB Tx power (dBm)", satEirpDbm);
    cmd.AddValue("radio", "Radio backend: nr (FR1) or mmwave", radio);
    cmd.AddValue("outputDir", "Output directory", outputDir);
    cmd.AddValue("measReports",
                 "nr backend: TS 38.331 periodical RSRP/RSRQ measurement reports (ms480), the "
                 "source of the measured RSRP/RSRQ in the KPM rows",
                 measReports);
    cmd.Parse(argc, argv);

    // Aircraft = UE (great-circle leg); LEO satellite = mmwave gNB with the E2 node.
    NodeContainer ueNodes;
    ueNodes.Create(1);
    Ptr<AeronauticalMobilityModel> aircraft = CreateObject<AeronauticalMobilityModel>();
    aircraft->SetFlightPlan(Vector{0, 0, cruiseAltM},
                            Vector{simSeconds * cruiseSpeed, 0, cruiseAltM}, cruiseAltM,
                            cruiseSpeed);
    ueNodes.Get(0)->AggregateObject(aircraft);

    NodeContainer satNodes;
    satNodes.Create(1);
    // Real SGP4 orbit projected into the scenario's local ENU frame: the
    // satellite passes overhead near t=0 and recedes with genuine orbital
    // dynamics (no straight-line placeholder).
    ns3::ntncon::WalkerConfig wcfgSat;
    wcfgSat.num_planes = 1;
    wcfgSat.total_sats = 80;
    wcfgSat.altitude_km = satAltM / 1000.0;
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
    rs.SetRunTag("sagin-flight-leo-e2");
    rs.SetCarrierFrequencyHz(kFreqHz);
    // NT-02: declared as CONDUCTED power at the array input. This carrier has
    // no TR 38.821 Set-1 reference in the toolkit, so the EIRP health gate
    // reports "not asserted" rather than certifying an uncalibrated budget.
    rs.SetSatConductedPowerDbm(satEirpDbm); // 80 dBm Ka-band budget — healthy for the nr LEO link too
    rs.SetRadioBackend(radio == "mmwave" ? NtnRealStackHelper::RadioBackend::Mmwave
                                         : NtnRealStackHelper::RadioBackend::Nr);
    if (radio != "mmwave")
    {
        rs.SetNumerology(3); // 120 kHz SCS: 20 GHz is Ka-band NTN (TS 38.101-5 FR2-NTN, 60/120 kHz)
    }
    if (radio != "mmwave" && measReports)
    {
        // The mmwave backend runs ideal RRC and never reports; on nr this gives
        // the KPM rows a UE-reported RSRP and RSRQ instead of a reconstruction.
        rs.SetPeriodicMeasurementReports(true, MilliSeconds(480));
    }
    rs.Build(satNodes, ueNodes);
    rs.InstallTraffic(NtnRealStackHelper::TrafficProfile::EmbbStreaming,
                      Seconds(1.0), Seconds(simSeconds - 0.5));
    rs.EnableAiFlowMonitor("sagin-flight-leo-e2"); // WS2 KPM series (TS 28.552 names)

    // E2 node on the satellite gNB + one periodic KPM subscription.
    Ptr<OranNtnE2Node> e2 = CreateObject<OranNtnE2Node>();
    e2->SetNodeId(42);
    e2->SetIsNtn(true);
    e2->SetFeederLinkDelay(MilliSeconds(2));
    e2->RegisterRanFunction(2, "E2SM-KPM v03.00");
    E2Subscription sub{};
    sub.subscriptionId = 1001;
    sub.ricRequestorId = 1;
    sub.ranFunctionId = 2;
    sub.reportingPeriod = MilliSeconds(reportMs);
    sub.maxBufferAge = Seconds(10);
    e2->HandleSubscriptionRequest(sub);

    std::filesystem::create_directories(outputDir);
    std::ofstream kpmOut(outputDir + "/sagin-flight-leo-kpm.csv");
    kpmOut << "t_s,gnbId,ueId,rsrp_dBm,rsrp_provenance,rsrq_dB,rsrq_provenance,cqi_provenance,"
              "meas_sinr_dB,cqi,elev_deg,doppler_Hz,prop_delay_ms,"
              "meas_throughput_Mbps,sliceId\n";
    uint64_t indicationsDelivered = 0;
    e2->SetIndicationCallback([&kpmOut, &indicationsDelivered](E2Indication ind) {
        const E2KpmReport& r = ind.kpmReport;
        // Before the first PHY measurement the report has radioValid=false;
        // the CSV writes empty radio fields instead of a placeholder number.
        const bool meas = r.radioValid;
        kpmOut << r.timestamp << "," << r.gnbId << "," << r.ueId << ",";
        // RSRP is written whenever it exists: a UE report carries an RSRP even
        // before the first PHY SINR sample (radioValid covers the SINR).
        if (std::isfinite(r.rsrp_dBm))
        {
            kpmOut << r.rsrp_dBm;
        }
        const auto pit = g_provenance.find(r.timestamp);
        const RadioProvenance prov = (pit != g_provenance.end()) ? pit->second : RadioProvenance{};
        kpmOut << "," << prov.rsrp << ",";
        if (std::isfinite(r.rsrq_dB))
        {
            kpmOut << r.rsrq_dB;
        }
        kpmOut << "," << prov.rsrq << "," << (meas ? prov.cqi : "no-measurement") << ",";
        if (meas)
        {
            kpmOut << r.sinr_dB << "," << static_cast<unsigned>(r.cqi);
        }
        else
        {
            kpmOut << ",";
        }
        kpmOut << "," << r.elevation_deg << ","
               << r.doppler_Hz << "," << r.propagationDelay_ms << "," << r.throughput_Mbps << ","
               << static_cast<unsigned>(r.sliceId) << "\n";
        ++indicationsDelivered;
    });

    std::ofstream hoOut(outputDir + "/sagin-flight-leo-handover.csv");
    hoOut << "t_s,event,elev_deg,range_m\n";

    Context ctx{&rs,    aircraft, sat,     e2,      minElevDeg,
                false,  0,        &hoOut,  sliceId, &indicationsDelivered, simSeconds};

    Simulator::Schedule(MilliSeconds(reportMs), &EmitKpm, &ctx, MilliSeconds(reportMs));
    Simulator::Stop(Seconds(simSeconds));
    Simulator::Run();
    rs.Collect();
    rs.WriteHealthReport();
    kpmOut.close();
    hoOut.close();

    std::printf("# sagin-flight-leo-e2 (E2-KPM on a real mmwave NR cell)\n"
                "#   sim=%.0f s  reportPeriod=%u ms  measured SINR=%.2f dB  throughput=%.3f Mbps\n"
                "#   KPM indications delivered: %llu  handover-style events: %u\n",
                simSeconds, reportMs, rs.GetMeanDlSinrDb(), rs.GetRxThroughputMbps(),
                (unsigned long long)indicationsDelivered, ctx.handovers);
    Simulator::Destroy();
    return 0;
}
