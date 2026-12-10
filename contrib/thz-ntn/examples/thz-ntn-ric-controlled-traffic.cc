/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
// Copyright (c) 2026 Muhammad Uzair
// SPDX-License-Identifier: GPL-2.0-only
//
// thz-ntn-ric-controlled-traffic — Roadmap §4.3.7 (thz-ntn × oran-ntn closed-
// loop full-stack example) on a REAL mmwave NR NTN cell.
//
//   telemetry: every second the KPM tick reads the MEASURED DL SINR off the
//              mmwave PHY trace (RxPacketTraceUe) and submits it as an E2-KPM
//              report via OranNtnE2Node::SubmitKpmMeasurement(). The reported
//              value is the INTRINSIC link quality — measured SINR minus the
//              compensation the RIC itself applied — so the xApp's decision
//              tracks the channel, not its own actuation (no bang-bang).
//   control:   an xApp callback (SetIndicationCallback) receives every
//              indication; when intrinsic SINR falls below --sinrThreshDb it
//              ENGAGES the ground RIS, whose far-field cascaded ray
//              (ThzNtnRis::ComputeCascadedPathLoss_dB, power-summed with the
//              blocked direct ray) is applied as a LIVE channel reconfiguration
//              (NtnStaticExtraLossModel); when the channel recovers it
//              releases the RIS.
//   data:      the saturating downlink flow rides the same real radio, so
//              the goodput tracks the closed loop — it collapses when an
//              urban-canyon blockage hits mid-run, recovers when the xApp
//              engages the RIS, and stays up when the blockage clears.
//
// Audit fix (2026-06 protocol-fidelity audit): previously the KPM
// SINR was a closed-form FSPL+absorption formula and the data plane a P2P
// RateErrorModel behind a sigmoid SnrToPer() — now both halves of the loop
// ride the measured radio. THz molecular absorption stays in the packet path
// via ThzNtnPropagationLossModel. Mobility is real (SGP4 satellite).
//
// Quick test:  --simSeconds=40 --xapp=1   (re-run with --xapp=0 to see the
//              goodput stay down for the whole blockage window).
#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/ntn-real-stack-helper.h"
#include "ns3/ntn-static-extra-loss-model.h"
#include "ns3/ntn-tr38811-mobility-model.h"
#include "ns3/oran-ntn-e2-interface.h"
#include "ns3/oran-ntn-types.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/thz-ntn-propagation-loss-model.h"
#include "ns3/thz-ntn-ris.h"
#include "ns3/walker-constellation.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("ThzNtnRicControlledTraffic");

namespace
{

NtnRealStackHelper* g_rs = nullptr;
Ptr<NtnStaticExtraLossModel> g_nlos; // blockage minus applied RIS compensation
Ptr<OranNtnE2Node> g_e2;

double g_sinrThreshDb = 15.0;
bool g_xappEnabled = true;
double g_blockageDb = 0.0;   // current canyon blockage (0 = LOS)
// RIS ray level relative to the unblocked direct ray (dB, negative). It used to
// hold ComputeSnrGain_dB(true) = 20 log10(N), the gain over ONE element, and
// that was applied as a gain over the direct link: a 64x64 panel "recovered"
// 72 dB, ignoring the RIS-to-terminal spreading loss entirely.
double g_risCompDb = 0.0;
bool g_risEngaged = false;

// Recovery once engaged: the blocked direct ray and the RIS ray add in power.
double
RisRecoveryDb(double blockageDb)
{
    if (blockageDb <= 0.0)
    {
        return 0.0;
    }
    const double engaged = -10.0 * std::log10(std::pow(10.0, -blockageDb / 10.0) +
                                              std::pow(10.0, g_risCompDb / 10.0));
    return std::max(0.0, blockageDb - engaged);
}
// Street-canyon geometry (geometry blockage model): the UE stands on the street centreline, the
// wall facing the satellite is half a street width away across the street axis.
double g_streetWidthM = 15.0;    // downtown canyon, H/W = 2
double g_buildingHeightM = 30.0;
double g_streetAzDeg = -1.0; // street axis azimuth (deg from north); < 0 = across the ground track
double g_ueHeightM = 1.5;

/// ITU-R P.526-15 eq. (31) single knife-edge diffraction loss J(v) (dB) of the direct ray
/// from a satellite at (elevation, azimuth) over the street wall, at wavelength lambda. The ray
/// along the street axis never meets a wall (0 dB).
double
CanyonDiffractionDb(double elevDeg, double azDeg, double lambdaM)
{
    const double rel = (azDeg - g_streetAzDeg) * M_PI / 180.0;
    const double across = std::abs(std::sin(rel));
    if (across < 1e-6 || elevDeg >= 90.0)
    {
        return 0.0;
    }
    const double d1 = 0.5 * g_streetWidthM / across;                 // horizontal path to wall
    const double rayH = d1 * std::tan(elevDeg * M_PI / 180.0);       // ray height at the wall
    const double h = (g_buildingHeightM - g_ueHeightM) - rayH;       // edge above the ray (+ = obstructed)
    const double dist = d1 / std::cos(elevDeg * M_PI / 180.0);       // slant distance to the edge
    const double v = h * std::sqrt(2.0 / (lambdaM * dist));          // d2 (to the satellite) -> inf
    if (v <= -0.78)
    {
        return 0.0;
    }
    return 6.9 + 20.0 * std::log10(std::sqrt((v - 0.1) * (v - 0.1) + 1.0) + v - 0.1);
}
uint32_t g_risEngagements = 0;
uint32_t g_kpmsSent = 0;
uint32_t g_xappActions = 0;

void
ApplyChannelState()
{
    const double comp = g_risEngaged ? RisRecoveryDb(g_blockageDb) : 0.0;
    g_nlos->SetLossDb(g_blockageDb - comp);
}

// The xApp: invoked on every E2-KPM indication. Engages/releases the RIS as a
// LIVE channel reconfiguration based on the reported intrinsic SINR.
void
RisXapp(E2Indication ind)
{
    ++g_xappActions;
    if (!g_xappEnabled)
    {
        return;
    }
    const double sinrDb = ind.kpmReport.sinr_dB; // intrinsic (see Tick)
    const bool wantEngage = (sinrDb < g_sinrThreshDb);
    if (wantEngage && !g_risEngaged)
    {
        g_risEngaged = true;
        ++g_risEngagements;
        ApplyChannelState();
    }
    else if (!wantEngage && g_risEngaged)
    {
        g_risEngaged = false;
        ApplyChannelState();
    }
}

} // namespace

int
main(int argc, char* argv[])
{
    double simSeconds = 40.0;
    double freqGHz = 100.0;    // sub-THz (3GPP spectrum model upper bound)
    double satEirpDbm = 115.0;
    double blockageDb = 35.0;
    double sinrThreshDb = 15.0;
    bool xappEnabled = true;
    uint32_t risN = 64; // 64x64 RIS panel
    double risDistM = 10.0; // RIS-to-terminal distance, beyond the ~2 D^2/lambda far field
    std::string humidityProfile = "mid_latitude_summer";
    std::string outputDir = "thz-ntn-ric-controlled-output";
    std::string radio = "nr"; // radio backend: nr (FR1) or mmwave

    CommandLine cmd(__FILE__);
    cmd.AddValue("simSeconds", "Simulation duration (s)", simSeconds);
    cmd.AddValue("freqGHz", "THz carrier frequency (GHz), capped at 100", freqGHz);
    cmd.AddValue("satEirpDbm", "Satellite EIRP / gNB Tx power (dBm)", satEirpDbm);
    cmd.AddValue("radio", "Radio backend: nr (FR1) or mmwave", radio);
    std::string blockageModel = "canyon";
    cmd.AddValue("blockageModel",
                 "canyon (ITU-R P.526 knife edge over the street wall from the live SGP4 "
                 "elevation/azimuth, default) | scripted (legacy fixed --blockageDb window at "
                 "30-75 % of the run)",
                 blockageModel);
    cmd.AddValue("blockageDb", "scripted model only: blockage applied mid-run (dB)", blockageDb);
    cmd.AddValue("streetWidthM", "canyon model: street width (m)", g_streetWidthM);
    cmd.AddValue("buildingHeightM", "canyon model: building height (m)", g_buildingHeightM);
    cmd.AddValue("streetAzDeg",
                 "canyon model: street axis azimuth (deg from north); -1 = perpendicular to the "
                 "satellite ground track (the wall faces the receding satellite)",
                 g_streetAzDeg);
    cmd.AddValue("sinrThreshDb",
                 "Intrinsic SINR threshold below which the xApp engages the RIS",
                 sinrThreshDb);
    cmd.AddValue("xapp", "Enable the RIS control xApp (0/1)", xappEnabled);
    cmd.AddValue("risN", "RIS panel side N (NxN elements)", risN);
    cmd.AddValue("risDistM", "RIS-to-terminal distance in m (far field)", risDistM);
    cmd.AddValue("humidityProfile", "Humidity profile label (reporting only)",
                 humidityProfile);
    cmd.AddValue("outputDir", "Output directory", outputDir);
    cmd.Parse(argc, argv);

    if (freqGHz > 100.0)
    {
        std::printf("# NOTE: 3GPP spectrum model caps the carrier at 100 GHz; "
                    "clamping %.0f -> 100 GHz\n",
                    freqGHz);
        freqGHz = 100.0;
    }
    g_sinrThreshDb = sinrThreshDb;
    g_xappEnabled = xappEnabled;

    // --- thz-ntn RIS physics (sets the recovery magnitude) ---
    Ptr<ThzNtnRis> ris = CreateObject<ThzNtnRis>();
    ris->Configure(risN, risN, freqGHz * 1e9, RisDeployment::GROUND);
    ris->ComputeOptimalPhases(45.0, 0.0, 0.0, 0.0);
    {
        // RIS ray vs direct ray: FSPL(d1) - PL_cascaded(d1, d2); d1 cancels.
        Ptr<ConstantPositionMobilityModel> tx = CreateObject<ConstantPositionMobilityModel>();
        Ptr<ConstantPositionMobilityModel> rp = CreateObject<ConstantPositionMobilityModel>();
        Ptr<ConstantPositionMobilityModel> rx = CreateObject<ConstantPositionMobilityModel>();
        const double d1 = 550.0e3;
        tx->SetPosition(Vector(0.0, 0.0, d1));
        rp->SetPosition(Vector(0.0, 0.0, 0.0));
        rx->SetPosition(Vector(risDistM, 0.0, 0.0));
        const double lambda = 299792458.0 / (freqGHz * 1e9);
        g_risCompDb = 20.0 * std::log10(4.0 * M_PI * d1 / lambda) -
                      ris->ComputeCascadedPathLoss_dB(tx, rp, rx);
    }

    // --- nodes + REAL mobility (SGP4 satellite, fixed ground UE) ---
    NodeContainer satNodes;
    satNodes.Create(1);
    NodeContainer ueNodes;
    ueNodes.Create(1);

    ns3::ntncon::WalkerConfig wcfg;
    wcfg.num_planes = 1;
    wcfg.total_sats = 80;
    wcfg.altitude_km = 550.0;
    wcfg.inclination_deg = 53.0;
    wcfg.epoch_unix_s = 1735689600.0;
    const auto elements = ns3::ntncon::WalkerConstellation::BuildDelta(wcfg);
    Ptr<ns3::ntncon::Sgp4MobilityModel> satSgp4 =
        CreateObject<ns3::ntncon::Sgp4MobilityModel>();
    satSgp4->SetElementsSgp4(elements[0]);
    double subLat, subLon, subAlt;
    satSgp4->GetGeodetic(subLat, subLon, subAlt);
    Ptr<NtnEnuProjectionMobilityModel> satEnu = CreateObject<NtnEnuProjectionMobilityModel>();
    satEnu->SetSource(satSgp4);
    satEnu->SetReference(subLat, subLon, 0.0);
    satNodes.Get(0)->AggregateObject(satEnu);

    MobilityHelper mob;
    mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    Ptr<ListPositionAllocator> uePos = CreateObject<ListPositionAllocator>();
    uePos->Add(Vector(0.0, 0.0, 1.5));
    mob.SetPositionAllocator(uePos);
    mob.Install(ueNodes);

    // --- REAL radio + THz physics in the packet path ---
    NtnRealStackHelper rs;
    rs.SetRadioBackend(radio == "mmwave" ? NtnRealStackHelper::RadioBackend::Mmwave
                                         : NtnRealStackHelper::RadioBackend::Nr);
    if (radio != "mmwave")
    {
        rs.SetNumerology(1); // FR1 30 kHz SCS
    }
    rs.SetSimTime(Seconds(simSeconds));
    rs.SetOutputDir(outputDir);
    rs.SetRunTag("thz-ntn-ric-controlled-traffic");
    rs.SetCarrierFrequencyHz(freqGHz * 1e9);
    // NT-02: declared as CONDUCTED power at the array input. This carrier has
    // no TR 38.821 Set-1 reference in the toolkit, so the EIRP health gate
    // reports "not asserted" rather than certifying an uncalibrated budget.
    rs.SetSatConductedPowerDbm(satEirpDbm);
    rs.Build(satNodes, ueNodes);
    g_rs = &rs;

    Ptr<ThzNtnPropagationLossModel> thz = CreateObject<ThzNtnPropagationLossModel>();
    thz->SetFrequency(freqGHz * 1e9);
    rs.AddExtraPropagationLoss(thz);

    g_nlos = CreateObject<NtnStaticExtraLossModel>();
    g_nlos->SetLossDb(0.0);
    rs.AddExtraPropagationLoss(g_nlos);

    rs.InstallTraffic(NtnRealStackHelper::TrafficProfile::EmbbStreaming,
                      Seconds(1.0), Seconds(simSeconds - 0.5));
    rs.EnableAiFlowMonitor("thz-ntn-ric-controlled-traffic");

    // --- oran-ntn E2 node + xApp closed-loop wiring ---
    g_e2 = CreateObject<OranNtnE2Node>();
    g_e2->SetNodeId(10);
    g_e2->SetIsNtn(true);
    // The E2 leg rides the feeder link: its delay is the live satellite-gateway slant
    // (NtnRealStackHelper feeder geometry), refreshed on every KPM tick below. It was a fixed
    // 2 ms. This initial value is the t = 0 slant once the helper has wired the gateway.
    g_e2->SetFeederLinkDelay(rs.ComputeFeederLinkDelay());
    g_e2->RegisterRanFunction(2, "E2SM-KPM v03.00 (THz downlink measured SINR)");
    E2Subscription sub{};
    sub.subscriptionId = 1;
    sub.ranFunctionId = 2;
    sub.reportingPeriod = Seconds(1.0);
    sub.eventTrigger = false;
    g_e2->HandleSubscriptionRequest(sub);
    g_e2->SetIndicationCallback(MakeCallback(&RisXapp));

    // --- urban-canyon blockage in the REAL channel ---
    const bool scripted = (blockageModel == "scripted");
    NS_ABORT_MSG_IF(!scripted && blockageModel != "canyon",
                    "--blockageModel must be canyon or scripted");
    const double tBlock = 0.30 * simSeconds;
    const double tClear = 0.75 * simSeconds;
    const double lambdaM = 299792458.0 / (freqGHz * 1e9);
    if (scripted)
    {
        Simulator::Schedule(Seconds(tBlock), [blockageDb] {
            g_blockageDb = blockageDb;
            ApplyChannelState();
        });
        Simulator::Schedule(Seconds(tClear), [] {
            g_blockageDb = 0.0;
            ApplyChannelState();
        });
    }
    else
    {
        // Every 100 ms: the diffraction loss of the direct ray over the wall it crosses, from
        // the satellite's live position (ENU frame at the UE: x east, y north, z up).
        Ptr<MobilityModel> ueM = ueNodes.Get(0)->GetObject<MobilityModel>();
        if (g_streetAzDeg < 0.0)
        {
            const Vector v = satEnu->GetVelocity(); // ground-track direction in the ENU frame
            g_streetAzDeg = std::fmod(std::atan2(v.x, v.y) * 180.0 / M_PI + 90.0 + 360.0, 180.0);
        }
        rs.RegisterPeriodicCallback(MilliSeconds(100), [ueM, satEnu, lambdaM](Time) {
            const Vector u = ueM->GetPosition();
            const Vector p = satEnu->GetPosition();
            const double dx = p.x - u.x, dy = p.y - u.y, dz = p.z - u.z;
            const double el = std::atan2(dz, std::hypot(dx, dy)) * 180.0 / M_PI;
            const double az = std::atan2(dx, dy) * 180.0 / M_PI;
            g_blockageDb = CanyonDiffractionDb(el, az, lambdaM);
            ApplyChannelState();
        });
    }

    std::printf("# thz-ntn-ric-controlled-traffic (Roadmap §4.3.7, measured radio)\n");
    std::printf("#   sim=%.0fs freq=%.0fGHz EIRP=%.1fdBm RIS=%ux%u (ray %.1f dB vs direct) "
                "xApp=%s thresh=%.1fdB\n",
                simSeconds, freqGHz, satEirpDbm, risN, risN, g_risCompDb,
                xappEnabled ? "on" : "off", sinrThreshDb);
    if (scripted)
    {
        std::printf("#   blockage (scripted): %.0f dB @%.0fs, clears @%.0fs\n", blockageDb,
                    tBlock, tClear);
    }
    else
    {
        std::printf("#   blockage (canyon, ITU-R P.526 knife edge): street %.0f m wide, "
                    "buildings %.0f m, axis %.0f deg; loss follows the SGP4 pass\n",
                    g_streetWidthM, g_buildingHeightM, g_streetAzDeg);
    }
    std::printf("# %5s  %9s  %9s  %5s  %8s  %8s  %9s\n",
                "t_s", "measured", "intrinsic", "ris", "extra_dB", "tbler", "goodput");

    // KPM tick: telemetry half of the loop, on the MEASURED radio.
    Ptr<MobilityModel> ueMob = ueNodes.Get(0)->GetObject<MobilityModel>();
    uint64_t lastRx = 0;
    rs.RegisterPeriodicCallback(
        Seconds(1.0),
        [ueMob, satEnu, &lastRx](Time now) {
            const Time feeder = g_rs->ComputeFeederLinkDelay();
            if (feeder.IsStrictlyPositive())
            {
                g_e2->SetFeederLinkDelay(feeder);
            }
            const double measured = g_rs->GetUeRecentSinrDb(0);
            const double comp =
                g_risEngaged ? RisRecoveryDb(g_blockageDb) : 0.0;
            const double intrinsic = measured - comp;
            const double tbler = g_rs->GetUeRecentTbler(0);
            const uint64_t rx = g_rs->GetUeRxBytes(0);
            const double mbps = (rx - lastRx) * 8.0 / 1e6;
            lastRx = rx;

            const Vector u = ueMob->GetPosition();
            const Vector s = satEnu->GetPosition();
            const double dx = s.x - u.x, dy = s.y - u.y, dz = s.z - u.z;
            const double elev =
                std::atan2(dz, std::max(std::sqrt(dx * dx + dy * dy), 1e-3)) * 180.0 / M_PI;

            if (!std::isnan(measured))
            {
                E2KpmReport report{};
                report.timestamp = now.GetSeconds();
                report.gnbId = 10;
                report.isNtn = true;
                report.ueId = 1;
                report.sinr_dB = intrinsic; // measured minus own actuation
                report.elevation_deg = elev;
                g_e2->SubmitKpmMeasurement(report);
                ++g_kpmsSent;
            }
            std::printf("  %5.1f  %9.2f  %9.2f  %5s  %8.2f  %8.3f  %9.3f\n",
                        now.GetSeconds(), measured, intrinsic,
                        g_risEngaged ? "ON" : "off", g_nlos->GetLossDb(), tbler, mbps);
        });

    Simulator::Stop(Seconds(simSeconds));
    Simulator::Run();
    rs.Collect();
    rs.WriteHealthReport();

    std::printf("# === summary ===  KPMs sent=%u  xApp actions=%u  RIS engagements=%u\n"
                "#                  measured cell SINR=%.2f dB  throughput=%.3f Mbps "
                "(closed loop on the measured radio)\n",
                g_kpmsSent, g_xappActions, g_risEngagements, rs.GetMeanDlSinrDb(),
                rs.GetRxThroughputMbps());

    Simulator::Destroy();
    return 0;
}
