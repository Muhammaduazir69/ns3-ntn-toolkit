/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026  Muhammad Uzair
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * ntn-fapi-real-stack — real FAPI L1/L2 boundary over a live mmwave NR NTN cell.
 *
 * Closes audit gap F1/F3 + CI gate 15. The SCF-222.10 L1<->L2 message ABI is no
 * longer assembled into local variables that fall out of scope: a
 * NtnFapiSapBridge DECORATES the real mmwave MAC<->PHY SAP
 * (contrib/mmwave/model/mmwave-phy-sap.h) on a NtnRealStackHelper cell:
 *
 *   * the real PHY's MmWaveEnbPhySapUser::SlotIndication(SfnSf) fires the FAPI
 *     SLOT.indication (0x82) with the SfnSf-derived frame/slot;
 *   * the real MAC's MmWavePhySapProvider::SetSlotAllocInfo(SlotAllocInfo) is
 *     translated into a FAPI DL_TTI.request (0x80) built from the actual DL DCIs
 *     (rnti/mcs/tbSize and the REAL mmwave HARQ process id);
 *   * the real per-TB decode at the UE (mmwave RxPacketTraceUe, m_corrupt) is
 *     recorded in RX_DATA.indication (0x85) / CRC.indication (0x86) shaped
 *     structs. These are UE-side PDSCH decode outcomes: in SCF FAPI the two
 *     messages report PUSCH reception at the gNB, and a PDSCH outcome travels
 *     as HARQ-ACK in UCI.indication, which the module does not emit.
 *
 * The bridge is a passive tap: every SAP call is forwarded unchanged and no PHY
 * consumes a FAPI struct. The example prints the time from DL_TTI.request to the
 * UE PDSCH decode of the same SFN/slot (CI gate 15; a scheduling-to-decode time,
 * not a FAPI request/response pair) and the scheduling-pipeline latency
 * (DL_TTI.request -> SLOT.indication). The carrier and cell configuration
 * structs are READ from the running PHY; no P5 message is modeled and FAPI does
 * not configure the PHY.
 *
 * Usage:
 *   ./ns3 run "ntn-fapi-real-stack --duration=20 --numUes=4"
 */

#include "ns3/config.h"
#include "ns3/core-module.h"
#include "ns3/mmwave-enb-net-device.h"
#include "ns3/mmwave-phy-mac-common.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/ntn-real-stack-helper.h"
#include "ns3/ntn-tr38811-mobility-model.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/walker-constellation.h"

#include "ns3/fapi-helpers.h"
#include "ns3/fapi-messages.h"
#include "ns3/fapi-pdu-types.h"
#include "ns3/ntn-fapi-sap-bridge.h"
#include "ns3/ntn-rrc-helper.h"
#include "ns3/ntn-ue-sib19-consumer.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <filesystem>
#include <system_error>

#include "ns3/ntn-scene-helper.h"

using namespace ns3;
using namespace ns3::fapi;

NS_LOG_COMPONENT_DEFINE("NtnFapiRealStack");

namespace
{
NtnRealStackHelper* g_rs = nullptr;
Ptr<NtnFapiSapBridge> g_bridge = nullptr;
uint16_t g_ueRnti = 0;

// Reverse FAPI path: feed the real per-TB decode into the bridge, which emits
// RX_DATA.indication / CRC.indication and closes the SAP latency measurement.
// Same RxPacketTraceUe trace the helper uses. P0-9: by default every RNTI of
// the cell is accounted (SCF 222.10: one CRC report per TB); --fapiRnti=ue0
// restores the earlier UE-0-only filter.
bool g_fapiUe0Only = false;

void
FapiPhyRxTrace(mmwave::RxPacketTraceParams p)
{
    if (g_fapiUe0Only && g_ueRnti == 0 && g_rs)
    {
        g_ueRnti = g_rs->GetUeRnti(0); // RNTI assigned once RRC connects at runtime
        if (g_ueRnti != 0 && g_bridge)
        {
            g_bridge->SetUeRnti(g_ueRnti);
        }
    }
    if (g_bridge)
    {
        g_bridge->OnPhyRx(p);
    }
}
} // namespace

int
main(int argc, char* argv[])
{
    double duration = 20.0;
    uint32_t numUes = 4;
    uint32_t scsKhz = 30;
    double altitudeKm = 550.0;
    double satEirpDbm = -1.0; // sentinel: backend-appropriate default chosen below
    // The FAPI SAP bridge decorates the mmwave MAC<->PHY SAP, so the DL_TTI /
    // SLOT / CRC.indication timing is only measured on the mmwave backend.
    // --radio=nr still selects the nr air interface (measured SINR/TBLER stay
    // valid) but the SAP bridge is not installed (nr has a different SAP).
    std::string radio = "mmwave";
    std::string outputDir = "ntn-fapi-real-stack-output";
    std::string fapiRnti = "all";
    bool ueTaPrecomp = true;

    CommandLine cmd(__FILE__);
    cmd.AddValue("duration", "Simulation duration (s)", duration);
    cmd.AddValue("numUes", "Number of UEs on the serving cell", numUes);
    cmd.AddValue("scsKhz", "Ignored: printed only. The mmwave cell keeps its own numerology", scsKhz);
    cmd.AddValue("altitude", "Satellite altitude (km)", altitudeKm);
    cmd.AddValue("satEirpDbm", "-1 = TR 38.821 Set-1 S-band EIRP density (34 dBW/MHz); otherwise conducted power at the array input (dBm)", satEirpDbm);
    cmd.AddValue("radio", "Radio backend: mmwave (FR2, FAPI SAP bridge) or nr (FR1)", radio);
    cmd.AddValue("outputDir", "Output directory", outputDir);
    cmd.AddValue("fapiRnti", "FAPI RX_DATA/CRC accounting: all (every RNTI) | ue0", fapiRnti);
    cmd.AddValue("ueTaPrecomp",
                 "UE pre-compensates its PRACH from a decoded SIB19 (TS 38.213 4.2); 0 = none, "
                 "so RACH.indication carries the whole round trip",
                 ueTaPrecomp);
    std::string netSimOut;
    std::string czmlOut;
    cmd.AddValue("netSim", "NetSimulyzer 3D JSON output (empty=off)", netSimOut);
    cmd.AddValue("czml", "Cesium CZML 3D output (empty=off)", czmlOut);
    cmd.Parse(argc, argv);
    NS_ABORT_MSG_IF(fapiRnti != "all" && fapiRnti != "ue0", "--fapiRnti=all|ue0");
    g_fapiUe0Only = (fapiRnti == "ue0");

    const bool useNr = (radio == "nr");
    // EIRP default (NT-02 calibration). The nr default used to be 70 dBm of
    // CONDUCTED power, about 88 dBm EIRP once the ~18 dB array gain is added,
    // ~11 dB above the TR 38.821 Table 6.1.1.1-1 Set-1 S-band payload
    // (34 dBW/MHz, 77 dBm over 20 MHz). On an S-band FR1 carrier the nr
    // default is now that Set-1 density, as ntn-v2x-real-stack does; an
    // explicit --satEirpDbm keeps meaning conducted power, and mmwave keeps
    // its historical 55.0 dBm.
    // The probe mirrors the cell's carrier and bandwidth and returns the
    // equivalent CONDUCTED power from the helper's own formula
    // (density + 10log10(BW_MHz) + 30 - ArrayGainDb()), so every other
    // consumer of satEirpDbm stays consistent with the radio.
    NtnRealStackHelper eirpProbe;
    const bool eirpFromTr38821 = satEirpDbm < 0.0 && useNr &&
                                 eirpProbe.GetCarrierFrequencyHz() > 1.0e9 &&
                                 eirpProbe.GetCarrierFrequencyHz() <= 7.125e9;
    if (eirpFromTr38821)
    {
        eirpProbe.SetSatEirpDensityDbwMhz(NtnRealStackHelper::kTr38821Set1SBandEirpDensityDbwMhz);
        satEirpDbm = eirpProbe.GetSatEirpDbm();
    }
    else if (satEirpDbm < 0.0)
    {
        satEirpDbm = useNr ? 70.0 : 55.0;
    }

    std::cout << "\n=== ntn-fapi REAL-STACK (real SCF-222 L1/L2 SAP on a live mmwave NR cell) ===\n"
              << "  FAPI SLOT.indication  <- real MmWaveEnbPhySapUser::SlotIndication(SfnSf)\n"
              << "  FAPI DL_TTI.request   <- real MmWavePhySapProvider::SetSlotAllocInfo(SlotAllocInfo)\n"
              << "  FAPI CRC.indication   <- real per-TB decode at the UE (mmwave m_corrupt); "
                 "a PDSCH decode outcome, not a gNB PUSCH CRC\n"
              << "  requested scs: " << scsKhz << " kHz (FAPI-7: not applied; the mmwave cell "
              << "keeps its own numerology, printed with the carrier config), " << numUes << " UEs, "
              << duration << " s\n\n";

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
    auto ueModels = ueMobility.Install(ueNodes, mobProfile, subLat - 0.03, subLat + 0.03,
                                       subLon - 0.03, subLon + 0.03);

    NtnRealStackHelper rs;
    rs.SetRadioBackend(radio == "mmwave" ? NtnRealStackHelper::RadioBackend::Mmwave
                                         : NtnRealStackHelper::RadioBackend::Nr);
    if (radio != "mmwave")
    {
        rs.SetNumerology(1); // FR1 30 kHz SCS (nr backend only)
    }
    rs.SetSimTime(Seconds(duration));
    rs.SetOutputDir(outputDir);
    rs.SetRunTag("ntn-fapi-real-stack");
    if (eirpFromTr38821)
    {
        // NT-02: TR 38.821 Table 6.1.1.1-1 Set-1 S-band EIRP density. The
        // helper back-computes the conducted power from the bandwidth and
        // the array gain, and again in Build().
        rs.SetSatEirpDensityDbwMhz(NtnRealStackHelper::kTr38821Set1SBandEirpDensityDbwMhz);
    }
    else
    {
        // NT-02: an explicit value (or a default on a carrier outside the
        // Set-1 S-band reference) is CONDUCTED power at the array input.
        rs.SetSatConductedPowerDbm(satEirpDbm);
    }
    rs.Build(satNodes, ueNodes);
    // satEirpDbm was resolved before Build() and handed to the rest of the
    // example; make sure the radio landed on the same conducted power.
    NS_ABORT_MSG_IF(eirpFromTr38821 && std::abs(rs.GetSatEirpDbm() - satEirpDbm) > 1e-6,
                    "Set-1 conducted power mismatch: radio "
                        << rs.GetSatEirpDbm() << " dBm vs " << satEirpDbm << " dBm");
    rs.InstallTraffic(NtnRealStackHelper::TrafficProfile::EmbbStreaming,
                      Seconds(1.0), Seconds(duration - 0.5));
    rs.EnableAiFlowMonitor("ntn-fapi-real-stack"); // WS2 KPM series (TS 28.552 names)
    g_rs = &rs;

    // ---- Install the real FAPI SAP bridge on the live mmwave enb cell -------
    if (radio == "mmwave")
    {
        Ptr<mmwave::MmWaveEnbNetDevice> enb =
            DynamicCast<mmwave::MmWaveEnbNetDevice>(rs.GetEnbDevices().Get(0));
        NS_ABORT_MSG_IF(!enb, "expected an MmWaveEnbNetDevice on the mmwave backend");
        g_bridge = CreateObject<NtnFapiSapBridge>();
        g_bridge->InstallEnb(enb); // interposes decorators + reads the PHY carrier/cell config
        // P0-9: the RACH.indication TimingAdvance is the residual the gNB would
        // measure: the true service-link round trip (gNB on the satellite,
        // NtnTimingAdvance from the live SGP4 geometry) minus what UE 0
        // pre-compensated from a SIB19 it decoded (GNSS + broadcast ephemeris,
        // TS 38.213 4.2). The UE acquires SIB19 before random access.
        {
            ntnrrc::NtnRrcHelper rrc;
            rrc.SetPayloadMode(ntnrrc::PayloadMode::RegenerativeFull);
            rrc.SetReferencePosition(ntngeo::GeodeticToEcef(subLat, subLon, 0.0));
            Ptr<ntnrrc::NtnTimingAdvance> ta = rrc.InstallTimingAdvance(ueModels[0], servSatMob);
            Ptr<ntnrrc::NtnSib19Broadcaster> sib =
                rrc.InstallSib19Broadcaster(servSatMob, g_bridge->GetCellConfig().phyCellId, ta);
            sib->RefreshNow();
            Ptr<ntnrrc::NtnUeSib19Consumer> ue = CreateObject<ntnrrc::NtnUeSib19Consumer>();
            ue->Setup(ueModels[0], ta);
            ue->ReceiveWire(sib->GetLatestSerialised());
            const Time rtt = ta->ComputeTotalTa();
            const Time pre = ueTaPrecomp ? ue->GetPrecompensator()->ComputeTa() : Time();
            g_bridge->SetNtnTimingAdvance(rtt, pre);
            std::cout << "  NTN TA for RACH.indication: round trip " << rtt.GetMicroSeconds()
                      << " us, UE pre-compensation " << pre.GetNanoSeconds() / 1e3
                      << " us (from decoded SIB19), residual "
                      << g_bridge->GetResidualTimingAdvance().GetNanoSeconds() << " ns\n";
        }
        const auto& cc = g_bridge->GetCarrierConfig();
        // dlGridSize is indexed by numerology; only the configured one is set.
        uint16_t numRb = 0;
        for (uint16_t g : cc.dlGridSize)
        {
            numRb = std::max(numRb, g);
        }
        std::cout << "  carrier config read from PHY: cellId=" << g_bridge->GetCellConfig().phyCellId
                  << " dlFreq=" << cc.dlFrequency / 1e3 << " MHz dlBW=" << cc.dlBandwidth
                  << " MHz numRb=" << numRb << " slots/ms="
                  << enb->GetPhy()->GetConfigurationParameters()->GetSlotsPerSubframe() << "\n\n";
    }

    // Reverse FAPI path: same real per-TB decode trace the helper connects.
    Config::ConnectWithoutContextFailSafe(
        "/NodeList/*/DeviceList/*/ComponentCarrierMap/*/MmWaveUePhy/DlSpectrumPhy/RxPacketTraceUe",
        MakeCallback(&FapiPhyRxTrace));

    Simulator::Stop(Seconds(duration));
    ns3::ntnobs::NtnSceneHelper ntnScene;
    if (!netSimOut.empty()) ntnScene.SetNetSimulyzer(netSimOut);
    if (!czmlOut.empty()) ntnScene.SetCzml(czmlOut);
    Ptr<ns3::ntnobs::NtnSceneRecorder> ntnSceneRec = ntnScene.Build(satNodes, ueNodes);

    Simulator::Run();
    if (ntnSceneRec) ntnSceneRec->Stop();
    rs.Collect();
    rs.WriteHealthReport();

    const uint64_t realRxBytes = rs.GetUeRxBytes(0);
    const double goodputMbps = (realRxBytes * 8.0) / (duration * 1e6);
    // P0-9: what crossed FAPI as RX_DATA.indication (decoded TB bytes, MAC PDU
    // level, so slightly above the application rate), for the cell and per RNTI.
    const double fapiCellMbps =
        g_bridge ? (g_bridge->GetRxDataBytes() * 8.0) / (duration * 1e6) : 0.0;

    std::cout << "\n--- FAPI Summary (real SCF-222 SAP on MEASURED radio) ---\n"
              << "  measured serving SINR (mean): " << rs.GetMeanDlSinrDb() << " dB\n"
              << "  measured DL TBLER (mean):     " << rs.GetMeanDlTbler() << "\n"
              << "  measured radio throughput:    " << rs.GetRxThroughputMbps() << " Mbps\n";

    if (g_bridge)
    {
        const double meanLatUs = g_bridge->GetMeanSapLatencySec() * 1e6;
        const double minLatUs = g_bridge->GetMinSapLatencySec() * 1e6;
        const double maxLatUs = g_bridge->GetMaxSapLatencySec() * 1e6;
        const double pipeUs = g_bridge->GetMeanSchedPipelineSec() * 1e6;
        std::cout << "\n--- FAPI SAP (CI gate 15: DL_TTI.request to UE PDSCH decode) ---\n"
                  << "  SLOT.indication fired:        " << g_bridge->GetSlotIndicationCount()
                  << " (real PHY slot cadence)\n"
                  << "  DL_TTI.request emitted:       " << g_bridge->GetDlTtiRequestCount()
                  << " (with DL data: " << g_bridge->GetDlTtiWithDataCount() << ")\n"
                  << "  RX_DATA.indication emitted:   " << g_bridge->GetRxDataIndicationCount() << "\n"
                  << "  CRC.indication emitted:       " << g_bridge->GetCrcIndicationCount()
                  << " (UE-side PDSCH decode outcomes)\n"
                  << "  matched (SFN/slot-aligned):   " << g_bridge->GetMatchedLatencyCount() << "\n"
                  << "  sched-pipeline latency (mean): DL_TTI.request -> SLOT.indication = "
                  << pipeUs << " us\n"
                  << "  SAP latency  DL_TTI.request -> UE PDSCH decode (SFN/slot aligned):\n"
                  << "    mean=" << meanLatUs << " us  min=" << minLatUs
                  << " us  max=" << maxLatUs << " us  last=" << g_bridge->GetLastSapLatencySec() * 1e6
                  << " us\n"
                  << "  -> every FAPI struct was filled from a real mmwave SAP call or decode at real "
                     "slot timing; none is consumed by the PHY.\n";
    }
    std::cout << "  UE 0 application delivered:   " << (realRxBytes / 1000)
              << " KB  goodput=" << goodputMbps << " Mbps (application, UE 0 only)\n";
    if (g_bridge)
    {
        std::cout << "  FAPI RX_DATA (cell, " << (g_fapiUe0Only ? "UE 0 RNTI only" : "all RNTIs")
                  << "): " << g_bridge->GetRxDataBytes() / 1000 << " KB  " << fapiCellMbps
                  << " Mbps (TB bytes) vs measured radio throughput " << rs.GetRxThroughputMbps()
                  << " Mbps (application)\n";
        for (const auto& [rnti, st] : g_bridge->GetPerRntiStats())
        {
            std::cout << "    RNTI " << rnti << ": CRC.indication " << st.crc << " (fail "
                      << st.crcFail << "), RX_DATA " << st.rxData << ", "
                      << (st.rxBytes * 8.0) / (duration * 1e6) << " Mbps\n";
        }
        const auto& rach = g_bridge->LastRachIndication();
        std::cout << "  RACH.indication: " << g_bridge->GetRachIndicationCount()
                  << " emitted; last TimingAdvance index "
                  << (rach.preambles.empty() ? -1 : int(rach.preambles[0].timingAdvance))
                  << " (0..3846, unit 16x64 Tc/2^mu; 65535 = out of range, "
                  << g_bridge->GetRachTaOutOfRangeCount() << " such; residual "
                  << g_bridge->GetResidualTimingAdvance().GetNanoSeconds() << " ns)\n";
    }

    // Persist the measured SCF-222 SAP latency (CI gate 15) to a result file, not
    // just the console, so the FAPI KPI is inspectable alongside sim_health.csv.
    if (g_bridge)
    {
        std::error_code ec;
        std::filesystem::create_directories(outputDir, ec);
        std::ofstream f(outputDir + "/fapi_sap.csv");
        // A KPI with no sample (no SFN/slot-matched TB, no known UE position,
        // no TA set) is an empty value, never "nan" text or a 0 placeholder.
        auto opt = [](double v, bool valid = true) {
            if (!valid || !std::isfinite(v))
            {
                return std::string();
            }
            std::ostringstream o;
            o << v;
            return o.str();
        };
        f << "metric,value,unit,provenance\n";
        f << "slot_indication_count," << g_bridge->GetSlotIndicationCount()
          << ",count,fapi-sap\n";
        f << "dl_tti_request_count," << g_bridge->GetDlTtiRequestCount() << ",count,fapi-sap\n";
        f << "dl_tti_with_data_count," << g_bridge->GetDlTtiWithDataCount() << ",count,fapi-sap\n";
        f << "crc_indication_count," << g_bridge->GetCrcIndicationCount() << ",count,fapi-sap\n";
        f << "rx_data_indication_count," << g_bridge->GetRxDataIndicationCount()
          << ",count,fapi-sap (" << (g_fapiUe0Only ? "ue0" : "all-rnti") << ")\n";
        f << "rx_data_goodput_mbps," << fapiCellMbps << ",Mbps,fapi RX_DATA TB bytes\n";
        // Signed: an over-compensating UE shows a negative residual here (the
        // RACH.indication field itself cannot carry one and clamps at 0).
        f << "rach_ta_residual_ns,"
          << opt(static_cast<double>(g_bridge->GetSignedResidualTimingAdvance().GetNanoSeconds()),
                 g_bridge->HasNtnTimingAdvance())
          << ",ns,ntn-timing-advance minus ue sib19 precompensation\n";
        f << "matched_latency_count," << g_bridge->GetMatchedLatencyCount() << ",count,fapi-sap\n";
        // FAPI-2: the latency rows carry WHICH latency they are. On a channel
        // with no propagation model these are the slot pipeline alone, and a
        // row labelled plain "measured" invited them to be read as an NR-NTN
        // turnaround. The label is probed from the live channel, not asserted.
        const char* latProv = g_bridge->GetSapLatencyProvenance();
        f << "sap_latency_mean_us," << opt(g_bridge->GetMeanSapLatencySec() * 1e6) << ",us,"
          << latProv << "\n";
        f << "sap_latency_min_us," << opt(g_bridge->GetMinSapLatencySec() * 1e6) << ",us,"
          << latProv << "\n";
        f << "sap_latency_max_us," << opt(g_bridge->GetMaxSapLatencySec() * 1e6) << ",us,"
          << latProv << "\n";
        f << "sched_pipeline_mean_us," << opt(g_bridge->GetMeanSchedPipelineSec() * 1e6) << ",us,"
          << latProv << "\n";
        f << "air_propagation_present," << (g_bridge->HasAirPropagationDelay() ? 1 : 0)
          << ",bool,probed-from-spectrum-channel\n";
        // 0 means no UE position was known when the channel was probed.
        f << "one_way_propagation_floor_us,"
          << opt(g_bridge->GetOneWayPropagationFloorSec() * 1e6,
                 g_bridge->GetOneWayPropagationFloorSec() > 0.0)
          << ",us,derived-from-geometry\n";
        f.close();
        std::cout << "  wrote " << outputDir << "/fapi_sap.csv (SAP latency KPI)\n";
    }

    Simulator::Destroy();
    return 0;
}
