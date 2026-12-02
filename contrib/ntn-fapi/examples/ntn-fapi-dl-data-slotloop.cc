/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026  Muhammad Uzair
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * ntn-fapi-dl-data-slotloop — the SCF-222 FAPI L1<->L2 data ABI (DL_TTI /
 * TX_DATA / RX_DATA / CRC.indication) exercised slot-by-slot, riding a REAL
 * mmwave NR NTN cell (NtnRealStackHelper: SpectrumPhy + MAC + HARQ + RLC/PDCP +
 * RRC + EPC). The FAPI message format is preserved verbatim, but the L1
 * CRC.indication is decided by the MEASURED PHY outcome: the recent DL SINR and
 * TBLER are read off the mmwave RxPacketTraceUe trace (the real SINR->BLER error
 * model), so CRC pass/fail and HARQ feedback follow the measured TBLER — not a
 * closed-form SinrToBler() sigmoid or a coin-flip. CRC failures and HARQ
 * retransmissions appear wherever the measured SINR of the pass produces them.
 *
 * Scope (FAPI-8): SCF FAPI CRC.indication and RX_DATA.indication report the
 * gNB's PUSCH decode. The decode used here is the UE's PDSCH decode, whose
 * outcome a real gNB L1 would report as HARQ-ACK in UCI.indication, K1 slots
 * plus one NTN round trip later (TS 38.213 section 9.2.3). The struct and
 * counters keep the CRC.indication shape for comparability with the stored
 * runs; read them as the DL HARQ outcome.
 *
 * Quick test:  --simSeconds=20 --numUes=4 --scsKhz=30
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
#include "ns3/ntn-fapi-sap-bridge.h"
#include "ns3/fapi-messages.h"
#include "ns3/fapi-pdu-types.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>

using namespace ns3;
using namespace ns3::fapi;

NS_LOG_COMPONENT_DEFINE("NtnFapiDlDataSlotLoop");

namespace
{
NtnRealStackHelper* g_rs = nullptr;
uint16_t g_ueRnti = 0;
double g_simTime = 20.0;
uint32_t g_slotsPerSubframe = 2;
uint32_t g_tbBytes = 1500;
uint16_t g_sfn = 0, g_slot = 0;
uint32_t g_harqId = 0;
uint64_t g_tbSent = 0, g_tbOk = 0, g_tbRetx = 0;
uint64_t g_bytesDelivered = 0;
Ptr<fapi::NtnFapiSapBridge> g_bridge;
bool g_pendingRetx = false;

// FAPI-3: the DL_TTI.request / TX_DATA.request assembly that used to live here
// was a free-running loop. It built the structs into locals that fell out of
// scope, stepped its own g_sfn/g_slot counters on its own timer, and was
// therefore uncorrelated with the SFN/slot the radio was actually running -
// while printing its output next to genuinely measured SINR and TBLER, which
// made it read as driven. NtnFapiSapBridge now supplies those messages off the
// real MAC-PHY SAP calls, so the slot numbers are the radio's own.


// FAPI CRC.indication / RX_DATA.indication driven by the REAL per-TB decode the
// mmwave error model already computed (RxPacketTraceParams::m_corrupt). Connected
// to the same RxPacketTraceUe trace the helper uses, filtered to UE-0's RNTI.
void
FapiPhyRxTrace(mmwave::RxPacketTraceParams p)
{
    if (g_ueRnti == 0 && g_rs)
    {
        g_ueRnti = g_rs->GetUeRnti(0); // RNTI assigned once RRC connects at runtime
    }
    if (p.m_tbSize == 0 || (g_ueRnti != 0 && p.m_rnti != g_ueRnti))
    {
        return; // skip control TBs and other UEs (mirror DlRxTrace filtering)
    }
    if (g_bridge)
    {
        // Same real per-TB decode, into the bridge's own reverse path, so its
        // RX_DATA/CRC counters and the example's accounting see one event.
        g_bridge->OnPhyRx(p);
    }
    const bool crcOk = !p.m_corrupt; // real decode outcome, no RNG
    const double sinrDb = 10.0 * std::log10(std::max(p.m_sinr, 1e-12));
    ++g_tbSent;
    // A retransmission is a TB whose own redundancy version is above zero. It
    // used to be "the TB after any failure", which with several UEs counted
    // another UE's new data and equalled the failure count by construction.
    if (p.m_rv > 0)
    {
        ++g_tbRetx;
    }

    RxDataIndication rx;
    rx.sfn = static_cast<uint16_t>(p.m_frameNum);
    rx.slot = p.m_slotNum;
    if (crcOk)
    {
        RxDataIndication::PduRx prx;
        prx.handle = static_cast<uint32_t>(g_tbSent);
        prx.rnti = p.m_rnti;
        prx.harqId = static_cast<uint16_t>(g_harqId);
        prx.pduLength = static_cast<uint16_t>(p.m_tbSize);
        rx.pdus.push_back(prx);
    }

    CrcIndication crc;
    crc.sfn = static_cast<uint16_t>(p.m_frameNum);
    crc.slot = p.m_slotNum;
    CrcIndication::CrcReport rep{};
    rep.handle = static_cast<uint32_t>(g_tbSent);
    rep.rnti = p.m_rnti;
    rep.harqId = static_cast<uint16_t>(g_harqId);
    rep.tbCrcStatusOk = crcOk; // == !m_corrupt
    rep.ul_cqi = static_cast<int16_t>(std::lround(std::max(-10.0, sinrDb)));
    crc.crcList.push_back(rep);

    if (crc.crcList[0].tbCrcStatusOk)
    {
        ++g_tbOk;
        g_bytesDelivered += rx.pdus.empty() ? 0 : rx.pdus[0].pduLength;
        g_pendingRetx = false;
        g_harqId = (g_harqId + 1) % 16;
    }
    else
    {
        g_pendingRetx = true; // real decode failure; the MAC schedules the retx
    }
}
} // namespace

int
main(int argc, char* argv[])
{
    double simSeconds = 20.0;
    uint32_t numUes = 4;
    uint32_t scsKhz = 30;
    uint32_t tbBytes = 1500;
    double altitudeKm = 550.0;
    double satEirpDbm = -1.0; // sentinel: backend-appropriate default chosen below
    // Default mmwave: this example builds FAPI CRC.indication per TB off the mmwave
    // RxPacketTraceUe trace (mmwave::RxPacketTraceParams), which the nr backend's
    // PHY trace cannot feed; --radio=nr still selects the nr air interface (the
    // helper's measured SINR/TBLER/throughput stay valid) but the per-TB FAPI loop
    // only populates on mmwave.
    std::string radio = "mmwave";
    std::string outputDir = "ntn-fapi-dl-data-slotloop-output";

    CommandLine cmd(__FILE__);
    cmd.AddValue("simSeconds", "Simulation duration (s)", simSeconds);
    cmd.AddValue("numUes", "Number of UEs on the serving cell", numUes);
    cmd.AddValue("scsKhz", "Ignored: printed only. The mmwave cell keeps its own numerology", scsKhz);
    cmd.AddValue("tbBytes", "Ignored: printed only. The MAC scheduler sizes every transport block", tbBytes);
    cmd.AddValue("altitude", "Satellite altitude (km)", altitudeKm);
    cmd.AddValue("satEirpDbm", "-1 = TR 38.821 Set-1 S-band EIRP density (34 dBW/MHz); otherwise conducted power at the array input (dBm)", satEirpDbm);
    cmd.AddValue("radio", "Radio backend: mmwave (FR2, per-TB FAPI loop) or nr (FR1)", radio);
    cmd.AddValue("outputDir", "Output directory", outputDir);
    cmd.Parse(argc, argv);
    g_simTime = simSeconds;
    g_tbBytes = tbBytes;
    g_slotsPerSubframe = std::max<uint32_t>(1, scsKhz / 15);
    (void)g_tbBytes;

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

    std::cout << "\n=== ntn-fapi-dl-data-slotloop (SCF-222 ABI on a real mmwave NR cell) ===\n"
              << "  FAPI L1 CRC.indication: decided by MEASURED PHY SINR/TBLER (not a sigmoid)\n"
              << "  requested scs: " << scsKhz << " kHz, TB " << tbBytes << " B (see the "
              << "numerology line below for what the cell runs), " << numUes << " UEs, "
              << simSeconds << " s\n\n";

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
        rs.SetNumerology(1); // FR1 30 kHz SCS (nr backend only)
    }
    rs.SetSimTime(Seconds(simSeconds));
    rs.SetOutputDir(outputDir);
    rs.SetRunTag("ntn-fapi-dl-data-slotloop");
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
                      Seconds(1.0), Seconds(simSeconds - 0.5));
    rs.EnableAiFlowMonitor("ntn-fapi-dl-data-slotloop"); // WS2 KPM series (TS 28.552 names)
    g_rs = &rs;
    g_ueRnti = rs.GetUeRnti(0); // 0 until RRC connects; refreshed in FapiPhyRxTrace

    // Drive FAPI CRC.indication off the SAME real per-TB decode trace the helper
    // connects (RxPacketTraceUe), filtered to UE-0. Connect after Build(). This
    // mmwave-specific path only matches on the mmwave backend (no-op under nr).
    Config::ConnectWithoutContextFailSafe(
        "/NodeList/*/DeviceList/*/ComponentCarrierMap/*/MmWaveUePhy/DlSpectrumPhy/RxPacketTraceUe",
        MakeCallback(&FapiPhyRxTrace));

    // Install the FAPI SAP bridge on the live mmwave cell. From here every FAPI
    // message this example reports has a real producer: SLOT.indication from
    // the PHY's own slot tick, DL_TTI/UL_TTI from the scheduler's allocation,
    // TX_DATA from the MAC PDU actually handed down.
    Ptr<mmwave::MmWaveEnbNetDevice> fapiEnb =
        DynamicCast<mmwave::MmWaveEnbNetDevice>(rs.GetEnbDevices().Get(0));
    if (fapiEnb)
    {
        g_bridge = CreateObject<fapi::NtnFapiSapBridge>();
        g_bridge->InstallEnb(fapiEnb);
        g_bridge->SetUeRnti(rs.GetUeRnti(0));
    }
    else
    {
        std::cout << "  NOTE: no mmwave gNB device, FAPI SAP bridge not installed\n";
    }

    // FAPI-7: report the numerology the cell actually runs. --scsKhz and
    // --tbBytes never reached the radio: the mmwave PHY keeps its own slot
    // configuration (the FAPI slot label is derived from it, see
    // NtnFapiSapBridge::InstallEnb) and the TB size of every DL_TTI.request is
    // the MAC scheduler's own decision. Printing the requested values as if they
    // ran made a sweep over them look like a result (TS 38.211 Table 4.2-1).
    if (fapiEnb && fapiEnb->GetPhy() && fapiEnb->GetPhy()->GetConfigurationParameters())
    {
        const uint32_t realSpsf =
            fapiEnb->GetPhy()->GetConfigurationParameters()->GetSlotsPerSubframe();
        std::cout << "  radio numerology (cell PHY config): " << realSpsf << " slots/ms, SCS "
                  << 15 * realSpsf << " kHz\n";
        if (realSpsf != g_slotsPerSubframe)
        {
            std::cout << "  NOTE: --scsKhz=" << scsKhz
                      << " is not applied to the radio; the FAPI slot numbers follow the cell.\n";
        }
        std::cout << "  NOTE: --tbBytes=" << tbBytes
                  << " is not applied; each TB size is the scheduler's (PDSCH tbSize).\n";
    }

    Simulator::Stop(Seconds(simSeconds));
    Simulator::Run();
    rs.Collect();
    rs.WriteHealthReport();

    // Goodput from the helper's already-measured real delivered bytes.
    const uint64_t realRxBytes = rs.GetUeRxBytes(0);
    const double goodputMbps = (realRxBytes * 8.0) / (simSeconds * 1e6);
    std::cout << "\n--- FAPI Summary (SCF-222 ABI on MEASURED radio) ---\n"
              << "  measured serving SINR (mean): " << rs.GetMeanDlSinrDb() << " dB\n"
              << "  measured DL TBLER (mean):     " << rs.GetMeanDlTbler() << "\n"
              << "  measured radio throughput:    " << rs.GetRxThroughputMbps() << " Mbps\n"
              << "  FAPI slots: sent=" << g_tbSent << " crcOk=" << g_tbOk << " retx=" << g_tbRetx
              << "\n"
              << "  UE 0 application delivered:   " << (realRxBytes / 1000) << " KB  goodput="
              << goodputMbps << " Mbps (UE 0 application bytes; FAPI loop tracks UE 0's RNTI)\n"
              << "  -> CRC.indication driven by the MEASURED error model (real m_corrupt decode).\n";

    if (g_bridge)
    {
        std::cout << "\n--- FAPI messages off the REAL MAC<->PHY SAP (no shadow loop) ---\n"
                  << "  SLOT.indication:  " << g_bridge->GetSlotIndicationCount() << "\n"
                  << "  DL_TTI.request:   " << g_bridge->GetDlTtiRequestCount() << " ("
                  << g_bridge->GetDlTtiWithDataCount() << " carrying data)\n"
                  << "  UL_TTI.request:   " << g_bridge->GetUlTtiRequestCount() << " ("
                  << g_bridge->GetUlTtiWithGrantCount() << " carrying a grant)\n"
                  << "  TX_DATA.request:  " << g_bridge->GetTxDataRequestCount() << " ("
                  << g_bridge->GetTxDataBytes() / 1000 << " KB of real PDU bytes)\n"
                  << "  RACH.indication:  " << g_bridge->GetRachIndicationCount() << "\n"
                  << "  SAP latency mean: " << g_bridge->GetMeanSapLatencySec() * 1e6 << " us ("
                  << g_bridge->GetSapLatencyProvenance() << ")\n";
    }

    Simulator::Destroy();
    return 0;
}
