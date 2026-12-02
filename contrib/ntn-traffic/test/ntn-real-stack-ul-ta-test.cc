/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
// Copyright (c) 2026 Muhammad Uzair
// SPDX-License-Identifier: GPL-2.0-only
//
// C1: uplink timing advance on the nr backend in air-delay mode
// (TS 38.213 4.2, TS 38.211 4.3.1, TS 38.214 6.1.2.1).
//
// With SetAirInterfaceDelay(true) the service-link delay is carried by the
// radio itself and the cell-specific K_offset is added to the gNB N2Delay.
// Without a UE timing advance the PUSCH, PUCCH and SRS reach the gNB about one
// round trip after the slot the gNB prepared for them: transport blocks are
// decoded against the wrong grant or none at all, and two UEs at different
// slant ranges arrive misaligned. NrUePhy::NtnUplinkTimingAdvance applies
// N_TA = 2 x slant / c per UE, from that UE's own propagation delay to its
// serving cell, so the uplink lands in the slot the gNB scheduled.

#include "ns3/applications-module.h"
#include "ns3/boolean.h"
#include "ns3/config.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/constant-velocity-mobility-model.h"
#include "ns3/internet-module.h"
#include "ns3/node-container.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-spectrum-phy.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/ntn-real-stack-helper.h"
#include "ns3/simulator.h"
#include "ns3/test.h"

#include <algorithm>
#include <cmath>
#include <vector>

using namespace ns3;

namespace
{

constexpr double kC = 299792458.0;
constexpr double kAltM = 600e3;
/// Ground offsets of the two UEs from the satellite's initial nadir. The
/// second UE is 200 km away: slant 632.5 km against 600 km, so its one-way
/// delay is about 108 us (three OFDM symbols at 30 kHz) longer.
const std::vector<double> kUeOffsetM{0.0, 200e3};

/// Uplink offered load per UE: 200 B every 8 ms (200 kbit/s of UDP payload),
/// segmented by RLC into back-to-back grants of a few tens of bytes.
constexpr uint32_t kUlPacketBytes = 200;
constexpr double kUlPeriodMs = 8.0;
const Time kTrafficStart = Seconds(1.0);
const Time kTrafficStop = Seconds(3.0);
const Time kSimStop = Seconds(4.0);

struct RunResult
{
    std::vector<uint64_t> offeredBytes;  ///< per UE, bytes the UdpClient sent
    std::vector<uint64_t> receivedBytes; ///< per UE, bytes the remote PacketSink got
    std::vector<double> taNs;            ///< per UE, N_TA * Tc applied last (ns)
    std::vector<double> slantStartM;     ///< per UE, slant range at t = 0
    std::vector<double> slantM;          ///< per UE, slant range at the end of the run
    std::vector<uint64_t> taTx;          ///< per UE, uplink transmissions sent advanced
    std::vector<uint64_t> taLate;        ///< per UE, grants too late to advance
    std::vector<uint64_t> taSkipped;     ///< per UE, advanced transmissions not placeable
    uint64_t misalignedDrops{0};         ///< data_rx_misaligned_drops (gNB + UEs)
    uint64_t ulNoExpectedTb{0};          ///< ul_data_rx_no_expected_tb (gNB)
    uint64_t ulCtrlRxDrops{0};           ///< UL CTRL arriving at a transmitting gNB
    uint64_t srsRxDrops{0};              ///< SRS arriving at a transmitting gNB
    uint64_t ueDlCtrlRxDrops{0};         ///< DL CTRL arriving at a transmitting UE
    uint64_t ueTxDrops{0};               ///< UE PUSCH/PUCCH not sent: UE was receiving
};

/// The advance is NrUePhy's default (attribute NtnUplinkTimingAdvance = true).
/// Running the suite with
///   NS_ATTRIBUTE_DEFAULT='ns3::NrUePhy::NtnUplinkTimingAdvance=false'
/// reproduces the behavior before the fix (C1).
RunResult
RunTwoUeUplink(bool airDelay = true)
{
    RunResult r;

    NodeContainer sat;
    NodeContainer ue;
    sat.Create(1);
    Ptr<ConstantVelocityMobilityModel> satMob = CreateObject<ConstantVelocityMobilityModel>();
    satMob->SetPosition(Vector(0.0, 0.0, kAltM));
    satMob->SetVelocity(Vector(7560.0, 0.0, 0.0)); // LEO-600 orbital speed
    sat.Get(0)->AggregateObject(satMob);
    ue.Create(kUeOffsetM.size());
    for (uint32_t i = 0; i < kUeOffsetM.size(); ++i)
    {
        Ptr<ConstantPositionMobilityModel> m = CreateObject<ConstantPositionMobilityModel>();
        m->SetPosition(Vector(kUeOffsetM[i], 0.0, 0.0));
        ue.Get(i)->AggregateObject(m);
        r.slantStartM.push_back(m->GetDistanceFrom(satMob));
    }

    NtnRealStackHelper rs;
    rs.SetRadioBackend(NtnRealStackHelper::RadioBackend::Nr);
    rs.SetNumerology(1);
    rs.SetSimTime(kSimStop);
    rs.SetOutputDir("test-ntn-ul-timing-advance");
    rs.SetSatEirpDensityDbwMhz(NtnRealStackHelper::kTr38821Set1SBandEirpDensityDbwMhz);
    // A terminal with uplink margin (10 dBi), so the uplink is limited by timing,
    // not by the handheld link budget.
    rs.SetUeAntennaGainDbi(10.0);
    // Half-duplex TDD: a UE transmitting 2d ahead of its slots cannot listen to the downlink
    // control that reaches it at the same instant. A period equal to the round trip in slots
    // (8 x 0.5 ms against 2d = 4.0-4.2 ms) puts the UE's advanced uplink slots over the
    // downlink time of the gNB's uplink slots, so the UE never has to drop either.
    rs.SetTddPattern("DL|DL|DL|DL|UL|UL|UL|UL|");
    if (airDelay)
    {
        rs.SetKOffsetConsumption(true);
        rs.SetAirInterfaceDelay(true);
    }
    rs.Build(sat, ue);

    // One uplink UDP flow per UE to its own sink on the remote host.
    std::vector<Ptr<PacketSink>> sinks;
    std::vector<Ptr<UdpClient>> clients;
    for (uint32_t i = 0; i < ue.GetN(); ++i)
    {
        const uint16_t port = 4000 + i;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), port));
        ApplicationContainer s = sinkHelper.Install(rs.GetRemoteHost());
        s.Start(Seconds(0.0));
        s.Stop(kSimStop);
        sinks.push_back(DynamicCast<PacketSink>(s.Get(0)));

        UdpClientHelper client(rs.GetRemoteHostIpv4Address(), port);
        client.SetAttribute("MaxPackets", UintegerValue(0xFFFFFFFF));
        client.SetAttribute("Interval", TimeValue(MicroSeconds(kUlPeriodMs * 1000)));
        client.SetAttribute("PacketSize", UintegerValue(kUlPacketBytes));
        ApplicationContainer c = client.Install(ue.Get(i));
        c.Start(kTrafficStart);
        c.Stop(kTrafficStop);
        clients.push_back(DynamicCast<UdpClient>(c.Get(0)));
    }

    Simulator::Stop(kSimStop);
    Simulator::Run();

    const NetDeviceContainer ueDevs = rs.GetUeDevices();
    const NetDeviceContainer gnbDevs = rs.GetEnbDevices();
    for (uint32_t i = 0; i < ue.GetN(); ++i)
    {
        r.offeredBytes.push_back(clients[i]->GetTotalTx());
        r.receivedBytes.push_back(sinks[i]->GetTotalRx());
        Ptr<NrUeNetDevice> dev = DynamicCast<NrUeNetDevice>(ueDevs.Get(i));
        Ptr<NrUePhy> phy = dev->GetPhy(0);
        r.taNs.push_back(phy->GetUlTimingAdvance().GetDouble());
        r.taTx.push_back(phy->GetUlTimingAdvanceTxCount());
        r.taLate.push_back(phy->GetUlTimingAdvanceLateGrantCount());
        r.taSkipped.push_back(phy->GetUlTimingAdvanceResidualCount());
        r.slantM.push_back(ue.Get(i)->GetObject<MobilityModel>()->GetDistanceFrom(satMob));
        for (uint32_t b = 0; b < dev->GetCcMapSize(); ++b)
        {
            Ptr<NrSpectrumPhy> sp = dev->GetPhy(b)->GetSpectrumPhy();
            r.misalignedDrops += sp->GetDataRxMisalignedDropCount();
            r.ueDlCtrlRxDrops += sp->GetDlCtrlRxDropCount();
            r.ueTxDrops += sp->GetDataDropCount() + sp->GetUlCtrlDropCount();
        }
    }
    for (uint32_t g = 0; g < gnbDevs.GetN(); ++g)
    {
        Ptr<NrGnbNetDevice> dev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(g));
        for (uint32_t b = 0; b < dev->GetCcMapSize(); ++b)
        {
            Ptr<NrSpectrumPhy> sp = dev->GetPhy(b)->GetSpectrumPhy();
            r.misalignedDrops += sp->GetDataRxMisalignedDropCount();
            r.ulNoExpectedTb += sp->GetUlDataRxNoExpectedTbCount();
            r.ulCtrlRxDrops += sp->GetUlCtrlRxDropCount();
            r.srsRxDrops += sp->GetSrsDropCount();
        }
    }
    Simulator::Destroy();
    return r;
}

void
Print(const std::string& label, const RunResult& r)
{
    std::clog << "[ntn-ul-ta] " << label << ": misaligned=" << r.misalignedDrops
              << " ulNoExpectedTb=" << r.ulNoExpectedTb << " ulCtrlRxDrops=" << r.ulCtrlRxDrops
              << " srsRxDrops=" << r.srsRxDrops << " ueDlCtrlRxDrops=" << r.ueDlCtrlRxDrops
              << " ueTxDrops=" << r.ueTxDrops;
    for (size_t i = 0; i < r.offeredBytes.size(); ++i)
    {
        std::clog << " | UE" << i << " offered=" << r.offeredBytes[i]
                  << " received=" << r.receivedBytes[i] << " N_TA=" << r.taNs[i]
                  << " ns (2*slant/c=" << 2.0 * r.slantM[i] / kC * 1e9
                  << " ns) advancedTx=" << r.taTx[i] << " lateGrants=" << r.taLate[i]
                  << " skipped=" << r.taSkipped[i];
    }
    std::clog << std::endl;
}

} // namespace

/// Two UEs at different slant ranges, uplink only, real air-interface delay and
/// K_offset. With the timing advance every PUSCH, PUCCH and SRS lands in the
/// slot the gNB scheduled: no misaligned or orphan receptions, and the uplink
/// carries the offered load.
class NtnUlTimingAdvanceTwoUeTest : public TestCase
{
  public:
    NtnUlTimingAdvanceTwoUeTest()
        : TestCase("C1: per-UE uplink timing advance aligns two UEs at different slant ranges")
    {
    }

  private:
    void DoRun() override
    {
        const RunResult r = RunTwoUeUplink();
        Print("air delay", r);

        NS_TEST_ASSERT_MSG_EQ(r.misalignedDrops,
                              0,
                              "with the timing advance no data reception may be misaligned");
        NS_TEST_ASSERT_MSG_EQ(r.ulNoExpectedTb,
                              0,
                              "with the timing advance every PUSCH must meet the TB the gNB "
                              "registered for its slot");
        NS_TEST_ASSERT_MSG_EQ(r.ulCtrlRxDrops,
                              0,
                              "with the timing advance no PUCCH may reach a transmitting gNB");
        NS_TEST_ASSERT_MSG_EQ(r.srsRxDrops,
                              0,
                              "with the timing advance no SRS may reach a transmitting gNB");
        for (size_t i = 0; i < r.offeredBytes.size(); ++i)
        {
            NS_TEST_ASSERT_MSG_GT(r.offeredBytes[i], 0, "the uplink client must have sent");
            // The only shortfall allowed is the residual HARQ loss on RLC UM,
            // which the zero-delay run of the same scenario shows too (< 1 %).
            NS_TEST_ASSERT_MSG_GT_OR_EQ(static_cast<double>(r.receivedBytes[i]),
                                        0.98 * static_cast<double>(r.offeredBytes[i]),
                                        "UE " << i << " uplink must carry its offered load");
            // N_TA = 2 x the UE's own slant / c (TS 38.213 4.2), not a cell mean.
            // The satellite moves, so the last advance lies between the round
            // trips at the start and at the end of the run.
            const double lo = 2.0 * std::min(r.slantStartM[i], r.slantM[i]) / kC * 1e9;
            const double hi = 2.0 * std::max(r.slantStartM[i], r.slantM[i]) / kC * 1e9;
            NS_TEST_ASSERT_MSG_GT_OR_EQ(r.taNs[i],
                                        lo - 1.0,
                                        "UE " << i << " N_TA must equal its own round trip");
            NS_TEST_ASSERT_MSG_LT_OR_EQ(r.taNs[i],
                                        hi + 1.0,
                                        "UE " << i << " N_TA must equal its own round trip");
            NS_TEST_ASSERT_MSG_GT(r.taTx[i], 0, "UE " << i << " must transmit advanced");
            NS_TEST_ASSERT_MSG_EQ(r.taLate[i],
                                  0,
                                  "K_offset must leave room to apply the advance to every grant");
        }
        // The two UEs get different advances (217 us apart at t = 0, closing
        // as the satellite flies toward the second UE).
        NS_TEST_ASSERT_MSG_GT(r.taNs[1] - r.taNs[0],
                              100e3,
                              "the farther UE must advance its uplink by more");
    }
};

/// Without the air-interface delay nothing changes: the advance is zero and no
/// transmission takes the advanced path, so terrestrial-timed runs keep the
/// stock nr behavior.
class NtnUlTimingAdvanceZeroDelayTest : public TestCase
{
  public:
    NtnUlTimingAdvanceZeroDelayTest()
        : TestCase("C1: zero air-interface delay leaves the uplink timing untouched")
    {
    }

  private:
    void DoRun() override
    {
        const RunResult r = RunTwoUeUplink(false);
        Print("no air delay", r);
        NS_TEST_ASSERT_MSG_EQ(r.misalignedDrops + r.ulNoExpectedTb, 0, "terrestrial timing");
        for (size_t i = 0; i < r.offeredBytes.size(); ++i)
        {
            NS_TEST_ASSERT_MSG_EQ(r.taNs[i], 0.0, "no propagation delay, no advance");
            NS_TEST_ASSERT_MSG_EQ(r.taTx[i], 0, "no transmission may take the advanced path");
        }
    }
};

class NtnRealStackUlTimingAdvanceTestSuite : public TestSuite
{
  public:
    NtnRealStackUlTimingAdvanceTestSuite()
        : TestSuite("ntn-real-stack-ul-timing-advance", Type::SYSTEM)
    {
        AddTestCase(new NtnUlTimingAdvanceZeroDelayTest, Duration::QUICK);
        AddTestCase(new NtnUlTimingAdvanceTwoUeTest, Duration::QUICK);
    }
};

static NtnRealStackUlTimingAdvanceTestSuite g_ntnRealStackUlTimingAdvanceTestSuite;
