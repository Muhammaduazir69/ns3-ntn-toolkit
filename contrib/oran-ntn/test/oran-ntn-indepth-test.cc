// Copyright (c) 2026 Muhammad Uzair
// SPDX-License-Identifier: GPL-2.0-only
//
// In-depth oran-ntn E2 validation (18 Nov 2026 test campaign).
//
// The E2 node runs inside Simulator::Run() with a feeder link between the
// satellite gNB and the RIC. Procedures checked against O-RAN WG3:
//   - E2AP RIC Subscription (clause 8.2.1): an unsupported RAN function is
//     refused; a request for an active id replaces it (modification); RIC
//     Subscription Delete (8.2.2) stops the reports;
//   - E2SM-KPM REPORT service, periodic style: one indication per UE per
//     reporting period, delivered one feeder-link delay after the measurement;
//   - E2SM-KPM event trigger: only measured (radio-valid) reports below the
//     threshold are reported;
//   - NTN store-and-forward during a feeder outage: buffered reports carry
//     their original timestamp, the on-board buffer drops the oldest on
//     overflow, and maxBufferAge discards stale reports.
// The cross-module case measures a real UDP flow with FlowMonitor and checks
// the KPM throughput the RIC receives is the one measured at report time.

#include "ns3/applications-module.h"
#include "ns3/flow-monitor-helper.h"
#include "ns3/internet-module.h"
#include "ns3/oran-ntn-e2-interface.h"
#include "ns3/ns3-ai-gym-interface.h"
#include "ns3/oran-ntn-gym-handover.h"
#include "ns3/oran-ntn-near-rt-ric.h"
#include "ns3/oran-ntn-phy-kpm-extractor.h"
#include "ns3/oran-ntn-xapp-tn-ntn-steering.h"
#include "ns3/point-to-point-module.h"
#include "ns3/simulator.h"
#include "ns3/string.h"
#include "ns3/test.h"

#include <cmath>
#include <map>
#include <vector>

using namespace ns3;

namespace
{

struct Rx
{
    std::vector<E2Indication> ind;
    std::vector<double> at;

    static void On(Rx* r, E2Indication i)
    {
        r->ind.push_back(i);
        r->at.push_back(Simulator::Now().GetSeconds());
    }
};

E2Subscription
KpmSub(uint32_t id, Time period, bool event = false, double thr = 0.0)
{
    E2Subscription s{};
    s.subscriptionId = id;
    s.ricRequestorId = 1;
    s.ranFunctionId = 2;
    s.reportingPeriod = period;
    s.eventTrigger = event;
    s.eventThreshold = thr;
    s.batchOnVisibility = true;
    s.maxBufferAge = Time(0);
    s.useIslRelay = false;
    return s;
}

E2KpmReport
Report(uint32_t ue, double sinr, bool valid = true)
{
    E2KpmReport r{};
    r.timestamp = Simulator::Now().GetSeconds();
    r.gnbId = 7;
    r.isNtn = true;
    r.ueId = ue;
    r.sinr_dB = sinr;
    r.radioValid = valid;
    return r;
}

Ptr<OranNtnE2Node>
MakeNode(Rx* rx, Time feeder)
{
    Ptr<OranNtnE2Node> n = CreateObject<OranNtnE2Node>();
    n->SetNodeId(7);
    n->SetIsNtn(true);
    n->SetFeederLinkDelay(feeder);
    n->RegisterRanFunction(2, "E2SM-KPM");
    n->RegisterRanFunction(3, "E2SM-RC");
    n->SetPeriodicReporting(true);
    n->SetIndicationCallback(MakeBoundCallback(&Rx::On, rx));
    return n;
}

} // namespace

// ---------------------------------------------------------------------------
/// Periodic KPM REPORT: 3 UEs, 100 ms period, 20 ms feeder link, 5 s. Exactly
/// one indication per UE per period, each delivered 20 ms after it was taken,
/// carrying the UE's latest measurement.
class OranE2PeriodicKpmTest : public TestCase
{
  public:
    OranE2PeriodicKpmTest()
        : TestCase("E2SM-KPM periodic report: one indication per UE per period, feeder-delayed")
    {
    }

  private:
    void DoRun() override
    {
        Rx rx;
        Ptr<OranNtnE2Node> n = MakeNode(&rx, MilliSeconds(20));
        for (uint32_t ue = 1; ue <= 3; ++ue)
        {
            for (int k = 0; k < 100; ++k)
            {
                Simulator::Schedule(MilliSeconds(50 * k + 5), [n, ue, k]() {
                    n->SubmitKpmMeasurement(Report(ue, 10.0 + ue + 0.01 * k));
                });
            }
        }
        // event-free subscription to the RC function: accepted, never reports KPM
        Simulator::Schedule(Seconds(0), [n]() {
            NS_ABORT_IF(!n->HandleSubscriptionRequest(KpmSub(1, MilliSeconds(100))));
            E2Subscription rc = KpmSub(2, MilliSeconds(100));
            rc.ranFunctionId = 3;
            NS_ABORT_IF(!n->HandleSubscriptionRequest(rc));
        });
        Simulator::Stop(Seconds(5.0));
        Simulator::Run();
        const uint64_t periodic = n->GetPeriodicIndicationCount();
        Simulator::Destroy();

        // the first period with a report is 0.1 s; 49 or 50 periods end before 5 s
        NS_TEST_ASSERT_MSG_GT_OR_EQ(rx.ind.size(), 3u * 49u, "one indication per UE per 100 ms");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(rx.ind.size(), 3u * 50u, "and no more");
        NS_TEST_ASSERT_MSG_EQ(periodic, rx.ind.size(),
                              "every indication is a periodic one: measurements alone do not report");
        uint32_t badDelay = 0;
        uint32_t stale = 0;
        for (size_t i = 0; i < rx.ind.size(); ++i)
        {
            const auto& d = rx.ind[i];
            badDelay += std::abs(rx.at[i] - d.originalTimestamp.GetSeconds() - 0.020) > 1e-9;
            NS_TEST_ASSERT_MSG_EQ(d.subscriptionId, 1u, "only the KPM subscription reports");
            // latest report was taken 45 ms (or 95 ms) before the period tick
            const double age = d.originalTimestamp.GetSeconds() - d.kpmReport.timestamp;
            stale += age > 0.050 + 1e-9;
        }
        NS_TEST_ASSERT_MSG_EQ(badDelay, 0u, "delivered exactly one feeder delay after the report");
        NS_TEST_ASSERT_MSG_EQ(stale, 0u, "each indication carries the UE's latest measurement");
    }
};

// ---------------------------------------------------------------------------
/// RIC Subscription lifecycle: an unsupported RAN function is refused
/// (Subscription Failure); re-subscribing an active id with a 200 ms period
/// replaces the 100 ms one instead of adding to it; Subscription Delete stops
/// all further indications.
class OranE2SubscriptionLifecycleTest : public TestCase
{
  public:
    OranE2SubscriptionLifecycleTest()
        : TestCase("RIC Subscription refusal, modification and delete (E2AP 8.2.1 - 8.2.2)")
    {
    }

  private:
    void DoRun() override
    {
        Rx rx;
        Ptr<OranNtnE2Node> n = MakeNode(&rx, MilliSeconds(10));
        E2Subscription bad = KpmSub(9, MilliSeconds(100));
        bad.ranFunctionId = 42;
        bool badAccepted = true;
        Simulator::Schedule(Seconds(0), [&]() {
            badAccepted = n->HandleSubscriptionRequest(bad);
            n->SubmitKpmMeasurement(Report(1, 12.0));
            n->HandleSubscriptionRequest(KpmSub(1, MilliSeconds(100)));
        });
        // 100 ms period until 1.001 s, then 200 ms (reports at 1.201 ... 3.001); delete at 3.002 s
        Simulator::Schedule(MilliSeconds(1001), [n]() { n->HandleSubscriptionRequest(KpmSub(1, MilliSeconds(200))); });
        Simulator::Schedule(MilliSeconds(3002), [n]() { n->HandleSubscriptionDelete(1); });
        Simulator::Stop(Seconds(5.0));
        Simulator::Run();
        const size_t active = n->GetActiveSubscriptions().size();
        Simulator::Destroy();

        NS_TEST_ASSERT_MSG_EQ(badAccepted, false, "unsupported RAN function refused");
        uint32_t first = 0;
        uint32_t second = 0;
        uint32_t after = 0;
        for (const auto& i : rx.ind)
        {
            const double t = i.originalTimestamp.GetSeconds();
            first += t < 1.001;
            second += t > 1.001 && t < 3.0015;
            after += t > 3.0015;
        }
        NS_TEST_ASSERT_MSG_EQ(first, 10u, "10 reports at 100 ms in the first second");
        NS_TEST_ASSERT_MSG_EQ(second, 10u, "the modified 200 ms period alone: 10 in 2 s");
        NS_TEST_ASSERT_MSG_EQ(after, 0u, "delete stops reporting");
        NS_TEST_ASSERT_MSG_EQ(active, 0u, "no active subscription left");
    }
};

// ---------------------------------------------------------------------------
/// Event-triggered KPM: only radio-valid reports with SINR below the threshold
/// are reported; a report without a radio measurement never triggers.
class OranE2EventTriggerTest : public TestCase
{
  public:
    OranE2EventTriggerTest()
        : TestCase("E2SM-KPM event trigger fires only on measured SINR below threshold")
    {
    }

  private:
    void DoRun() override
    {
        Rx rx;
        Ptr<OranNtnE2Node> n = MakeNode(&rx, MilliSeconds(15));
        Simulator::Schedule(Seconds(0), [n]() { n->HandleSubscriptionRequest(KpmSub(5, Time(0), true, 3.0)); });
        // SINR sweeps 10 -> -10 dB and back; every 5th report has no radio value
        uint32_t expected = 0;
        for (int k = 1; k <= 200; ++k)
        {
            const double sinr = 10.0 - 20.0 * std::abs(std::sin(M_PI * k / 100.0));
            const bool valid = k % 5 != 0;
            expected += valid && sinr < 3.0;
            Simulator::Schedule(MilliSeconds(10 * k), [n, sinr, valid]() {
                n->SubmitKpmMeasurement(Report(1, sinr, valid));
            });
        }
        Simulator::Run();
        Simulator::Destroy();
        NS_TEST_ASSERT_MSG_EQ(rx.ind.size(), expected, "exactly the qualifying reports");
        for (const auto& i : rx.ind)
        {
            NS_TEST_ASSERT_MSG_LT(i.kpmReport.sinr_dB, 3.0, "below the threshold");
            NS_TEST_ASSERT_MSG_EQ(i.kpmReport.radioValid, true, "only measured reports trigger");
        }
        NS_TEST_ASSERT_MSG_GT(expected, 20u, "the sweep crosses the threshold");
    }
};

// ---------------------------------------------------------------------------
/// Store-and-forward over a 2 s feeder outage with a 100 ms periodic report:
/// (a) a large buffer delivers all 20 buffered reports at restoration with
/// their original timestamps; (b) a 15-report buffer keeps the newest 15 and
/// counts 5 drops; (c) maxBufferAge = 1 s keeps only the last second; (d) a
/// subscription that does not batch on visibility drops everything during the
/// outage. Two identical runs give identical delivery sequences.
class OranE2FeederOutageBufferTest : public TestCase
{
  public:
    OranE2FeederOutageBufferTest()
        : TestCase("Feeder outage store-and-forward: original timestamps, overflow, maxBufferAge")
    {
    }

  private:
    struct Out
    {
        std::vector<double> orig;
        std::vector<double> at;
        uint32_t dropped{0};
    };

    static void Drop(uint32_t* d, uint32_t, uint32_t)
    {
        ++*d;
    }

    Out RunOnce(uint32_t bufSize, Time maxAge, bool batch)
    {
        Rx rx;
        Out o;
        Ptr<OranNtnE2Node> n = MakeNode(&rx, MilliSeconds(30));
        n->SetOnBoardBufferSize(bufSize);
        n->TraceConnectWithoutContext("ReportDropped", MakeBoundCallback(&Drop, &o.dropped));
        E2Subscription s = KpmSub(1, MilliSeconds(100));
        s.maxBufferAge = maxAge;
        s.batchOnVisibility = batch;
        Simulator::Schedule(Seconds(0), [n, s]() {
            n->SubmitKpmMeasurement(Report(1, 9.0));
            n->HandleSubscriptionRequest(s);
        });
        Simulator::Schedule(MilliSeconds(1050), [n]() { n->SetFeederLinkAvailable(false); });
        Simulator::Schedule(MilliSeconds(3050), [n]() { n->SetFeederLinkAvailable(true); });
        Simulator::Stop(Seconds(4.0));
        Simulator::Run();
        Simulator::Destroy();
        for (size_t i = 0; i < rx.ind.size(); ++i)
        {
            o.orig.push_back(rx.ind[i].originalTimestamp.GetSeconds());
            o.at.push_back(rx.at[i]);
        }
        return o;
    }

    static uint32_t CountIn(const Out& o, double lo, double hi)
    {
        uint32_t c = 0;
        for (double t : o.orig)
        {
            c += t > lo && t < hi;
        }
        return c;
    }

    void DoRun() override
    {
        const Out big = RunOnce(1000, Time(0), true);
        NS_TEST_ASSERT_MSG_EQ(CountIn(big, 1.05, 3.05), 20u, "all 20 outage reports delivered");
        NS_TEST_ASSERT_MSG_EQ(big.dropped, 0u, "nothing dropped");
        uint32_t lateOk = 0;
        for (size_t i = 0; i < big.orig.size(); ++i)
        {
            if (big.orig[i] > 1.05 && big.orig[i] < 3.05)
            {
                lateOk += std::abs(big.at[i] - (3.05 + 0.030)) < 1e-9;
            }
        }
        NS_TEST_ASSERT_MSG_EQ(lateOk, 20u, "flushed one feeder delay after restoration, timestamps kept");

        const Out small = RunOnce(15, Time(0), true);
        NS_TEST_ASSERT_MSG_EQ(CountIn(small, 1.05, 3.05), 15u, "a 15-report buffer keeps 15");
        NS_TEST_ASSERT_MSG_EQ(small.dropped, 5u, "and drops 5");
        NS_TEST_ASSERT_MSG_EQ(CountIn(small, 1.05, 1.55), 0u, "the oldest are the ones dropped");

        const Out aged = RunOnce(1000, Seconds(1), true);
        NS_TEST_ASSERT_MSG_EQ(CountIn(aged, 1.05, 3.05), 10u, "maxBufferAge 1 s keeps the last second");
        NS_TEST_ASSERT_MSG_EQ(CountIn(aged, 1.05, 2.04), 0u, "older reports are discarded");
        NS_TEST_ASSERT_MSG_EQ(aged.dropped, 10u, "and counted");

        const Out noBatch = RunOnce(1000, Time(0), false);
        NS_TEST_ASSERT_MSG_EQ(CountIn(noBatch, 1.05, 3.05), 0u, "no batching: outage reports lost");
        NS_TEST_ASSERT_MSG_EQ(noBatch.dropped, 20u, "and counted as drops");
        NS_TEST_ASSERT_MSG_EQ(CountIn(noBatch, 3.05, 4.0), 9u, "reporting resumes after restoration");

        const Out again = RunOnce(15, Time(0), true);
        NS_TEST_ASSERT_MSG_EQ((again.orig == small.orig), true, "deterministic delivery sequence");
        NS_TEST_ASSERT_MSG_EQ((again.at == small.at), true, "deterministic delivery times");
    }
};

// ---------------------------------------------------------------------------
/// Cross-layer, packet level: a 2 Mb/s UDP flow over a P2P link is measured
/// by FlowMonitor every 100 ms; the per-window throughput goes into the E2
/// node's KPM report, through a 25 ms feeder link and a 0.5 s feeder outage.
/// Every indication the RIC receives carries exactly the throughput measured
/// in its window, including the buffered ones, and the mean equals the
/// offered IP-layer rate (2.056 Mb/s for 1000-byte payloads).
class OranE2FlowMonitorKpmTest : public TestCase
{
  public:
    OranE2FlowMonitorKpmTest()
        : TestCase("FlowMonitor-measured throughput reaches the RIC intact through outage buffering")
    {
    }

  private:
    void DoRun() override
    {
        NodeContainer nodes;
        nodes.Create(2);
        InternetStackHelper inet;
        inet.Install(nodes);
        PointToPointHelper p2p;
        p2p.SetDeviceAttribute("DataRate", StringValue("20Mbps"));
        p2p.SetChannelAttribute("Delay", StringValue("10ms"));
        NetDeviceContainer d = p2p.Install(nodes);
        Ipv4AddressHelper ip;
        ip.SetBase("10.28.0.0", "255.255.255.252");
        Ipv4InterfaceContainer ifs = ip.Assign(d);
        OnOffHelper onoff("ns3::UdpSocketFactory", InetSocketAddress(ifs.GetAddress(1), 9));
        onoff.SetConstantRate(DataRate("2Mbps"), 1000);
        ApplicationContainer src = onoff.Install(nodes.Get(0));
        src.Start(Seconds(0.0));
        src.Stop(Seconds(4.0));
        PacketSinkHelper ps("ns3::UdpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), 9));
        ps.Install(nodes.Get(1));
        FlowMonitorHelper fmh;
        Ptr<FlowMonitor> fm = fmh.InstallAll();

        Rx rx;
        Ptr<OranNtnE2Node> n = MakeNode(&rx, MilliSeconds(25));
        n->SetPeriodicReporting(false); // event-free: report per submitted measurement
        E2Subscription s = KpmSub(3, Time(0), true, 1e9); // every radio-valid report qualifies
        Simulator::Schedule(Seconds(0), [n, s]() { n->HandleSubscriptionRequest(s); });
        std::map<double, double> measured; // window end -> Mb/s
        uint64_t lastBytes = 0;
        for (int k = 1; k <= 40; ++k)
        {
            Simulator::Schedule(MilliSeconds(100 * k), [&, n]() {
                uint64_t bytes = 0;
                for (const auto& [id, st] : fm->GetFlowStats())
                {
                    bytes += st.rxBytes;
                }
                const double mbps = (bytes - lastBytes) * 8.0 / 0.1 / 1e6;
                lastBytes = bytes;
                E2KpmReport r = Report(1, 15.0);
                r.throughput_Mbps = mbps;
                measured[r.timestamp] = mbps;
                n->SubmitKpmMeasurement(r);
            });
        }
        Simulator::Schedule(MilliSeconds(1550), [n]() { n->SetFeederLinkAvailable(false); });
        Simulator::Schedule(MilliSeconds(2050), [n]() { n->SetFeederLinkAvailable(true); });
        Simulator::Stop(Seconds(4.5));
        Simulator::Run();
        Simulator::Destroy();

        NS_TEST_ASSERT_MSG_EQ(rx.ind.size(), 40u, "every window reported, outage ones buffered");
        uint32_t mismatched = 0;
        uint32_t buffered = 0;
        double sum = 0;
        for (const auto& i : rx.ind)
        {
            auto it = measured.find(i.kpmReport.timestamp);
            mismatched += it == measured.end() || it->second != i.kpmReport.throughput_Mbps;
            buffered += i.isBuffered;
            if (i.kpmReport.timestamp > 0.15 && i.kpmReport.timestamp < 3.95)
            {
                sum += i.kpmReport.throughput_Mbps;
            }
        }
        NS_TEST_ASSERT_MSG_EQ(mismatched, 0u, "the RIC sees the throughput measured in each window");
        NS_TEST_ASSERT_MSG_EQ(buffered, 5u, "the 5 windows inside the outage arrive buffered");
        NS_TEST_ASSERT_MSG_EQ_TOL(sum / 38.0, 2.056, 0.03, "mean KPM throughput = offered IP-layer rate");
    }
};

/**
 * The gym env must expose the action an external agent chose (the Python path
 * steps it through Notify(), so the scenario never sees the container), and
 * the PHY-KPM extractor must report exactly the SINR it was fed for a
 * registered RNTI while an unregistered UE reads as "no data" (sinrMeasured
 * false). Both were silently wrong in the gym handover example until 18 Nov.
 */
class OranGymLastActionAndExtractorFeedTest : public TestCase
{
  public:
    OranGymLastActionAndExtractorFeedTest()
        : TestCase("gym env reports the last action; extractor reports the fed SINR")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<OranNtnGymHandover> env = CreateObject<OranNtnGymHandover>();
        NS_TEST_ASSERT_MSG_EQ(env->GetLastAction(), 0u, "no action yet reads as stay");
        for (uint32_t a : {2u, 0u, 1u})
        {
            Ptr<OpenGymDiscreteContainer> act = CreateObject<OpenGymDiscreteContainer>(4);
            act->SetValue(a);
            env->ExecuteActions(act); // no xApp: nothing is routed, the action is still recorded
            NS_TEST_ASSERT_MSG_EQ(env->GetLastAction(), a, "GetLastAction returns the executed action");
        }

        Ptr<OranNtnPhyKpmExtractor> ex = CreateObject<OranNtnPhyKpmExtractor>();
        ex->SetRadioGeometry(20e6, 7.0);
        const E2KpmReport none = ex->GetRealKpmReport(0);
        NS_TEST_ASSERT_MSG_EQ(none.sinrMeasured, false, "an unfed UE is not labelled measured");
        ex->RegisterRnti(7, 0, 1);
        ex->IngestMeasuredSample(7, 18.25, 125000, 0.08);
        ex->IngestMeasuredSample(99, 3.0, 1000, 0.5); // unknown RNTI: dropped
        const E2KpmReport rep = ex->GetRealKpmReport(0);
        NS_TEST_ASSERT_MSG_EQ(rep.sinrMeasured, true, "a fed UE is labelled measured");
        NS_TEST_ASSERT_MSG_EQ_TOL(rep.sinr_dB, 18.25, 1e-9, "report carries the ingested SINR");
        NS_TEST_ASSERT_MSG_EQ(rep.gnbId, 1u, "serving cell from RegisterRnti");
        // RSRP = SINR + kTB + NF at 20 MHz: -174 + 73.01 + 7 = -93.99 dBm.
        NS_TEST_ASSERT_MSG_EQ_TOL(rep.rsrp_dBm, 18.25 - 93.9897, 1e-3, "RSRP against the configured carrier");
    }
};

// ---------------------------------------------------------------------------
/// Audit 29 Nov 2026 regressions on the E2 node and termination:
///  - a RIC Control cannot cross a feeder link that is down (it used to be
///    scheduled and executed on the satellite one feeder delay later);
///  - E2 node removal releases the node's subscriptions and its indication
///    path (it used to erase the map entry only, so the node kept reporting);
///  - a default-constructed report or subscription has defined members.
class OranE2OutageControlAndRemovalTest : public TestCase
{
  public:
    OranE2OutageControlAndRemovalTest()
        : TestCase("E2: no RC action across a feeder outage; node removal releases subscriptions")
    {
    }

  private:
    void DoRun() override
    {
        E2KpmReport blank;
        E2Subscription blankSub;
        NS_TEST_ASSERT_MSG_EQ(blank.batteryStateOfCharge, 0.0, "report members are initialized");
        NS_TEST_ASSERT_MSG_EQ(blank.inEclipse, false, "report flags are initialized");
        NS_TEST_ASSERT_MSG_EQ(blankSub.eventTrigger, false, "subscription members are initialized");

        Rx rx;
        Ptr<OranNtnE2Node> n = MakeNode(&rx, MilliSeconds(20));
        n->SetPeriodicReporting(false);
        uint32_t executed = 0;
        n->SetRcActionCallback([&executed](E2RcAction) {
            ++executed;
            return true;
        });
        Ptr<OranNtnE2Termination> term = CreateObject<OranNtnE2Termination>();
        term->RegisterE2Node(n);
        uint32_t delivered = 0;
        bool duringOutage = true;
        bool afterOutage = false;
        E2RcAction a{};
        a.actionType = E2RcActionType::BEAM_SWITCH;
        a.targetGnbId = 7;

        Simulator::Schedule(Seconds(0), [&]() {
            const uint32_t id = term->CreateSubscription(7, KpmSub(0, MilliSeconds(100)));
            term->RegisterXappCallback(id, 1, [&delivered](uint32_t, E2Indication) {
                ++delivered;
            });
        });
        Simulator::Schedule(MilliSeconds(100), [n]() { n->SubmitKpmMeasurement(Report(1, 10.0)); });
        Simulator::Schedule(MilliSeconds(200), [n]() { n->SetFeederLinkAvailable(false); });
        Simulator::Schedule(MilliSeconds(250), [&]() { duringOutage = term->RouteRcAction(a); });
        Simulator::Schedule(MilliSeconds(400), [n]() { n->SetFeederLinkAvailable(true); });
        Simulator::Schedule(MilliSeconds(450), [&]() { afterOutage = term->RouteRcAction(a); });
        Simulator::Schedule(MilliSeconds(600), [term]() { term->DeregisterE2Node(7); });
        Simulator::Schedule(MilliSeconds(700), [n]() { n->SubmitKpmMeasurement(Report(1, 11.0)); });
        Simulator::Stop(Seconds(1.0));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(duringOutage, false, "RC action is refused while the feeder is down");
        NS_TEST_ASSERT_MSG_EQ(afterOutage, true, "and routed again once it is back");
        NS_TEST_ASSERT_MSG_EQ(executed, 1u, "only the action sent on a live feeder actuates");
        NS_TEST_ASSERT_MSG_EQ(n->GetRcActionsLostToOutage(), 1u, "the lost action is counted");
        NS_TEST_ASSERT_MSG_EQ(delivered, 1u, "no indication reaches an xApp after node removal");
        NS_TEST_ASSERT_MSG_EQ(n->GetActiveSubscriptions().size(), 0u,
                              "removal deletes the node's subscriptions");
        NS_TEST_ASSERT_MSG_EQ(term->GetSubscriptionCount(), 0u, "and the termination's routes");
        Simulator::Destroy();
    }
};

namespace
{
/// Minimal xApp for the policy checks below: no decisions of its own.
class PolicyProbeXapp : public OranNtnXappBase
{
  public:
    void ProcessKpmReport(const E2KpmReport&) override
    {
    }
    void DecisionCycle() override
    {
    }
    E2Subscription GetRequiredSubscription() const override
    {
        return KpmSub(0, MilliSeconds(100));
    }
};
} // namespace

// ---------------------------------------------------------------------------
/// Audit 29 Nov 2026 regressions on the A1 handover policy check:
///  - a non-finite candidate SINR or TTE does not pass the A1 floors
///    (`NaN < floor` is false, so it used to pass);
///  - the handover-rate cap counts handovers that were routed, not policy
///    checks: a check alone (or a handover the conflict manager then rejects)
///    must not use up the budget.
class OranA1HandoverPolicyAccountingTest : public TestCase
{
  public:
    OranA1HandoverPolicyAccountingTest()
        : TestCase("A1 HO policy: NaN fails the floors; rate cap counts routed handovers only")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<OranNtnNearRtRic> ric = CreateObject<OranNtnNearRtRic>();
        ric->Initialize();
        Ptr<PolicyProbeXapp> x = CreateObject<PolicyProbeXapp>();
        ric->RegisterXapp(x);

        A1NtnPolicy p{};
        p.policyId = 1;
        p.type = A1PolicyType::HO_THRESHOLD;
        p.scope = "global";
        p.active = true;
        p.param1 = 5.0;  // minimum TTE (s)
        p.param2 = -3.0; // minimum SINR (dB)
        p.maxHandoverRate = 2.0;
        ric->HandleA1Policy(p);

        E2RcAction ho{};
        ho.actionType = E2RcActionType::HANDOVER_TRIGGER;
        ho.targetGnbId = 9;
        ho.targetUeId = 1;
        ho.parameter1 = 10.0; // candidate SINR
        ho.parameter2 = 30.0; // candidate TTE

        E2RcAction nanSinr = ho;
        nanSinr.parameter1 = std::nan("");
        E2RcAction nanTte = ho;
        nanTte.parameter2 = std::nan("");
        NS_TEST_ASSERT_MSG_EQ(x->CheckPolicyCompliance(nanSinr), false, "NaN SINR fails the floor");
        NS_TEST_ASSERT_MSG_EQ(x->CheckPolicyCompliance(nanTte), false, "NaN TTE fails the floor");

        for (int i = 0; i < 5; ++i)
        {
            NS_TEST_ASSERT_MSG_EQ(x->CheckPolicyCompliance(ho), true,
                                  "a policy check alone does not consume the rate budget");
        }
        x->NoteHandoverRouted(1);
        NS_TEST_ASSERT_MSG_EQ(x->CheckPolicyCompliance(ho), true, "one routed handover: under cap");
        x->NoteHandoverRouted(1);
        NS_TEST_ASSERT_MSG_EQ(x->CheckPolicyCompliance(ho), false,
                              "two routed handovers in the window reach the cap of 2 per minute");
        // Audit 2: the cap is per UE ("one handover per beam dwell" of a
        // terminal); another UE of the same xApp still has its full budget.
        E2RcAction ho2 = ho;
        ho2.targetUeId = 2;
        NS_TEST_ASSERT_MSG_EQ(x->CheckPolicyCompliance(ho2), true,
                              "UE 2 is not limited by UE 1's handovers");
        ric->Dispose();
        Simulator::Destroy();
    }
};

// ---------------------------------------------------------------------------
/// Audit 29 Nov 2026 (second pass) on routing and RIC bookkeeping:
///  - a handover action with a serving cell is delivered to the SERVING E2
///    node (E2SM-RC Style 3), so that node's feeder state decides delivery;
///  - an E2 node that registers after the xApps started gets their
///    subscriptions;
///  - a rejection because another xApp holds a resource lock is not counted
///    as a conflict (and no unrelated conflict is handed to the xApp).
class OranRcServingRouteLateNodeLockTest : public TestCase
{
  public:
    OranRcServingRouteLateNodeLockTest()
        : TestCase("E2 and RIC: HO routed to serving node; late node subscribed; lock is not a conflict")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<OranNtnNearRtRic> ric = CreateObject<OranNtnNearRtRic>();
        ric->Initialize();
        Ptr<PolicyProbeXapp> x = CreateObject<PolicyProbeXapp>();
        const uint32_t xid = ric->RegisterXapp(x);
        Ptr<OranNtnE2Termination> term = ric->GetE2Termination();

        Rx rx7;
        Rx rx8;
        Ptr<OranNtnE2Node> serving = MakeNode(&rx7, MilliSeconds(20));
        Ptr<OranNtnE2Node> target = MakeNode(&rx8, MilliSeconds(5));
        target->SetNodeId(8);
        uint32_t execServing = 0;
        uint32_t execTarget = 0;
        serving->SetRcActionCallback([&execServing](E2RcAction) {
            ++execServing;
            return true;
        });
        target->SetRcActionCallback([&execTarget](E2RcAction) {
            ++execTarget;
            return true;
        });

        uint32_t subsBefore = 0;
        uint32_t subsAfterLateNode = 0;
        bool hoDuringServingOutage = true;
        bool hoAfter = false;
        bool lockedBeam = true;
        E2RcAction ho{};
        ho.actionType = E2RcActionType::HANDOVER_TRIGGER;
        ho.targetGnbId = 8;
        ho.servingGnbId = 7;
        ho.targetUeId = 1;

        Simulator::Schedule(Seconds(0), [&]() {
            term->RegisterE2Node(serving);
            x->Start();
            subsBefore = term->GetSubscriptionCount();
        });
        // node 8 joins after the xApp started
        Simulator::Schedule(MilliSeconds(50), [&]() {
            term->RegisterE2Node(target);
            subsAfterLateNode = term->GetSubscriptionCount();
        });
        Simulator::Schedule(MilliSeconds(100), [&]() { serving->SetFeederLinkAvailable(false); });
        Simulator::Schedule(MilliSeconds(150), [&]() { hoDuringServingOutage = term->RouteRcAction(ho); });
        Simulator::Schedule(MilliSeconds(200), [&]() { serving->SetFeederLinkAvailable(true); });
        Simulator::Schedule(MilliSeconds(250), [&]() { hoAfter = term->RouteRcAction(ho); });
        Simulator::Schedule(MilliSeconds(400), [&]() {
            ric->GetConflictManager()->LockResource(999, "beam", 8, Seconds(1));
            E2RcAction beam{};
            beam.actionType = E2RcActionType::BEAM_SWITCH;
            beam.targetGnbId = 8;
            beam.targetBeamId = 3;
            lockedBeam = ric->ProcessXappAction(xid, beam);
        });
        Simulator::Stop(Seconds(1.0));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(subsBefore, 1u, "one subscription on the node present at start");
        NS_TEST_ASSERT_MSG_EQ(subsAfterLateNode, 2u, "the late node is subscribed too");
        NS_TEST_ASSERT_MSG_EQ(hoDuringServingOutage, false,
                              "HO is addressed to the serving node, whose feeder is down");
        NS_TEST_ASSERT_MSG_EQ(hoAfter, true, "and routed once the serving feeder is back");
        NS_TEST_ASSERT_MSG_EQ(execServing, 1u, "the serving node executes the handover control");
        NS_TEST_ASSERT_MSG_EQ(execTarget, 0u, "the target node does not receive it");
        NS_TEST_ASSERT_MSG_EQ(lockedBeam, false, "an action on a locked resource is refused");
        NS_TEST_ASSERT_MSG_EQ(ric->GetLockRejectionCount(), 1u, "counted as a lock rejection");
        NS_TEST_ASSERT_MSG_EQ(ric->GetMetrics().totalConflicts, 0u, "not as a conflict");
        ric->Dispose();
        Simulator::Destroy();
    }
};

// ---------------------------------------------------------------------------
/// TN-NTN steering under an A1 HO_THRESHOLD policy (audit 29 Nov 2026, found in
/// the oran-ntn-full-scenario smoke run: 74 of 74 steering actions rejected).
/// The steering handover used to carry the network type and its score in
/// parameter1/parameter2, which the A1 check reads as candidate SINR and TTE,
/// and named no target cell. It now carries the target cell and the measured
/// SINR/TTE of the chosen network. A UE on a weak NTN cell with a strong TN cell
/// is steered and the action is routed; the same situation under a policy whose
/// SINR floor the TN cell does not meet is still rejected as a violation.
class OranSteeringA1PolicyTest : public TestCase
{
  public:
    OranSteeringA1PolicyTest()
        : TestCase("TN-NTN steering HO carries candidate SINR and TTE: routed, real A1 violation rejected")
    {
    }

  private:
    struct Out
    {
        uint32_t violations{0};
        uint32_t routed{0};
        uint32_t executed{0};
        uint32_t executedTarget{0};
    };

    static Out Run(double sinrFloorDb)
    {
        Out o;
        Ptr<OranNtnNearRtRic> ric = CreateObject<OranNtnNearRtRic>();
        ric->Initialize();
        Ptr<OranNtnE2Termination> term = ric->GetE2Termination();
        Rx rxN;
        Rx rxT;
        Ptr<OranNtnE2Node> ntn = MakeNode(&rxN, MilliSeconds(5)); // gNB 7, NTN
        ntn->SetPeriodicReporting(false);
        Ptr<OranNtnE2Node> tn = MakeNode(&rxT, MilliSeconds(1));
        tn->SetNodeId(20);
        tn->SetIsNtn(false);
        tn->SetPeriodicReporting(false);
        auto count = [&o](E2RcAction a) {
            ++o.executed;
            o.executedTarget = a.targetGnbId;
            return true;
        };
        ntn->SetRcActionCallback(count);
        tn->SetRcActionCallback(count);
        term->RegisterE2Node(ntn);
        term->RegisterE2Node(tn);

        Ptr<OranNtnXappTnNtnSteering> x = CreateObject<OranNtnXappTnNtnSteering>();
        ric->RegisterXapp(x);

        A1NtnPolicy p{};
        p.policyId = 1;
        p.type = A1PolicyType::HO_THRESHOLD;
        p.scope = "global";
        p.active = true;
        p.param1 = 5.0;         // minimum TTE (s)
        p.param2 = sinrFloorDb; // minimum SINR (dB)
        ric->HandleA1Policy(p);

        Simulator::Schedule(MilliSeconds(1), [x]() { x->Start(); });
        // Measured reports of UE 1 on both networks: weak NTN, strong TN.
        Simulator::Schedule(MilliSeconds(10), [x]() {
            E2KpmReport n = Report(1, 1.0);
            n.gnbId = 7;
            n.isNtn = true;
            n.tte_s = 120.0;
            n.prbUtilization = 0.5;
            x->HandleKpmIndication(1, n);
            E2KpmReport t = Report(1, 18.0);
            t.gnbId = 20;
            t.isNtn = false;
            t.prbUtilization = 0.2;
            t.throughput_Mbps = 50.0;
            x->HandleKpmIndication(2, t);
        });
        Simulator::Stop(Seconds(2.0));
        Simulator::Run();
        o.violations = ric->GetMetrics().totalPolicyViolations;
        o.routed = term->GetTotalActionsRouted();
        ric->Dispose();
        Simulator::Destroy();
        return o;
    }

    void DoRun() override
    {
        const Out ok = Run(-3.0);
        NS_TEST_ASSERT_MSG_EQ(ok.violations, 0u, "a measured 18 dB TN candidate passes a -3 dB floor");
        NS_TEST_ASSERT_MSG_GT(ok.routed, 0u, "the steering handover is routed");
        NS_TEST_ASSERT_MSG_GT(ok.executed, 0u, "and executed by an E2 node");
        NS_TEST_ASSERT_MSG_EQ(ok.executedTarget, 20u, "it names the TN cell as target");

        const Out bad = Run(25.0);
        NS_TEST_ASSERT_MSG_GT(bad.violations, 0u, "an 18 dB candidate under a 25 dB floor is a violation");
        NS_TEST_ASSERT_MSG_EQ(bad.routed, 0u, "and nothing is routed");
        NS_TEST_ASSERT_MSG_EQ(bad.executed, 0u, "nor executed");
    }
};

class OranNtnInDepthTestSuite : public TestSuite
{
  public:
    OranNtnInDepthTestSuite()
        : TestSuite("oran-ntn-indepth", Type::UNIT)
    {
        AddTestCase(new OranE2PeriodicKpmTest, Duration::QUICK);
        AddTestCase(new OranE2SubscriptionLifecycleTest, Duration::QUICK);
        AddTestCase(new OranE2EventTriggerTest, Duration::QUICK);
        AddTestCase(new OranE2FeederOutageBufferTest, Duration::QUICK);
        AddTestCase(new OranE2FlowMonitorKpmTest, Duration::QUICK);
        AddTestCase(new OranGymLastActionAndExtractorFeedTest, Duration::QUICK);
        AddTestCase(new OranE2OutageControlAndRemovalTest, Duration::QUICK);
        AddTestCase(new OranA1HandoverPolicyAccountingTest, Duration::QUICK);
        AddTestCase(new OranRcServingRouteLateNodeLockTest, Duration::QUICK);
        AddTestCase(new OranSteeringA1PolicyTest, Duration::QUICK);
    }
};

static OranNtnInDepthTestSuite g_oranNtnInDepthTestSuite;
