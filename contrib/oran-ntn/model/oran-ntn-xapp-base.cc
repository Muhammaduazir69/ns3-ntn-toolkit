/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-only
 * Author: Muhammad Uzair
 */

#include "oran-ntn-xapp-base.h"

#include "oran-ntn-near-rt-ric.h"

#include <ns3/log.h>
#include <ns3/simulator.h>
#include <ns3/uinteger.h>

#include <chrono>
#include <cmath>
#include <limits>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("OranNtnXappBase");
NS_OBJECT_ENSURE_REGISTERED(OranNtnXappBase);

TypeId
OranNtnXappBase::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::OranNtnXappBase")
            .SetParent<Object>()
            .SetGroupName("OranNtn")
            .AddAttribute("DecisionInterval",
                          "Interval between decision cycles",
                          TimeValue(MilliSeconds(100)),
                          MakeTimeAccessor(&OranNtnXappBase::m_decisionInterval),
                          MakeTimeChecker())
            .AddAttribute("MaxReportsPerGnb",
                          "Maximum KPM reports stored per gNB",
                          UintegerValue(100),
                          MakeUintegerAccessor(&OranNtnXappBase::m_maxReportsPerGnb),
                          MakeUintegerChecker<uint32_t>())
            .AddAttribute("DataRetentionWindow",
                          "How long to keep KPM data",
                          TimeValue(Seconds(60)),
                          MakeTimeAccessor(&OranNtnXappBase::m_dataRetentionWindow),
                          MakeTimeChecker())
            .AddTraceSource("ActionSubmitted",
                            "An RC action was submitted to the RIC",
                            MakeTraceSourceAccessor(&OranNtnXappBase::m_actionSubmitted),
                            "ns3::OranNtnXappBase::ActionTracedCallback")
            .AddTraceSource("ActionResult",
                            "Result of an RC action submission",
                            MakeTraceSourceAccessor(&OranNtnXappBase::m_actionResult),
                            "ns3::OranNtnXappBase::ActionResultTracedCallback")
            .AddTraceSource("ConflictEncountered",
                            "This xApp's action conflicted with another",
                            MakeTraceSourceAccessor(&OranNtnXappBase::m_conflictEncountered),
                            "ns3::OranNtnXappBase::ConflictTracedCallback")
            .AddTraceSource("DecisionConfidence",
                            "Confidence of each decision made",
                            MakeTraceSourceAccessor(&OranNtnXappBase::m_decisionConfidence),
                            "ns3::OranNtnXappBase::ConfidenceTracedCallback");
    return tid;
}

OranNtnXappBase::OranNtnXappBase()
    : m_maxReportsPerGnb(100),
      m_dataRetentionWindow(Seconds(60)),
      m_xappId(0),
      m_xappName("unnamed"),
      m_priority(128),
      m_state(XappState::REGISTERED),
      m_decisionInterval(MilliSeconds(100))
{
    NS_LOG_FUNCTION(this);
    m_metrics = {};
}

OranNtnXappBase::~OranNtnXappBase()
{
    NS_LOG_FUNCTION(this);
}

void
OranNtnXappBase::DoDispose()
{
    NS_LOG_FUNCTION(this);
    Simulator::Cancel(m_decisionEvent);
    m_kpmDatabase.clear();
    m_ric = nullptr;
    Object::DoDispose();
}

// ---- Identity ----

void
OranNtnXappBase::SetXappId(uint32_t id)
{
    m_xappId = id;
}

void
OranNtnXappBase::SetXappName(const std::string& name)
{
    m_xappName = name;
}

void
OranNtnXappBase::SetPriority(uint8_t priority)
{
    m_priority = priority;
}

uint32_t
OranNtnXappBase::GetXappId() const
{
    return m_xappId;
}

std::string
OranNtnXappBase::GetXappName() const
{
    return m_xappName;
}

uint8_t
OranNtnXappBase::GetPriority() const
{
    return m_priority;
}

XappState
OranNtnXappBase::GetState() const
{
    return m_state;
}

XappMetrics
OranNtnXappBase::GetMetrics() const
{
    return m_metrics;
}

// ---- Lifecycle ----

void
OranNtnXappBase::Start()
{
    NS_LOG_FUNCTION(this << m_xappName);
    m_state = XappState::RUNNING;

    SetupSubscriptions();

    // Start decision cycle
    m_decisionEvent = Simulator::Schedule(m_decisionInterval,
                                           &OranNtnXappBase::DecisionCycleWrapper,
                                           this);

    NS_LOG_INFO("xApp " << m_xappName << " (id=" << m_xappId << ") started"
                << " with decision interval " << m_decisionInterval.As(Time::MS));
}

void
OranNtnXappBase::Stop()
{
    NS_LOG_FUNCTION(this << m_xappName);
    m_state = XappState::DEREGISTERED;
    Simulator::Cancel(m_decisionEvent);

    // Delete subscriptions
    if (m_ric)
    {
        auto e2term = m_ric->GetE2Termination();
        for (uint32_t subId : m_subscriptionIds)
        {
            e2term->DeleteSubscription(subId);
        }
    }
    m_subscriptionIds.clear();
    m_subscribedNodes.clear();

    NS_LOG_INFO("xApp " << m_xappName << " stopped. Metrics: "
                << m_metrics.totalDecisions << " decisions, "
                << m_metrics.successfulActions << " routed actions, "
                << m_metrics.actuatedActions << " actuated");
}

void
OranNtnXappBase::Suspend()
{
    NS_LOG_FUNCTION(this);
    m_state = XappState::SUSPENDED;
    Simulator::Cancel(m_decisionEvent);
}

void
OranNtnXappBase::Resume()
{
    NS_LOG_FUNCTION(this);
    m_state = XappState::RUNNING;
    m_decisionEvent = Simulator::Schedule(m_decisionInterval,
                                           &OranNtnXappBase::DecisionCycleWrapper,
                                           this);
}

void
OranNtnXappBase::SetRic(Ptr<OranNtnNearRtRic> ric)
{
    m_ric = ric;
}

// ---- E2 data ingestion ----

void
OranNtnXappBase::HandleKpmIndication(uint32_t subscriptionId,
                                       const E2KpmReport& report)
{
    NS_LOG_FUNCTION(this << subscriptionId << report.gnbId);

    // Same rule as the near-RT RIC router, for the local-delivery path: no radio measurement, no
    // input to radio decisions (see E2KpmReport::radioValid).
    if (!report.radioValid)
    {
        return;
    }

    auto& gnbReports = m_kpmDatabase[report.gnbId];
    gnbReports.push_back(report);

    // Trim to max size
    while (gnbReports.size() > m_maxReportsPerGnb)
    {
        gnbReports.pop_front();
    }

    // Call subclass processing
    ProcessKpmReport(report);
}

E2KpmReport
OranNtnXappBase::GetLatestReport(uint32_t gnbId) const
{
    auto it = m_kpmDatabase.find(gnbId);
    if (it != m_kpmDatabase.end() && !it->second.empty())
    {
        return it->second.back();
    }
    return E2KpmReport{};
}

std::vector<E2KpmReport>
OranNtnXappBase::GetReportsInWindow(Time window) const
{
    std::vector<E2KpmReport> result;
    double now = Simulator::Now().GetSeconds();
    double windowSec = window.GetSeconds();

    for (const auto& [gnbId, reports] : m_kpmDatabase)
    {
        for (const auto& r : reports)
        {
            if (now - r.timestamp <= windowSec)
            {
                result.push_back(r);
            }
        }
    }
    return result;
}

std::vector<E2KpmReport>
OranNtnXappBase::GetUeReportsInWindow(uint32_t ueId, Time window) const
{
    std::vector<E2KpmReport> result;
    double now = Simulator::Now().GetSeconds();
    double windowSec = window.GetSeconds();

    for (const auto& [gnbId, reports] : m_kpmDatabase)
    {
        for (const auto& r : reports)
        {
            if (r.ueId == ueId && (now - r.timestamp) <= windowSec)
            {
                result.push_back(r);
            }
        }
    }
    return result;
}

void
OranNtnXappBase::SetUeServingCell(uint32_t ueId, uint32_t gnbId)
{
    m_ueServingCell[ueId] = gnbId;
}

bool
OranNtnXappBase::GetUeServingCell(uint32_t ueId, uint32_t& gnbId) const
{
    auto it = m_ueServingCell.find(ueId);
    if (it == m_ueServingCell.end())
    {
        return false;
    }
    gnbId = it->second;
    return true;
}

E2KpmReport
OranNtnXappBase::GetUeServingReport(uint32_t ueId, Time window, bool& found) const
{
    found = false;
    E2KpmReport serving{};
    uint32_t servingGnb = 0;
    bool haveServing = GetUeServingCell(ueId, servingGnb);

    // Pass 1: newest report from the KNOWN serving cell.
    // Pass 2 (fallback): newest report from any cell — by timestamp, never by
    // gnbId map order.
    double bestServingTs = -std::numeric_limits<double>::infinity();
    double bestAnyTs = -std::numeric_limits<double>::infinity();
    E2KpmReport newestAny{};
    bool haveAny = false;
    double now = Simulator::Now().GetSeconds();
    double windowSec = window.GetSeconds();

    for (const auto& [gnbId, reports] : m_kpmDatabase)
    {
        for (const auto& r : reports)
        {
            if (r.ueId != ueId || (now - r.timestamp) > windowSec)
            {
                continue;
            }
            if (r.timestamp > bestAnyTs)
            {
                bestAnyTs = r.timestamp;
                newestAny = r;
                haveAny = true;
            }
            if (haveServing && gnbId == servingGnb && r.timestamp > bestServingTs)
            {
                bestServingTs = r.timestamp;
                serving = r;
                found = true;
            }
        }
    }

    if (found)
    {
        return serving;
    }
    // Serving cell unknown or has no report in window: newest report overall.
    found = haveAny;
    return newestAny;
}

// ---- A1 policy ----

std::vector<A1Policy>
OranNtnXappBase::GetApplicablePolicies() const
{
    std::vector<A1Policy> result;
    if (m_ric)
    {
        auto a1Adapter = m_ric->GetA1Adapter();
        auto policies = a1Adapter->GetActivePolicies();
        for (const auto& p : policies)
        {
            result.push_back(p);
        }
    }
    return result;
}

bool
OranNtnXappBase::CheckSlicePolicyCompliance(const E2RcAction& action,
                                            const std::vector<A1NtnPolicy>& policies) const
{
    // ORAN-07. A1 slice policies carry the TS 22.261 SLA the slice was admitted
    // under: param1 = minimum throughput (Mbit/s), param2 = maximum latency
    // (ms), param3 = reliability target. A PRB-allocation action that starves
    // the slice cannot honour any of them, so the check that is both meaningful
    // and decidable from the action alone is the allocation itself.
    //
    // Action semantics (see the slice-manager xApp): parameter1 = target PRB
    // share in [0,1] for the slice named by action.targetSliceId.
    const double requestedShare = action.parameter1;
    const std::string scope = "slice:" + std::to_string(static_cast<int>(action.targetSliceId));

    for (const auto& policy : policies)
    {
        if (policy.type != A1PolicyType::SLICE_SLA || !policy.active)
        {
            continue;
        }
        // Match the policy scoped to this slice; a global slice policy applies
        // to all of them.
        if (policy.scope != scope && policy.scope != "global")
        {
            continue;
        }
        // A slice with a positive minimum throughput cannot meet it on zero
        // resources. This is deliberately the weakest defensible test: turning
        // a Mbit/s floor into a PRB count needs the spectral efficiency the
        // action does not carry, and inventing one here would be a fabricated
        // number in an enforcement path.
        if (policy.param1 > 0.0 && requestedShare <= 0.0)
        {
            NS_LOG_INFO("xApp " << m_xappName << ": SLICE_PRB_ALLOCATION rejected -- slice "
                        << static_cast<int>(action.targetSliceId)
                        << " has an A1 SLA requiring " << policy.param1
                        << " Mbit/s but the action allocates no resources (policy "
                        << policy.policyId << ")");
            return false;
        }
        // A share outside [0,1] is not an allocation at all.
        if (requestedShare < 0.0 || requestedShare > 1.0)
        {
            NS_LOG_INFO("xApp " << m_xappName << ": SLICE_PRB_ALLOCATION rejected -- share "
                        << requestedShare << " is outside [0,1] (policy " << policy.policyId
                        << ")");
            return false;
        }
    }
    return true;
}

bool
OranNtnXappBase::CheckPolicyCompliance(const E2RcAction& action) const
{
    if (!m_ric)
    {
        return true;
    }

    auto a1Adapter = m_ric->GetA1Adapter();
    auto policies = a1Adapter->GetActivePolicies();

    // ORAN-07. This used to be a bare early return: every action that was not a
    // HANDOVER_TRIGGER was approved unconditionally, so of the eleven
    // A1PolicyType values only HO_THRESHOLD was ever evaluated. Slice SLA
    // policies - which the helper generates for every slice through
    // GenerateSlicePolicies - governed nothing, and no action could ever violate
    // them, which is why the violation counter for those types was structurally
    // zero rather than merely low.
    //
    // A SLICE_PRB_ALLOCATION action is now checked against the SLICE_SLA policy
    // scoped to the slice it targets. The other action types still have no
    // governing policy semantics defined; they are approved, but that is stated
    // here rather than hidden behind an early return, so the next person can see
    // what is and is not enforced.
    if (action.actionType == E2RcActionType::SLICE_PRB_ALLOCATION)
    {
        return CheckSlicePolicyCompliance(action, policies);
    }
    if (action.actionType != E2RcActionType::HANDOVER_TRIGGER)
    {
        return true;
    }

    const Time now = Simulator::Now();

    for (const auto& policy : policies)
    {
        if (policy.type != A1PolicyType::HO_THRESHOLD || !policy.active)
        {
            continue;
        }

        // Action semantics (see OranNtnXappHoPredict::BuildAction):
        //   parameter1 = candidate-cell SINR (dB)
        //   parameter2 = candidate-cell TTE (s)
        // Policy semantics (see OranNtnA1PolicyManager::GenerateOrbitAwarePolicies):
        //   param1 = minimum acceptable TTE (s)
        //   param2 = minimum acceptable SINR threshold (dB)
        const double candSinrDb = action.parameter1;
        const double candTteS = action.parameter2;

        // (1) SINR-threshold check: reject a HO onto a target below the A1 SINR
        //     floor (would trade a working link for a weaker one).
        //     Written as !(x >= floor) so a non-finite candidate value (a
        //     neighbor report with no measurement yet carries NaN) is rejected
        //     instead of passing: `NaN < floor` is false.
        if (!(candSinrDb >= policy.param2))
        {
            NS_LOG_INFO("xApp " << m_xappName << ": HANDOVER_TRIGGER rejected -- "
                        "candidate SINR " << candSinrDb << " dB < A1 threshold "
                        << policy.param2 << " dB (policy " << policy.policyId << ")");
            return false;
        }

        // (2) TTE-threshold check: reject a HO onto a target that will not stay
        //     in coverage long enough (candidate TTE below the A1 minimum).
        if (!(candTteS >= policy.param1))
        {
            NS_LOG_INFO("xApp " << m_xappName << ": HANDOVER_TRIGGER rejected -- "
                        "candidate TTE " << candTteS << " s < A1 minimum "
                        << policy.param1 << " s (policy " << policy.policyId << ")");
            return false;
        }

        // (3) HO-rate check: enforce A1NtnPolicy::maxHandoverRate (HO per minute)
        //     over a sliding 60 s window of handovers the RIC actually routed
        //     (recorded by NoteHandoverRouted, after conflict resolution).
        //     The cap applies PER UE. GenerateOrbitAwarePolicies derives it as
        //     60 / beam dwell ("one handover per dwell"), a property of one
        //     terminal crossing beams. It used to be enforced on ONE window
        //     shared by every UE of the xApp, so 30 UEs together were allowed
        //     7.3 handovers per minute: oran-ntn-full-scenario rejected 831
        //     of 842 ho-predict handovers as "rate cap reached".
        if (policy.maxHandoverRate > 0.0)
        {
            const Time window = Seconds(60.0);
            auto& times = m_recentHoTimes[action.targetUeId];
            while (!times.empty() && (now - times.front()) > window)
            {
                times.pop_front();
            }
            if (static_cast<double>(times.size()) >= policy.maxHandoverRate)
            {
                NS_LOG_INFO("xApp " << m_xappName << ": HANDOVER_TRIGGER rejected -- "
                            "HO rate of UE " << action.targetUeId << " " << times.size()
                            << "/min reached A1 cap " << policy.maxHandoverRate
                            << "/min (policy " << policy.policyId << ")");
                return false;
            }
        }
    }

    // Compliant with every HO_THRESHOLD policy. The handover is NOT recorded
    // here: this check runs before conflict resolution and routing, and a
    // handover the conflict manager then rejects never happened, so it must not
    // consume the A1 rate budget. The near-RT RIC calls NoteHandoverRouted once
    // the action is routed.
    //
    // Scope note: HO_THRESHOLD policies are applied whatever their scope
    // ("plane:<n>" from GenerateOrbitAwarePolicies), because an RC action does
    // not carry the orbital plane of its target. The strictest active policy
    // therefore governs every handover.
    return true;
}

void
OranNtnXappBase::NoteHandoverRouted(uint32_t ueId)
{
    // Sliding 60 s window for the A1 maxHandoverRate cap. Pruned on every
    // routed handover so the deque stays bounded even when no policy carries a
    // rate cap.
    const Time now = Simulator::Now();
    auto& times = m_recentHoTimes[ueId];
    while (!times.empty() && (now - times.front()) > Seconds(60.0))
    {
        times.pop_front();
    }
    times.push_back(now);
}

// ---- RC action submission ----

bool
OranNtnXappBase::SubmitAction(const E2RcAction& action)
{
    NS_LOG_FUNCTION(this << m_xappName << static_cast<uint8_t>(action.actionType));

    m_actionSubmitted(m_xappId, action);

    if (!m_ric)
    {
        NS_LOG_WARN("xApp " << m_xappName << ": No RIC connected, action dropped");
        m_metrics.failedActions++;
        m_actionResult(m_xappId, action, false);
        return false;
    }

    bool success = m_ric->ProcessXappAction(m_xappId, action);

    if (success)
    {
        // ORAN-13: this counts ROUTING acceptance, which is what
        // ProcessXappAction returns. Actuation is counted separately through
        // RecordActuation, because the two genuinely differ whenever no
        // actuator is wired for an action type.
        m_metrics.successfulActions++;
    }
    else
    {
        m_metrics.failedActions++;
    }

    m_actionResult(m_xappId, action, success);
    return success;
}

// ---- Conflict handling ----

void
OranNtnXappBase::HandleConflict(const XappConflict& conflict)
{
    NS_LOG_FUNCTION(this << m_xappName);
    m_metrics.conflictsEncountered++;

    if (conflict.winnerId == m_xappId)
    {
        m_metrics.conflictsWon++;
    }

    m_conflictEncountered(m_xappId, conflict);
}

// ---- Decision cycle ----

void
OranNtnXappBase::SetDecisionInterval(Time interval)
{
    m_decisionInterval = interval;
}

Time
OranNtnXappBase::GetDecisionInterval() const
{
    return m_decisionInterval;
}

// ---- Helpers ----

E2RcAction
OranNtnXappBase::BuildAction(E2RcActionType type, uint32_t targetGnb,
                               uint32_t targetUe, double confidence) const
{
    E2RcAction action;
    action.timestamp = Simulator::Now().GetSeconds();
    action.xappId = m_xappId;
    action.xappName = m_xappName;
    action.actionType = type;
    action.targetGnbId = targetGnb;
    action.targetUeId = targetUe;
    // Handover control goes to the E2 node serving the UE (E2SM-RC Style 3),
    // so carry the serving cell when this xApp knows it.
    if (type == E2RcActionType::HANDOVER_TRIGGER || type == E2RcActionType::HANDOVER_CANCEL)
    {
        uint32_t serving = 0;
        if (targetUe != 0 && GetUeServingCell(targetUe, serving))
        {
            action.servingGnbId = serving;
        }
    }
    action.targetBeamId = 0;
    action.targetSliceId = 0;
    action.confidence = confidence;
    action.parameter1 = 0.0;
    action.parameter2 = 0.0;
    action.executed = false;
    return action;
}

void
OranNtnXappBase::RecordDecision(bool success, double confidence, double latency_ms)
{
    m_metrics.totalDecisions++;
    double n = static_cast<double>(m_metrics.totalDecisions);

    // Confidence: averaged over the decisions that carry one. An xApp without a
    // calibrated confidence passes NaN; nine xApps used to pass a constant
    // (0.80 ... 1.0) that the metrics file then reported as an average.
    if (std::isfinite(confidence))
    {
        const double k = static_cast<double>(++m_metrics.confidenceSamples);
        m_metrics.avgConfidence = m_metrics.avgConfidence * ((k - 1) / k) + confidence / k;
    }

    // Latency: a caller that did not time its own decision (latency_ms <= 0)
    // gets the measured wall-clock time of the decision cycle it ran in, so
    // every decision has a measured latency instead of 0.
    if (latency_ms <= 0.0 && m_cycleStartNs != 0)
    {
        const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                std::chrono::steady_clock::now().time_since_epoch())
                                .count();
        latency_ms = (now - m_cycleStartNs) / 1e6;
    }
    m_metrics.avgDecisionLatency_ms =
        m_metrics.avgDecisionLatency_ms * ((n - 1) / n) + latency_ms / n;
    if (latency_ms > 0.0)
    {
        m_metrics.decisionLatencies_ms.push_back(latency_ms);
    }

    m_decisionConfidence(m_xappId, confidence);
}

void
OranNtnXappBase::DecisionCycleWrapper()
{
    if (m_state != XappState::RUNNING)
    {
        return;
    }

    m_cycleStartNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
                         std::chrono::steady_clock::now().time_since_epoch())
                         .count();
    DecisionCycle();
    m_cycleStartNs = 0;

    m_decisionEvent = Simulator::Schedule(m_decisionInterval,
                                           &OranNtnXappBase::DecisionCycleWrapper,
                                           this);
}

void
OranNtnXappBase::SetupSubscriptions()
{
    if (!m_ric)
    {
        return;
    }

    auto e2term = m_ric->GetE2Termination();

    // Subscribe to all connected E2 nodes. Nodes that register later are
    // subscribed through SubscribeToNode, called by the near-RT RIC.
    auto nodeIds = e2term->GetConnectedNodeIds();
    for (uint32_t gnbId : nodeIds)
    {
        SubscribeToNode(gnbId);
    }

    NS_LOG_INFO("xApp " << m_xappName << ": Created " << m_subscriptionIds.size()
                << " E2 subscriptions across " << nodeIds.size() << " nodes");
}

void
OranNtnXappBase::SubscribeToNode(uint32_t gnbId)
{
    if (!m_ric || m_state != XappState::RUNNING)
    {
        return;
    }
    auto e2term = m_ric->GetE2Termination();
    auto known = m_subscribedNodes.find(gnbId);
    if (known != m_subscribedNodes.end() && e2term->HasSubscription(known->second))
    {
        return; // already subscribed (a removed node's subscription is gone)
    }
    E2Subscription sub = GetRequiredSubscription();
    uint32_t subId = e2term->CreateSubscription(gnbId, sub);
    if (subId > 0)
    {
        m_subscriptionIds.push_back(subId);
        m_subscribedNodes[gnbId] = subId;

        // Register callback so E2 indications route to this xApp
        e2term->RegisterXappCallback(subId,
                                     m_xappId,
                                     MakeCallback(&OranNtnXappBase::HandleIndicationFromE2, this));
    }
}

void
OranNtnXappBase::HandleIndicationFromE2(uint32_t xappId, E2Indication indication)
{
    if (indication.ranFunctionId == 2) // KPM
    {
        HandleKpmIndication(indication.subscriptionId, indication.kpmReport);
    }
}

} // namespace ns3
