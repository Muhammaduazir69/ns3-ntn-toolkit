/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-only
 * Author: Muhammad Uzair
 *
 * Gymnasium Environment for Handover xApp
 */

#include "oran-ntn-gym-handover.h"

#include "oran-ntn-sat-bridge.h"
#include "oran-ntn-xapp-ho-predict.h"

#include <ns3/container.h>
#include <ns3/double.h>
#include <ns3/log.h>
#include <ns3/simulator.h>
#include <ns3/spaces.h>
#include <ns3/boolean.h>
#include <ns3/uinteger.h>

#include <algorithm>
#include <cmath>
#include <sstream>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("OranNtnGymHandover");
NS_OBJECT_ENSURE_REGISTERED(OranNtnGymHandover);

TypeId
OranNtnGymHandover::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::OranNtnGymHandover")
            .SetParent<OpenGymEnv>()
            .SetGroupName("OranNtn")
            .AddConstructor<OranNtnGymHandover>()
            .AddAttribute("MaxCandidates",
                          "Maximum number of handover candidate cells",
                          UintegerValue(4),
                          MakeUintegerAccessor(&OranNtnGymHandover::m_maxCandidates),
                          MakeUintegerChecker<uint32_t>(1, 16))
            .AddAttribute("MaxSteps",
                          "Maximum number of steps per episode",
                          UintegerValue(1000),
                          MakeUintegerAccessor(&OranNtnGymHandover::m_maxSteps),
                          MakeUintegerChecker<uint32_t>())
            .AddAttribute("SinrImprovementWeight",
                          "Reward weight for SINR improvement after HO",
                          DoubleValue(1.0),
                          MakeDoubleAccessor(&OranNtnGymHandover::m_sinrImprovementWeight),
                          MakeDoubleChecker<double>())
            .AddAttribute("PingPongPenaltyWeight",
                          "Penalty weight for ping-pong handovers",
                          DoubleValue(-5.0),
                          MakeDoubleAccessor(&OranNtnGymHandover::m_pingPongPenaltyWeight),
                          MakeDoubleChecker<double>())
            .AddAttribute("HoCostWeight",
                          "Cost weight for executing a handover",
                          DoubleValue(-0.5),
                          MakeDoubleAccessor(&OranNtnGymHandover::m_hoCostWeight),
                          MakeDoubleChecker<double>())
            .AddAttribute("TteBonusWeight",
                          "Reward weight for TTE improvement",
                          DoubleValue(0.1),
                          MakeDoubleAccessor(&OranNtnGymHandover::m_tteBonusWeight),
                          MakeDoubleChecker<double>())
            .AddAttribute("MeasuredFeatures",
                          "Wave 2 M2: feature 5 is the best neighbour's RRC-measured RSRP minus "
                          "the serving cell's (dB, TS 38.331 measResults) instead of a candidate "
                          "SINR; non-measured features (NaN) are exported as 0.",
                          BooleanValue(false),
                          MakeBooleanAccessor(&OranNtnGymHandover::m_measuredFeatures),
                          MakeBooleanChecker())
            .AddAttribute("GoodputReward",
                          "Wave 2 M2: reward = GoodputWeight x measured serving goodput (Mb/s, "
                          "delivered bytes of the last KPM period) + HO cost + ping-pong penalty, "
                          "instead of the SINR/TTE delta.",
                          BooleanValue(false),
                          MakeBooleanAccessor(&OranNtnGymHandover::m_goodputReward),
                          MakeBooleanChecker())
            .AddAttribute("GoodputWeight",
                          "Reward per Mb/s of measured goodput (GoodputReward)",
                          DoubleValue(0.2),
                          MakeDoubleAccessor(&OranNtnGymHandover::m_goodputWeight),
                          MakeDoubleChecker<double>())
            .AddAttribute("ElevationContinuityWeight",
                          "Reward weight for elevation angle continuity",
                          DoubleValue(0.05),
                          MakeDoubleAccessor(&OranNtnGymHandover::m_elevationContinuityWeight),
                          MakeDoubleChecker<double>());
    return tid;
}

OranNtnGymHandover::OranNtnGymHandover()
    : m_xapp(nullptr),
      m_satBridge(nullptr),
      m_maxCandidates(4),
      m_currentUeId(0),
      m_preActionSinr(0.0),
      m_postActionSinr(0.0),
      m_preActionTte(0.0),
      m_postActionTte(0.0),
      m_pingPongDetected(false),
      m_handoverExecuted(false),
      m_hoLeadTime(0.0),
      m_stepCount(0),
      m_maxSteps(1000),
      m_cumulativeReward(0.0),
      m_sinrImprovementWeight(1.0),
      m_pingPongPenaltyWeight(-5.0),
      m_hoCostWeight(-0.5),
      m_tteBonusWeight(0.1),
      m_elevationContinuityWeight(0.05)
{
    NS_LOG_FUNCTION(this);
}

OranNtnGymHandover::~OranNtnGymHandover()
{
    NS_LOG_FUNCTION(this);
}

void
OranNtnGymHandover::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_xapp = nullptr;
    m_satBridge = nullptr;
    OpenGymEnv::DoDispose();
}

void
OranNtnGymHandover::SetXapp(Ptr<OranNtnXappHoPredict> xapp)
{
    NS_LOG_FUNCTION(this << xapp);
    m_xapp = xapp;
}

void
OranNtnGymHandover::SetSatBridge(Ptr<OranNtnSatBridge> bridge)
{
    NS_LOG_FUNCTION(this << bridge);
    m_satBridge = bridge;
}

void
OranNtnGymHandover::SetMaxCandidates(uint32_t n)
{
    NS_LOG_FUNCTION(this << n);
    m_maxCandidates = n;
}

void
OranNtnGymHandover::SetCurrentUe(uint32_t ueId)
{
    NS_LOG_FUNCTION(this << ueId);
    m_currentUeId = ueId;
}

void
OranNtnGymHandover::UpdatePostAction(double newSinr, double newTte, bool pingPongDetected)
{
    NS_LOG_FUNCTION(this << newSinr << newTte << pingPongDetected);
    m_postActionSinr = newSinr;
    m_postActionTte = newTte;
    m_pingPongDetected = pingPongDetected;
}

// ---------------------------------------------------------------------------
// OpenGymEnv interface
// ---------------------------------------------------------------------------

Ptr<OpenGymSpace>
OranNtnGymHandover::GetActionSpace()
{
    NS_LOG_FUNCTION(this);
    // Action 0 = stay, 1..maxCandidates = handover to candidate i
    return CreateObject<OpenGymDiscreteSpace>(m_maxCandidates + 1);
}

Ptr<OpenGymSpace>
OranNtnGymHandover::GetObservationSpace()
{
    NS_LOG_FUNCTION(this);
    // 12 features: servingSinr, servingTte, servingElevation, servingDoppler,
    //              sinrSlope, bestCandSinr, bestCandTte, bestCandElevation,
    //              timeSinceLastHo, recentHoCount, prbUtil, activeUes
    std::vector<uint32_t> shape = {12};
    return CreateObject<OpenGymBoxSpace>(-200.0f, 200.0f, shape, "float");
}

Ptr<OpenGymDataContainer>
OranNtnGymHandover::GetObservation()
{
    NS_LOG_FUNCTION(this);

    std::vector<uint32_t> shape = {12};
    auto box = CreateObject<OpenGymBoxContainer<float>>(shape);

    // ORAN-04 FIX (2026-08-24). GetReward() differences a post-action state
    // against a pre-action one, but the post-action slots were written ONLY by
    // UpdatePostAction(), which has no caller anywhere in the tree. They
    // therefore held their constructed 0.0 forever, so sinrImprovement reduced
    // to -m_preActionSinr: on a healthy link the agent was rewarded, linearly,
    // for LOWERING the serving SINR. The transition is now latched here, at the
    // one point where both ends of it are known. Rolling last cycle's
    // observation into "pre" before this cycle's becomes "post" makes the
    // reward a genuine temporal difference over one control period, with no
    // external bookkeeping required. UpdatePostAction() is kept so a scenario
    // that measures the post-action state out of band can still override it.
    m_preActionSinr = m_postActionSinr;
    m_preActionTte = m_postActionTte;

    // Default values when xApp/bridge not connected
    float servingSinr = 0.0f;
    float servingTte = 0.0f;
    float servingElevation = 0.0f;
    float servingDoppler = 0.0f;
    float sinrSlope = 0.0f;
    float bestCandSinr = -200.0f;
    float bestCandTte = 0.0f;
    float bestCandElevation = 0.0f;
    float timeSinceLastHo = 0.0f;
    float recentHoCount = 0.0f;
    float prbUtil = 0.0f;
    float activeUes = 0.0f;

    if (m_xapp)
    {
        // Serving-cell state: resolve the TRUE serving cell (published by the RAN
        // via SetUeServingCell), not the highest-gnbId report (a std::map ordering
        // artifact). Falls back to the newest report by timestamp if unknown.
        bool haveServing = false;
        E2KpmReport report = m_xapp->GetUeServingReport(m_currentUeId, Seconds(10), haveServing);
        servingSinr = static_cast<float>(report.sinr_dB);
        servingTte = static_cast<float>(report.tte_s);
        servingElevation = static_cast<float>(report.elevation_deg);
        servingDoppler = static_cast<float>(report.doppler_Hz);
        m_lastObservedServingCell = haveServing ? report.gnbId : 0;

        // SINR slope from the serving cell's own history, ordered by TIME (the
        // window vector is gnbId-ordered, so sort before differencing).
        auto ueReports = m_xapp->GetUeReportsInWindow(m_currentUeId, Seconds(10));
        std::vector<E2KpmReport> servingHist;
        for (const auto& r : ueReports)
        {
            if (r.gnbId == report.gnbId)
            {
                servingHist.push_back(r);
            }
        }
        std::sort(servingHist.begin(), servingHist.end(),
                  [](const E2KpmReport& a, const E2KpmReport& b) {
                      return a.timestamp < b.timestamp;
                  });
        if (servingHist.size() >= 2)
        {
            sinrSlope = static_cast<float>(servingHist.back().sinr_dB -
                                           servingHist[servingHist.size() - 2].sinr_dB);
        }

        // Best candidate info from all recent reports (different gNBs)
        auto allReports = m_xapp->GetReportsInWindow(Seconds(5));
        std::vector<E2KpmReport> candidates;
        for (const auto& r : allReports)
        {
            if (r.gnbId != report.gnbId && r.ueId == m_currentUeId)
            {
                candidates.push_back(r);
            }
        }
        if (m_measuredFeatures)
        {
            // Measured: the A3 margin of the best neighbour on RRC RSRP.
            double best = -200.0;
            const double servRsrp = report.rsrpMeasured ? report.rsrp_dBm : std::nan("");
            for (const auto& r : candidates)
            {
                if (r.rsrpMeasured && std::isfinite(servRsrp) && r.rsrp_dBm - servRsrp > best)
                {
                    best = r.rsrp_dBm - servRsrp;
                    bestCandTte = static_cast<float>(r.tte_s);
                    bestCandElevation = static_cast<float>(r.elevation_deg);
                }
            }
            bestCandSinr = static_cast<float>(best);
        }
        else if (!candidates.empty())
        {
            // Find best candidate by SINR
            auto bestIt = std::max_element(
                candidates.begin(),
                candidates.end(),
                [](const E2KpmReport& a, const E2KpmReport& b) {
                    return a.sinr_dB < b.sinr_dB;
                });
            bestCandSinr = static_cast<float>(bestIt->sinr_dB);
            bestCandTte = static_cast<float>(bestIt->tte_s);
            bestCandElevation = static_cast<float>(bestIt->elevation_deg);
        }

        // Time the UE has been on its current serving cell: age of the OLDEST
        // serving-cell report in the window (time-ordered, not gnbId-ordered).
        if (servingHist.size() >= 2)
        {
            timeSinceLastHo = static_cast<float>(
                Simulator::Now().GetSeconds() - servingHist.front().timestamp);
        }
        recentHoCount = 0.0f; // Approximated from report count changes
        prbUtil = static_cast<float>(report.prbUtilization);
        activeUes = static_cast<float>(report.activeUes);
    }

    // This cycle's measured state is the POST-action end of the transition the
    // next GetReward() scores. On the very first observation there is no prior
    // state, so seed "pre" from it and let the first improvement be zero rather
    // than a spurious step from 0 dB.
    if (m_measuredFeatures)
    {
        // An RL agent cannot take NaN: a feature without a measurement is 0.
        for (float* f : {&servingSinr, &servingTte, &servingElevation, &servingDoppler, &sinrSlope,
                         &bestCandSinr, &bestCandTte, &bestCandElevation, &prbUtil, &activeUes})
        {
            if (!std::isfinite(*f))
            {
                *f = 0.0f;
            }
        }
    }
    if (m_xapp)
    {
        bool hs = false;
        const E2KpmReport sr = m_xapp->GetUeServingReport(m_currentUeId, Seconds(10), hs);
        m_postActionGoodput =
            (hs && sr.throughputMeasured && std::isfinite(sr.throughput_Mbps)) ? sr.throughput_Mbps
                                                                               : 0.0;
    }
    m_postActionSinr = servingSinr;
    m_postActionTte = servingTte;
    if (!m_haveFirstObservation)
    {
        m_preActionSinr = servingSinr;
        m_preActionTte = servingTte;
        m_haveFirstObservation = true;
    }

    // Ping-pong: the serving cell returned to the one it held two control
    // periods ago. Derived from the observed serving-cell sequence rather than
    // asserted by a caller, so the penalty term is measured like the rest.
    if (m_xapp)
    {
        const uint32_t nowCell = m_lastObservedServingCell;
        m_pingPongDetected = (m_servingCellPrevPrev != 0 && nowCell != 0 &&
                              nowCell == m_servingCellPrevPrev && nowCell != m_servingCellPrev);
        m_servingCellPrevPrev = m_servingCellPrev;
        m_servingCellPrev = nowCell;
    }

    box->AddValue(servingSinr);
    box->AddValue(servingTte);
    box->AddValue(servingElevation);
    box->AddValue(servingDoppler);
    box->AddValue(sinrSlope);
    box->AddValue(bestCandSinr);
    box->AddValue(bestCandTte);
    box->AddValue(bestCandElevation);
    box->AddValue(timeSinceLastHo);
    box->AddValue(recentHoCount);
    box->AddValue(prbUtil);
    box->AddValue(activeUes);

    NS_LOG_DEBUG("Observation: sinr=" << servingSinr << " tte=" << servingTte
                                      << " elev=" << servingElevation
                                      << " bestCandSinr=" << bestCandSinr);
    return box;
}

float
OranNtnGymHandover::GetReward()
{
    NS_LOG_FUNCTION(this);

    // SINR improvement component
    double sinrImprovement = m_postActionSinr - m_preActionSinr;

    // Ping-pong penalty (exponential)
    double pingPongPenalty = m_pingPongDetected ? 1.0 : 0.0;

    // Handover execution cost
    double hoCost = m_handoverExecuted ? 1.0 : 0.0;

    // TTE bonus: normalized improvement (max 120s TTE)
    double tteImprovement = std::max(0.0, m_postActionTte - m_preActionTte) / 120.0;

    // Compute combined reward
    float reward = static_cast<float>(
        m_sinrImprovementWeight * sinrImprovement +
        m_pingPongPenaltyWeight * pingPongPenalty +
        m_hoCostWeight * hoCost +
        m_tteBonusWeight * tteImprovement);
    if (m_goodputReward)
    {
        // Wave 2 M2: the measured goodput the UE got after the last action
        // (delivered bytes over the KPM period), so an interruption or a worse
        // cell costs reward through the data plane, not through a formula.
        reward = static_cast<float>(m_goodputWeight * m_postActionGoodput +
                                    m_pingPongPenaltyWeight * pingPongPenalty +
                                    m_hoCostWeight * hoCost);
    }

    m_cumulativeReward += reward;
    m_stepCount++;

    NS_LOG_DEBUG("Reward=" << reward << " (sinrDelta=" << sinrImprovement
                           << " pingPong=" << pingPongPenalty << " hoCost=" << hoCost
                           << " tteDelta=" << tteImprovement << ")");
    return reward;
}

bool
OranNtnGymHandover::GetGameOver()
{
    NS_LOG_FUNCTION(this);
    bool gameOver = (m_stepCount >= m_maxSteps);
    if (gameOver)
    {
        NS_LOG_INFO("Episode complete: steps=" << m_stepCount
                                               << " cumReward=" << m_cumulativeReward);
    }
    return gameOver;
}

std::string
OranNtnGymHandover::GetExtraInfo()
{
    NS_LOG_FUNCTION(this);
    std::ostringstream oss;
    oss << "step=" << m_stepCount
        << ",ueId=" << m_currentUeId
        << ",cumReward=" << m_cumulativeReward
        << ",hoExecuted=" << m_handoverExecuted
        << ",pingPong=" << m_pingPongDetected;
    return oss.str();
}

uint32_t
OranNtnGymHandover::GetLastAction() const
{
    return m_lastAction;
}

bool
OranNtnGymHandover::ExecuteActions(Ptr<OpenGymDataContainer> action)
{
    NS_LOG_FUNCTION(this << action);

    auto discrete = DynamicCast<OpenGymDiscreteContainer>(action);
    if (!discrete)
    {
        NS_LOG_WARN("Expected discrete action container");
        return false;
    }

    uint32_t chosenAction = discrete->GetValue();
    m_lastAction = chosenAction;
    NS_LOG_DEBUG("Action=" << chosenAction << " for UE " << m_currentUeId);

    m_handoverExecuted = false;

    if (chosenAction > 0 && m_xapp)
    {
        // Action > 0 means handover to candidate (chosenAction - 1)
        uint32_t candidateIdx = chosenAction - 1;

        // Serving cell = the UE's TRUE serving cell (not the highest-gnbId report).
        bool haveServing = false;
        E2KpmReport servingRep = m_xapp->GetUeServingReport(m_currentUeId, Seconds(5), haveServing);
        uint32_t servingGnb = haveServing ? servingRep.gnbId : 0;
        auto allReports = m_xapp->GetReportsInWindow(Seconds(5));
        std::vector<E2KpmReport> candidates;
        for (const auto& r : allReports)
        {
            if (r.gnbId != servingGnb && r.ueId == m_currentUeId)
            {
                candidates.push_back(r);
            }
        }
        if (m_measuredFeatures)
        {
            // Action i hands over to the i-th DISTINCT neighbour gNB (ascending
            // id); the report list holds several reports per gNB, so indexing it
            // directly named the same cell for every action.
            std::vector<E2KpmReport> uniq;
            for (uint32_t g : CandidateGnbs(servingGnb))
            {
                for (const auto& r : candidates)
                {
                    if (r.gnbId == g)
                    {
                        uniq.push_back(r);
                        break;
                    }
                }
            }
            candidates.swap(uniq);
        }

        if (candidateIdx < candidates.size())
        {
            E2RcAction hoAction;
            hoAction.timestamp = Simulator::Now().GetSeconds();
            hoAction.xappId = m_xapp->GetXappId();
            hoAction.xappName = m_xapp->GetXappName();
            hoAction.actionType = E2RcActionType::HANDOVER_TRIGGER;
            hoAction.targetGnbId = candidates[candidateIdx].gnbId;
            hoAction.targetUeId = m_currentUeId;
            {
                uint32_t serving = 0;
                if (m_xapp->GetUeServingCell(m_currentUeId, serving))
                {
                    hoAction.servingGnbId = serving; // routed to the serving E2 node
                }
            }
            hoAction.targetBeamId = candidates[candidateIdx].beamId;
            hoAction.confidence = 1.0;
            hoAction.executed = false;

            const bool routed = m_xapp->SubmitAction(hoAction);
            if (!m_measuredFeatures)
            {
                // The RL action moved the UE: update the tracked serving cell so the
                // next observation reads the new serving baseline (the RAN will also
                // republish it once the real handover completes).
                m_xapp->SetUeServingCell(m_currentUeId, candidates[candidateIdx].gnbId);
            }
            // Measured mode: the serving cell is what the RAN reports after the
            // handover actually completes, never assumed from the request.
            m_handoverExecuted = m_measuredFeatures ? routed : true;
            NS_LOG_INFO("RL triggered HO: UE " << m_currentUeId << " -> gNB "
                                                << candidates[candidateIdx].gnbId);
        }
        else
        {
            NS_LOG_WARN("Candidate index " << candidateIdx << " out of range ("
                                           << candidates.size() << " available)");
        }
    }
    else
    {
        NS_LOG_DEBUG("Stay decision for UE " << m_currentUeId);
    }

    return true;
}

std::vector<uint32_t>
OranNtnGymHandover::CandidateGnbs(uint32_t servingGnb) const
{
    std::vector<uint32_t> out;
    if (!m_xapp)
    {
        return out;
    }
    for (const auto& r : m_xapp->GetReportsInWindow(Seconds(5)))
    {
        if (r.ueId == m_currentUeId && r.gnbId != servingGnb &&
            std::find(out.begin(), out.end(), r.gnbId) == out.end())
        {
            out.push_back(r.gnbId);
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}

} // namespace ns3
