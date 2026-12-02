/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-only
 * Author: Muhammad Uzair
 *
 * HO Prediction xApp - Proactive handover using SINR trend analysis
 * and simplified DQN/LSTM on-board inference for NTN scenarios.
 */

#include "oran-ntn-xapp-ho-predict.h"

#include <ns3/boolean.h>
#include <ns3/double.h>
#include <ns3/log.h>
#include <ns3/simulator.h>
#include <ns3/uinteger.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("OranNtnXappHoPredict");
NS_OBJECT_ENSURE_REGISTERED(OranNtnXappHoPredict);

TypeId
OranNtnXappHoPredict::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::OranNtnXappHoPredict")
            .SetParent<OranNtnXappBase>()
            .SetGroupName("OranNtn")
            .AddConstructor<OranNtnXappHoPredict>()
            .AddAttribute("SinrDropThreshold",
                          "SINR threshold below which handover is needed (dB)",
                          DoubleValue(3.0),
                          MakeDoubleAccessor(&OranNtnXappHoPredict::m_sinrDropThreshold),
                          MakeDoubleChecker<double>(-20.0, 40.0))
            .AddAttribute("A3OffsetDb",
                          "Measured-RSRP path (Wave 2 M2): hand over when a neighbour's RRC-reported "
                          "RSRP exceeds the serving cell's by this offset (TS 38.331 5.5.4.4 A3 "
                          "entering condition). Used only for candidates whose report carries a "
                          "measured RSRP and no SINR, i.e. reports from OranNtnRealStackBinding.",
                          DoubleValue(3.0),
                          MakeDoubleAccessor(&OranNtnXappHoPredict::m_a3OffsetDb),
                          MakeDoubleChecker<double>(-30.0, 30.0))
            .AddAttribute("DecisionsEnabled",
                          "Wave 2 M2: false keeps the xApp as the KPM database of an RL "
                          "environment (OranNtnGymHandover) without issuing its own handovers, "
                          "so the agent is the only mobility decision maker.",
                          BooleanValue(true),
                          MakeBooleanAccessor(&OranNtnXappHoPredict::m_decisionsEnabled),
                          MakeBooleanChecker())
            .AddAttribute("TteMinimum",
                          "Minimum TTE required for a candidate satellite",
                          TimeValue(Seconds(30.0)),
                          MakeTimeAccessor(&OranNtnXappHoPredict::m_tteMinimum),
                          MakeTimeChecker())
            .AddAttribute("ProactiveLeadTime",
                          "How far ahead to predict SINR for proactive HO",
                          TimeValue(Seconds(5.0)),
                          MakeTimeAccessor(&OranNtnXappHoPredict::m_proactiveLeadTime),
                          MakeTimeChecker())
            .AddAttribute("PingPongGuardTime",
                          "Minimum time between consecutive handovers per UE",
                          TimeValue(Seconds(2.0)),
                          MakeTimeAccessor(&OranNtnXappHoPredict::m_pingPongGuardTime),
                          MakeTimeChecker())
            .AddAttribute("TrendWindowSize",
                          "Number of SINR samples for trend analysis",
                          UintegerValue(20),
                          MakeUintegerAccessor(&OranNtnXappHoPredict::m_trendWindowSize),
                          MakeUintegerChecker<uint32_t>(3, 200))
            .AddAttribute("AiEnabled",
                          "Enable AI-assisted mode (DQN/LSTM) vs. rule-based",
                          BooleanValue(false),
                          MakeBooleanAccessor(&OranNtnXappHoPredict::m_aiEnabled),
                          MakeBooleanChecker())
            .AddTraceSource("HoTriggered",
                            "A proactive handover was triggered",
                            MakeTraceSourceAccessor(&OranNtnXappHoPredict::m_hoTriggered),
                            "ns3::OranNtnXappHoPredict::HoTriggeredTracedCallback");
    return tid;
}

OranNtnXappHoPredict::OranNtnXappHoPredict()
    : m_sinrDropThreshold(3.0),
      m_tteMinimum(Seconds(30.0)),
      m_proactiveLeadTime(Seconds(5.0)),
      m_pingPongGuardTime(Seconds(2.0)),
      m_trendWindowSize(20),
      m_aiEnabled(false)
{
    NS_LOG_FUNCTION(this);
    m_hoPredMetrics = {};
}

OranNtnXappHoPredict::~OranNtnXappHoPredict()
{
    NS_LOG_FUNCTION(this);
}

// ============================================================================
//  Configuration setters
// ============================================================================

void
OranNtnXappHoPredict::SetSinrDropThreshold(double dB)
{
    m_sinrDropThreshold = dB;
}

void
OranNtnXappHoPredict::SetTteMinimum(Time tte)
{
    m_tteMinimum = tte;
}

void
OranNtnXappHoPredict::SetProactiveLeadTime(Time lead)
{
    m_proactiveLeadTime = lead;
}

void
OranNtnXappHoPredict::SetPingPongGuardTime(Time guard)
{
    m_pingPongGuardTime = guard;
}

void
OranNtnXappHoPredict::SetTrendWindowSize(uint32_t samples)
{
    m_trendWindowSize = samples;
}

// ============================================================================
//  AI model interface
// ============================================================================

void
OranNtnXappHoPredict::SetDqnWeights(const std::vector<double>& weights)
{
    m_dqnWeights = weights;
}

void
OranNtnXappHoPredict::SetLstmWeights(const std::vector<double>& weights)
{
    m_lstmWeights = weights;
}

void
OranNtnXappHoPredict::SetAiEnabled(bool enabled)
{
    m_aiEnabled = enabled;
}

// ============================================================================
//  Metrics
// ============================================================================

OranNtnXappHoPredict::HoPredictMetrics
OranNtnXappHoPredict::GetHoPredictMetrics() const
{
    return m_hoPredMetrics;
}

// ============================================================================
//  E2 KPM report processing
// ============================================================================

void
OranNtnXappHoPredict::ProcessKpmReport(const E2KpmReport& report)
{
    NS_LOG_FUNCTION(this << report.ueId << report.gnbId << report.sinr_dB);

    // This xApp acts on NTN cells only; terrestrial reports are handled by the
    // TN-NTN steering xApp. Ignoring them here keeps the per-cell SINR tracks
    // free of cross-RAT contamination.
    if (!report.isNtn)
    {
        return;
    }

    auto& state = m_ueStates[report.ueId];

    // Track the latest SINR/TTE for every NTN cell this UE measures. The
    // de-facto serving cell is the strongest beam (standard NTN camp-on-best);
    // building the trend from a single cell — rather than the previous mix of
    // serving + candidate reports — is what makes the slope/R^2 meaningful.
    state.lastTteByGnb[report.gnbId] = report.tte_s;
    if (report.rsrpMeasured)
    {
        state.lastRsrpByGnb[report.gnbId] = report.rsrp_dBm;
    }
    // A neighbour report from the measured producer carries an RRC RSRP and no
    // SINR (no SS-SINR is reported for neighbours). Keep it out of the SINR
    // track, which ranks serving cells by SINR; it is used by the A3 path below.
    if (!std::isnan(report.sinr_dB))
    {
        state.lastSinrByGnb[report.gnbId] = report.sinr_dB;
    }
    else if (state.lastSinrByGnb.empty())
    {
        return;
    }

    // Identify the serving cell with hysteretic camp-on (how a real UE behaves):
    // keep the current serving beam until another exceeds it by a margin. A
    // plain argmax-SINR mislabels the cell because the setting serving satellite
    // and the rising candidate carry near-equal SINR right at the crossover —
    // precisely the low-TTE moment a proactive HO must catch.
    constexpr double kCampOnHysteresisDb = 2.0;
    uint32_t serving = state.servingGnbId;
    if (serving == 0 || state.lastSinrByGnb.find(serving) == state.lastSinrByGnb.end())
    {
        // No camp-on yet: take the strongest beam.
        double bestSinr = -1e30;
        for (const auto& [gnb, sinr] : state.lastSinrByGnb)
        {
            if (sinr > bestSinr)
            {
                bestSinr = sinr;
                serving = gnb;
            }
        }
    }
    else
    {
        const double servSinr = state.lastSinrByGnb[serving];
        for (const auto& [gnb, sinr] : state.lastSinrByGnb)
        {
            if (gnb != serving && sinr > servSinr + kCampOnHysteresisDb)
            {
                serving = gnb;
                break;
            }
        }
    }
    state.servingGnbId = serving;
    state.servingTte = state.lastTteByGnb[serving];
    double bestSinr = state.lastSinrByGnb[serving];

    // Append a SINR sample for the serving cell only, at most once per KPM
    // tick (the serving and candidate reports for a UE share a timestamp).
    if (report.gnbId == serving &&
        (state.sinrHistory.empty() ||
         report.timestamp > state.sinrHistory.back().first + 1e-9))
    {
        state.sinrHistory.push_back(std::make_pair(report.timestamp, report.sinr_dB));
        while (state.sinrHistory.size() > m_trendWindowSize)
        {
            state.sinrHistory.pop_front();
        }
    }

    NS_LOG_DEBUG("UE " << report.ueId << ": serving gNB " << serving
                 << " SINR=" << bestSinr << " dB, TTE=" << state.servingTte
                 << " s (history size=" << state.sinrHistory.size() << ")");
}

// ============================================================================
//  Decision cycle
// ============================================================================

void
OranNtnXappHoPredict::DecisionCycle()
{
    NS_LOG_FUNCTION(this);

    // Wall-clock timer for per-decision latency instrumentation.
    auto _cycle_t0 = std::chrono::high_resolution_clock::now();
    auto _elapsed_ms = [&_cycle_t0]() {
        return std::chrono::duration<double, std::milli>(
                   std::chrono::high_resolution_clock::now() - _cycle_t0)
            .count();
    };

    double now = Simulator::Now().GetSeconds();
    if (!m_decisionsEnabled)
    {
        return;
    }

    for (auto& [ueId, state] : m_ueStates)
    {
        // Need at least 3 samples for meaningful trend
        if (state.sinrHistory.size() < 3)
        {
            continue;
        }

        // A committed handover is considered settled once the ping-pong guard
        // has elapsed; clearing the flag lets the UE hand over again as the
        // next serving satellite sets (otherwise each UE fires at most once).
        if (state.handoverPending && state.lastHandoverTime > Time(0) &&
            (Simulator::Now() - state.lastHandoverTime) >= m_pingPongGuardTime)
        {
            state.handoverPending = false;
        }

        // Skip if handover is already pending
        if (state.handoverPending)
        {
            continue;
        }

        // Ping-pong guard: skip if recent handover
        if (state.lastHandoverTime > Time(0) &&
            (Simulator::Now() - state.lastHandoverTime) < m_pingPongGuardTime)
        {
            NS_LOG_DEBUG("UE " << ueId << ": Skipping - within ping-pong guard time");
            m_hoPredMetrics.pingPongsAvoided++;
            continue;
        }

        // Compute SINR trend
        SinrTrend trend = ComputeSinrTrend(ueId);

        NS_LOG_DEBUG("UE " << ueId << ": slope=" << trend.slope
                     << " dB/s, predicted=" << trend.predictedSinr
                     << " dB, R²=" << trend.r_squared);

        // Check if SINR is predicted to drop below threshold within lead time
        bool needsHandover = false;

        if (m_aiEnabled)
        {
            // Use LSTM prediction for more accurate SINR forecast
            double predictedSinr = LstmPredictSinr(ueId, m_proactiveLeadTime);
            needsHandover = (predictedSinr < m_sinrDropThreshold);
        }
        else
        {
            // Rule-based: check linear regression prediction
            needsHandover = (trend.predictedSinr < m_sinrDropThreshold) &&
                            (trend.slope < 0.0) &&
                            (trend.r_squared > 0.3); // Require reasonable fit
        }

        // TTE-aware proactive trigger: in LEO NTN the dominant reason to hand
        // over is the serving satellite setting (geometry), not interference.
        // When the serving link's remaining lifetime drops below the minimum
        // TTE we would accept from a candidate, hand over proactively even if
        // the SINR is still healthy — this is the NTN-correct proactive signal
        // and fires across the abundant windows where a serving pass is ending.
        if (state.servingTte > 0.0 && state.servingTte < m_tteMinimum.GetSeconds())
        {
            NS_LOG_INFO("UE " << ueId << ": proactive HO on serving TTE="
                        << state.servingTte << " s < min=" << m_tteMinimum.GetSeconds()
                        << " s");
            needsHandover = true;
        }

        // Wave 2 M2: measured-RSRP A3 path. When the serving and neighbour
        // RSRP both come from RRC MeasurementReports (TS 38.331 measResults),
        // the entering condition Mn > Mp + Off decides, on measured values
        // only; the neighbour SINR is never extrapolated.
        uint32_t a3Candidate = 0;
        double a3Margin = 0.0;
        {
            auto sp = state.lastRsrpByGnb.find(state.servingGnbId);
            if (sp != state.lastRsrpByGnb.end() && std::isfinite(sp->second))
            {
                for (const auto& [g, rsrp] : state.lastRsrpByGnb)
                {
                    if (g != state.servingGnbId && std::isfinite(rsrp) &&
                        rsrp - sp->second > m_a3OffsetDb && rsrp - sp->second > a3Margin)
                    {
                        a3Candidate = g;
                        a3Margin = rsrp - sp->second;
                    }
                }
            }
        }
        if (a3Candidate != 0)
        {
            needsHandover = true;
        }

        if (!needsHandover)
        {
            continue;
        }

        NS_LOG_INFO("UE " << ueId << ": Proactive HO needed, predicted SINR="
                    << trend.predictedSinr << " dB < threshold="
                    << m_sinrDropThreshold << " dB");

        // Search for best candidate gNB using TTE-aware ranking
        uint32_t bestCandidate = 0;
        double bestScore = -1.0;
        double bestCandSinr = 0.0;
        double bestCandTte = 0.0;
        double bestCandElevation = 0.0;

        // Scan all gNBs in the KPM database for candidate cells
        for (const auto& [gnbId, reports] : m_kpmDatabase)
        {
            if (gnbId == state.servingGnbId || reports.empty())
            {
                continue;
            }

            // Find the latest report for this UE from this gNB
            const E2KpmReport* latestUeReport = nullptr;
            for (auto it = reports.rbegin(); it != reports.rend(); ++it)
            {
                if (it->ueId == ueId)
                {
                    latestUeReport = &(*it);
                    break;
                }
            }

            if (!latestUeReport)
            {
                continue;
            }

            // Filter: candidate must meet minimum TTE
            if (latestUeReport->tte_s < m_tteMinimum.GetSeconds())
            {
                NS_LOG_DEBUG("  Candidate gNB " << gnbId << ": TTE="
                             << latestUeReport->tte_s << " s < min="
                             << m_tteMinimum.GetSeconds() << " s, skipping");
                continue;
            }

            // Filter: candidate SINR must be above threshold
            if (latestUeReport->sinr_dB < m_sinrDropThreshold)
            {
                continue;
            }

            // TTE-aware ranking score:
            //   score = w1 * normalized_sinr + w2 * normalized_tte + w3 * normalized_elevation
            double normSinr = std::min(latestUeReport->sinr_dB / 30.0, 1.0);
            double normTte = std::min(latestUeReport->tte_s / 300.0, 1.0);
            double normElev = std::min(latestUeReport->elevation_deg / 90.0, 1.0);

            double score = 0.4 * normSinr + 0.4 * normTte + 0.2 * normElev;

            NS_LOG_DEBUG("  Candidate gNB " << gnbId << ": SINR="
                         << latestUeReport->sinr_dB << " dB, TTE="
                         << latestUeReport->tte_s << " s, score=" << score);

            if (score > bestScore)
            {
                bestScore = score;
                bestCandidate = gnbId;
                bestCandSinr = latestUeReport->sinr_dB;
                bestCandTte = latestUeReport->tte_s;
                bestCandElevation = latestUeReport->elevation_deg;
            }
        }

        if (a3Candidate != 0)
        {
            // The measured A3 decision takes precedence over the SINR ranking.
            bestCandidate = a3Candidate;
            bestScore = 1.0;
            bestCandSinr = std::nan("");
            bestCandTte = state.lastTteByGnb.count(a3Candidate) ? state.lastTteByGnb[a3Candidate]
                                                                 : std::nan("");
        }

        if (bestCandidate == 0)
        {
            NS_LOG_DEBUG("UE " << ueId << ": No suitable candidate found");
            continue;
        }

        // AI-assisted action selection (if enabled)
        if (m_aiEnabled && !m_dqnWeights.empty())
        {
            // Build feature vector for DQN
            HoFeatureVector features;
            features.servingSinr = state.sinrHistory.back().second;
            features.servingTte = 0.0;
            features.servingElevation = 0.0;
            features.servingDoppler = 0.0;
            features.sinrSlope = trend.slope;
            features.bestCandSinr = bestCandSinr;
            features.bestCandTte = bestCandTte;
            features.bestCandElevation = bestCandElevation;
            features.timeSinceLastHo = (state.lastHandoverTime > Time(0))
                                           ? (now - state.lastHandoverTime.GetSeconds())
                                           : 999.0;
            features.recentHoCount = state.recentHandovers;

            // Fetch serving cell info from latest report
            auto servingReport = GetLatestReport(state.servingGnbId);
            features.servingTte = servingReport.tte_s;
            features.servingElevation = servingReport.elevation_deg;
            features.servingDoppler = servingReport.doppler_Hz;

            uint32_t action = DqnSelectAction(features);
            if (action == 0)
            {
                NS_LOG_DEBUG("UE " << ueId << ": DQN says STAY");
                continue; // DQN decided not to handover
            }
        }

        // Submit handover action
        double confidence =
            (a3Candidate != 0) ? 1.0 : std::min(trend.r_squared * bestScore, 1.0);
        E2RcAction hoAction = BuildAction(E2RcActionType::HANDOVER_TRIGGER,
                                           bestCandidate,
                                           ueId,
                                           confidence);
        hoAction.servingGnbId = state.servingGnbId; // E2SM-RC: sent to the serving node
        hoAction.parameter1 = bestCandSinr; // Store candidate SINR
        hoAction.parameter2 = bestCandTte;  // Store candidate TTE

        bool accepted = SubmitAction(hoAction);

        if (accepted)
        {
            state.handoverPending = true;
            state.lastHandoverTime = Simulator::Now();
            state.recentHandovers++;
            // Follow the camp-on to the new serving cell so the next decision
            // cycle tracks the satellite we just handed over to.
            state.servingGnbId = bestCandidate;

            m_hoPredMetrics.proactiveHandovers++;

            // Compute lead time (how early we triggered)
            double leadTime = 0.0;
            if (trend.timeToThreshold > Time(0))
            {
                leadTime = trend.timeToThreshold.GetSeconds();
            }
            // Update running average of lead time
            double n = static_cast<double>(m_hoPredMetrics.proactiveHandovers);
            m_hoPredMetrics.avgLeadTime_s =
                m_hoPredMetrics.avgLeadTime_s * ((n - 1.0) / n) + leadTime / n;

            RecordDecision(true, confidence, _elapsed_ms());

            m_hoTriggered(ueId, bestCandidate, bestCandSinr, bestCandTte);

            NS_LOG_INFO("UE " << ueId << ": Proactive HO to gNB " << bestCandidate
                        << " (SINR=" << bestCandSinr << " dB, TTE=" << bestCandTte
                        << " s, confidence=" << confidence << ")");
        }
        else
        {
            RecordDecision(false, confidence, _elapsed_ms());
            NS_LOG_WARN("UE " << ueId << ": HO action rejected by RIC");
        }
    }
}

// ============================================================================
//  SINR trend analysis via linear regression
// ============================================================================

OranNtnXappHoPredict::SinrTrend
OranNtnXappHoPredict::ComputeSinrTrend(uint32_t ueId) const
{
    SinrTrend result;
    result.slope = 0.0;
    result.intercept = 0.0;
    result.r_squared = 0.0;
    result.predictedSinr = 0.0;
    result.timeToThreshold = Seconds(0);

    auto it = m_ueStates.find(ueId);
    if (it == m_ueStates.end() || it->second.sinrHistory.size() < 3)
    {
        return result;
    }

    const auto& history = it->second.sinrHistory;
    uint32_t n = history.size();

    // Linear regression: SINR = slope * time + intercept
    double sumT = 0.0;
    double sumS = 0.0;
    double sumTS = 0.0;
    double sumTT = 0.0;
    double sumSS = 0.0;

    for (const auto& [t, s] : history)
    {
        sumT += t;
        sumS += s;
        sumTS += t * s;
        sumTT += t * t;
        sumSS += s * s;
    }

    double nd = static_cast<double>(n);
    double denom = nd * sumTT - sumT * sumT;

    if (std::abs(denom) < 1e-12)
    {
        // Degenerate case: all timestamps identical
        result.intercept = sumS / nd;
        result.predictedSinr = result.intercept;
        return result;
    }

    result.slope = (nd * sumTS - sumT * sumS) / denom;
    result.intercept = (sumS - result.slope * sumT) / nd;

    // R-squared (coefficient of determination)
    double meanS = sumS / nd;
    double ssTot = sumSS - nd * meanS * meanS;
    double ssRes = 0.0;
    for (const auto& [t, s] : history)
    {
        double predicted = result.slope * t + result.intercept;
        double residual = s - predicted;
        ssRes += residual * residual;
    }

    result.r_squared = (ssTot > 1e-12) ? (1.0 - ssRes / ssTot) : 0.0;
    result.r_squared = std::max(0.0, result.r_squared);

    // Predict SINR at current time + lead time
    double now = Simulator::Now().GetSeconds();
    double futureTime = now + m_proactiveLeadTime.GetSeconds();
    result.predictedSinr = result.slope * futureTime + result.intercept;

    // Time to threshold: solve slope * t + intercept = threshold
    if (result.slope < -1e-9)
    {
        double tThreshold = (m_sinrDropThreshold - result.intercept) / result.slope;
        double timeRemaining = tThreshold - now;
        if (timeRemaining > 0.0)
        {
            result.timeToThreshold = Seconds(timeRemaining);
        }
    }

    return result;
}

// ============================================================================
//  DQN action selection (simplified on-board inference)
// ============================================================================

uint32_t
OranNtnXappHoPredict::DqnSelectAction(const HoFeatureVector& features) const
{
    NS_LOG_FUNCTION(this);

    if (m_dqnWeights.empty())
    {
        return 1; // Default: handover to best candidate
    }

    // Build feature array
    std::vector<double> featureVec = {
        features.servingSinr / 30.0,          // Normalize to ~[0,1]
        features.servingTte / 300.0,
        features.servingElevation / 90.0,
        features.servingDoppler / 50000.0,
        features.sinrSlope / 5.0,             // dB/s, normalized
        features.bestCandSinr / 30.0,
        features.bestCandTte / 300.0,
        features.bestCandElevation / 90.0,
        std::min(features.timeSinceLastHo / 60.0, 1.0),
        std::min(static_cast<double>(features.recentHoCount) / 5.0, 1.0),
    };

    // Simple dot product with weights for each action
    // Weights layout: [action0_w0..w9, action1_w0..w9, ...]
    uint32_t numFeatures = featureVec.size();
    uint32_t numActions = m_dqnWeights.size() / numFeatures;

    if (numActions < 2)
    {
        return 1; // Not enough weights, default to handover
    }

    uint32_t bestAction = 0;
    double bestQValue = -1e30;

    for (uint32_t a = 0; a < numActions; ++a)
    {
        double qValue = 0.0;
        for (uint32_t f = 0; f < numFeatures; ++f)
        {
            uint32_t wIdx = a * numFeatures + f;
            if (wIdx < m_dqnWeights.size())
            {
                qValue += m_dqnWeights[wIdx] * featureVec[f];
            }
        }

        if (qValue > bestQValue)
        {
            bestQValue = qValue;
            bestAction = a;
        }
    }

    NS_LOG_DEBUG("DQN selected action " << bestAction
                 << " with Q-value " << bestQValue);

    return bestAction;
}

// ============================================================================
//  LSTM SINR prediction (simplified weighted moving average)
// ============================================================================

double
OranNtnXappHoPredict::LstmPredictSinr(uint32_t ueId, Time horizon) const
{
    NS_LOG_FUNCTION(this << ueId << horizon.GetSeconds());

    auto it = m_ueStates.find(ueId);
    if (it == m_ueStates.end() || it->second.sinrHistory.empty())
    {
        return 0.0;
    }

    const auto& history = it->second.sinrHistory;
    uint32_t n = history.size();

    if (n < 2)
    {
        return history.back().second;
    }

    // Weighted moving average: more recent samples get higher weight
    // If LSTM weights are provided, use them; otherwise use exponential decay
    double weightedSum = 0.0;
    double weightSum = 0.0;

    for (uint32_t i = 0; i < n; ++i)
    {
        double weight;
        if (!m_lstmWeights.empty() && i < m_lstmWeights.size())
        {
            weight = m_lstmWeights[i];
        }
        else
        {
            // Exponential decay: more recent = higher weight
            double alpha = 0.9;
            weight = std::pow(alpha, static_cast<double>(n - 1 - i));
        }

        weightedSum += weight * history[i].second;
        weightSum += weight;
    }

    double smoothedSinr = (weightSum > 0.0) ? (weightedSum / weightSum) : 0.0;

    // Estimate velocity from the last two weighted averages and extrapolate
    // Use the linear trend slope for extrapolation
    SinrTrend trend = ComputeSinrTrend(ueId);
    double predictedSinr = smoothedSinr + trend.slope * horizon.GetSeconds();

    NS_LOG_DEBUG("LSTM predict UE " << ueId << ": smoothed=" << smoothedSinr
                 << " dB, slope=" << trend.slope
                 << " dB/s, predicted=" << predictedSinr << " dB");

    return predictedSinr;
}

// ============================================================================
//  E2 subscription
// ============================================================================

E2Subscription
OranNtnXappHoPredict::GetRequiredSubscription() const
{
    E2Subscription sub;
    sub.subscriptionId = 0; // Assigned by E2 termination
    sub.ricRequestorId = GetXappId();
    sub.ranFunctionId = 2;  // KPM service model
    sub.reportingPeriod = MilliSeconds(100);
    sub.eventTrigger = false; // Periodic reporting
    sub.eventThreshold = 0.0;

    // NTN extensions
    // ORAN-05: left at the default (true) so a feeder outage buffers on board
    // instead of silently discarding this xApp's telemetry. // Need real-time SINR updates
    sub.maxBufferAge = Seconds(1);
    sub.useIslRelay = true; // Use ISL if feeder link unavailable

    return sub;
}

} // namespace ns3
