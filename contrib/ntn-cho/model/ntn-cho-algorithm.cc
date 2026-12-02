/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Muhammad Uzair
 */

#include "ntn-cho-algorithm.h"

#include <ns3/boolean.h>
#include <ns3/double.h>
#include <ns3/enum.h>
#include <ns3/log.h>
#include <ns3/simulator.h>

#include <algorithm>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NtnChoAlgorithm");
NS_OBJECT_ENSURE_REGISTERED(NtnChoAlgorithm);

TypeId
NtnChoAlgorithm::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NtnChoAlgorithm")
            .SetParent<Object>()
            .SetGroupName("NtnCho")
            .AddConstructor<NtnChoAlgorithm>()
            .AddTraceSource("HandoverExecuted",
                            "Fired when a CHO handover is executed",
                            MakeTraceSourceAccessor(&NtnChoAlgorithm::m_handoverExecutedTrace),
                            "ns3::NtnChoAlgorithm::HandoverExecutedTracedCallback")
            .AddTraceSource("HandoverOutcome",
                            "Fired with handover success/failure outcome",
                            MakeTraceSourceAccessor(&NtnChoAlgorithm::m_handoverOutcomeTrace),
                            "ns3::NtnChoAlgorithm::HandoverOutcomeTracedCallback")
            .AddTraceSource("CandidateEval",
                            "Fired when a candidate is evaluated",
                            MakeTraceSourceAccessor(&NtnChoAlgorithm::m_candidateEvalTrace),
                            "ns3::NtnChoAlgorithm::CandidateEvalTracedCallback")
            .AddTraceSource("StateTransition",
                            "Fired on CHO state machine transition",
                            MakeTraceSourceAccessor(&NtnChoAlgorithm::m_stateTransitionTrace),
                            "ns3::NtnChoAlgorithm::StateTransitionTracedCallback")
            .AddAttribute("ThzBeamTrackingThreshold",
                          "Maximum THz pointing error before HO trigger (degrees)",
                          DoubleValue(0.3),
                          MakeDoubleAccessor(&NtnChoAlgorithm::m_thzBeamTrackingThreshold_deg),
                          MakeDoubleChecker<double>(0.0, 10.0))
            .AddAttribute("ThzSnrThreshold",
                          "Minimum THz SNR for candidate admission (dB)",
                          DoubleValue(0.0),
                          MakeDoubleAccessor(&NtnChoAlgorithm::m_thzSnrThreshold_dB),
                          MakeDoubleChecker<double>(-30.0, 50.0))
            .AddAttribute("EnableMultiBandCho",
                          "Enable Ka-band + THz dual candidate sets",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NtnChoAlgorithm::m_enableMultiBandCho),
                          MakeBooleanChecker())
            .AddAttribute("ThzBeamwidth",
                          "THz beam 3dB beamwidth for TTE calculation (degrees)",
                          DoubleValue(0.5),
                          MakeDoubleAccessor(&NtnChoAlgorithm::m_thzBeamwidth_deg),
                          MakeDoubleChecker<double>(0.01, 5.0));
    return tid;
}

NtnChoAlgorithm::NtnChoAlgorithm()
    : m_state(CHO_IDLE),
      m_servingCellId(INVALID_CELL_ID),
      m_ueVelocity(Vector(0, 0, 0)),
      m_lastHoTime(Seconds(0)),
      m_lastSourceCell(INVALID_CELL_ID),
      m_thzBeamTrackingThreshold_deg(0.3),
      m_thzSnrThreshold_dB(0.0),
      m_enableMultiBandCho(false),
      m_thzBeamwidth_deg(0.5)
{
    NS_LOG_FUNCTION(this);
}

NtnChoAlgorithm::~NtnChoAlgorithm()
{
    NS_LOG_FUNCTION(this);
}

void
NtnChoAlgorithm::DoDispose()
{
    NS_LOG_FUNCTION(this);
    StopMonitoring();
    // The T304 lambda captures this; it must not outlive the object.
    if (m_t304Event.IsPending())
    {
        Simulator::Cancel(m_t304Event);
    }
    m_tteEstimator = nullptr;
    m_orbitPredictor = nullptr;
    m_candidates.clear();
    Object::DoDispose();
}

void
NtnChoAlgorithm::Configure(ChoConfig config)
{
    NS_LOG_FUNCTION(this);
    m_config = config;
    NS_LOG_INFO("CHO configured: trigger=" << config.triggerType
                << " d1=" << config.d1Threshold_m
                << "m qualityTh=" << config.qualityThreshold_dB
                << "dB tteMin=" << config.tteMinimum.GetSeconds() << "s");
}

NtnChoAlgorithm::ChoConfig
NtnChoAlgorithm::GetConfig() const
{
    return m_config;
}

void
NtnChoAlgorithm::SetTteEstimator(Ptr<NtnTteEstimator> estimator)
{
    m_tteEstimator = estimator;
}

void
NtnChoAlgorithm::SetOrbitPredictor(Ptr<NtnOrbitPredictor> predictor)
{
    m_orbitPredictor = predictor;
}

void
NtnChoAlgorithm::AddCandidateCell(uint16_t cellId, uint32_t satId, uint32_t beamId)
{
    NS_LOG_FUNCTION(this << cellId << satId << beamId);

    if (m_candidates.size() >= m_config.maxCandidates)
    {
        NS_LOG_WARN("Maximum candidates (" << (int)m_config.maxCandidates
                    << ") reached. Ignoring cell " << cellId);
        return;
    }

    CandidateInfo cand;
    cand.cellId = cellId;
    cand.satId = satId;
    cand.beamId = beamId;
    m_candidates[cellId] = cand;

    if (m_state == CHO_IDLE)
    {
        TransitionState(CHO_PREPARED);
    }
}

void
NtnChoAlgorithm::RemoveCandidateCell(uint16_t cellId)
{
    m_candidates.erase(cellId);
}

void
NtnChoAlgorithm::ClearCandidates()
{
    m_candidates.clear();
    if (m_state == CHO_PREPARED || m_state == CHO_CONDITION_MONITORING)
    {
        StopMonitoring();
        TransitionState(CHO_IDLE);
    }
}

void
NtnChoAlgorithm::UpdateMeasurement(uint16_t cellId, double sinr_dB, double gain_dB)
{
    auto it = m_candidates.find(cellId);
    if (it != m_candidates.end())
    {
        CandidateInfo& cand = it->second;
        cand.sinr_dB = sinr_dB;
        cand.gain_dB = gain_dB;
        cand.lastUpdate = Simulator::Now();
        ++m_measReports;

        // ---- Rel-19 LTM: L1 moving-average filter over the last K reports ----
        // CHO-12: gate the L1 filter on its own measurement period. Without
        // this it advanced on every report, so the "L1" measurement and the
        // report cadence were the same thing.
        const Time now = Simulator::Now();
        const bool l1Due = (m_config.ltmL1MeasurementPeriod <= Time()) ||
                           (cand.lastL1Sample == Time()) ||
                           ((now - cand.lastL1Sample) >= m_config.ltmL1MeasurementPeriod);
        if (!l1Due)
        {
            // Inside the L1 period: the report is consumed by the other
            // triggers but does not advance the L1 filter.
            goto l1_done;
        }
        cand.lastL1Sample = now;
        ++m_l1Samples;
        ++cand.l1SampleSeq; // one more L1 report for the consecutive-report count
        {
        const uint8_t k = std::max<uint8_t>(1, m_config.ltmL1FilterK);
        if (cand.l1Filtered_dB <= -99.0)
        {
            cand.l1Filtered_dB = sinr_dB; // first report seeds the filter
        }
        else
        {
            const double alpha = 1.0 / static_cast<double>(k);
            cand.l1Filtered_dB = (1.0 - alpha) * cand.l1Filtered_dB + alpha * sinr_dB;
        }
        }
    l1_done:;

        // ---- PCHO: bounded SINR history for the trajectory forecast ----
        cand.sinrHistory.emplace_back(Simulator::Now().GetSeconds(), sinr_dB);
        if (cand.sinrHistory.size() > 32)
        {
            cand.sinrHistory.erase(cand.sinrHistory.begin());
        }
    }
    if (cellId == m_servingCellId)
    {
        UpdateServingMeasurement(sinr_dB);
        // CHO-4: keep the persistent serving record current even once the cell
        // has left the candidate map.
        m_servingState.cellId = cellId;
        m_servingState.sinr_dB = sinr_dB;
        m_servingState.gain_dB = gain_dB;
        m_servingState.lastUpdate = Simulator::Now();
        m_haveServingState = true;
    }
}

void
NtnChoAlgorithm::UpdateServingMeasurement(double sinr_dB)
{
    m_servingSinr_dB = sinr_dB;
    m_servingSinrHistory.emplace_back(Simulator::Now().GetSeconds(), sinr_dB);
    if (m_servingSinrHistory.size() > 32)
    {
        m_servingSinrHistory.erase(m_servingSinrHistory.begin());
    }
}

bool
NtnChoAlgorithm::TriggerNeedsOrbitPredictor(TriggerType t)
{
    // CHO-5: triggers whose condition dereferences the orbit predictor, via
    // DistanceToMovingReference (D2) or the D1 beam-center fallback. D1 on
    // fixed reference locations does not; EvaluateConditions() exempts it.
    switch (t)
    {
    case TRIGGER_LOCATION_D1:
    case TRIGGER_DISTANCE_D2:
        return true;
    default:
        return false;
    }
}

bool
NtnChoAlgorithm::TriggerNeedsTteEstimator(TriggerType t)
{
    // CHO-5: triggers whose condition needs a time-to-exit. These are separate
    // requirements: D2 needs the orbit predictor but no TTE, while T1 needs the
    // estimator. Demanding both for every one of them would reject a scenario
    // that is correctly configured for the trigger it selected.
    switch (t)
    {
    case TRIGGER_TTE_AWARE:
    case TRIGGER_TIME_T1:
    case TRIGGER_TRAJECTORY_PREDICTIVE:
        return true;
    default:
        return false;
    }
}

void
NtnChoAlgorithm::SetServingCell(uint16_t cellId)
{
    // CHO-14: stamp the attach time so the dwell trigger has a reference. A
    // re-assertion of the SAME cell does not restart the dwell, or a periodic
    // caller refreshing the serving cell would hold the timer at zero forever.
    if (cellId != m_servingCellId)
    {
        m_servingSince = Simulator::Now();
    }
    m_servingCellId = cellId;
    // CHO-4: seed the serving geometry from the candidate map if the cell is
    // already known there, so the standardized triggers have something to
    // compare against from the first tick rather than only after a handover.
    auto it = m_candidates.find(cellId);
    if (it != m_candidates.end())
    {
        m_servingState = it->second;
        // Only claim the record is usable once it actually carries geometry.
        // Seeding an empty one and marking it valid would make ServingState()
        // prefer stale zeros over the live candidate entry, which is the same
        // class of bug as the one this member exists to fix.
        m_haveServingState = (m_servingState.slantRangeM > 0.0);
    }
    else if (m_servingState.cellId != cellId)
    {
        m_servingState = CandidateInfo{};
        m_servingState.cellId = cellId;
        m_haveServingState = false;
    }
}

const NtnChoAlgorithm::CandidateInfo*
NtnChoAlgorithm::ServingState() const
{
    // CHO-4: prefer the persistent serving record; fall back to the candidate
    // map for the pre-handover case where the serving cell is still listed.
    if (m_haveServingState && m_servingState.cellId == m_servingCellId)
    {
        return &m_servingState;
    }
    auto it = m_candidates.find(m_servingCellId);
    return (it != m_candidates.end()) ? &it->second : nullptr;
}

void
NtnChoAlgorithm::UpdateCandidateElevation(uint16_t cellId, double elevationDeg)
{
    auto it = m_candidates.find(cellId);
    if (it != m_candidates.end())
    {
        it->second.elevationDeg = elevationDeg;
    }
    if (cellId == m_servingCellId)
    {
        m_servingState.elevationDeg = elevationDeg;
    }
}

void
NtnChoAlgorithm::SeedCandidatePrediction(uint16_t cellId, Time tte, Time usable)
{
    auto it = m_candidates.find(cellId);
    if (it == m_candidates.end())
    {
        return;
    }
    it->second.tte = tte;
    it->second.usable = usable;
    it->second.tteAt = tte;
    it->second.usableAt = usable;
    it->second.tteComputedAt = Simulator::Now();
    it->second.tteUeEcef = m_uePosition.ToVector();
}

void
NtnChoAlgorithm::RefreshPrediction(CandidateInfo& cand)
{
    const Time now = Simulator::Now();
    const Vector ue = m_uePosition.ToVector();
    bool recompute = (m_config.tteCacheRefresh <= Seconds(0)) || cand.tteComputedAt < Seconds(0) ||
                     (now - cand.tteComputedAt >= m_config.tteCacheRefresh);
    if (!recompute)
    {
        const double dx = ue.x - cand.tteUeEcef.x;
        const double dy = ue.y - cand.tteUeEcef.y;
        const double dz = ue.z - cand.tteUeEcef.z;
        recompute = std::sqrt(dx * dx + dy * dy + dz * dz) > m_config.tteCacheMoveM;
    }
    if (recompute)
    {
        const auto r = m_tteEstimator->ComputeTte(m_uePosition, m_ueVelocity, cand.satId,
                                                  cand.beamId, m_config.gainThreshold_dB);
        ++m_tteEvalCount;
        cand.tte = r.tte;
        cand.usable = r.usable;
        cand.tteAt = r.tte;
        cand.usableAt = r.usable;
        cand.tteComputedAt = now;
        cand.tteUeEcef = ue;
        return;
    }
    // Age the cached prediction. A saturated exit (at the horizon) stays
    // saturated; the usable time ages at the candidate's current LOS rate.
    const Time el = now - cand.tteComputedAt;
    const Time horizon = m_tteEstimator->GetMaxPredictionWindow();
    cand.tte = (cand.tteAt >= horizon) ? cand.tteAt : std::max(Seconds(0), cand.tteAt - el);
    const double rate = (cand.tteAt > Seconds(0))
                            ? cand.usableAt.GetSeconds() / cand.tteAt.GetSeconds()
                            : 1.0;
    cand.usable = (cand.tteAt >= horizon)
                      ? cand.usableAt
                      : std::max(Seconds(0), cand.usableAt - Seconds(rate * el.GetSeconds()));
}

void
NtnChoAlgorithm::UpdateCandidateSlantRange(uint16_t cellId, double slantRangeM)
{
    auto it = m_candidates.find(cellId);
    if (it != m_candidates.end())
    {
        it->second.slantRangeM = slantRangeM;
    }
    if (cellId == m_servingCellId)
    {
        // CHO-4: the elevation and timing-advance triggers need the SERVING
        // slant range, which is no longer in the candidate map after a handover.
        m_servingState.cellId = cellId;
        m_servingState.slantRangeM = slantRangeM;
        m_haveServingState = true;
    }
}

NtnChoAlgorithm::MechanismStats
NtnChoAlgorithm::GetMechanismStats() const
{
    return m_mechStats;
}

double
NtnChoAlgorithm::ForecastSinr(const std::vector<std::pair<double, double>>& history,
                              double horizonS) const
{
    // Least-squares linear trend over the history window — the documented
    // stand-in for the PCHO GRU trajectory predictor (Yang et al.). With a
    // LEO pass the SINR trend over a few seconds is locally linear, so the
    // trend forecast captures the approach/recede dynamics the GRU learns.
    const size_t n = history.size();
    if (n < 2)
    {
        return n == 1 ? history.back().second : -100.0;
    }
    double sumT = 0, sumS = 0, sumTT = 0, sumTS = 0;
    for (const auto& [t, s] : history)
    {
        sumT += t;
        sumS += s;
        sumTT += t * t;
        sumTS += t * s;
    }
    const double denom = n * sumTT - sumT * sumT;
    if (std::abs(denom) < 1e-9)
    {
        return history.back().second;
    }
    const double slope = (n * sumTS - sumT * sumS) / denom;
    const double intercept = (sumS - slope * sumT) / n;
    const double tF = Simulator::Now().GetSeconds() + horizonS;
    return intercept + slope * tF;
}

double
NtnChoAlgorithm::ElevationFromSlantDeg(double slantRangeM) const
{
    if (slantRangeM <= 0.0)
    {
        return std::numeric_limits<double>::quiet_NaN();
    }
    // Spherical-Earth relation for a circular shell at the configured
    // altitude: sin(elev) = ((R+h)^2 - R^2 - d^2) / (2 R d).
    constexpr double kRe = 6371e3;
    const double rs = kRe + m_config.orbitAltitudeKm * 1e3;
    const double d = slantRangeM;
    const double s = (rs * rs - kRe * kRe - d * d) / (2.0 * kRe * d);
    if (s < -1.0 || s > 1.0)
    {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return std::asin(s) * 180.0 / M_PI;
}

void
NtnChoAlgorithm::EvaluateBeamDwell(CandidateInfo& cand)
{
    // CHO-14: a beam-dwell POLICY trigger, not a 3GPP event.
    //
    // The enum has always been documented as "Timer-based beam dwell trigger"
    // and carries no 3GPP citation, so this implements exactly that and nothing
    // more: once the UE has been attached to its serving beam for
    // beamDwellThreshold, admit any candidate that is actually usable. The
    // standardized time condition is TRIGGER_TIME_T1 (TS 38.331 condEventT1),
    // handled separately; conflating the two would put a 3GPP label on a policy.
    //
    // Quality is still required. A dwell timer alone would hand a UE onto a
    // candidate worse than the beam it is leaving, which is not a handover
    // policy, it is a timer.
    cand.admitted = false;

    if (m_servingCellId == INVALID_CELL_ID)
    {
        // Nothing to dwell on yet; initial acquisition is not a handover.
        return;
    }

    const Time dwell = Simulator::Now() - m_servingSince;
    if (dwell < m_config.beamDwellThreshold)
    {
        return;
    }

    const bool usable = (cand.sinr_dB >= m_config.qualityThreshold_dB);
    // And it must be better than staying, or the trigger churns the UE around a
    // ring of equally poor beams every time the timer expires.
    const bool better = !m_haveServingState ||
                        (cand.sinr_dB > m_servingState.sinr_dB + m_config.beamDwellHysteresis_dB);
    cand.admitted = usable && better;

    NS_LOG_DEBUG("beam-dwell: cell " << cand.cellId << " dwell=" << dwell.GetSeconds()
                 << "s thr=" << m_config.beamDwellThreshold.GetSeconds()
                 << "s sinr=" << cand.sinr_dB << " admitted=" << cand.admitted);
}

void
NtnChoAlgorithm::EvaluateEventA3(CandidateInfo& cand)
{
    // CHO-18: A3 had no A3 condition in it.
    //
    // The arm this replaces sat inside the D1-gated block and read, in full,
    // "A3: admit based purely on SINR comparison" followed by an unconditional
    // cand.admitted = true. There was no comparison. A3 admitted whatever the
    // D1 location condition had already admitted, which made it a duplicate of
    // TRIGGER_LOCATION_D1 wearing a measurement-event label, and tied a pure
    // measurement event to a location condition TS 38.331 does not involve.
    //
    // TS 38.331 CondEventA3 entering condition (5.5.4.4):
    //     Mn + Ofn + Ocn - Hys > Mp + Ofp + Ocp + Off
    // with the per-cell and per-frequency offsets zero here, so it reduces to
    // the neighbour beating the serving cell by a3Offset_dB, held for the
    // time-to-trigger before the candidate is admitted.
    cand.admitted = false;
    cand.tte = Seconds(0); // A3 is a measurement event, it predicts nothing

    const CandidateInfo* servingIt = ServingState();
    if (!servingIt)
    {
        cand.a3MetSince = Seconds(-1.0);
        return;
    }
    if (cand.cellId == m_servingCellId)
    {
        cand.a3MetSince = Seconds(-1.0);
        return; // the serving cell is not a neighbour of itself
    }

    const bool entering = (cand.sinr_dB > servingIt->sinr_dB + m_config.a3Offset_dB);
    if (!entering)
    {
        cand.a3MetSince = Seconds(-1.0); // leaving condition resets the TTT
        return;
    }
    if (cand.a3MetSince < Seconds(0))
    {
        cand.a3MetSince = Simulator::Now();
    }
    cand.admitted = (Simulator::Now() - cand.a3MetSince >= m_config.a3TimeToTrigger);
}

void
NtnChoAlgorithm::EvaluateStandardNtnTrigger(CandidateInfo& cand)
{
    cand.admitted = false;
    cand.tte = Seconds(0);
    if (cand.sinr_dB < m_config.qualityThreshold_dB)
    {
        // The quality precondition IS the A4 entering condition (Thresh =
        // qualityThreshold_dB); leaving it resets the A4 time-to-trigger.
        cand.a4MetSince = Seconds(-1.0);
        return; // every class keeps the radio-quality precondition
    }
    if (cand.a4MetSince < Seconds(0))
    {
        cand.a4MetSince = Simulator::Now();
    }
    if (m_config.combineWithA4 &&
        Simulator::Now() - cand.a4MetSince < m_config.a3TimeToTrigger)
    {
        // Rel-17 combination semantics: the A4 leg must hold for the TTT
        // before a T1/D1/D2 CondEvent may admit the candidate.
        return;
    }
    constexpr double kC = 299792458.0;

    switch (m_config.triggerType)
    {
    case TRIGGER_TIME_T1: {
        // CHO-16: the standardized condition, when the scenario supplies its
        // epoch.
        //
        // TS 38.331 condEventT1 enters while the UE's own time lies inside
        // [t1-Threshold, t1-Threshold + duration], with t1-Threshold an
        // ABSOLUTE epoch broadcast in the conditional reconfiguration. What
        // this arm implemented under that name was a serving-cell
        // time-to-exit test - ephemeris-derived and useful, but a different
        // condition wearing a 3GPP label.
        if (m_config.t1ThresholdEpoch > Seconds(0))
        {
            // Wave 6A: evaluate the IE as signalled, t1-Threshold in 10 ms UTC
            // units since 1900 and duration in 100 ms units, against the UE's
            // UTC clock (TS 38.331 5.5.4.16: enter Mt > Thresh1, leave
            // Mt > Thresh1 + Duration).
            const CondEventT1Ie ie = GetCondEventT1Ie();
            cand.admitted =
                ie.IsInside(m_config.utcEpochUnixS + Simulator::Now().GetSeconds());
            break;
        }

        // Fallback: the time-to-exit behaviour every committed result was
        // measured with. Warned about once, because running it under the
        // condEventT1 name is exactly what the finding is about.
        if (!m_t1FallbackWarned)
        {
            m_t1FallbackWarned = true;
            NS_LOG_WARN("CHO-16: TRIGGER_TIME_T1 is running the serving time-to-exit "
                        "condition, not TS 38.331 condEventT1. Set ChoConfig::"
                        "t1ThresholdEpoch to a non-zero absolute epoch for the "
                        "standardized condition.");
        }
        if (!m_tteEstimator)
        {
            return;
        }
        const CandidateInfo* servingIt = ServingState();
        if (!servingIt)
        {
            return;
        }
        const auto servingTte = m_tteEstimator->ComputeTte(m_uePosition,
                                                           m_ueVelocity,
                                                           servingIt->satId,
                                                           servingIt->beamId,
                                                           m_config.gainThreshold_dB);
        cand.admitted = (servingTte.tte > Seconds(0) &&
                         servingTte.tte <= m_config.t1WindowDuration);
        break;
    }
    case TRIGGER_ELEVATION: {
        const CandidateInfo* servingIt = ServingState();
        if (!servingIt)
        {
            return;
        }
        // F7: the topocentric elevation when the scenario supplies it; the
        // spherical slant-range relation only as a fallback (it reads about
        // 0.4 deg low at 30 deg for a 6928 km shell against a 6371 km sphere).
        const double servingElev = std::isfinite(servingIt->elevationDeg)
                                       ? servingIt->elevationDeg
                                       : ElevationFromSlantDeg(servingIt->slantRangeM);
        const double candElev = std::isfinite(cand.elevationDeg)
                                    ? cand.elevationDeg
                                    : ElevationFromSlantDeg(cand.slantRangeM);
        cand.admitted = (!std::isnan(servingElev) && !std::isnan(candElev) &&
                         servingElev < m_config.elevationMinDeg &&
                         candElev >= m_config.elevationMinDeg + m_config.elevationHystDeg);
        break;
    }
    case TRIGGER_TIMING_ADVANCE: {
        const CandidateInfo* servingIt = ServingState();
        if (!servingIt || cand.slantRangeM <= 0.0 || servingIt->slantRangeM <= 0.0)
        {
            return;
        }
        const Time taServing = Seconds(2.0 * servingIt->slantRangeM / kC);
        const Time taCand = Seconds(2.0 * cand.slantRangeM / kC);
        cand.admitted = (taServing > m_config.taServingMax) ||
                        (taServing - taCand >= m_config.taAdvantage);
        break;
    }
    case TRIGGER_DISTANCE_D2: {
        // Rel-18 CondEventD2 (TS 38.331 §5.5.4.15a): both reference
        // locations MOVE with the satellites (live ephemeris beam centers).
        // Entering condition: Ml1 - Hys > Thresh1 AND Ml2 + Hys < Thresh2.
        const CandidateInfo* servingIt = ServingState();
        if (!servingIt)
        {
            return;
        }
        const double dServing = DistanceToMovingReference(*servingIt);
        const double dCand = DistanceToMovingReference(cand);
        if (dServing < 0.0 || dCand < 0.0)
        {
            return; // no ephemeris for one of the moving references
        }
        const double hys = m_config.d2HysteresisLocation_m;
        cand.admitted = (dServing - hys > m_config.d2Thresh1_m) &&
                        (dCand + hys < m_config.d2Thresh2_m);
        break;
    }
    default:
        break;
    }
}

void
NtnChoAlgorithm::EvaluateLtmConditional(CandidateInfo& cand)
{
    // Rel-19 conditional LTM: the L1-filtered candidate measurement must
    // exceed the serving L1 quality + hysteresis for N consecutive reports
    // (LTM speed), AND the candidate must pass the ephemeris TTE stability
    // filter (CHO reliability) when an estimator is wired.
    //
    // The count advances once per L1 REPORT, i.e. once per advance of the L1
    // filter in UpdateMeasurement, not once per call of this function. Counting
    // calls let a 100 ms evaluation period satisfy "2 consecutive reports" on a
    // single 1 s report.
    if (cand.l1SampleSeq != cand.l1CountedSeq)
    {
        cand.l1CountedSeq = cand.l1SampleSeq;
        const bool above = cand.l1Filtered_dB >= m_servingSinr_dB + m_config.ltmHysteresis_dB;
        cand.l1AboveCount = above ? std::min<uint8_t>(cand.l1AboveCount + 1, 250) : 0;
    }

    bool tteOk = true;
    if (m_tteEstimator)
    {
        auto tteResult = m_tteEstimator->ComputeTte(m_uePosition,
                                                    m_ueVelocity,
                                                    cand.satId,
                                                    cand.beamId,
                                                    m_config.gainThreshold_dB);
        cand.tte = tteResult.tte;
        // Apply the CHO-reliability TTE filter only when an estimate exists,
        // i.e. the predictor knows this satellite. ComputeTte returns zero both
        // for an unknown satellite and for a terminal already outside the gain
        // contour; only the first is "unknown". A known satellite whose beam
        // does not cover the terminal has no time left and must not pass.
        GeoCoordinate satPos;
        const bool satKnown =
            m_orbitPredictor && m_orbitPredictor->ResolveSatPosition(cand.satId, satPos);
        tteOk = !satKnown || (cand.tte >= m_config.tteMinimum);
    }
    cand.admitted = (cand.l1AboveCount >= m_config.ltmConsecutiveReports) && tteOk &&
                    (cand.sinr_dB >= m_config.qualityThreshold_dB);
}

void
NtnChoAlgorithm::EvaluateTrajectoryPredictive(CandidateInfo& cand)
{
    // PCHO: forecast both trajectories at +horizon; admit a candidate when
    // the serving cell is PREDICTED to fall below quality within the horizon
    // while the candidate is predicted to stay above it, and the candidate's
    // predicted time-of-stay (capped by the ephemeris TTE) clears the floor.
    const double h = m_config.predictionHorizon.GetSeconds();
    if (cand.sinrHistory.size() < m_config.predictionMinSamples ||
        m_servingSinrHistory.size() < m_config.predictionMinSamples)
    {
        cand.admitted = false;
        return;
    }
    const double servingPredicted = ForecastSinr(m_servingSinrHistory, h);
    cand.predictedSinr_dB = ForecastSinr(cand.sinrHistory, h);

    // Predicted time-of-stay: time until the candidate's forecast trend
    // crosses the quality threshold (clamped to [0, 10*h]), fused with the
    // ephemeris TTE when available.
    double tosS = 10.0 * h;
    const double now = Simulator::Now().GetSeconds();
    const double slope = (cand.predictedSinr_dB - cand.sinr_dB) / std::max(1e-3, h);
    if (slope < -1e-6)
    {
        tosS = std::max(0.0, (cand.sinr_dB - m_config.qualityThreshold_dB) / -slope);
    }
    if (m_tteEstimator)
    {
        auto tteResult = m_tteEstimator->ComputeTte(m_uePosition,
                                                    m_ueVelocity,
                                                    cand.satId,
                                                    cand.beamId,
                                                    m_config.gainThreshold_dB);
        cand.tte = tteResult.tte;
        if (cand.tte > Seconds(0)) // zero = no ephemeris registered (unknown)
        {
            tosS = std::min(tosS, cand.tte.GetSeconds());
        }
    }
    cand.predictedTos = Seconds(tosS);
    (void)now;

    // PCHO fires proactively on EITHER predicted condition (Yang et al.):
    //  (a) predicted serving outage within the horizon, or
    //  (b) predicted best-server change — the candidate trajectory is forecast
    //      to exceed the serving trajectory by the hysteresis margin.
    const bool servingWillDegrade = servingPredicted < m_config.qualityThreshold_dB;
    const bool bestServerChange =
        cand.predictedSinr_dB >= servingPredicted + m_config.pchoHysteresis_dB;
    const bool candidateWillHold = cand.predictedSinr_dB >= m_config.qualityThreshold_dB;
    cand.admitted = (servingWillDegrade || bestServerChange) && candidateWillHold &&
                    (cand.predictedTos >= m_config.minPredictedTos) &&
                    (cand.sinr_dB >= m_config.qualityThreshold_dB);
}

void
NtnChoAlgorithm::StartMonitoring(GeoCoordinate uePosition, Vector ueVelocity)
{
    NS_LOG_FUNCTION(this);
    m_uePosition = uePosition;
    m_ueVelocity = ueVelocity;

    if (m_state == CHO_PREPARED || m_state == CHO_CONDITION_MONITORING)
    {
        // A second call restarts the loop instead of adding a second chain.
        if (m_monitorEvent.IsPending())
        {
            Simulator::Cancel(m_monitorEvent);
        }
        m_monitoringActive = true;
        TransitionState(CHO_CONDITION_MONITORING);
        DoEvaluateConditions();
    }
}

void
NtnChoAlgorithm::UpdateUeKinematics(GeoCoordinate uePosition, Vector ueVelocity)
{
    m_uePosition = uePosition;
    m_ueVelocity = ueVelocity;
}

void
NtnChoAlgorithm::StopMonitoring()
{
    NS_LOG_FUNCTION(this);
    m_monitoringActive = false;
    if (m_monitorEvent.IsPending())
    {
        Simulator::Cancel(m_monitorEvent);
    }
}

void
NtnChoAlgorithm::DoEvaluateConditions()
{
    if (m_state != CHO_CONDITION_MONITORING)
    {
        // A handover is executing; ReturnToRest() resumes the loop.
        return;
    }

    EvaluateConditions();

    // Schedule the next evaluation, unless a callback fired from the
    // evaluation above stopped the loop or already rescheduled it (a handover
    // executed and completed inside it).
    if (m_monitoringActive && m_state == CHO_CONDITION_MONITORING && !m_monitorEvent.IsPending())
    {
        m_monitorEvent = Simulator::Schedule(m_config.conditionMonitorPeriod,
                                             &NtnChoAlgorithm::DoEvaluateConditions,
                                             this);
    }
}

void
NtnChoAlgorithm::ReturnToRest()
{
    // The monitoring loop used to end at the first handover: completion and
    // T304 expiry both went to CHO_IDLE with the candidates still armed, and
    // nothing could leave CHO_IDLE again except adding a new candidate.
    if (m_candidates.empty())
    {
        TransitionState(CHO_IDLE);
        return;
    }
    if (!m_monitoringActive)
    {
        TransitionState(CHO_PREPARED);
        return;
    }
    TransitionState(CHO_CONDITION_MONITORING);
    if (!m_monitorEvent.IsPending())
    {
        m_monitorEvent = Simulator::Schedule(m_config.conditionMonitorPeriod,
                                             &NtnChoAlgorithm::DoEvaluateConditions,
                                             this);
    }
}

void
NtnChoAlgorithm::EvaluateConditions()
{
    NS_LOG_FUNCTION(this);

    // CHO-5: refuse to run a trigger that cannot possibly fire.
    //
    // Several triggers need an orbit predictor or a TTE estimator, which arrive
    // through NtnChoHelper::SetupConstellation(). A scenario that selects one of
    // them without calling it gets an algorithm whose condition checks all
    // return early: the trigger is silently dead for the whole run while the
    // scenario reports it as the mechanism under test. That is how a
    // conformance check can stay green while measuring nothing. Fail loudly
    // once, at the first evaluation, rather than produce a confident zero.
    if (!m_predicateCheckDone)
    {
        m_predicateCheckDone = true;
        // D1 measured against fixed reference locations reads no ephemeris.
        const bool d1OnFixedReferences = (m_config.triggerType == TRIGGER_LOCATION_D1 &&
                                          m_config.d1UseFixedReferenceLocations);
        NS_ABORT_MSG_IF(TriggerNeedsOrbitPredictor(m_config.triggerType) &&
                            !d1OnFixedReferences && !m_orbitPredictor,
                        "CHO trigger " << static_cast<uint32_t>(m_config.triggerType)
                                       << " evaluates a moving reference point and needs an "
                                          "orbit predictor, which was not supplied. Call "
                                          "NtnChoHelper::SetupConstellation() before "
                                          "CreateChoAlgorithm(). Continuing would leave the "
                                          "trigger permanently unable to fire while still "
                                          "being reported as active.");
        // CHO-16: T1 driven by its standardized absolute epoch reads the
        // clock, not the ephemeris, so it does not need the estimator.
        const bool t1RunsOnTheClock = (m_config.triggerType == TRIGGER_TIME_T1 &&
                                       m_config.t1ThresholdEpoch > Seconds(0));
        NS_ABORT_MSG_IF(TriggerNeedsTteEstimator(m_config.triggerType) && !t1RunsOnTheClock &&
                            !m_tteEstimator,
                        "CHO trigger " << static_cast<uint32_t>(m_config.triggerType)
                                       << " needs a time-to-exit estimator, which was not "
                                          "supplied. Call NtnChoHelper::SetupConstellation() "
                                          "before CreateChoAlgorithm(), or select a trigger "
                                          "that runs on measurements alone.");
    }

    for (auto& [cellId, cand] : m_candidates)
    {
        // The serving cell is tracked for hysteresis/outage prediction but is
        // never admitted as its own handover target.
        if (cellId == m_servingCellId)
        {
            cand.admitted = false;
            continue;
        }

        // ---- Novel 6G triggers: measurement-driven, not D1-gated ----
        if (m_config.triggerType == TRIGGER_LTM_CONDITIONAL)
        {
            EvaluateLtmConditional(cand);
            m_candidateEvalTrace(cellId, cand.sinr_dB, cand.tte, cand.admitted);
            if (cand.admitted && !m_admitCallback.IsNull())
            {
                m_admitCallback(cellId, cand.sinr_dB, cand.tte);
            }
            continue;
        }
        if (m_config.triggerType == TRIGGER_TRAJECTORY_PREDICTIVE)
        {
            EvaluateTrajectoryPredictive(cand);
            m_candidateEvalTrace(cellId, cand.sinr_dB, cand.tte, cand.admitted);
            if (cand.admitted && !m_admitCallback.IsNull())
            {
                m_admitCallback(cellId, cand.sinr_dB, cand.tte);
            }
            continue;
        }
        // CHO-14: the beam-dwell trigger had no dispatch arm at all.
        //
        // TRIGGER_TIME_BASED matched none of the branches here, fell through to
        // the D1 path, and then matched none of the four arms there either, so
        // cand.admitted was never set true and SelectBestCandidate - which
        // requires admitted - returned INVALID_CELL_ID forever. A configured
        // trigger that can never fire is worse than an absent one: the scenario
        // runs, reports no handovers, and looks like a mobility result.
        if (m_config.triggerType == TRIGGER_TIME_BASED)
        {
            EvaluateBeamDwell(cand);
            m_candidateEvalTrace(cellId, cand.sinr_dB, cand.tte, cand.admitted);
            if (cand.admitted && !m_admitCallback.IsNull())
            {
                m_admitCallback(cellId, cand.sinr_dB, cand.tte);
            }
            continue;
        }
        if (m_config.triggerType == TRIGGER_TIME_T1 ||
            m_config.triggerType == TRIGGER_ELEVATION ||
            m_config.triggerType == TRIGGER_TIMING_ADVANCE ||
            m_config.triggerType == TRIGGER_DISTANCE_D2)
        {
            EvaluateStandardNtnTrigger(cand);
            m_candidateEvalTrace(cellId, cand.sinr_dB, cand.tte, cand.admitted);
            if (cand.admitted && !m_admitCallback.IsNull())
            {
                m_admitCallback(cellId, cand.sinr_dB, cand.tte);
            }
            continue;
        }

        // CHO-18: A3 is a measurement event and is dispatched before the D1
        // step, because gating it on the location condition is what turned it
        // into a copy of TRIGGER_LOCATION_D1.
        if (m_config.triggerType == TRIGGER_EVENT_A3)
        {
            EvaluateEventA3(cand);
            m_candidateEvalTrace(cellId, cand.sinr_dB, cand.tte, cand.admitted);
            if (cand.admitted && !m_admitCallback.IsNull())
            {
                m_admitCallback(cellId, cand.sinr_dB, cand.tte);
            }
            continue;
        }

        // Step 1: Check D1 condition
        // tteRequireD1 = false: an Earth-moving cell has no fixed reference
        // location for D1 to measure against, so time-to-exit admission runs on
        // quality and predicted exit alone.
        const bool skipD1 = (m_config.triggerType == TRIGGER_TTE_AWARE && !m_config.tteRequireD1);
        bool d1Now = skipD1 ? true : CheckD1Condition(cand);

        if (d1Now && !cand.d1Met)
        {
            cand.d1Met = true;
            cand.d1MetSince = Simulator::Now();
            NS_LOG_DEBUG("D1 condition MET for cell " << cellId);
        }
        else if (!d1Now)
        {
            cand.d1Met = false;
            cand.admitted = false;
        }

        // Step 2: If D1 met and quality sufficient, compute TTE
        if (cand.d1Met && cand.sinr_dB >= m_config.qualityThreshold_dB)
        {
            if (m_tteEstimator && m_config.triggerType == TRIGGER_TTE_AWARE)
            {
                RefreshPrediction(cand);

                // Admit if TTE >= minimum
                cand.admitted = (cand.tte >= m_config.tteMinimum);
            }
            else if (m_config.triggerType == TRIGGER_LOCATION_D1)
            {
                // Baseline: admit based on D1 + quality only (no TTE)
                cand.admitted = true;
                cand.tte = Seconds(0); // Unknown
            }
            else if (m_config.triggerType == TRIGGER_THZ_BEAM_QUALITY)
            {
                // THz beam quality: check pointing error and THz SNR
                bool thzOk = EvaluateThzBeamQuality(cellId);
                if (thzOk)
                {
                    double thzTte = ComputeThzBeamTte(cellId);
                    cand.tte = Seconds(thzTte);
                    cand.admitted = (cand.tte >= m_config.tteMinimum);
                }
                else
                {
                    cand.admitted = false;
                    cand.tte = Seconds(0);
                }
            }
        }
        else if (cand.d1Met && cand.sinr_dB < m_config.qualityThreshold_dB)
        {
            cand.admitted = false;
        }

        // Fire trace
        m_candidateEvalTrace(cellId, cand.sinr_dB, cand.tte, cand.admitted);

        if (cand.admitted && !m_admitCallback.IsNull())
        {
            m_admitCallback(cellId, cand.sinr_dB, cand.tte);
        }
    }
}

uint16_t
NtnChoAlgorithm::SelectBestCandidate() const
{
    NS_LOG_FUNCTION(this);

    // ================================================================
    // THE NOVEL TTE-AWARE CANDIDATE SELECTION ALGORITHM
    //
    // Input:  Set of candidate cells with measured SINR and computed TTE
    // Output: Best candidate cell ID
    //
    // 1. Filter: remove candidates with SINR < Q_threshold
    // 2. Filter: remove candidates with TTE < TTE_minimum
    // 3. Select: candidate with maximum TTE
    // 4. Tie-break: if multiple within epsilon, pick highest SINR
    // ================================================================

    // ---- Novel 6G triggers have their own selection rules ----
    // CHO-14: the dwell trigger needs one too. The default rule below admits on
    // `admitted && d1Met && ...`, and the dwell trigger does not use D1 at all,
    // so a candidate it admitted would still be refused here and the trigger
    // would remain unable to fire even with its evaluation arm in place.
    if (m_config.triggerType == TRIGGER_TIME_BASED)
    {
        // Best available beam among those the dwell trigger admitted.
        const CandidateInfo* bestDwell = nullptr;
        for (const auto& [cellId, info] : m_candidates)
        {
            if (info.admitted && (!bestDwell || info.sinr_dB > bestDwell->sinr_dB))
            {
                bestDwell = &info;
            }
        }
        return bestDwell ? bestDwell->cellId : INVALID_CELL_ID;
    }
    if (m_config.triggerType == TRIGGER_LTM_CONDITIONAL)
    {
        // LTM: fastest-quality cell — max L1-filtered SINR among admitted.
        const CandidateInfo* bestLtm = nullptr;
        for (const auto& [cellId, info] : m_candidates)
        {
            if (info.admitted && (!bestLtm || info.l1Filtered_dB > bestLtm->l1Filtered_dB))
            {
                bestLtm = &info;
            }
        }
        return bestLtm ? bestLtm->cellId : INVALID_CELL_ID;
    }
    if (m_config.triggerType == TRIGGER_TRAJECTORY_PREDICTIVE)
    {
        // PCHO: max predicted time-of-stay; tie-break on predicted SINR.
        const CandidateInfo* bestP = nullptr;
        for (const auto& [cellId, info] : m_candidates)
        {
            if (!info.admitted)
            {
                continue;
            }
            if (!bestP || info.predictedTos > bestP->predictedTos ||
                (info.predictedTos == bestP->predictedTos &&
                 info.predictedSinr_dB > bestP->predictedSinr_dB))
            {
                bestP = &info;
            }
        }
        return bestP ? bestP->cellId : INVALID_CELL_ID;
    }

    if (m_config.triggerType == TRIGGER_TIME_T1 ||
        m_config.triggerType == TRIGGER_ELEVATION ||
        m_config.triggerType == TRIGGER_TIMING_ADVANCE ||
        m_config.triggerType == TRIGGER_DISTANCE_D2 ||
        m_config.triggerType == TRIGGER_EVENT_A3 ||
        m_config.triggerType == TRIGGER_LOCATION_D1)
    {
        // CHO-19: D2, A3 and D1 reached the default rule below, which requires
        // `tte >= tteMinimum`. All three deliberately set tte = 0, because none
        // of them computes a time-to-exit: D2 is a distance condition, A3 a
        // measurement event, D1 a location condition. So all three were admitted
        // by their evaluator and then refused by a filter belonging to a
        // different trigger, and could never be selected at any geometry. This
        // is CHO-14 again, three more times.
        //
        // The admit set already encodes the standardized condition; take the
        // strongest measured candidate.
        const CandidateInfo* bestStd = nullptr;
        for (const auto& [cellId, info] : m_candidates)
        {
            if (info.admitted && (!bestStd || info.sinr_dB > bestStd->sinr_dB))
            {
                bestStd = &info;
            }
        }
        return bestStd ? bestStd->cellId : INVALID_CELL_ID;
    }

    m_lastSelectViaNet = false;
    // N1: the ranking score, the expected usable time when configured
    const bool byUsable = m_config.rankByUsableTime;
    const auto score = [byUsable](const CandidateInfo* c) { return byUsable ? c->usable : c->tte; };
    const Time now = Simulator::Now();
    // N3: the cell just left through the safety net is not a target for
    // escapeHoldoff, unless nothing else is available
    const bool holdActive = m_config.escapeHoldoff > Seconds(0) && m_escapedCell != 0 &&
                            (now - m_escapedAt) < m_config.escapeHoldoff;
    const auto applyHold = [&](std::vector<const CandidateInfo*>& v) {
        if (!holdActive || v.size() <= 1)
        {
            return;
        }
        std::vector<const CandidateInfo*> w;
        for (const CandidateInfo* c : v)
        {
            if (c->cellId != m_escapedCell)
            {
                w.push_back(c);
            }
        }
        if (!w.empty())
        {
            v.swap(w);
        }
    };

    std::vector<const CandidateInfo*> admissible;

    for (const auto& [cellId, info] : m_candidates)
    {
        if (info.admitted &&
            info.d1Met &&
            info.sinr_dB >= m_config.qualityThreshold_dB &&
            info.tte >= m_config.tteMinimum)
        {
            admissible.push_back(&info);
        }
    }
    applyHold(admissible);

    // Sort by the ranking score, descending
    std::sort(admissible.begin(), admissible.end(),
              [&score](const CandidateInfo* a, const CandidateInfo* b) {
                  return score(a) > score(b);
              });

    // Exit-triggered execution: stay until the serving cell is about to be
    // lost, then take the admissible candidate with the best score. The
    // serving cell's exit and its sigma are recomputed at every evaluation.
    if (m_config.tteExitTriggered && m_tteEstimator)
    {
        const CandidateInfo* servingIt = ServingState();
        if (servingIt)
        {
            const auto servingTte = m_tteEstimator->ComputeTte(m_uePosition,
                                                               m_ueVelocity,
                                                               servingIt->satId,
                                                               servingIt->beamId,
                                                               m_config.gainThreshold_dB);
            ++m_tteEvalCount;
            // No serving measurement yet means the quality is unknown, not lost:
            // the member's initial value is a sentinel, and reading it as a
            // collapsed link handed every freshly attached terminal over at once.
            const bool belowFloor = !m_servingSinrHistory.empty() &&
                                    m_servingSinr_dB < m_config.tteServingFloor_dB;
            if (!belowFloor)
            {
                m_servingBelowFloorSince = Seconds(-1);
            }
            else if (m_servingBelowFloorSince < Seconds(0))
            {
                m_servingBelowFloorSince = now;
            }
            const bool qualityLost =
                belowFloor && (now - m_servingBelowFloorSince >= m_config.tteServingFloorTtt);
            Time margin = m_config.tteExitMargin;
            double sigR = m_config.ephSigmaRadialM;
            double sigA = m_config.ephSigmaAlongM;
            double sigC = m_config.ephSigmaCrossM;
            if (!m_ephSigmaProvider.IsNull())
            {
                const Vector sig = m_ephSigmaProvider(servingIt->satId);
                sigR = sig.x;
                sigA = sig.y;
                sigC = sig.z;
            }
            if (sigR > 0.0 || sigA > 0.0 || sigC > 0.0)
            {
                const double sigmaS = m_tteEstimator->ComputeTteSigma(m_uePosition,
                                                                      m_ueVelocity,
                                                                      servingIt->satId,
                                                                      servingIt->beamId,
                                                                      m_config.gainThreshold_dB,
                                                                      sigR,
                                                                      sigA,
                                                                      sigC);
                m_tteEvalCount += 7;
                margin += Seconds(m_config.tteMarginZ * sigmaS);
            }
            m_lastExitMargin = margin;
            m_lastServingTte = servingTte.tte;
            m_plannedTarget = admissible.empty() ? INVALID_CELL_ID : admissible.front()->cellId;
            if (!qualityLost && servingTte.tte > margin)
            {
                return INVALID_CELL_ID; // serving cell still has life left
            }
            if (qualityLost)
            {
                // F2: the serving link is lost, so any candidate that meets the
                // quality floor beats staying. tau_min and the better-than-
                // serving test describe a planned exit, not an escape; applying
                // them here left a terminal on a dead link whenever no candidate
                // had ten seconds of predicted coverage left.
                // F23: nor does an escape require time left inside the
                // quality-feasible contour. tte is the time to exit e_Q, so with
                // e_Q = 40 deg every strong satellite below 40 deg has tte = 0 and
                // was excluded; the terminal then stayed on its blocked link
                // until radio link failure (urban: 9.4 RLF per terminal-hour at
                // e_Q = 40 deg against 0.6 at 25 deg). Prepared candidates are
                // covering satellites (the scenario releases those that leave
                // coverage), so every prepared candidate above the floor is
                // admissible; ties of the score, frequent at 0, go to the
                // strongest candidate.
                std::vector<const CandidateInfo*> pool;
                for (const auto& [cellId, info] : m_candidates)
                {
                    if (cellId != m_servingCellId && info.d1Met &&
                        info.sinr_dB >= m_config.qualityThreshold_dB)
                    {
                        pool.push_back(&info);
                    }
                }
                if (m_config.escapeByQuality)
                {
                    // R2: the strongest candidate that is better than the
                    // serving link, as the standardized fallback does.
                    pool.erase(std::remove_if(pool.begin(), pool.end(),
                                              [&](const CandidateInfo* c) {
                                                  return !(c->sinr_dB > m_servingSinr_dB);
                                              }),
                               pool.end());
                }
                applyHold(pool);
                if (pool.empty())
                {
                    return INVALID_CELL_ID;
                }
                if (m_config.escapeByQuality)
                {
                    const CandidateInfo* bestQ = *std::max_element(
                        pool.begin(), pool.end(), [](const CandidateInfo* a, const CandidateInfo* b) {
                            return a->sinr_dB < b->sinr_dB;
                        });
                    m_lastSelectViaNet = true;
                    return bestQ->cellId;
                }
                // An escape answers a measured loss, which the ephemeris cannot
                // see. Ranking every candidate above the floor by predicted
                // (usable) time picked weak, long-lived targets that were often
                // faded or blocked themselves, and the handover failed at
                // completion (97 % of the rule's failures were escapes). With
                // escapeNearBestDb >= 0 the ranking is restricted to candidates
                // within that margin of the strongest one.
                if (m_config.escapeNearBestDb >= 0.0)
                {
                    double strongest = -1e300;
                    for (const CandidateInfo* c : pool)
                    {
                        strongest = std::max(strongest, c->sinr_dB);
                    }
                    pool.erase(std::remove_if(pool.begin(), pool.end(),
                                              [&](const CandidateInfo* c) {
                                                  return c->sinr_dB < strongest - m_config.escapeNearBestDb;
                                              }),
                               pool.end());
                }
                const CandidateInfo* best = *std::max_element(
                    pool.begin(), pool.end(), [&score](const CandidateInfo* a, const CandidateInfo* b) {
                        const auto sa = score(a);
                        const auto sb = score(b);
                        if (sa != sb)
                        {
                            return sa < sb;
                        }
                        return a->sinr_dB < b->sinr_dB;
                    });
                m_lastSelectViaNet = true;
                NS_LOG_INFO("TTE safety-net selection: cell " << best->cellId);
                return best->cellId;
            }
            if (admissible.empty())
            {
                return INVALID_CELL_ID;
            }
            const CandidateInfo* best = admissible.front();
            if (best->tte <= servingTte.tte)
            {
                return INVALID_CELL_ID; // nothing outlives the cell we are on
            }
            NS_LOG_INFO("TTE exit-triggered selection: cell " << best->cellId << " (TTE="
                        << best->tte.GetSeconds() << " s, serving TTE="
                        << servingTte.tte.GetSeconds() << " s)");
            return best->cellId;
        }
    }

    if (admissible.empty())
    {
        NS_LOG_DEBUG("No admissible candidates for TTE-aware selection");
        return INVALID_CELL_ID;
    }

    if (m_config.requireBetterThanServing && m_tteEstimator && !m_config.tteExitTriggered)
    {
        const CandidateInfo* servingIt = ServingState();
        if (servingIt)
        {
            const auto servingTte = m_tteEstimator->ComputeTte(m_uePosition,
                                                               m_ueVelocity,
                                                               servingIt->satId,
                                                               servingIt->beamId,
                                                               m_config.gainThreshold_dB);
            const Time bestTte = admissible.front()->tte;

            // A19b: a tie AT THE PREDICTION HORIZON carries no information.
            //
            // The first version of this check declined whenever the serving TTE
            // was at least the best candidate's, and that turned "prefer staying
            // on a tie" into "never hand over": measured over a 600 s pass it
            // declined every single switch, because both sides sit at the 120 s
            // horizon for most of the pass and equality at a cap is an artifact
            // of where the estimator stops looking, not a statement that the two
            // cells are equally good.
            //
            // When both are saturated the comparison is skipped and selection
            // falls through to the ranking below. The rule only declines when it
            // can actually see both exits.
            const Time horizon = m_tteEstimator->GetMaxPredictionWindow();
            const Time margin = MilliSeconds(100);
            const bool bothSaturated = (servingTte.tte + margin >= horizon) &&
                                       (bestTte + margin >= horizon);
            if (!bothSaturated && servingTte.tte >= bestTte)
            {
                NS_LOG_DEBUG("staying: serving TTE " << servingTte.tte.GetSeconds()
                             << " s >= best candidate " << bestTte.GetSeconds() << " s");
                return INVALID_CELL_ID;
            }
        }
    }

    // Tie-breaking: within epsilon of the best TTE, pick highest SINR
    const CandidateInfo* best = admissible[0];
    for (size_t i = 1; i < admissible.size(); i++)
    {
        if ((best->tte - admissible[i]->tte) <= m_config.tteEpsilon &&
            admissible[i]->sinr_dB > best->sinr_dB)
        {
            best = admissible[i];
        }
    }

    NS_LOG_INFO("TTE-aware selection: cell " << best->cellId
                << " (TTE=" << best->tte.GetSeconds()
                << "s, SINR=" << best->sinr_dB << " dB)");
    return best->cellId;
}

void
NtnChoAlgorithm::SetCandidateStateForTest(uint16_t cellId, Time tte, bool admitted, bool d1Met)
{
    auto it = m_candidates.find(cellId);
    if (it == m_candidates.end())
    {
        return;
    }
    it->second.tte = tte;
    it->second.admitted = admitted;
    it->second.d1Met = d1Met;
}

uint16_t
NtnChoAlgorithm::SelectBaselineA3(double servingSinr_dB) const
{
    NS_LOG_FUNCTION(this << servingSinr_dB);

    uint16_t bestCell = INVALID_CELL_ID;
    double bestSinr = -200.0;

    for (const auto& [cellId, info] : m_candidates)
    {
        // A3: neighbor SINR > serving SINR + offset
        if (info.sinr_dB > (servingSinr_dB + m_config.a3Offset_dB) &&
            info.sinr_dB > bestSinr)
        {
            bestSinr = info.sinr_dB;
            bestCell = cellId;
        }
    }

    return bestCell;
}

uint16_t
NtnChoAlgorithm::SelectBaselineLocationOnly() const
{
    NS_LOG_FUNCTION(this);

    uint16_t bestCell = INVALID_CELL_ID;
    double bestSinr = -200.0;

    for (const auto& [cellId, info] : m_candidates)
    {
        if (info.d1Met && info.sinr_dB >= m_config.qualityThreshold_dB &&
            info.sinr_dB > bestSinr)
        {
            bestSinr = info.sinr_dB;
            bestCell = cellId;
        }
    }

    return bestCell;
}

void
NtnChoAlgorithm::ExecuteHandover(uint16_t targetCellId)
{
    NS_LOG_FUNCTION(this << targetCellId);

    if (targetCellId == INVALID_CELL_ID)
    {
        NS_LOG_WARN("Cannot execute HO to invalid cell");
        m_handoverOutcomeTrace(targetCellId, false, "InvalidTarget");
        return;
    }
    if (m_state == CHO_EXECUTING)
    {
        // One reconfiguration-with-sync at a time (TS 38.331 5.3.5.8.3). A
        // second request used to overwrite m_t304Event without cancelling it,
        // so the first timer later expired and counted a failure for a
        // handover that had been superseded.
        NS_LOG_WARN("ExecuteHandover(" << targetCellId << ") ignored: handover to cell "
                                       << m_pendingTargetCell << " is still executing");
        return;
    }

    // N3: remember the cell left through the safety net
    if (m_lastSelectViaNet)
    {
        m_escapedCell = m_servingCellId;
        m_escapedAt = Simulator::Now();
        m_lastSelectViaNet = false;
    }

    // Record Time-of-Stay from last handover
    Time tos = Seconds(0);
    if (m_lastHoTime > Seconds(0))
    {
        tos = Simulator::Now() - m_lastHoTime;
    }

    uint16_t sourceCell = m_servingCellId;

    // Check for ping-pong
    bool isPingPong = (targetCellId == m_lastSourceCell &&
                       tos < Seconds(5.0)); // 5s ping-pong threshold

    TransitionState(CHO_EXECUTING);

    // ---- Novel 6G execution accounting (LTM fast switch + RACH-less) ----
    // Base execution latency: Rel-19 LTM = MAC-CE cell switch (tens of ms);
    // classic CHO = RRC reconfiguration execution.
    const bool isLtm = (m_config.triggerType == TRIGGER_LTM_CONDITIONAL);
    // Time::ToDouble keeps the sub-millisecond part; GetMilliSeconds() is an
    // integer and truncated it.
    double interruptionMs = (isLtm ? m_config.ltmSwitchDelay : m_config.choExecutionDelay)
                                .ToDouble(Time::MS);
    // RACH-less (RCHO): with UE GNSS + satellite ephemeris (SIB19) the target
    // TA is pre-compensated (TS 38.821 §6.3.3), so the RACH is skipped;
    // otherwise the NTN RACH (incl. slant RTT) is paid.
    auto targetIt = m_candidates.find(targetCellId);
    const bool haveSlant = (targetIt != m_candidates.end() && targetIt->second.slantRangeM > 0.0);
    if (m_config.rachLess && haveSlant)
    {
        m_mechStats.lastPreCompTaUs =
            2.0 * targetIt->second.slantRangeM / 299792458.0 * 1e6; // round-trip TA
        // CHO-10: a RACH-less execution crosses the air interface zero times
        // for random access, which is the whole point of pre-compensating the
        // TA from ephemeris and GNSS (TS 38.821 section 6.3.3).
        m_mechStats.lastRachTraversals = 0;
        m_mechStats.lastRachPropagationMs = 0.0;
        // P0-8: the RRCReconfigurationComplete leg on the configured grant
        // (TS 38.300 9.2.3.2) is one UE-to-target traversal; skipping the RACH
        // does not skip it.
        if (m_config.countRachLessCompletion)
        {
            interruptionMs += targetIt->second.slantRangeM / 299792458.0 * 1e3;
        }
        ++m_mechStats.rachLessExecutions;
        // CHO-12: hand the pre-compensation to whoever owns timing advance.
        // Without this the value stopped in a stats struct and RACH-less
        // changed no transmit timing anywhere.
        if (!m_preCompSink.IsNull())
        {
            const Time rtt = MicroSeconds(static_cast<int64_t>(m_mechStats.lastPreCompTaUs));
            // Fully pre-compensated: the UE applies the whole round trip, so
            // the gNB measures no residual. That is what skipping the RACH
            // rests on.
            m_preCompSink(rtt, rtt);
        }
    }
    else
    {
        // CHO-10. Slant-dependent RACH cost. This used to charge 2*slant/c,
        // a single round trip, for a four-message procedure. TS 38.321
        // section 5.1 contention-based random access is msg1 preamble, msg2
        // random-access response, msg3 scheduled transmission and msg4
        // contention resolution: four one-way traversals, or two slant round
        // trips, plus the RAR window and processing. One round trip
        // under-counted every handover by a full slant RTT, roughly 10 ms at
        // 1500 km, which is the same order as the interruption being reported.
        //
        // Fall back to the constant only when the target's slant is unknown.
        if (haveSlant)
        {
            const double oneWayMs = targetIt->second.slantRangeM / 299792458.0 * 1e3;
            const double propMs =
                static_cast<double>(m_config.rachOneWayTraversals) * oneWayMs;
            const double rachMs = propMs +
                                  m_config.rachResponseWindow.ToDouble(Time::MS) +
                                  m_config.rachProcessingDelay.ToDouble(Time::MS);
            interruptionMs += rachMs;
            m_mechStats.lastRachTraversals = m_config.rachOneWayTraversals;
            m_mechStats.lastRachPropagationMs = propMs;
        }
        else
        {
            interruptionMs += m_config.rachDuration.ToDouble(Time::MS);
            m_mechStats.lastRachTraversals = 0;
            m_mechStats.lastRachPropagationMs = 0.0;
        }
        ++m_mechStats.rachExecutions;
        // CHO-12: the un-compensated case, reported so a consumer sees the
        // difference. The UE applies nothing, so the whole round trip is
        // residual - which is precisely why the RACH has to be paid.
        if (!m_preCompSink.IsNull() && haveSlant)
        {
            const double rttUs = 2.0 * targetIt->second.slantRangeM / 299792458.0 * 1e6;
            m_preCompSink(MicroSeconds(static_cast<int64_t>(rttUs)), Time());
        }
    }
    if (isLtm)
    {
        ++m_mechStats.ltmSwitches;
    }
    if (m_config.triggerType == TRIGGER_TRAJECTORY_PREDICTIVE)
    {
        ++m_mechStats.pchoTriggers;
    }
    m_mechStats.lastInterruptionMs = interruptionMs;
    m_mechStats.totalInterruptionMs += interruptionMs;

    // Fire execution trace
    m_handoverExecutedTrace(sourceCell, targetCellId, tos);

    // ---- GAP H2 FIX: T304 must be able to EXPIRE -------------------------
    // TS 38.331 §5.3.5.8.3: T304 starts when the UE applies the
    // reconfiguration-with-sync and stops only when the handover COMPLETES; if
    // it expires the UE declares handover failure and re-establishes. The old
    // code scheduled T304 here and then unconditionally Simulator::Cancel()'d it
    // ~20 lines below, in the SAME call — so expiry was unreachable and every
    // handover "succeeded" by construction, regardless of what the radio did.
    // The timer now survives this function and is stopped only by
    // NotifyHandoverComplete() (driven by the radio's RRC completion trace).
    m_t304Event = Simulator::Schedule(m_config.t304Timer, [this, targetCellId]() {
        NS_LOG_WARN("T304 expired for HO to cell " << targetCellId
                                                   << " — handover FAILURE (TS 38.331 5.3.5.8.3)");
        ++m_mechStats.handoverFailures;
        m_handoverOutcomeTrace(targetCellId, false, "T304Expired");
        // Failure: the UE did NOT arrive at the target; keep the serving cell as
        // it was and go back to monitoring so a later attempt can be prepared.
        m_pendingTargetCell = INVALID_CELL_ID;
        m_pendingPingPong = false;
        ReturnToRest();
    });

    m_lastSourceCell = sourceCell;
    m_lastHoTime = Simulator::Now();
    m_pendingTargetCell = targetCellId;
    m_pendingPingPong = isPingPong;

    // ---- Actuate ---------------------------------------------------------
    // The callback is the bridge to the real radio (see
    // NtnRealStackHelper::TriggerHandover): it issues a genuine X2/Xn
    // reconfiguration-with-sync. The outcome then arrives asynchronously via
    // NotifyHandoverComplete() from the RRC HandoverEndOk trace — it is NOT
    // knowable here, which is the whole point of T304.
    if (!m_hoCallback.IsNull())
    {
        m_hoCallback(sourceCell, targetCellId);
        // Serving cell is updated on CONFIRMED completion, not on request.
        return;
    }

    // No radio wired: this instance is being used as a standalone decision model
    // (analysis / unit tests / trace-only studies). Self-complete so those uses
    // keep working, but be explicit that nothing was actuated — a decision
    // module must never silently look like a control loop.
    NS_LOG_INFO("no handover callback registered — completing the CHO decision in the model only "
                "(no radio was actuated; wire NtnRealStackHelper::TriggerHandover to close the "
                "loop)");
    NotifyHandoverComplete(targetCellId, true);
}

void
NtnChoAlgorithm::NotifyHandoverComplete(uint16_t cellId, bool success)
{
    // Called by the radio bridge when the RRC reports the outcome
    // (HandoverEndOk -> success). Stops T304 per TS 38.331 §5.3.5.8.3.
    if (m_t304Event.IsPending())
    {
        Simulator::Cancel(m_t304Event);
    }
    // The ping-pong flag belongs to the handover ExecuteHandover() requested.
    // A completion for another cell (the radio moved by itself) must not
    // inherit it from an earlier request.
    const bool pingPong = (cellId == m_pendingTargetCell) && m_pendingPingPong;
    m_pendingTargetCell = INVALID_CELL_ID;
    m_pendingPingPong = false;
    if (!success)
    {
        ++m_mechStats.handoverFailures;
        m_handoverOutcomeTrace(cellId, false, "HandoverFailure");
        ReturnToRest();
        return;
    }

    // CHO-20: remember the cell we are leaving, and its live geometry, before
    // the serving id moves. It becomes a neighbour the moment this completes.
    const uint16_t previousServing = m_servingCellId;
    const CandidateInfo previousServingState = m_servingState;
    const bool havePreviousServingState = m_haveServingState;

    m_servingCellId = cellId;
    m_handoverOutcomeTrace(cellId, true, pingPong ? "PingPong" : "Success");
    TransitionState(CHO_COMPLETED);

    // ---- GAP H3 FIX: re-arm instead of going permanently silent -----------
    // The old code did m_candidates.clear() here and nothing ever re-prepared
    // them, so SelectBestCandidate() returned 0 forever and every run was capped
    // at exactly ONE handover — the advertised multi-handover KPIs (ToS
    // distribution, ping-pong rate) could not structurally contain more than one
    // event. Rel-17 CHO keeps prepared candidates across an execution
    // (attemptCondReconfig), so drop only the cell we just moved TO (it is now
    // the serving cell, not a candidate) and keep the rest armed.
    // CHO-4: capture the new serving cell's geometry BEFORE dropping it from
    // the candidate map, so the triggers that compare against serving keep
    // working for the rest of the run.
    {
        auto newServing = m_candidates.find(cellId);
        if (newServing != m_candidates.end())
        {
            m_servingState = newServing->second;
            m_haveServingState = true;
        }
    }
    m_candidates.erase(cellId);

    // CHO-20: re-arm the cell we just left, which is what actually drained the
    // candidate map.
    //
    // GAP H3 above stopped clearing every candidate and kept "the rest" armed.
    // In a two-cell scenario there is no rest: the map holds {A, B}, the UE is
    // on A, a handover to B erases B, a handover back to A erases A, and from
    // the second execution onward the map is EMPTY for the remainder of the
    // run. Every trigger then evaluates nothing and SelectBestCandidate returns
    // INVALID_CELL_ID at every tick regardless of geometry, which is why all six
    // trigger classes produced byte-identical output: none of them was running.
    //
    // Rel-17 keeps prepared candidates across an execution, and the cell just
    // vacated is a legitimate neighbour, so put it back with the geometry the
    // serving record was carrying and its condition timers reset.
    if (previousServing != INVALID_CELL_ID && previousServing != cellId &&
        m_candidates.find(previousServing) == m_candidates.end() &&
        m_candidates.size() < m_config.maxCandidates)
    {
        CandidateInfo back = havePreviousServingState ? previousServingState : CandidateInfo{};
        back.cellId = previousServing;
        back.admitted = false;
        back.d1Met = false;
        back.tte = Seconds(0);
        back.a3MetSince = Seconds(-1.0);
        back.a4MetSince = Seconds(-1.0);
        back.l1AboveCount = 0;
        m_candidates[previousServing] = back;
    }
    ReturnToRest();
}

void
NtnChoAlgorithm::CancelHandover()
{
    NS_LOG_FUNCTION(this);
    StopMonitoring();
    if (m_t304Event.IsPending())
    {
        Simulator::Cancel(m_t304Event);
    }
    TransitionState(CHO_IDLE);
}

NtnChoAlgorithm::ChoState
NtnChoAlgorithm::GetState() const
{
    return m_state;
}

std::map<uint16_t, NtnChoAlgorithm::CandidateInfo>
NtnChoAlgorithm::GetCandidates() const
{
    return m_candidates;
}

uint32_t
NtnChoAlgorithm::GetNumAdmittedCandidates() const
{
    uint32_t count = 0;
    for (const auto& [id, info] : m_candidates)
    {
        if (info.admitted)
        {
            count++;
        }
    }
    return count;
}

void
NtnChoAlgorithm::SetHandoverExecutionCallback(HandoverExecutionCallback cb)
{
    m_hoCallback = cb;
}

void
NtnChoAlgorithm::SetEphSigmaProvider(EphSigmaProvider cb)
{
    m_ephSigmaProvider = cb;
}

void
NtnChoAlgorithm::SetCandidateAdmittedCallback(CandidateAdmittedCallback cb)
{
    m_admitCallback = cb;
}

bool
NtnChoAlgorithm::CheckD1Condition(const CandidateInfo& cand) const
{
    // TS 38.331 5.5.4.15: condEventD1 measures the UE against two FIXED
    // reference locations, referenceLocation1 (Ml1, serving leg) and
    // referenceLocation2 (Ml2, candidate leg). Moving references are D2.
    if (m_config.d1UseFixedReferenceLocations)
    {
        const Vector ue = m_uePosition.ToVector();
        const auto distanceTo = [&ue](const Vector& ref) {
            const double ex = ue.x - ref.x;
            const double ey = ue.y - ref.y;
            const double ez = ue.z - ref.z;
            return std::sqrt(ex * ex + ey * ey + ez * ez);
        };
        const CondEventD1Ie fixedIe = GetCondEventD1Ie();
        if (!fixedIe.CandidateLegMet(distanceTo(m_config.d1ReferenceLocation2)))
        {
            return false;
        }
        if (m_config.d1ServingThreshold_m >= 0.0)
        {
            return fixedIe.ServingLegMet(distanceTo(m_config.d1ReferenceLocation1));
        }
        return true;
    }

    // Documented fallback (ChoConfig::d1UseFixedReferenceLocations = false):
    // the live beam centers, which move with the satellite on an Earth-moving
    // cell. Said once, because this is the D2 reference under D1 thresholds.
    if (!m_d1FallbackWarned)
    {
        m_d1FallbackWarned = true;
        NS_LOG_WARN("condEventD1 is running on the moving beam-center fallback, not on fixed "
                    "reference locations. Set ChoConfig::d1UseFixedReferenceLocations and "
                    "d1ReferenceLocation1/2 for the TS 38.331 5.5.4.15 condition.");
    }
    if (!m_orbitPredictor)
    {
        return false;
    }

    auto snap = m_orbitPredictor->GetBeamSnapshot(cand.satId, cand.beamId, m_uePosition);

    // D1: UE within d1Threshold of beam center
    Vector ueCart = m_uePosition.ToVector();
    Vector bcCart = snap.beamCenter.ToVector();
    double dx = ueCart.x - bcCart.x;
    double dy = ueCart.y - bcCart.y;
    double dz = ueCart.z - bcCart.z;
    double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

    // Wave 6A: thresholds and hysteresis as signalled (50 m / 10 m steps),
    // entering condition per TS 38.331 5.5.4.15.
    const CondEventD1Ie ie = GetCondEventD1Ie();
    if (!ie.CandidateLegMet(dist))
    {
        return false;
    }
    if (m_config.d1ServingThreshold_m >= 0.0)
    {
        const CandidateInfo* serving = ServingState();
        if (!serving)
        {
            return false;
        }
        auto ss = m_orbitPredictor->GetBeamSnapshot(serving->satId, serving->beamId, m_uePosition);
        const Vector sc = ss.beamCenter.ToVector();
        const double ml1 = std::sqrt((ueCart.x - sc.x) * (ueCart.x - sc.x) +
                                     (ueCart.y - sc.y) * (ueCart.y - sc.y) +
                                     (ueCart.z - sc.z) * (ueCart.z - sc.z));
        return ie.ServingLegMet(ml1);
    }
    return true;
}

CondEventT1Ie
NtnChoAlgorithm::GetCondEventT1Ie() const
{
    bool clamped = false;
    const CondEventT1Ie ie =
        CondEventT1Ie::Encode(m_config.utcEpochUnixS + m_config.t1ThresholdEpoch.GetSeconds(),
                              m_config.t1WindowDuration,
                              &clamped);
    if (clamped && !m_t1ClampWarned)
    {
        m_t1ClampWarned = true;
        NS_LOG_WARN("condEventT1: configured window (duration "
                    << m_config.t1WindowDuration.As(Time::S)
                    << ") is outside the TS 38.331 range (duration 0.1-600 s); clamped to "
                    << ie.DurationTime().As(Time::S));
    }
    return ie;
}

CondEventD1Ie
NtnChoAlgorithm::GetCondEventD1Ie() const
{
    CondEventD1Ie ie;
    ie.distanceThreshFromReference2 = CondEventD1Ie::EncodeThreshold(m_config.d1Threshold_m);
    ie.distanceThreshFromReference1 =
        CondEventD1Ie::EncodeThreshold(std::max(0.0, m_config.d1ServingThreshold_m));
    ie.hysteresisLocation = CondEventD1Ie::EncodeHysteresis(m_config.d1HysteresisLocation_m);
    return ie;
}

double
NtnChoAlgorithm::DistanceToMovingReference(const CandidateInfo& cand) const
{
    if (!m_orbitPredictor)
    {
        return -1.0;
    }
    // CHO-12: NTN-NTN candidates reference the target SATELLITE, not its
    // ground beam centre. Resolving through the beam snapshot for a
    // satellite-to-satellite handover measures the wrong distance entirely -
    // it is the UE's offset from a ground footprint, which for a spaceborne
    // terminal is not the quantity the D2 thresholds are about.
    GeoCoordinate reference;
    if (cand.referenceKind == CandidateInfo::ReferenceKind::SatelliteEphemeris)
    {
        if (!m_orbitPredictor->ResolveSatPosition(cand.satId, reference))
        {
            return -1.0; // unknown satellite: say so rather than fall back
        }
    }
    else
    {
        reference = m_orbitPredictor->GetBeamSnapshot(cand.satId, cand.beamId, m_uePosition)
                        .beamCenter;
    }
    const Vector ueCart = m_uePosition.ToVector();
    const Vector refCart = reference.ToVector();
    const double dx = ueCart.x - refCart.x;
    const double dy = ueCart.y - refCart.y;
    const double dz = ueCart.z - refCart.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double
NtnChoAlgorithm::DistanceToMovingReferenceForTest(uint16_t cellId) const
{
    auto it = m_candidates.find(cellId);
    return it == m_candidates.end() ? -1.0 : DistanceToMovingReference(it->second);
}

bool
NtnChoAlgorithm::SetCandidateReferenceIsSatellite(uint16_t cellId, bool isSatellite)
{
    auto it = m_candidates.find(cellId);
    if (it == m_candidates.end())
    {
        return false;
    }
    it->second.referenceKind = isSatellite
                                   ? CandidateInfo::ReferenceKind::SatelliteEphemeris
                                   : CandidateInfo::ReferenceKind::GroundBeamCentre;
    return true;
}

bool
NtnChoAlgorithm::GetCandidateReferenceIsSatellite(uint16_t cellId) const
{
    auto it = m_candidates.find(cellId);
    return it != m_candidates.end() &&
           it->second.referenceKind == CandidateInfo::ReferenceKind::SatelliteEphemeris;
}

bool
NtnChoAlgorithm::IsCandidateAdmitted(uint16_t cellId) const
{
    auto it = m_candidates.find(cellId);
    return it != m_candidates.end() && it->second.admitted;
}

Time
NtnChoAlgorithm::GetCandidateTte(uint16_t cellId) const
{
    auto it = m_candidates.find(cellId);
    return it == m_candidates.end() ? Seconds(0) : it->second.tte;
}

void
NtnChoAlgorithm::TransitionState(ChoState newState)
{
    if (m_state != newState)
    {
        NS_LOG_INFO("CHO state: " << m_state << " -> " << newState);
        ChoState old = m_state;
        m_state = newState;
        m_stateTransitionTrace(old, newState);
    }
}

bool
NtnChoAlgorithm::EvaluateThzBeamQuality(uint32_t candidateIdx) const
{
    NS_LOG_FUNCTION(this << candidateIdx);

    auto it = m_candidates.find(static_cast<uint16_t>(candidateIdx));
    if (it == m_candidates.end())
    {
        return false;
    }

    const CandidateInfo& cand = it->second;

    if (!m_orbitPredictor)
    {
        return false;
    }

    // Get beam snapshot to determine pointing error
    auto snap = m_orbitPredictor->GetBeamSnapshot(cand.satId, cand.beamId, m_uePosition);
    Vector ueCart = m_uePosition.ToVector();
    Vector bcCart = snap.beamCenter.ToVector();
    double dx = ueCart.x - bcCart.x;
    double dy = ueCart.y - bcCart.y;
    double dz = ueCart.z - bcCart.z;
    double offsetDist = std::sqrt(dx * dx + dy * dy + dz * dz);

    // Convert linear offset to angular pointing error (approximate)
    // pointingError_deg ~ atan(offset / altitude) in degrees
    double altitudeM = snap.satellitePosition.GetAltitude();
    double pointingError_deg = std::atan2(offsetDist, altitudeM) * 180.0 / M_PI;

    // Check pointing error threshold
    if (pointingError_deg >= m_thzBeamTrackingThreshold_deg)
    {
        NS_LOG_DEBUG("THz beam quality FAIL for cell " << candidateIdx
                     << ": pointing error=" << pointingError_deg
                     << " deg >= threshold=" << m_thzBeamTrackingThreshold_deg << " deg");
        return false;
    }

    // Check THz SNR threshold
    if (cand.sinr_dB < m_thzSnrThreshold_dB)
    {
        NS_LOG_DEBUG("THz beam quality FAIL for cell " << candidateIdx
                     << ": THz SNR=" << cand.sinr_dB
                     << " dB < threshold=" << m_thzSnrThreshold_dB << " dB");
        return false;
    }

    NS_LOG_DEBUG("THz beam quality OK for cell " << candidateIdx
                 << ": pointing error=" << pointingError_deg
                 << " deg, SNR=" << cand.sinr_dB << " dB");
    return true;
}

double
NtnChoAlgorithm::ComputeThzBeamTte(uint32_t candidateIdx) const
{
    NS_LOG_FUNCTION(this << candidateIdx);

    auto it = m_candidates.find(static_cast<uint16_t>(candidateIdx));
    if (it == m_candidates.end() || !m_orbitPredictor)
    {
        return 0.0;
    }

    const CandidateInfo& cand = it->second;

    // Get satellite snapshot
    auto snap = m_orbitPredictor->GetBeamSnapshot(cand.satId, cand.beamId, m_uePosition);
    double altitudeKm = snap.satellitePosition.GetAltitude() / 1000.0;

    // THz beam coverage radius = altitude * tan(beamwidth/2)
    double halfBeamRad = (m_thzBeamwidth_deg / 2.0) * M_PI / 180.0;
    double coverageRadiusKm = altitudeKm * std::tan(halfBeamRad);

    // Compute current pointing error
    Vector ueCart = m_uePosition.ToVector();
    Vector bcCart = snap.beamCenter.ToVector();
    double dx = ueCart.x - bcCart.x;
    double dy = ueCart.y - bcCart.y;
    double dz = ueCart.z - bcCart.z;
    double offsetDist = std::sqrt(dx * dx + dy * dy + dz * dz);
    double altitudeM = snap.satellitePosition.GetAltitude();
    double pointingError_deg = std::atan2(offsetDist, altitudeM) * 180.0 / M_PI;

    // Effective radius reduced by pointing error
    double effectiveRadiusKm = coverageRadiusKm *
        (1.0 - pointingError_deg / m_thzBeamwidth_deg);
    if (effectiveRadiusKm < 0.0)
    {
        effectiveRadiusKm = 0.0;
    }

    // Ground track velocity (approximate from satellite velocity)
    // v_ground = v_sat * R_earth / (R_earth + altitude)
    static constexpr double R_EARTH_KM = 6371.0;
    double orbitalVelocityKm_s = std::sqrt(398600.4418 / (R_EARTH_KM + altitudeKm));
    double groundTrackVelocityKm_s = orbitalVelocityKm_s * R_EARTH_KM /
        (R_EARTH_KM + altitudeKm);

    if (groundTrackVelocityKm_s <= 0.0)
    {
        return 0.0;
    }

    // TTE = coverage diameter / ground track velocity
    double tteSec = (2.0 * effectiveRadiusKm) / groundTrackVelocityKm_s;

    NS_LOG_DEBUG("THz beam TTE for cell " << candidateIdx
                 << ": altitude=" << altitudeKm << " km"
                 << ", coverage_r=" << coverageRadiusKm << " km"
                 << ", effective_r=" << effectiveRadiusKm << " km"
                 << ", v_ground=" << groundTrackVelocityKm_s << " km/s"
                 << ", TTE=" << tteSec << " s");
    return tteSec;
}

void
NtnChoAlgorithm::PrepareMultiBandCandidates()
{
    NS_LOG_FUNCTION(this);

    if (!m_enableMultiBandCho)
    {
        NS_LOG_DEBUG("Multi-band CHO not enabled");
        return;
    }

    for (auto& [cellId, cand] : m_candidates)
    {
        // Evaluate THz quality
        bool thzGood = EvaluateThzBeamQuality(cellId);

        // Evaluate Ka-band quality (standard D1 + SINR check)
        bool kaGood = (CheckD1Condition(cand) &&
                       cand.sinr_dB >= m_config.qualityThreshold_dB);

        if (thzGood)
        {
            // THz primary: compute THz TTE, Ka-band as fallback
            double thzTte = ComputeThzBeamTte(cellId);
            cand.tte = Seconds(thzTte);
            cand.admitted = (cand.tte >= m_config.tteMinimum);
            NS_LOG_INFO("Cell " << cellId
                        << ": THz PRIMARY (TTE=" << thzTte << "s)"
                        << ", Ka-band FALLBACK=" << (kaGood ? "available" : "unavailable"));
        }
        else if (kaGood)
        {
            // Ka-band only: use standard TTE computation
            if (m_tteEstimator)
            {
                auto tteResult = m_tteEstimator->ComputeTte(
                    m_uePosition, m_ueVelocity,
                    cand.satId, cand.beamId,
                    m_config.gainThreshold_dB);
                cand.tte = tteResult.tte;
                cand.admitted = (cand.tte >= m_config.tteMinimum);
            }
            else
            {
                cand.admitted = true;
                cand.tte = Seconds(0);
            }
            NS_LOG_INFO("Cell " << cellId
                        << ": Ka-band ONLY (TTE=" << cand.tte.GetSeconds() << "s)");
        }
        else
        {
            cand.admitted = false;
            cand.tte = Seconds(0);
            NS_LOG_DEBUG("Cell " << cellId << ": neither THz nor Ka-band available");
        }

        m_candidateEvalTrace(cellId, cand.sinr_dB, cand.tte, cand.admitted);
    }
}

} // namespace ns3
