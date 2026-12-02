/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Muhammad Uzair
 */

#include "ntn-tte-estimator.h"

#include "ntn-tr38811-mobility-model.h"

#include <ns3/double.h>
#include <ns3/log.h>
#include <ns3/simulator.h>
#include <ns3/uinteger.h>

#include <algorithm>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NtnTteEstimator");
NS_OBJECT_ENSURE_REGISTERED(NtnTteEstimator);

TypeId
NtnTteEstimator::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NtnTteEstimator")
            .SetParent<Object>()
            .SetGroupName("NtnCho")
            .AddConstructor<NtnTteEstimator>()
            .AddAttribute("PredictionStep",
                          "Time step for coarse forward search",
                          TimeValue(Seconds(1.0)),
                          MakeTimeAccessor(&NtnTteEstimator::m_predictionStep),
                          MakeTimeChecker(MilliSeconds(100), Seconds(10)))
            // The ceiling was 600 s, shorter than a single LEO pass above a low
            // elevation mask (about 10 min at 550 km and 25 deg, over 20 min
            // at 1200 km and 10 deg). A horizon that cannot reach the exit
            // reports every long-lived cell as "at least the horizon", which
            // is the saturated tie recorded as A19b. One hour covers any LEO
            // pass; the 120 s default is kept for the existing scenarios.
            .AddAttribute("MaxPredictionWindow",
                          "Maximum look-ahead time for TTE prediction. Set it to cover a full "
                          "pass when exit times are compared across candidates.",
                          TimeValue(Seconds(120.0)),
                          MakeTimeAccessor(&NtnTteEstimator::m_maxPredictionWindow),
                          MakeTimeChecker(Seconds(10), Seconds(3600)))
            .AddAttribute("BinarySearchTolerance",
                          "Precision of binary search for exit time",
                          TimeValue(MilliSeconds(100)),
                          MakeTimeAccessor(&NtnTteEstimator::m_binarySearchTolerance),
                          MakeTimeChecker(MilliSeconds(10), Seconds(1)))
            .AddAttribute("MaxBinarySearchIterations",
                          "Maximum iterations for binary search convergence",
                          UintegerValue(20),
                          MakeUintegerAccessor(&NtnTteEstimator::m_maxBinarySearchIter),
                          MakeUintegerChecker<uint32_t>(5, 50))
            .AddTraceSource("TteComputed",
                            "Fired when a TTE is computed for a candidate beam",
                            MakeTraceSourceAccessor(&NtnTteEstimator::m_tteComputedTrace),
                            "ns3::NtnTteEstimator::TteComputedTracedCallback");
    return tid;
}

NtnTteEstimator::NtnTteEstimator()
    : m_predictionStep(Seconds(1.0)),
      m_maxPredictionWindow(Seconds(120.0)),
      m_binarySearchTolerance(MilliSeconds(100)),
      m_maxBinarySearchIter(20)
{
    NS_LOG_FUNCTION(this);
}

NtnTteEstimator::~NtnTteEstimator()
{
    NS_LOG_FUNCTION(this);
}

void
NtnTteEstimator::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_orbitPredictor = nullptr;
    Object::DoDispose();
}

void
NtnTteEstimator::SetOrbitPredictor(Ptr<NtnOrbitPredictor> predictor)
{
    NS_LOG_FUNCTION(this << predictor);
    m_orbitPredictor = predictor;
}

void
NtnTteEstimator::SetLosProbabilityTable(const std::map<int, double>& pctByBin)
{
    m_plosPct = pctByBin;
}

double
NtnTteEstimator::LosProbability(double elevDeg) const
{
    if (m_plosPct.empty())
    {
        return 1.0;
    }
    int q = static_cast<int>(std::lround(elevDeg / 10.0)) * 10;
    q = std::max(10, std::min(90, q));
    const auto it = m_plosPct.find(q);
    return (it == m_plosPct.end()) ? 1.0 : it->second / 100.0;
}

NtnTteEstimator::TteResult
NtnTteEstimator::ComputeTte(GeoCoordinate uePosition,
                             Vector ueVelocity,
                             uint32_t satId,
                             uint32_t beamId,
                             double gainThreshold_dB) const
{
    NS_LOG_FUNCTION(this << satId << beamId << gainThreshold_dB);
    NS_ASSERT_MSG(m_orbitPredictor, "OrbitPredictor not set");

    TteResult result;
    result.satId = satId;
    result.beamId = beamId;
    result.cellId = 0;
    result.isValid = false;

    // Step 0: Check current gain
    double currentGain = m_orbitPredictor->ComputeBeamGain(satId, beamId, uePosition);
    result.currentGain_dB = currentGain;
    result.peakGain_dB = currentGain;

    if (currentGain < gainThreshold_dB)
    {
        // UE is not currently covered by this beam
        NS_LOG_DEBUG("Beam " << beamId << " of sat " << satId
                              << " does not cover UE (gain=" << currentGain
                              << " < threshold=" << gainThreshold_dB << ")");
        result.tte = Seconds(0);
        result.exitGain_dB = currentGain;
        return result;
    }

    // Step 1: Coarse forward search - find first time gain drops below threshold
    Time tGood = Seconds(0);
    Time tBad = m_maxPredictionWindow;
    bool exitFound = false;
    // N1: usable-time integral along the same predicted samples
    const bool weighLos = !m_plosPct.empty();
    double pPrev = 1.0;
    double usableS = 0.0;
    if (weighLos)
    {
        const auto s0 = m_orbitPredictor->GetBeamSnapshotAtTime(satId, beamId, uePosition, Seconds(0));
        pPrev = LosProbability(
            ntngeo::GeodeticElevationDeg(uePosition.ToVector(), s0.satellitePosition.ToVector()));
    }

    for (Time t = m_predictionStep; t <= m_maxPredictionWindow; t += m_predictionStep)
    {
        // Project UE position (for mobile UEs)
        GeoCoordinate projectedUe = ProjectUePosition(uePosition, ueVelocity, t);

        // ---- GAP C1 FIX: advance the SATELLITE too ------------------------
        // This used to call ComputeBeamGain(satId, beamId, projectedUe), whose
        // comment claimed "the satellite position is automatically updated by
        // the SGP4 model". It is not: simulation time does not advance inside a
        // single event, so every iteration of this loop evaluated the gain with
        // the satellite frozen at Simulator::Now(). For a static UE the gain was
        // therefore IDENTICAL at every step, the exit was never found, and this
        // function returned TTE == m_maxPredictionWindow (120 s) for every beam
        // — making the TTE-aware admission (tte >= tteMinimum) always true and
        // condEventT1 (serving TTE <= window) unreachable. The headline
        // mechanism was a constant.
        //
        // GetBeamSnapshotAtTime propagates the satellite to t+dt and (since the
        // C1 fix in NtnOrbitPredictor) evaluates the body-fixed beam pattern at
        // that propagated geometry.
        const NtnOrbitPredictor::BeamSnapshot snap =
            m_orbitPredictor->GetBeamSnapshotAtTime(satId, beamId, projectedUe, t);
        double gain = snap.gainAtUe_dB;
        const bool inside = (gain >= gainThreshold_dB);
        if (weighLos && inside)
        {
            const double pk = LosProbability(ntngeo::GeodeticElevationDeg(
                projectedUe.ToVector(), snap.satellitePosition.ToVector()));
            usableS += 0.5 * (pPrev + pk) * m_predictionStep.GetSeconds();
            pPrev = pk;
        }

        if (gain > result.peakGain_dB)
        {
            result.peakGain_dB = gain;
        }

        if (gain < gainThreshold_dB)
        {
            // Found exit: beam quality dropped below threshold
            tBad = t;
            tGood = t - m_predictionStep;
            exitFound = true;
            NS_LOG_DEBUG("Coarse exit found at t=" << t.GetSeconds()
                                                    << "s (gain=" << gain << " dB)");
            break;
        }
    }

    if (!exitFound)
    {
        // Beam covers UE for the entire prediction window
        result.tte = m_maxPredictionWindow;
        result.usable = weighLos ? Seconds(usableS) : result.tte;
        // CHO-1 (residual): this projected the UE to the horizon but evaluated
        // the gain with ComputeBeamGain, which places the satellite at
        // Simulator::Now(). The terminal moved and the satellite did not, which
        // is the frozen-satellite defect corrected elsewhere in this file and
        // missed here. GetBeamSnapshotAtTime advances both.
        result.exitGain_dB =
            m_orbitPredictor
                ->GetBeamSnapshotAtTime(
                    satId, beamId,
                    ProjectUePosition(uePosition, ueVelocity, m_maxPredictionWindow),
                    m_maxPredictionWindow)
                .gainAtUe_dB;
        result.isValid = true;
        NS_LOG_DEBUG("No exit within prediction window. TTE >= "
                     << m_maxPredictionWindow.GetSeconds() << "s");
        m_tteComputedTrace(satId, beamId, result.tte, result.currentGain_dB);
        return result;
    }

    // Step 2: Binary search for precise exit time between tGood and tBad
    Time preciseExit =
        FindBeamExitTime(uePosition, ueVelocity, satId, beamId, gainThreshold_dB, tGood, tBad);

    result.tte = preciseExit;
    // N1: the last partial step at the last covered elevation's P_LOS
    result.usable = weighLos ? Seconds(usableS + pPrev * std::max(0.0, (preciseExit - tGood).GetSeconds()))
                             : result.tte;
    result.exitGain_dB = gainThreshold_dB; // By definition at the exit point
    result.isValid = true;

    NS_LOG_INFO("TTE for sat " << satId << " beam " << beamId << " = " << result.tte.GetSeconds()
                                << "s (current gain=" << result.currentGain_dB
                                << " dB, peak=" << result.peakGain_dB << " dB)");

    m_tteComputedTrace(satId, beamId, result.tte, result.currentGain_dB);
    return result;
}

double
NtnTteEstimator::ComputeTteSigma(GeoCoordinate uePosition,
                                 Vector ueVelocity,
                                 uint32_t satId,
                                 uint32_t beamId,
                                 double gainThreshold_dB,
                                 double sigmaRadialM,
                                 double sigmaAlongM,
                                 double sigmaCrossM) const
{
    NS_ASSERT_MSG(m_orbitPredictor, "OrbitPredictor not set");
    if (sigmaRadialM <= 0.0 && sigmaAlongM <= 0.0 && sigmaCrossM <= 0.0)
    {
        return 0.0;
    }
    const TteResult nominal = ComputeTte(uePosition, ueVelocity, satId, beamId, gainThreshold_dB);
    if (!nominal.isValid || nominal.tte <= Seconds(0))
    {
        return 0.0;
    }
    const Vector base = m_orbitPredictor->GetEphemerisErrorRtn(satId);
    const double sig[3] = {sigmaRadialM, sigmaAlongM, sigmaCrossM};
    double var = 0.0;
    for (int k = 0; k < 3; ++k)
    {
        if (sig[k] <= 0.0)
        {
            continue;
        }
        // Central difference: the exit time is not linear in a cross-track or
        // radial offset near a grazing pass, and a one-sided step would fold
        // that curvature into the slope.
        Vector up = base;
        Vector dn = base;
        double* u = (k == 0 ? &up.x : (k == 1 ? &up.y : &up.z));
        double* d = (k == 0 ? &dn.x : (k == 1 ? &dn.y : &dn.z));
        *u += sig[k];
        *d -= sig[k];
        m_orbitPredictor->SetEphemerisErrorRtn(satId, up.x, up.y, up.z);
        const double tUp =
            ComputeTte(uePosition, ueVelocity, satId, beamId, gainThreshold_dB).tte.GetSeconds();
        m_orbitPredictor->SetEphemerisErrorRtn(satId, dn.x, dn.y, dn.z);
        const double tDn =
            ComputeTte(uePosition, ueVelocity, satId, beamId, gainThreshold_dB).tte.GetSeconds();
        const double half = 0.5 * (tUp - tDn); // = d(tte)/d(axis) * sigma
        var += half * half;
    }
    m_orbitPredictor->SetEphemerisErrorRtn(satId, base.x, base.y, base.z);
    return std::sqrt(var);
}

std::vector<NtnTteEstimator::TteResult>
NtnTteEstimator::ComputeBatchTte(GeoCoordinate uePosition,
                                  Vector ueVelocity,
                                  std::vector<CandidateBeamInfo> candidates,
                                  double gainThreshold_dB) const
{
    NS_LOG_FUNCTION(this << candidates.size() << gainThreshold_dB);

    std::vector<TteResult> results;
    results.reserve(candidates.size());

    for (const auto& cand : candidates)
    {
        TteResult res = ComputeTte(uePosition, ueVelocity, cand.satId, cand.beamId, gainThreshold_dB);
        res.cellId = cand.cellId;
        res.currentSinr_dB = cand.sinr_dB;
        results.push_back(res);
    }

    // Sort by TTE descending (longest coverage first)
    std::sort(results.begin(), results.end(), [](const TteResult& a, const TteResult& b) {
        return a.tte > b.tte;
    });

    return results;
}

NtnTteEstimator::TteResult
NtnTteEstimator::ComputeTteDistance(GeoCoordinate uePosition,
                                    Vector ueVelocity,
                                    uint32_t satId,
                                    uint32_t beamId,
                                    double d1Threshold_m) const
{
    NS_LOG_FUNCTION(this << satId << beamId << d1Threshold_m);
    NS_ASSERT_MSG(m_orbitPredictor, "OrbitPredictor not set");

    TteResult result;
    result.satId = satId;
    result.beamId = beamId;
    result.cellId = 0;
    result.isValid = false;
    result.currentGain_dB = m_orbitPredictor->ComputeBeamGain(satId, beamId, uePosition);
    result.peakGain_dB = result.currentGain_dB;

    // Get current beam center
    auto snap = m_orbitPredictor->GetBeamSnapshot(satId, beamId, uePosition);
    GeoCoordinate beamCenter = snap.beamCenter;

    // Check current distance
    Vector ueCart = uePosition.ToVector();
    Vector bcCart = beamCenter.ToVector();
    double dx = ueCart.x - bcCart.x;
    double dy = ueCart.y - bcCart.y;
    double dz = ueCart.z - bcCart.z;
    double currentDist = std::sqrt(dx * dx + dy * dy + dz * dz);

    if (currentDist > d1Threshold_m)
    {
        result.tte = Seconds(0);
        result.exitGain_dB = result.currentGain_dB;
        return result;
    }

    // Coarse search
    Time tGood = Seconds(0);
    Time tBad = m_maxPredictionWindow;
    bool exitFound = false;

    for (Time t = m_predictionStep; t <= m_maxPredictionWindow; t += m_predictionStep)
    {
        GeoCoordinate projUe = ProjectUePosition(uePosition, ueVelocity, t);
        auto futureSnap = m_orbitPredictor->GetBeamSnapshotAtTime(satId, beamId, projUe, t);

        Vector pCart = projUe.ToVector();
        Vector fbcCart = futureSnap.beamCenter.ToVector();
        double ddx = pCart.x - fbcCart.x;
        double ddy = pCart.y - fbcCart.y;
        double ddz = pCart.z - fbcCart.z;
        double dist = std::sqrt(ddx * ddx + ddy * ddy + ddz * ddz);

        if (dist > d1Threshold_m)
        {
            tBad = t;
            tGood = t - m_predictionStep;
            exitFound = true;
            break;
        }
    }

    if (!exitFound)
    {
        result.tte = m_maxPredictionWindow;
        result.exitGain_dB = result.currentGain_dB;
        result.isValid = true;
        m_tteComputedTrace(satId, beamId, result.tte, result.currentGain_dB);
        return result;
    }

    result.tte =
        FindDistanceExitTime(uePosition, ueVelocity, satId, beamId, d1Threshold_m, tGood, tBad);
    // Gain at the exit instant with BOTH ends advanced. ComputeBeamGain holds
    // the satellite at Now while the UE is projected to the exit time.
    result.exitGain_dB =
        m_orbitPredictor
            ->GetBeamSnapshotAtTime(satId,
                                    beamId,
                                    ProjectUePosition(uePosition, ueVelocity, result.tte),
                                    result.tte)
            .gainAtUe_dB;
    result.isValid = true;

    m_tteComputedTrace(satId, beamId, result.tte, result.currentGain_dB);
    return result;
}

Time
NtnTteEstimator::FindBeamExitTime(GeoCoordinate uePos,
                                   Vector ueVelocity,
                                   uint32_t satId,
                                   uint32_t beamId,
                                   double threshold_dB,
                                   Time tGood,
                                   Time tBad) const
{
    NS_LOG_FUNCTION(this << satId << beamId << tGood.GetSeconds() << tBad.GetSeconds());

    for (uint32_t iter = 0; iter < m_maxBinarySearchIter; iter++)
    {
        if ((tBad - tGood) <= m_binarySearchTolerance)
        {
            break;
        }

        Time tMid = Seconds((tGood.GetSeconds() + tBad.GetSeconds()) / 2.0);
        // GAP C1 (refinement half): propagate the SATELLITE to tMid via a beam
        // snapshot — exactly as the coarse search (line ~148) and the sibling
        // FindDistanceExitTime (line ~356) do. The old code called
        // ComputeBeamGain(satId, beamId, uePos) with no time, so the gain was
        // frozen at Simulator::Now() across the whole binary search: it never
        // crossed the threshold and the refinement collapsed to the upper
        // bracket (tBad), silently returning the coarse-grid granularity instead
        // of a refined exit time. Evaluating at tMid makes the search real.
        // CHO-13: project the UE to tMid too. Propagating only the satellite
        // refined against a geometry that never existed: the coarse search had
        // the terminal moving, the refinement had it standing still, and the
        // bracket the refinement was handed came from the moving search.
        const GeoCoordinate ueAtMid = ProjectUePosition(uePos, ueVelocity, tMid);
        double gain =
            m_orbitPredictor->GetBeamSnapshotAtTime(satId, beamId, ueAtMid, tMid).gainAtUe_dB;

        if (gain >= threshold_dB)
        {
            tGood = tMid;
        }
        else
        {
            tBad = tMid;
        }
    }

    return tGood;
}

Time
NtnTteEstimator::FindDistanceExitTime(GeoCoordinate uePos,
                                       Vector ueVelocity,
                                       uint32_t satId,
                                       uint32_t beamId,
                                       double distThreshold_m,
                                       Time tGood,
                                       Time tBad) const
{
    NS_LOG_FUNCTION(this << satId << beamId << tGood.GetSeconds() << tBad.GetSeconds());

    for (uint32_t iter = 0; iter < m_maxBinarySearchIter; iter++)
    {
        if ((tBad - tGood) <= m_binarySearchTolerance)
        {
            break;
        }

        Time tMid = Seconds((tGood.GetSeconds() + tBad.GetSeconds()) / 2.0);
        // The coarse search above moves the terminal; the refinement has to
        // move it the same way, or it brackets one geometry and refines
        // another (the CHO-13 defect, which was fixed only in the gain search).
        const GeoCoordinate ueAtMid = ProjectUePosition(uePos, ueVelocity, tMid);
        auto snap = m_orbitPredictor->GetBeamSnapshotAtTime(satId, beamId, ueAtMid, tMid);

        Vector uCart = ueAtMid.ToVector();
        Vector bCart = snap.beamCenter.ToVector();
        double dx = uCart.x - bCart.x;
        double dy = uCart.y - bCart.y;
        double dz = uCart.z - bCart.z;
        double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

        if (dist <= distThreshold_m)
        {
            tGood = tMid;
        }
        else
        {
            tBad = tMid;
        }
    }

    return tGood;
}

GeoCoordinate
NtnTteEstimator::ProjectUePosition(GeoCoordinate uePos, Vector velocity, Time dt) const
{
    if (velocity.x == 0 && velocity.y == 0 && velocity.z == 0)
    {
        return uePos; // Static UE
    }

    const double dtSec = dt.GetSeconds();

    // CHO-13: the velocity arrives in ECEF, so it must be rotated into the
    // local horizon before it can be read as north/east rates.
    //
    // This used to do `dLat = velocity.x*dt/111320` and
    // `dLon = velocity.y*dt/(111320*cos(lat))`, i.e. it treated the vector's x
    // as a NORTHWARD rate and y as an EASTWARD one. Every caller supplies ECEF:
    // NtnTr38811MobilityModel reports ECEF, and NtnChoAlgorithm stores whatever
    // StartMonitoring was handed into m_ueVelocity. In ECEF, x and y are axes
    // through the Greenwich meridian and 90 degrees east of it, so the old
    // mapping was only correct for a UE at (0, 0) heading a very specific way,
    // and elsewhere it moved the projected UE in the wrong direction entirely.
    //
    // ECEF -> ENU at the UE's geodetic position; the same rotation used
    // elsewhere in the toolkit.
    const double latRad = uePos.GetLatitude() * M_PI / 180.0;
    const double lonRad = uePos.GetLongitude() * M_PI / 180.0;
    const double sinLat = std::sin(latRad);
    const double cosLat = std::cos(latRad);
    const double sinLon = std::sin(lonRad);
    const double cosLon = std::cos(lonRad);

    const double vEast = -sinLon * velocity.x + cosLon * velocity.y;
    const double vNorth = -sinLat * cosLon * velocity.x - sinLat * sinLon * velocity.y +
                          cosLat * velocity.z;
    const double vUp = cosLat * cosLon * velocity.x + cosLat * sinLon * velocity.y +
                       sinLat * velocity.z;

    const double metersPerDegLat = 111320.0;
    // Guard the pole, where a metre east is an unbounded number of degrees.
    const double metersPerDegLon = 111320.0 * std::max(1e-6, cosLat);

    const double dLat = (vNorth * dtSec) / metersPerDegLat;
    const double dLon = (vEast * dtSec) / metersPerDegLon;
    const double dAlt = vUp * dtSec;

    return GeoCoordinate(uePos.GetLatitude() + dLat,
                         uePos.GetLongitude() + dLon,
                         uePos.GetAltitude() + dAlt);
}

// CHO-15: the dead duplicate THz TTE pair used to live here.
//
// ComputeThzBeamTte() and ComputeThzEffectiveCoverage_km() were private, and
// the only call to either was the first calling the second. Nothing outside
// this file ever reached them. The live implementation is
// NtnChoAlgorithm::ComputeThzBeamTte(), which is what every scenario actually
// runs.
//
// They are deleted rather than wired up, because the dead copy was also the
// WRONG one: it took the ground-track speed as satVelocity * cos(nadir), which
// is the line-of-sight projection of the orbital velocity and not the speed of
// the sub-satellite point. The live version uses v_orb * R_e / r, the correct
// ground-track relation. Keeping two implementations of one quantity is how
// they drift; keeping the incorrect one as a spare is worse.


} // namespace ns3
