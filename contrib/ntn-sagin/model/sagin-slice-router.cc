/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Muhammad Uzair (ns3-ntn-toolkit, Roadmap §4.4.7)
 */
#include "sagin-slice-router.h"

#include "ns3/log.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("SaginSliceRouter");
NS_OBJECT_ENSURE_REGISTERED(SaginSliceRouter);

namespace
{
constexpr double kSpeedOfLightMs = 299792458.0; // m/s
} // namespace

TypeId
SaginSliceRouter::GetTypeId()
{
    static TypeId tid = TypeId("ns3::SaginSliceRouter")
                            .SetParent<Object>()
                            .SetGroupName("NtnSagin")
                            .AddConstructor<SaginSliceRouter>();
    return tid;
}

SaginSliceRouter::SaginSliceRouter()
{
    // Register the three canonical slices by default so RouteForQfi works
    // out-of-the-box.
    AddSlice(ntnslice::DefaultEmbb());
    AddSlice(ntnslice::DefaultUrllc());
    AddSlice(ntnslice::DefaultMmtc());

    // Default QFI to S-NSSAI bands. These are toolkit defaults for scenarios
    // that number their flows 1..63; they are NOT the TS 23.501 Table 5.7.4-1
    // 5QI classes (there 5QI 1-4 are GBR voice, video and gaming, the
    // delay-critical GBR values are 82-90, and no 5QI denotes mMTC). A QFI is
    // assigned per PDU session by the SMF; use SetQfiSlice() for a real plan.
    for (uint8_t q = 1; q <= 4; ++q)
    {
        m_qfiMap[q] = {ntnslice::SliceSst::Urllc, ntnslice::kSdUnset};
    }
    for (uint8_t q = 5; q <= 9; ++q)
    {
        m_qfiMap[q] = {ntnslice::SliceSst::Embb, ntnslice::kSdUnset};
    }
    for (uint16_t q = 10; q <= 63; ++q)
    {
        m_qfiMap[static_cast<uint8_t>(q)] =
            {ntnslice::SliceSst::Mmtc, ntnslice::kSdUnset};
    }
}

SaginSliceRouter::~SaginSliceRouter() = default;

void
SaginSliceRouter::AddSlice(const ntnslice::SliceProfile& profile)
{
    m_slices[ntnslice::PackSnssai(profile.snssai)] = profile;
}

void
SaginSliceRouter::SetQfiSlice(uint8_t qfi, const ntnslice::Snssai& snssai)
{
    m_qfiMap[qfi] = snssai;
}

ntnslice::Snssai
SaginSliceRouter::QfiToSnssai(uint8_t qfi) const
{
    auto it = m_qfiMap.find(qfi);
    if (it != m_qfiMap.end())
    {
        return it->second;
    }
    // Unmapped QFI → eMBB by convention.
    return {ntnslice::SliceSst::Embb, ntnslice::kSdUnset};
}

ntnslice::SliceProfile
SaginSliceRouter::GetProfile(const ntnslice::Snssai& s) const
{
    auto it = m_slices.find(ntnslice::PackSnssai(s));
    if (it != m_slices.end())
    {
        return it->second;
    }
    return ntnslice::DefaultEmbb();
}

double
SaginSliceRouter::OneWayLatencyMs(double rangeM)
{
    return (rangeM / kSpeedOfLightMs) * 1000.0;
}

SaginScoreCallback
SaginSliceRouter::MakeSliceScorer(const ntnslice::SliceProfile& profile) const
{
    const double budgetMs = profile.latencyBudgetMs;
    const bool allowGeo = profile.allowGeo;
    const double geoAlt = m_geoAltThresholdM;
    return [budgetMs, allowGeo, geoAlt](const SaginHopCandidate& c) -> double {
        const double neg = -std::numeric_limits<double>::infinity();
        // GEO-equivalent gate: a high-altitude hop is refused by slices
        // that disallow GEO (URLLC).
        // Altitude of the candidate: z in the local frames of the SAGIN
        // mobility models, the WGS-84 height for ECEF positions (where z is
        // the polar component, not a height).
        const Vector pos = c.node->GetPosition();
        double candAltM = pos.z;
        if (pos.GetLength() > 0.5 * 6371000.0)
        {
            // Height above the WGS-84 ellipsoid radius at the point's
            // geocentric latitude (within a few metres of the geodetic height
            // for the GEO threshold; GeographicPositions asserts at the poles).
            constexpr double kA = 6378137.0;
            constexpr double kB = 6356752.314245;
            const double r = pos.GetLength();
            const double sinLat = pos.z / r;
            const double cosLat = std::sqrt(std::max(0.0, 1.0 - sinLat * sinLat));
            const double rEll = kA * kB / std::sqrt(kB * kB * cosLat * cosLat + kA * kA * sinLat * sinLat);
            candAltM = r - rEll;
        }
        if (!allowGeo && candAltM >= geoAlt)
        {
            return neg;
        }
        // Latency-budget gate, PER HOP: the one-way propagation latency of
        // this hop must fit within the slice budget. The latency accumulated
        // over earlier hops is not added, so a multi-hop path can exceed the
        // budget in total; lower hops are short, and the single longest space
        // link dominates, which is what this gate captures.
        const double hopLatencyMs = OneWayLatencyMs(c.rangeM);
        if (hopLatencyMs > budgetMs)
        {
            return neg;
        }
        // Feasible: prefer higher elevation (better link budget). Add a
        // small latency-penalty term so that, among equal-elevation
        // candidates, the lower-latency one wins.
        return c.elevationDeg - 0.001 * hopLatencyMs;
    };
}

std::vector<SaginHop>
SaginSliceRouter::RouteForSlice(Ptr<MobilityModel> source,
                                 const ntnslice::Snssai& snssai)
{
    std::vector<SaginHop> empty;
    if (!m_router)
    {
        return empty;
    }
    const ntnslice::SliceProfile profile = GetProfile(snssai);

    // SAVE the caller's scorer state (global + per-layer) so installing the
    // slice scorer for this one Route() does not destroy a scorer the caller
    // had already installed (header contract: "restores the prior scorer").
    const SaginScoreCallback savedGlobal = m_router->GetScorer();
    SaginScoreCallback savedLayer[4] = {
        m_router->GetLayerScorer(SaginLayer::Ground),
        m_router->GetLayerScorer(SaginLayer::Uav),
        m_router->GetLayerScorer(SaginLayer::Haps),
        m_router->GetLayerScorer(SaginLayer::Leo),
    };

    // SetScorer installs the slice scorer globally and clears per-layer ones.
    m_router->SetScorer(MakeSliceScorer(profile));
    auto path = m_router->Route(source);

    // RESTORE exactly what the caller had. SetScorer(savedGlobal) re-seats the
    // saved global scorer (nullptr => default greedy) and clears per-layer
    // scorers; then re-seat each saved per-layer scorer.
    m_router->SetScorer(savedGlobal);
    for (uint8_t l = 0; l < 4; ++l)
    {
        if (savedLayer[l])
        {
            m_router->SetLayerScorer(static_cast<SaginLayer>(l), savedLayer[l]);
        }
    }
    return path;
}

std::vector<SaginHop>
SaginSliceRouter::RouteForQfi(Ptr<MobilityModel> source, uint8_t qfi)
{
    return RouteForSlice(source, QfiToSnssai(qfi));
}

} // namespace ns3
