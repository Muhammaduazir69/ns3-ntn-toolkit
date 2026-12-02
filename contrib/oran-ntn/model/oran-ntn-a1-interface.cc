/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-only
 * Author: Muhammad Uzair
 */

#include "oran-ntn-a1-interface.h"

#include <ns3/log.h>
#include <ns3/simulator.h>

#include <algorithm>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("OranNtnA1Interface");

// ============================================================================
//  OranNtnA1PolicyManager (Non-RT RIC side)
// ============================================================================

NS_OBJECT_ENSURE_REGISTERED(OranNtnA1PolicyManager);

TypeId
OranNtnA1PolicyManager::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::OranNtnA1PolicyManager")
            .SetParent<Object>()
            .SetGroupName("OranNtn")
            .AddConstructor<OranNtnA1PolicyManager>()
            .AddAttribute("ExpiryCheckInterval",
                          "How often to check for expired policies",
                          TimeValue(Seconds(10)),
                          MakeTimeAccessor(&OranNtnA1PolicyManager::m_expiryCheckInterval),
                          MakeTimeChecker())
            .AddTraceSource("PolicyCreated",
                            "A new A1 policy was created",
                            MakeTraceSourceAccessor(&OranNtnA1PolicyManager::m_policyCreated),
                            "ns3::OranNtnA1PolicyManager::PolicyTracedCallback")
            .AddTraceSource("PolicyEnforced",
                            "Policy enforcement feedback received",
                            MakeTraceSourceAccessor(&OranNtnA1PolicyManager::m_policyEnforced),
                            "ns3::OranNtnA1PolicyManager::EnforcementTracedCallback")
            .AddTraceSource("PolicyViolation",
                            "A policy violation was detected",
                            MakeTraceSourceAccessor(&OranNtnA1PolicyManager::m_policyViolation),
                            "ns3::OranNtnA1PolicyManager::ViolationTracedCallback");
    return tid;
}

OranNtnA1PolicyManager::OranNtnA1PolicyManager()
    : m_nextPolicyId(1),
      m_expiryCheckInterval(Seconds(10)),
      m_violationCount(0)
{
    NS_LOG_FUNCTION(this);
}

OranNtnA1PolicyManager::~OranNtnA1PolicyManager()
{
    NS_LOG_FUNCTION(this);
}

void
OranNtnA1PolicyManager::DoDispose()
{
    NS_LOG_FUNCTION(this);
    Simulator::Cancel(m_expiryCheckEvent);
    m_policies.clear();
    m_distributionCb = MakeNullCallback<void, A1NtnPolicy>();
    m_feedbackCb = MakeNullCallback<void, uint32_t, bool, std::string>();
    Object::DoDispose();
}

uint32_t
OranNtnA1PolicyManager::CreatePolicy(const A1NtnPolicy& policy)
{
    NS_LOG_FUNCTION(this);
    A1NtnPolicy p = policy;
    p.policyId = m_nextPolicyId++;
    p.active = true;
    p.timestamp = Simulator::Now().GetSeconds();

    m_policies[p.policyId] = p;
    m_policyCreated(p.policyId, p);

    DistributePolicy(p);

    // Start expiry checking if not running
    if (!m_expiryCheckEvent.IsPending())
    {
        m_expiryCheckEvent = Simulator::Schedule(m_expiryCheckInterval,
                                                  &OranNtnA1PolicyManager::CheckPolicyExpiry,
                                                  this);
    }

    NS_LOG_INFO("A1 PolicyManager: Created policy " << p.policyId
                << " type=" << static_cast<uint8_t>(p.type)
                << " scope=" << p.scope);
    return p.policyId;
}

bool
OranNtnA1PolicyManager::UpdatePolicy(uint32_t policyId, const A1NtnPolicy& policy)
{
    NS_LOG_FUNCTION(this << policyId);
    auto it = m_policies.find(policyId);
    if (it == m_policies.end())
    {
        return false;
    }

    A1NtnPolicy p = policy;
    p.policyId = policyId;
    // An update (A1AP PUT on an existing policy id) replaces the statement;
    // the policy stays in force until DeletePolicy() or its validUntil.
    // A1Policy::active defaults to false, so copying the caller's flag made
    // an update built from a fresh struct DEACTIVATE the policy at the
    // Near-RT RIC while the SMO still listed it.
    p.active = true;
    p.timestamp = Simulator::Now().GetSeconds();
    it->second = p;

    DistributePolicy(p);
    return true;
}

bool
OranNtnA1PolicyManager::DeletePolicy(uint32_t policyId)
{
    NS_LOG_FUNCTION(this << policyId);
    auto it = m_policies.find(policyId);
    if (it == m_policies.end())
    {
        return false;
    }
    it->second.active = false;
    DistributePolicy(it->second);
    m_policies.erase(it);
    return true;
}

A1NtnPolicy
OranNtnA1PolicyManager::GetPolicy(uint32_t policyId) const
{
    auto it = m_policies.find(policyId);
    if (it != m_policies.end())
    {
        return it->second;
    }
    return A1NtnPolicy{};
}

std::vector<A1NtnPolicy>
OranNtnA1PolicyManager::GetPoliciesByType(A1PolicyType type) const
{
    std::vector<A1NtnPolicy> result;
    for (const auto& [id, p] : m_policies)
    {
        if (p.type == type && p.active)
        {
            result.push_back(p);
        }
    }
    return result;
}

std::vector<A1NtnPolicy>
OranNtnA1PolicyManager::GetPoliciesForSatellite(uint32_t satId) const
{
    std::vector<A1NtnPolicy> result;
    for (const auto& [id, p] : m_policies)
    {
        if (!p.active)
        {
            continue;
        }
        // Global scope or specific satellite match
        if (p.satelliteId == 0 || p.satelliteId == satId)
        {
            result.push_back(p);
        }
    }
    return result;
}

void
OranNtnA1PolicyManager::HandlePolicyFeedback(uint32_t policyId, bool enforced,
                                               std::string status)
{
    NS_LOG_FUNCTION(this << policyId << enforced << status);
    m_policyEnforced(policyId, enforced);

    if (!enforced)
    {
        m_violationCount++;
        m_policyViolation(policyId, status);
    }

    if (!m_feedbackCb.IsNull())
    {
        m_feedbackCb(policyId, enforced, status);
    }
}

void
OranNtnA1PolicyManager::SetPolicyFeedbackCallback(PolicyFeedbackCallback cb)
{
    m_feedbackCb = cb;
}

void
OranNtnA1PolicyManager::HandlePolicyStatus(A1PolicyStatusRecord rec)
{
    auto it = m_status.find(rec.policyId);
    if (it == m_status.end())
    {
        StatusTrack t;
        t.last = rec;
        t.first = rec.reportedAt;
        m_status[rec.policyId] = t;
    }
    else
    {
        StatusTrack& t = it->second;
        if (t.last.status == A1EnforceStatus::ENFORCED)
        {
            t.enforcedAccum += rec.reportedAt - t.last.reportedAt;
        }
        t.last = rec;
    }
    m_statusHistory.push_back(rec);
    HandlePolicyFeedback(rec.policyId,
                         rec.status == A1EnforceStatus::ENFORCED,
                         rec.status == A1EnforceStatus::ENFORCED ? "ENFORCED"
                                                                 : A1EnforceReasonName(rec.reason));
}

A1PolicyStatusRecord
OranNtnA1PolicyManager::GetPolicyStatus(uint32_t policyId) const
{
    auto it = m_status.find(policyId);
    if (it == m_status.end())
    {
        A1PolicyStatusRecord none;
        none.policyId = policyId;
        return none;
    }
    return it->second.last;
}

double
OranNtnA1PolicyManager::GetEnforcedTimeShare(uint32_t policyId) const
{
    auto it = m_status.find(policyId);
    if (it == m_status.end())
    {
        return 0.0;
    }
    const StatusTrack& t = it->second;
    const Time now = Simulator::Now();
    Time enforced = t.enforcedAccum;
    if (t.last.status == A1EnforceStatus::ENFORCED)
    {
        enforced += now - t.last.reportedAt;
    }
    const Time span = now - t.first;
    return span > Time() ? enforced.GetSeconds() / span.GetSeconds()
                         : (t.last.status == A1EnforceStatus::ENFORCED ? 1.0 : 0.0);
}

void
OranNtnA1PolicyManager::WritePolicyStatusCsv(std::ostream& os) const
{
    os << "policy_id,reported_s,received_s,enforce_status,enforce_reason\n";
    for (const auto& r : m_statusHistory)
    {
        os << r.policyId << "," << r.reportedAt.GetSeconds() << "," << r.receivedAt.GetSeconds()
           << "," << A1EnforceStatusName(r.status) << "," << A1EnforceReasonName(r.reason) << "\n";
    }
}

void
OranNtnA1PolicyManager::GenerateOrbitAwarePolicies(uint32_t numPlanes,
                                                     uint32_t satsPerPlane,
                                                     double inclinationDeg,
                                                     double altitudeKm)
{
    NS_LOG_FUNCTION(this << numPlanes << satsPerPlane << inclinationDeg << altitudeKm);

    // Compute orbital period: T = 2*pi * sqrt(a^3 / mu)
    double earthRadiusKm = 6371.0;
    double muEarth = 398600.4418; // km^3/s^2
    double semiMajorAxis = earthRadiusKm + altitudeKm;
    double orbitalPeriod = 2.0 * M_PI * std::sqrt(std::pow(semiMajorAxis, 3) / muEarth);

    // Beam dwell time estimate. The sub-satellite point moves along the ground
    // track at 2*pi*Re/T (about 7 km/s for LEO) whatever the inclination. The
    // previous cos(inclination) factor made the speed zero for a polar orbit
    // (infinite dwell, zero handover-rate cap) and negative above 90 degrees.
    // inclinationDeg is kept in the signature for callers and logging.
    double groundSpeed = 2.0 * M_PI * earthRadiusKm / orbitalPeriod;
    double beamRadius = altitudeKm * std::tan(3.0 * M_PI / 180.0); // ~3 deg beamwidth
    double beamDwellTime = 2.0 * beamRadius / groundSpeed;

    // Create per-plane HO threshold policies
    for (uint32_t plane = 0; plane < numPlanes; plane++)
    {
        A1NtnPolicy hoPolicy;
        hoPolicy.type = A1PolicyType::HO_THRESHOLD;
        hoPolicy.scope = "plane:" + std::to_string(plane);
        hoPolicy.priority = 10;
        hoPolicy.orbitalPlaneId = plane + 1;
        hoPolicy.satelliteId = 0; // all sats in plane
        hoPolicy.beamGroupId = 0;
        hoPolicy.orbitAware = true;
        hoPolicy.active = true;

        // TTE threshold = 20% of beam dwell time
        hoPolicy.param1 = beamDwellTime * 0.2;  // TTE minimum (seconds)
        hoPolicy.param2 = -3.0;                  // SINR threshold (dB)
        hoPolicy.param3 = 50000.0;               // D1 distance threshold (m)
        hoPolicy.maxHandoverRate = 60.0 / beamDwellTime; // max 1 HO per dwell

        CreatePolicy(hoPolicy);
    }

    NS_LOG_INFO("A1 PolicyManager: Generated " << numPlanes
                << " orbit-aware HO policies. Orbital period="
                << orbitalPeriod << "s, beam dwell=" << beamDwellTime << "s");
}

void
OranNtnA1PolicyManager::GenerateSlicePolicies(const std::vector<SliceConfig>& slices)
{
    NS_LOG_FUNCTION(this << slices.size());

    for (const auto& slice : slices)
    {
        A1NtnPolicy slicePolicy;
        slicePolicy.type = A1PolicyType::SLICE_SLA;
        slicePolicy.scope = "slice:" + std::to_string(slice.sliceId);
        slicePolicy.priority = 5; // high priority for SLA
        slicePolicy.orbitalPlaneId = 0;
        slicePolicy.satelliteId = 0;
        slicePolicy.beamGroupId = 0;
        slicePolicy.orbitAware = false;
        slicePolicy.active = true;

        slicePolicy.param1 = slice.minThroughput_Mbps;
        slicePolicy.param2 = slice.maxLatency_ms;
        slicePolicy.param3 = slice.reliabilityTarget;

        CreatePolicy(slicePolicy);
    }
}

void
OranNtnA1PolicyManager::SetDistributionCallback(PolicyDistributionCallback cb)
{
    m_distributionCb = cb;
}

uint32_t
OranNtnA1PolicyManager::GetTotalPolicies() const
{
    return static_cast<uint32_t>(m_policies.size());
}

uint32_t
OranNtnA1PolicyManager::GetActivePolicies() const
{
    uint32_t count = 0;
    for (const auto& [id, p] : m_policies)
    {
        if (p.active)
        {
            count++;
        }
    }
    return count;
}

uint32_t
OranNtnA1PolicyManager::GetViolationCount() const
{
    return m_violationCount;
}

void
OranNtnA1PolicyManager::DistributePolicy(const A1NtnPolicy& policy)
{
    if (m_distributionCb.IsNull())
    {
        return;
    }
    // ORAN-15: A1 delivery takes time.
    //
    // This used to invoke the callback inline, so a ground SMO policy reached
    // the Near-RT RIC at the same simulation instant even when that RIC is
    // modelled as satellite-hosted. A1 is the slowest O-RAN interface and the
    // one an NTN feeder leg affects most, so instantaneous delivery is the
    // least defensible place to omit a delay.
    //
    // Zero keeps the previous behaviour and dispatches inline, so a scenario
    // that has not thought about A1 latency does not silently acquire one, and
    // no existing result moves.
    if (m_deliveryDelay <= Seconds(0))
    {
        m_distributionCb(policy);
        return;
    }
    ++m_inFlight;
    Simulator::Schedule(m_deliveryDelay, [this, policy]() {
        if (m_inFlight > 0)
        {
            --m_inFlight;
        }
        if (!m_distributionCb.IsNull())
        {
            m_distributionCb(policy);
        }
    });
}

void
OranNtnA1PolicyManager::CheckPolicyExpiry()
{
    Time now = Simulator::Now();
    for (auto it = m_policies.begin(); it != m_policies.end();)
    {
        if (it->second.validUntil > Seconds(0) && now >= it->second.validUntil)
        {
            NS_LOG_INFO("A1 PolicyManager: Policy " << it->first << " expired");
            it->second.active = false;
            DistributePolicy(it->second);
            it = m_policies.erase(it);
        }
        else
        {
            ++it;
        }
    }

    if (!m_policies.empty())
    {
        m_expiryCheckEvent = Simulator::Schedule(m_expiryCheckInterval,
                                                  &OranNtnA1PolicyManager::CheckPolicyExpiry,
                                                  this);
    }
}

// ============================================================================
//  OranNtnA1Adapter (Near-RT RIC side)
// ============================================================================

NS_OBJECT_ENSURE_REGISTERED(OranNtnA1Adapter);

TypeId
OranNtnA1Adapter::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::OranNtnA1Adapter")
            .SetParent<Object>()
            .SetGroupName("OranNtn")
            .AddConstructor<OranNtnA1Adapter>()
            .AddTraceSource("PolicyReceived",
                            "A1 policy received from Non-RT RIC",
                            MakeTraceSourceAccessor(&OranNtnA1Adapter::m_policyReceived),
                            "ns3::OranNtnA1Adapter::PolicyTracedCallback")
            .AddTraceSource("EnforcementReported",
                            "Policy enforcement status reported",
                            MakeTraceSourceAccessor(&OranNtnA1Adapter::m_enforcementReported),
                            "ns3::OranNtnA1Adapter::EnforcementTracedCallback");
    return tid;
}

OranNtnA1Adapter::OranNtnA1Adapter()
{
    NS_LOG_FUNCTION(this);
}

OranNtnA1Adapter::~OranNtnA1Adapter()
{
    NS_LOG_FUNCTION(this);
}

void
OranNtnA1Adapter::DoDispose()
{
    m_activePolicies.clear();
    m_feedbackCb = MakeNullCallback<void, uint32_t, bool, std::string>();
    m_statusCb = MakeNullCallback<void, A1PolicyStatusRecord>();
    for (auto& [id, ev] : m_lapseEvents)
    {
        ev.Cancel();
    }
    m_lapseEvents.clear();
    Object::DoDispose();
}

// ---------------------------------------------------------------------------
// Wave 6B: A1TD policy status (enforceStatus / enforceReason)
//
// The adapter used to accept every policy silently and the only feedback path,
// ReportEnforcement(bool, free-text string), was called by nothing in the
// toolkit, so the Non-RT RIC never learned whether a policy it issued was being
// enforced, and a dataset could not show a closed policy loop. Each arriving
// policy is now evaluated against what this Near-RT RIC manages and can do,
// and an A1TD status (ENFORCED, or NOT_ENFORCED with SCOPE_NOT_APPLICABLE /
// STATEMENT_NOT_APPLICABLE / OTHER_REASON) travels back over A1 with the A1
// delay. A policy that lapses at its validUntil reports NOT_ENFORCED too.
// ---------------------------------------------------------------------------

const char*
A1EnforceStatusName(A1EnforceStatus s)
{
    return s == A1EnforceStatus::ENFORCED ? "ENFORCED" : "NOT_ENFORCED";
}

const char*
A1EnforceReasonName(A1EnforceReason r)
{
    switch (r)
    {
    case A1EnforceReason::NONE:
        return "";
    case A1EnforceReason::SCOPE_NOT_APPLICABLE:
        return "SCOPE_NOT_APPLICABLE";
    case A1EnforceReason::STATEMENT_NOT_APPLICABLE:
        return "STATEMENT_NOT_APPLICABLE";
    case A1EnforceReason::OTHER_REASON:
        return "OTHER_REASON";
    }
    return "OTHER_REASON";
}

std::pair<A1EnforceStatus, A1EnforceReason>
OranNtnA1Adapter::Evaluate(const A1NtnPolicy& p) const
{
    if (!IsLive(p))
    {
        return {A1EnforceStatus::NOT_ENFORCED, A1EnforceReason::OTHER_REASON};
    }
    if (!m_scopes.empty() && p.scope != "global" && !p.scope.empty() && !m_scopes.count(p.scope))
    {
        return {A1EnforceStatus::NOT_ENFORCED, A1EnforceReason::SCOPE_NOT_APPLICABLE};
    }
    if (!m_types.empty() && !m_types.count(static_cast<uint8_t>(p.type)))
    {
        return {A1EnforceStatus::NOT_ENFORCED, A1EnforceReason::STATEMENT_NOT_APPLICABLE};
    }
    return {A1EnforceStatus::ENFORCED, A1EnforceReason::NONE};
}

void
OranNtnA1Adapter::ReportPolicyStatus(uint32_t policyId, A1EnforceStatus s, A1EnforceReason r)
{
    ++m_statusSent;
    m_enforcementReported(policyId, s == A1EnforceStatus::ENFORCED);
    if (m_statusCb.IsNull())
    {
        return;
    }
    A1PolicyStatusRecord rec;
    rec.policyId = policyId;
    rec.status = s;
    rec.reason = (s == A1EnforceStatus::ENFORCED) ? A1EnforceReason::NONE : r;
    rec.reportedAt = Simulator::Now();
    // A1 back to the Non-RT RIC costs the same leg as the policy did.
    Simulator::Schedule(m_feedbackDelay, [cb = m_statusCb, rec]() mutable {
        rec.receivedAt = Simulator::Now();
        cb(rec);
    });
}

void
OranNtnA1Adapter::OnPolicyLapse(uint32_t policyId)
{
    m_lapseEvents.erase(policyId);
    if (m_activePolicies.erase(policyId))
    {
        ReportPolicyStatus(policyId, A1EnforceStatus::NOT_ENFORCED, A1EnforceReason::OTHER_REASON);
    }
}

void
OranNtnA1Adapter::HandleIncomingPolicy(A1NtnPolicy policy)
{
    NS_LOG_FUNCTION(this << policy.policyId);

    // ORAN-31: a policy that arrives after its validUntil is not activated. A
    // feeder outage can hold an A1 message long enough for its lease to lapse
    // in transit, and activating it on arrival would enforce an expired intent.
    auto lapse = m_lapseEvents.find(policy.policyId);
    if (lapse != m_lapseEvents.end())
    {
        lapse->second.Cancel();
        m_lapseEvents.erase(lapse);
    }
    if (policy.active && !IsLive(policy))
    {
        m_activePolicies.erase(policy.policyId);
        NS_LOG_INFO("A1 Adapter: Rejected policy " << policy.policyId
                    << " (arrived after validUntil)");
        ReportPolicyStatus(policy.policyId, A1EnforceStatus::NOT_ENFORCED,
                           A1EnforceReason::OTHER_REASON);
    }
    else if (policy.active)
    {
        const auto [st, why] = Evaluate(policy);
        if (st == A1EnforceStatus::ENFORCED)
        {
            m_activePolicies[policy.policyId] = policy;
            NS_LOG_INFO("A1 Adapter: Activated policy " << policy.policyId);
            if (policy.validUntil > Seconds(0))
            {
                m_lapseEvents[policy.policyId] =
                    Simulator::Schedule(policy.validUntil - Simulator::Now(),
                                        &OranNtnA1Adapter::OnPolicyLapse, this, policy.policyId);
            }
        }
        else
        {
            // Not applicable here: not stored, so no xApp acts on it.
            m_activePolicies.erase(policy.policyId);
            NS_LOG_INFO("A1 Adapter: policy " << policy.policyId << " NOT_ENFORCED, "
                        << A1EnforceReasonName(why));
        }
        ReportPolicyStatus(policy.policyId, st, why);
    }
    else
    {
        // Tell the Non-RT RIC the policy is no longer enforced; without the
        // status report its enforced-time share kept accruing after deletion.
        if (m_activePolicies.erase(policy.policyId))
        {
            ReportPolicyStatus(policy.policyId,
                               A1EnforceStatus::NOT_ENFORCED,
                               A1EnforceReason::OTHER_REASON);
        }
        NS_LOG_INFO("A1 Adapter: Deactivated policy " << policy.policyId);
    }

    m_policyReceived(policy);
}

// ORAN-31 FIX (2026-10-16). The adapter enforced a policy until a
// deactivation message reached it, and nothing else. Expiry was evaluated only
// by the Non-RT side (OranNtnA1PolicyManager::CheckPolicyExpiry), which then
// DISTRIBUTES the deactivation. When the Near-RT RIC sits behind a feeder link
// that is down, that message cannot arrive, so an on-board RIC kept enforcing
// an A1 policy past its validUntil for the whole outage, which is exactly when
// a stale intent does most harm. validUntil is now honoured where the policy
// is enforced: every read below filters out policies whose lease has lapsed.
// validUntil == 0 keeps the old meaning (no expiry).
bool
OranNtnA1Adapter::IsLive(const A1NtnPolicy& p)
{
    return p.validUntil <= Seconds(0) || Simulator::Now() < p.validUntil;
}

std::vector<A1NtnPolicy>
OranNtnA1Adapter::GetActivePolicies() const
{
    std::vector<A1NtnPolicy> result;
    result.reserve(m_activePolicies.size());
    for (const auto& [id, p] : m_activePolicies)
    {
        if (IsLive(p))
        {
            result.push_back(p);
        }
    }
    return result;
}

std::vector<A1NtnPolicy>
OranNtnA1Adapter::GetPoliciesByType(A1PolicyType type) const
{
    std::vector<A1NtnPolicy> result;
    for (const auto& [id, p] : m_activePolicies)
    {
        if (p.type == type && IsLive(p))
        {
            result.push_back(p);
        }
    }
    return result;
}

double
OranNtnA1Adapter::GetThreshold(A1PolicyType type, const std::string& paramName) const
{
    double threshold = 0.0;
    bool found = false;

    for (const auto& [id, p] : m_activePolicies)
    {
        if (p.type != type || !IsLive(p))
        {
            continue;
        }

        double val = 0.0;
        if (paramName == "tte_min")
        {
            val = p.param1;
        }
        else if (paramName == "sinr_threshold")
        {
            val = p.param2;
        }
        else if (paramName == "d1_threshold")
        {
            val = p.param3;
        }

        if (!found || val > threshold)
        {
            threshold = val;
            found = true;
        }
    }
    return threshold;
}

void
OranNtnA1Adapter::ReportEnforcement(uint32_t policyId, bool enforced,
                                      std::string status)
{
    NS_LOG_FUNCTION(this << policyId << enforced);
    m_enforcementReported(policyId, enforced);

    if (!m_feedbackCb.IsNull())
    {
        m_feedbackCb(policyId, enforced, status);
    }
}

void
OranNtnA1Adapter::SetFeedbackCallback(FeedbackCallback cb)
{
    m_feedbackCb = cb;
}

} // namespace ns3
