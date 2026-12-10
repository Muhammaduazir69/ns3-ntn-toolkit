/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
// Copyright (c) 2026 Muhammad Uzair
// SPDX-License-Identifier: GPL-2.0-only

#include "ntn-nr-sidelink.h"

#include "ns3/double.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NtnNrSidelink");

// ===========================================================================
//  NtnSlUeMac
// ===========================================================================
NS_OBJECT_ENSURE_REGISTERED(NtnSlUeMac);

TypeId
NtnSlUeMac::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NtnSlUeMac")
                            .SetParent<Object>()
                            .SetGroupName("NtnV2x")
                            .AddConstructor<NtnSlUeMac>();
    return tid;
}

NtnSlUeMac::NtnSlUeMac()
{
    m_rand = CreateObject<UniformRandomVariable>();
}

NtnSlUeMac::~NtnSlUeMac()
{
}

void
NtnSlUeMac::SetSelectionWindow(uint32_t t1Slots, uint32_t t2Slots)
{
    NS_ASSERT_MSG(t2Slots > t1Slots, "selection window T2 must exceed T1");
    m_t1Slots = t1Slots;
    m_t2Slots = t2Slots;
}

int64_t
NtnSlUeMac::AssignStreams(int64_t stream)
{
    m_rand->SetStream(stream);
    return 1;
}

void
NtnSlUeMac::SenseReservation(uint64_t slot, uint32_t subch, double rsrpDbm)
{
    auto key = std::make_pair(slot, subch);
    auto it = m_sensed.find(key);
    if (it == m_sensed.end() || rsrpDbm > it->second)
    {
        m_sensed[key] = rsrpDbm;
    }
}

void
NtnSlUeMac::PruneSensing(uint64_t nowSlot)
{
    for (auto it = m_sensed.begin(); it != m_sensed.end();)
    {
        if (it->first.first < nowSlot)
        {
            it = m_sensed.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

void
NtnSlUeMac::DeliverRx(uint32_t fromUeId, Ptr<Packet> pkt)
{
    if (!m_rx.IsNull())
    {
        m_rx(fromUeId, pkt);
    }
}

Ptr<Packet>
NtnSlUeMac::BuildTxPacket()
{
    // V2X-3. A real packet crosses PC5 now. When the scenario supplies a
    // builder it stamps its own payload (a J2735 BSM, in the shipped example);
    // otherwise synthesise an opaque packet of the configured size so
    // byte-count-only scenarios are unaffected.
    if (!m_txPacket.IsNull())
    {
        Ptr<Packet> p = m_txPacket(m_ueId);
        if (p)
        {
            return p;
        }
    }
    return Create<Packet>(m_pktBytes);
}

NtnSlGrant
NtnSlUeMac::SelectResource(uint64_t nowSlot)
{
    return SelectResourceAt(nowSlot, nowSlot);
}

NtnSlGrant
NtnSlUeMac::SelectResourceAt(uint64_t nowSlot, uint64_t arrivalSlot)
{
    PruneSensing(nowSlot);
    ++m_reselections;

    const uint32_t C = m_pool.ResourcesPerSlot();
    const uint64_t winStart = arrivalSlot + m_t1Slots;
    // the packet delay budget of a periodic message does not exceed its period (the aligned mode only)
    const uint64_t winEnd = arrivalSlot + (m_align ? std::min(m_t2Slots, m_prsvpSlots) : m_t2Slots); // inclusive
    const uint32_t windowSlots = static_cast<uint32_t>(winEnd - winStart + 1);
    const uint32_t total = windowSlots * C;
    NS_ASSERT_MSG(total > 0, "empty selection window");

    // TS 38.214 clause 8.1.4: build candidate single-slot resources S_A, then exclude
    // any resource a sensed neighbour has RESERVED (periodically, mod Prsvp) with
    // SL-RSRP above the threshold. If < 20% remain, raise the threshold by 3 dB
    // and repeat. Then pick uniformly at random from the remaining set S_B
    // (the random pick is the MAC step of TS 38.321 clause 5.22.1.1).
    double thresh = m_rsrpThreshDbm;
    std::vector<NtnSlGrant> candidates;
    for (int guard = 0; guard < 40; ++guard) // threshold can climb at most 40*3 dB
    {
        candidates.clear();
        for (uint64_t s = winStart; s <= winEnd; ++s)
        {
            for (uint32_t c = 0; c < C; ++c)
            {
                // Exclude if a sensed reservation collides (periodic projection):
                // any sensed (slot', c) with slot' % Prsvp == s % Prsvp and rsrp>thresh.
                bool excluded = false;
                for (const auto& [key, rsrp] : m_sensed)
                {
                    if (key.second == c && rsrp > thresh &&
                        (m_prsvpSlots == 0 ||
                         (key.first % m_prsvpSlots) == (s % m_prsvpSlots)))
                    {
                        excluded = true;
                        break;
                    }
                }
                if (!excluded)
                {
                    NtnSlGrant g;
                    g.slot = s;
                    g.startSubch = c;
                    g.lenSubch = 1;
                    g.valid = true;
                    candidates.push_back(g);
                }
            }
        }
        if (candidates.size() * 5 >= total) // >= 20%
        {
            break;
        }
        thresh += 3.0; // TS 38.214 clause 8.1.4, step 7
    }

    if (candidates.empty())
    {
        // Degenerate: threshold escaped its guard (should not happen). Fall back
        // to the whole window so the UE still transmits (never silently drops).
        for (uint64_t s = winStart; s <= winEnd; ++s)
        {
            for (uint32_t c = 0; c < C; ++c)
            {
                NtnSlGrant g{s, c, 1, true};
                candidates.push_back(g);
            }
        }
    }

    uint32_t pick = static_cast<uint32_t>(m_rand->GetInteger(0, candidates.size() - 1));
    return candidates[pick];
}

// ===========================================================================
//  NtnSlChannel
// ===========================================================================
NS_OBJECT_ENSURE_REGISTERED(NtnSlChannel);

TypeId
NtnSlChannel::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NtnSlChannel")
            .SetParent<Object>()
            .SetGroupName("NtnV2x")
            .AddConstructor<NtnSlChannel>()
            .AddAttribute("TxPowerDbm", "PC5 transmit power (dBm)", DoubleValue(23.0),
                          MakeDoubleAccessor(&NtnSlChannel::m_txPowerDbm), MakeDoubleChecker<double>())
            .AddAttribute("PathLossExponent", "Log-distance path-loss exponent", DoubleValue(2.2),
                          MakeDoubleAccessor(&NtnSlChannel::m_plExp), MakeDoubleChecker<double>());
    return tid;
}

NtnSlChannel::NtnSlChannel()
{
    // V2X-4: shadowing and blockage draws. Seeded from ns-3's stream manager,
    // so a run stays reproducible under RngSeedManager like everything else.
    m_shadowRv = CreateObject<NormalRandomVariable>();
    m_shadowRv->SetAttribute("Mean", DoubleValue(0.0));
    m_shadowRv->SetAttribute("Variance", DoubleValue(m_shadowSigmaDb * m_shadowSigmaDb));
    m_nlosvRv = CreateObject<NormalRandomVariable>();
    m_nlosvRv->SetAttribute("Mean", DoubleValue(m_nlosvMeanDb));
    m_nlosvRv->SetAttribute("Variance", DoubleValue(m_nlosvSigmaDb * m_nlosvSigmaDb));
}

NtnSlChannel::~NtnSlChannel()
{
}

int64_t
NtnSlChannel::AssignStreams(int64_t stream)
{
    m_streamBase = stream;
    m_shadowRv->SetStream(stream);
    m_nlosvRv->SetStream(stream + 1);
    if (m_condRv)
    {
        m_condRv->SetStream(stream + 2);
        m_stdNormal->SetStream(stream + 3);
    }
    return 4;
}

double
NtnSlChannel::SlRsrpPerReDbm(double subchannelPowerDbm) const
{
    // TS 38.215 clause 5.1.22: SL-RSRP is the average power PER RESOURCE
    // ELEMENT. SlRsrpDbm() is the power over the whole subchannel.
    const double nRe = 12.0 * std::max<uint32_t>(1, m_pool.subchannelSizeRb);
    return subchannelPowerDbm - 10.0 * std::log10(nRe);
}

NtnSlChannel::LinkState&
NtnSlChannel::LinkStateOf(Ptr<MobilityModel> tx, Ptr<MobilityModel> rx, double dcorrM) const
{
    // One shadowing process per link (unordered pair), as in TR 37.885 clause
    // 6.2.3, not one draw per call: the wanted signal, the sensing of the same
    // transmission and its use as interference must all see the same value.
    // The value follows a first-order process with correlation
    // exp(-moved / dcorr), where "moved" is the larger displacement of the two
    // ends since the last update.
    const void* pa = PeekPointer(tx);
    const void* pb = PeekPointer(rx);
    const bool swapped = pb < pa;
    const auto key = swapped ? std::make_pair(pb, pa) : std::make_pair(pa, pb);
    const Vector p0 = (swapped ? rx : tx)->GetPosition();
    const Vector p1 = (swapped ? tx : rx)->GetPosition();
    auto it = m_link.find(key);
    if (it == m_link.end())
    {
        LinkState s;
        s.shadowDb = m_shadowRv->GetValue();
        s.nlosvDevDb = m_nlosvRv->GetValue() - m_nlosvMeanDb;
        s.p0 = p0;
        s.p1 = p1;
        return m_link.emplace(key, s).first->second;
    }
    LinkState& s = it->second;
    const double moved = std::max(CalculateDistance(p0, s.p0), CalculateDistance(p1, s.p1));
    if (moved >= kShadowUpdateStepM)
    {
        const double rho = std::exp(-moved / dcorrM);
        const double w = std::sqrt(1.0 - rho * rho);
        s.shadowDb = rho * s.shadowDb + w * m_shadowRv->GetValue();
        s.nlosvDevDb = rho * s.nlosvDevDb + w * (m_nlosvRv->GetValue() - m_nlosvMeanDb);
        s.p0 = p0;
        s.p1 = p1;
    }
    return s;
}

int32_t
NtnSlChannel::DrawReselectionCounter(Ptr<NtnSlUeMac> ue) const
{
    // TS 38.321 clause 5.22.1.1: uniform in [5, 15] for a reservation interval
    // of 100 ms or more, and in [5 x 100 / max(20, P_rsvp), 15 x 100 /
    // max(20, P_rsvp)] (P_rsvp in ms) for a shorter one, so that a resource is
    // kept for about the same time. The scale 100 / max(20, P) need not be an
    // integer (P = 30 ms gives 3.33): the bounds are rounded inward.
    const int64_t periodNs = m_pool.slotDuration.GetNanoSeconds() * ue->m_prsvpSlots;
    uint32_t lo = 5;
    uint32_t hi = 15;
    if (periodNs > 0 && periodNs < 100'000'000)
    {
        const int64_t den = std::max<int64_t>(20'000'000, periodNs);
        lo = static_cast<uint32_t>((5 * 100'000'000LL + den - 1) / den); // ceil
        hi = static_cast<uint32_t>((15 * 100'000'000LL) / den);          // floor
    }
    return static_cast<int32_t>(ue->m_rand->GetInteger(lo, hi));
}

void
NtnSlChannel::AddUe(Ptr<NtnSlUeMac> ue)
{
    ue->m_pool = m_pool;
    m_ues.push_back(ue);
}

void
NtnSlChannel::SetUrbanChannel(bool on, double nlosP)
{
    m_urban = on;
    m_nlosP = nlosP;
    if (on && !m_condRv)
    {
        m_condRv = CreateObject<UniformRandomVariable>();
        m_stdNormal = CreateObject<NormalRandomVariable>();
        if (m_streamBase >= 0)
        {
            m_condRv->SetStream(m_streamBase + 2);
            m_stdNormal->SetStream(m_streamBase + 3);
        }
    }
}

double
NtnSlChannel::UrbanLossDb(Ptr<MobilityModel> tx, Ptr<MobilityModel> rx) const
{
    // TR 37.885 urban: Table 6.2-1 gives P(LOS) = min(1, 1.05 exp(-0.0114 d)) for a link no building obstructs, the
    // remainder being NLOSv (a blocking vehicle), as ns-3's ThreeGppV2vUrbanChannelConditionModel implements; two
    // vehicles on one straight street are such a link. Table 6.2.1-1 gives the path loss and shadowing. m_nlosP is a
    // stress knob: the share of pairs given the NLOS law regardless of the geometry.
    const double d = std::max(tx->GetDistanceFrom(rx), 1.0);
    const void* pa = PeekPointer(tx);
    const void* pb = PeekPointer(rx);
    const auto key = pa < pb ? std::make_pair(pa, pb) : std::make_pair(pb, pa);
    auto it = m_pair.find(key);
    if (it == m_pair.end() || std::abs(d - it->second.d0) > 10.0)
    {
        const double pLos = std::min(1.0, 1.05 * std::exp(-0.0114 * d));
        const double stress = m_condRv->GetValue();
        const int cond = stress < m_nlosP ? 2 : (m_condRv->GetValue() < pLos ? 0 : 1);
        // The shadowing and blockage draws belong to the link state: they are
        // drawn with the condition and kept with it, not redrawn on every call.
        const double shadowZ = m_stdNormal->GetValue();
        const double blockZ = m_stdNormal->GetValue();
        m_pair[key] = {cond, d, shadowZ, blockZ};
        it = m_pair.find(key);
    }
    const double fc = m_carrierHz / 1e9;
    double pl;
    if (it->second.cond == 2)
    {
        pl = 36.85 + 30.0 * std::log10(d) + 18.9 * std::log10(fc) + 4.0 * it->second.shadowZ;
    }
    else
    {
        pl = 38.77 + 16.7 * std::log10(d) + 18.2 * std::log10(fc) + 3.0 * it->second.shadowZ;
        if (it->second.cond == 1)
        {
            // antenna heights equal: case 3 of TR 37.885 clause 6.2.1
            pl += std::max(0.0, 5.0 + std::max(0.0, 15.0 * std::log10(d) - 41.0) + 4.0 * it->second.blockZ);
        }
    }
    return pl;
}

double
NtnSlChannel::SlRsrpDbm(Ptr<MobilityModel> tx, Ptr<MobilityModel> rx) const
{
    if (m_urban)
    {
        return m_txPowerDbm - UrbanLossDb(tx, rx);
    }
    if (m_useTr37885)
    {
        return m_txPowerDbm - Tr37885PathLossDb(tx, rx);
    }
    double d = tx->GetDistanceFrom(rx);
    d = std::max(d, 1.0);
    double pl = m_refLossDb + 10.0 * m_plExp * std::log10(d);
    return m_txPowerDbm - pl;
}

bool
NtnSlChannel::IsNlosv(Ptr<MobilityModel> tx, Ptr<MobilityModel> rx) const
{
    // NLOSv per TR 37.885: another VEHICLE obstructs the tx-rx path. A third
    // registered UE counts as a blocker when it lies between the two and close
    // to the line joining them. This is geometry the module already has; the
    // old model had no notion of blockage at all.
    const Vector a = tx->GetPosition();
    const Vector b = rx->GetPosition();
    const double abx = b.x - a.x;
    const double aby = b.y - a.y;
    const double abLen2 = abx * abx + aby * aby;
    if (abLen2 < 1.0)
    {
        return false;
    }
    std::vector<Ptr<MobilityModel>> candidates;
    candidates.reserve(m_ues.size() + m_extraBlockers.size());
    for (const auto& ue : m_ues)
    {
        candidates.push_back(ue->GetMobility());
    }
    for (const auto& e : m_extraBlockers)
    {
        candidates.push_back(e);
    }
    for (const auto& m : candidates)
    {
        if (!m || m == tx || m == rx)
        {
            continue;
        }
        const Vector c = m->GetPosition();
        // Projection parameter of c onto the segment ab.
        const double t = ((c.x - a.x) * abx + (c.y - a.y) * aby) / abLen2;
        if (t <= 0.0 || t >= 1.0)
        {
            continue; // not between them
        }
        const double px = a.x + t * abx;
        const double py = a.y + t * aby;
        const double lateral = std::hypot(c.x - px, c.y - py);
        if (lateral <= m_blockerLateralM)
        {
            return true;
        }
    }
    return false;
}

double
NtnSlChannel::Tr37885PathLossDb(Ptr<MobilityModel> tx, Ptr<MobilityModel> rx) const
{
    // TR 37.885 Table 6.2.1-1, Highway LOS:
    //   PL = 32.4 + 20 log10(d_3D [m]) + 20 log10(fc [GHz])
    double d = tx->GetDistanceFrom(rx);
    d = std::max(d, 1.0);
    const double fcGhz = m_carrierHz / 1e9;
    double pl = 32.4 + 20.0 * std::log10(d) + 20.0 * std::log10(fcGhz);

    // Log-normal shadowing, sigma 3 dB in LOS, one correlated process per
    // link with the 25 m highway decorrelation distance of TR 37.885 Table
    // 6.2.3-1. sigma == 0 contributes nothing, which keeps the closed form
    // checkable.
    const LinkState& link = LinkStateOf(tx, rx, kHighwayDecorrM);
    if (m_shadowSigmaDb > 0.0)
    {
        pl += link.shadowDb;
    }

    // NLOSv: an additional blockage loss when a vehicle obstructs the path
    // (TR 37.885 clause 6.2.1: mean 5 + max(0, 15 log10(d) - 41) dB for equal
    // antenna heights, the same law the urban branch uses). Clamped at zero
    // because blockage cannot improve the link.
    if (IsNlosv(tx, rx))
    {
        pl += std::max(0.0,
                       m_nlosvMeanDb + std::max(0.0, 15.0 * std::log10(d) - 41.0) +
                           link.nlosvDevDb);
    }
    return pl;
}

void
NtnSlChannel::SetShadowingSigmaDb(double db)
{
    // The RNGs are built in the constructor from the defaults, so a setter
    // that only wrote the member left the DRAW at its old variance - the
    // configured value would have been silently ignored.
    m_shadowSigmaDb = db;
    if (m_shadowRv)
    {
        m_shadowRv->SetAttribute("Variance", DoubleValue(db * db));
    }
}

void
NtnSlChannel::SetNlosvBlockage(double meanDb, double sigmaDb)
{
    m_nlosvMeanDb = meanDb;
    m_nlosvSigmaDb = sigmaDb;
    if (m_nlosvRv)
    {
        m_nlosvRv->SetAttribute("Mean", DoubleValue(meanDb));
        m_nlosvRv->SetAttribute("Variance", DoubleValue(sigmaDb * sigmaDb));
    }
}

bool
NtnSlChannel::AddBlockerForTest(Ptr<MobilityModel> m)
{
    if (!m)
    {
        return false;
    }
    m_extraBlockers.push_back(m);
    return true;
}

double
NtnSlChannel::NoiseFloorDbm() const
{
    // kTB at 290 K plus the receiver noise figure, over one subchannel.
    return -174.0 + 10.0 * std::log10(std::max(1.0, m_subchBwHz)) + m_noiseFigureDb;
}

void
NtnSlChannel::Start(Time firstTx, Time stop)
{
    m_stop = stop;
    m_running = true;
    m_slot = 0;
    // Give every UE an initial grant (first selection at slot 0).
    for (auto& ue : m_ues)
    {
        NtnSlGrant g;
        if (ue->m_align)
        {
            ue->m_arrival = static_cast<uint64_t>(ue->m_rand->GetInteger(0, ue->m_prsvpSlots - 1));
            g = ue->SelectResourceAt(0, ue->m_arrival);
        }
        else
        {
            g = ue->SelectResource(0);
        }
        // Offset the first transmission into the selection window.
        m_grants[ue->GetUeId()] = g;
        m_reselCounter[ue->GetUeId()] = DrawReselectionCounter(ue); // SL_RESOURCE_RESELECTION_COUNTER
    }
    // The event holds a reference: a scenario that drops its last pointer to
    // the channel before the stop time must not leave an event on a freed object.
    Simulator::Schedule(firstTx, &NtnSlChannel::SlotTick, Ptr<NtnSlChannel>(this));
}

void
NtnSlChannel::SlotTick()
{
    if (!m_running || Simulator::Now() > m_stop)
    {
        m_running = false;
        return;
    }

    // 1. Collect transmissions scheduled for THIS slot.
    struct Tx
    {
        Ptr<NtnSlUeMac> ue;
        uint32_t subch;
        /// V2X-3: the packet this transmission carries. Built ONCE per
        /// transmission, so every receiver in the slot decodes the same bytes -
        /// building per receiver would give each one its own BSM and quietly
        /// break any continuity check on the sequence.
        Ptr<Packet> pkt;
    };
    std::vector<Tx> txs;
    for (auto& ue : m_ues)
    {
        auto it = m_grants.find(ue->GetUeId());
        if (it != m_grants.end() && it->second.valid && it->second.slot == m_slot)
        {
            txs.push_back({ue, it->second.startSubch, ue->BuildTxPacket()});
        }
    }

    // SINR of transmission t at a receiver, given its received power: thermal
    // noise plus every other transmitter on the same subchannel, in linear power.
    auto sinrDbOf = [&](const Tx& t, const Ptr<NtnSlUeMac>& rxUe, double rsrp) {
        const double noiseMw = std::pow(10.0, NoiseFloorDbm() / 10.0);
        double interfMw = 0.0;
        for (const auto& other : txs)
        {
            if (other.ue == t.ue || other.subch != t.subch || other.ue == rxUe)
            {
                continue;
            }
            const double rsrpOther = SlRsrpDbm(other.ue->GetMobility(), rxUe->GetMobility());
            interfMw += std::pow(10.0, rsrpOther / 10.0);
        }
        const double sigMw = std::pow(10.0, rsrp / 10.0);
        return 10.0 * std::log10(sigMw / (noiseMw + interfMw));
    };

    // 2. Deliver: for each receiver NOT transmitting this slot (half-duplex),
    //    attempt every transmitter; a co-channel neighbour within the collision
    //    margin corrupts the packet.
    for (auto& rxUe : m_ues)
    {
        bool rxIsTx = std::any_of(txs.begin(), txs.end(),
                                  [&](const Tx& t) { return t.ue == rxUe; });
        if (rxIsTx)
        {
            // Half-duplex: a UE cannot receive while it transmits. TR 37.885 counts
            // every UE in range of the transmitter in the PRR denominator, so these
            // missed receptions are failures, not exclusions.
            for (const auto& t : txs)
            {
                if (t.ue == rxUe)
                {
                    continue;
                }
                const double dist = t.ue->GetMobility()->GetDistanceFrom(rxUe->GetMobility());
                ++m_rxAttempt;
                RangeBucket& b = BucketOf(dist);
                ++b.attempt;
                ++b.halfDuplex;
            }
            continue;
        }
        for (const auto& t : txs)
        {
            double rsrp = SlRsrpDbm(t.ue->GetMobility(), rxUe->GetMobility());
            double dist = t.ue->GetMobility()->GetDistanceFrom(rxUe->GetMobility());
            ++m_rxAttempt;
            // exact distance bin (kPrrBinM wide)
            ++BucketOf(dist).attempt;

            bool decodable;
            if (m_useTr37885)
            {
                // V2X-4: decode is an SINR test against a TS 38.214 threshold,
                // not a bare RSRP threshold. Same-subchannel transmitters are
                // summed as INTERFERENCE in linear power rather than compared
                // one at a time against a margin, so two weak interferers can
                // jointly break a link that neither breaks alone - which is the
                // behaviour that produces a real PRR-vs-distance curve.
                decodable = (sinrDbOf(t, rxUe, rsrp) > m_decodeSinrDb);
            }
            else
            {
                decodable = rsrp > m_decodeThreshDbm;
                // Co-channel collision: another transmitter on the same
                // subchannel heard within the margin.
                if (decodable)
                {
                    for (const auto& other : txs)
                    {
                        if (other.ue == t.ue || other.subch != t.subch)
                        {
                            continue;
                        }
                        double rsrpOther =
                            SlRsrpDbm(other.ue->GetMobility(), rxUe->GetMobility());
                        if (rsrpOther > rsrp - m_collisionMarginDb)
                        {
                            decodable = false;
                            break;
                        }
                    }
                }
            }

            if (decodable)
            {
                ++m_rxSuccess;
                ++BucketOf(dist).success;
                // V2X-5. Delivery used to happen synchronously inside SlotTick,
                // in the same event as the transmission, so the one-way delay of
                // every PC5 message was identically zero and the module exposed
                // no delay KPI at all. A V2X safety study whose latency is zero
                // by construction cannot say anything about latency.
                //
                // A transmission occupies its slot: the receiver cannot decode
                // before the slot ends. Add the propagation time on top, which
                // at V2X ranges is sub-microsecond and so is dominated by the
                // slot, but is the term that makes the number a delay rather
                // than a constant.
                const double propS = dist / 299792458.0;
                const Time owd = m_pool.slotDuration + Seconds(propS);
                // With aligned reselection the message has a real arrival slot,
                // so the latency KPI also carries the wait from arrival to the
                // selected resource (TR 37.885 counts latency from packet arrival
                // at the MAC; that wait is up to T2 slots and dominates the slot).
                // Delivery itself stays at the end of the transmitting slot.
                Time latency = owd;
                if (t.ue->m_align && m_slot > t.ue->m_arrival)
                {
                    latency += m_pool.slotDuration * static_cast<int64_t>(m_slot - t.ue->m_arrival - 1);
                }
                m_delaySumS += latency.GetSeconds();
                m_delayMaxS = std::max(m_delayMaxS, latency.GetSeconds());
                ++m_delayCount;
                Ptr<NtnSlUeMac> dst = rxUe;
                const uint32_t src = t.ue->GetUeId();
                Ptr<Packet> copy = t.pkt->Copy();
                Simulator::Schedule(owd, [dst, src, copy]() { dst->DeliverRx(src, copy); });
            }
        }
    }

    // 3. Post-TX bookkeeping: announce the periodic reservation to peers (they
    //    sense it), advance the reselection counter, and reselect when it hits 0.
    for (const auto& t : txs)
    {
        ++t.ue->m_txCount;
        ++m_txTotal;
        uint32_t uid = t.ue->GetUeId();
        uint64_t nextSlot = m_slot + t.ue->m_prsvpSlots;

        // Peers within sensing range decode the SCI reserving nextSlot@subch.
        for (auto& peer : m_ues)
        {
            if (peer == t.ue)
            {
                continue;
            }
            double rsrp = SlRsrpDbm(t.ue->GetMobility(), peer->GetMobility());
            if (m_useTr37885)
            {
                // TS 38.214 clause 8.1.4: a UE does not monitor a slot in which
                // it transmits, so it learns nothing about that slot.
                const bool peerTransmits = std::any_of(txs.begin(), txs.end(), [&](const Tx& o) {
                    return o.ue == peer;
                });
                // The SCI rides in the same subchannel as the data: it is
                // decoded under the same SINR test, so a collided SCI is not
                // sensed. The exclusion threshold is an SL-RSRP per resource
                // element (TS 38.215), not the power of the whole subchannel.
                if (!peerTransmits && sinrDbOf(t, peer, rsrp) > m_decodeSinrDb)
                {
                    peer->SenseReservation(nextSlot, t.subch, SlRsrpPerReDbm(rsrp));
                }
            }
            else if (rsrp > m_decodeThreshDbm)
            {
                // Legacy log-distance mode: thresholds are on subchannel power.
                peer->SenseReservation(nextSlot, t.subch, rsrp);
            }
        }

        int32_t& ctr = m_reselCounter[uid];
        --ctr;
        if (ctr > 0)
        {
            // Keep the same subchannel; periodic reservation.
            NtnSlGrant g = m_grants[uid];
            g.slot = nextSlot;
            m_grants[uid] = g;
            t.ue->m_arrival += t.ue->m_prsvpSlots;
        }
        else
        {
            NtnSlGrant g;
            if (t.ue->m_align)
            {
                t.ue->m_arrival += t.ue->m_prsvpSlots;
                g = t.ue->SelectResourceAt(m_slot, t.ue->m_arrival);
            }
            else
            {
                g = t.ue->SelectResource(m_slot);
            }
            m_grants[uid] = g;
            m_reselCounter[uid] = DrawReselectionCounter(t.ue);
        }
    }

    ++m_slot;
    Simulator::Schedule(m_pool.slotDuration, &NtnSlChannel::SlotTick, Ptr<NtnSlChannel>(this));
}

NtnSlChannel::RangeBucket&
NtnSlChannel::BucketOf(double distM) const
{
    const auto bin = static_cast<uint32_t>(std::max(0.0, distM) / kPrrBinM);
    RangeBucket& b = m_rangeBuckets[bin];
    b.range = (bin + 1) * kPrrBinM;  // upper edge of the bin
    return b;
}

double
NtnSlChannel::GetPrrWithinRange(double rangeM) const
{
    uint64_t att = 0;
    uint64_t suc = 0;
    for (const auto& [bin, b] : m_rangeBuckets)
    {
        if (b.range <= rangeM + 1e-9)
        {
            att += b.attempt;
            suc += b.success;
        }
    }
    return att ? double(suc) / att : 0.0;
}

uint64_t
NtnSlChannel::GetRxAttemptsWithinRange(double rangeM) const
{
    uint64_t att = 0;
    for (const auto& [bin, b] : m_rangeBuckets)
    {
        if (b.range <= rangeM + 1e-9)
        {
            att += b.attempt;
        }
    }
    return att;
}

std::vector<NtnSlChannel::PrrBin>
NtnSlChannel::GetPrrType1Curve(double binM) const
{
    NS_ABORT_MSG_IF(binM < kPrrBinM || std::fmod(binM, kPrrBinM) > 1e-9,
                    "GetPrrType1Curve: bin width must be a multiple of " << kPrrBinM << " m");
    const auto per = static_cast<uint32_t>(std::lround(binM / kPrrBinM));
    std::map<uint32_t, PrrBin> out;
    for (const auto& [bin, b] : m_rangeBuckets)
    {
        const uint32_t k = bin / per;
        PrrBin& o = out[k];
        o.loM = k * binM;
        o.hiM = (k + 1) * binM;
        o.attempts += b.attempt;
        o.success += b.success;
        o.halfDuplex += b.halfDuplex;
    }
    std::vector<PrrBin> v;
    for (auto& [k, o] : out)
    {
        o.prr = o.attempts ? double(o.success) / o.attempts : 0.0;
        v.push_back(o);
    }
    return v;
}

double
NtnSlChannel::GetPrrWithinRangeExcludingHalfDuplex(double rangeM) const
{
    uint64_t att = 0;
    uint64_t suc = 0;
    for (const auto& [bin, b] : m_rangeBuckets)
    {
        if (b.range <= rangeM + 1e-9)
        {
            att += b.attempt - b.halfDuplex;
            suc += b.success;
        }
    }
    return att ? double(suc) / att : 0.0;
}

} // namespace ns3
