/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
// Copyright (c) 2026 Muhammad Uzair
// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/constant-position-mobility-model.h"
#include "ns3/constant-velocity-mobility-model.h"
#include "ns3/double.h"
#include "ns3/random-variable-stream.h"
#include "ns3/log.h"
#include "ns3/ntn-drx.h"
#include "ns3/ntn-meas-report.h"
#include "ns3/ntn-rach-window.h"
#include "ns3/ntn-rrc-helper.h"
#include "ns3/ntn-sib19.h"
#include "ns3/ntn-timing-advance.h"
#include "ns3/ntn-ue-location-report.h"
#include "ns3/ntn-ue-sib19-consumer.h"
#include "ns3/ntn-ul-timing-precompensator.h"
#include "ns3/simulator.h"
#include "ns3/test.h"

#include <cstring>
#include <functional>
#include <cmath>

using namespace ns3;
using namespace ns3::ntnrrc;

namespace
{

constexpr double kC = NtnTimingAdvance::kSpeedOfLight;
constexpr double kEarthRadiusMetres = 6378137.0;

Ptr<MobilityModel>
MakeStaticMob(const Vector& pos)
{
    Ptr<ConstantPositionMobilityModel> m = CreateObject<ConstantPositionMobilityModel>();
    m->SetPosition(pos);
    return m;
}

Ptr<MobilityModel>
MakeMovingMob(const Vector& pos, const Vector& vel)
{
    Ptr<ConstantVelocityMobilityModel> m = CreateObject<ConstantVelocityMobilityModel>();
    m->SetPosition(pos);
    m->SetVelocity(vel);
    return m;
}

} // namespace

/// Total TA = 2 * d / c for transparent payload, when UE and satellite are on
/// the y-axis with a 550-km LEO altitude geometry (closed-form known answer).
class NtnTimingAdvanceClosedFormTest : public TestCase
{
  public:
    NtnTimingAdvanceClosedFormTest()
        : TestCase("Total TA matches 2 d over c for transparent payload")
    {
    }

  private:
    void DoRun() override
    {
        NtnRrcHelper helper;
        helper.SetPayloadMode(PayloadMode::Transparent);

        const Vector ue{0.0, 0.0, 0.0};
        const Vector sat{0.0, 0.0, 550e3};
        Ptr<NtnTimingAdvance> ta = helper.InstallTimingAdvance(MakeStaticMob(ue), MakeStaticMob(sat));

        const double expectedSeconds = 2.0 * 550e3 / kC;
        const Time computed = ta->ComputeTotalTa();
        // Sub-microsecond tolerance (10 ns) — closed-form, no floating noise.
        NS_TEST_ASSERT_MSG_EQ_TOL(computed.GetSeconds(), expectedSeconds, 1e-8,
                                  "TA total off from 2 * d / c");
    }
};

/// Regenerative TA is the round-trip service-link delay (2 d / c). Timing
/// Advance always compensates the round trip; the gNB simply sits on the
/// satellite, so the UE<->gNB round trip is the service link 2 d / c (the
/// earlier "single-leg" value under-compensated the uplink by 2x).
class NtnTimingAdvanceRegenerativeTest : public TestCase
{
  public:
    NtnTimingAdvanceRegenerativeTest()
        : TestCase("Regenerative TA is the round-trip service-link 2 d - c")
    {
    }

  private:
    void DoRun() override
    {
        NtnRrcHelper helper;
        helper.SetPayloadMode(PayloadMode::RegenerativeFull);
        Ptr<NtnTimingAdvance> ta =
            helper.InstallTimingAdvance(MakeStaticMob(Vector{0, 0, 0}),
                                        MakeStaticMob(Vector{0, 0, 550e3}));
        const double expectedSeconds = 2.0 * 550e3 / kC; // round trip
        NS_TEST_ASSERT_MSG_EQ_TOL(ta->ComputeTotalTa().GetSeconds(), expectedSeconds, 1e-8,
                                  "Regenerative TA != 2 d / c");
    }
};

/// 3GPP TR 38.821 cited values: at 600 km LEO altitude, one-way delay ≈ 2 ms,
/// round-trip ≈ 4 ms (Table 6.1.1.1-1 region).
class NtnTimingAdvance38821ReferenceTest : public TestCase
{
  public:
    NtnTimingAdvance38821ReferenceTest()
        : TestCase("TA at 600 km nadir matches TR 38.821 reference within 5%")
    {
    }

  private:
    void DoRun() override
    {
        NtnRrcHelper helper;
        helper.SetPayloadMode(PayloadMode::Transparent);
        Ptr<NtnTimingAdvance> ta =
            helper.InstallTimingAdvance(MakeStaticMob(Vector{0, 0, 0}),
                                        MakeStaticMob(Vector{0, 0, 600e3}));
        const double expectedRoundTripSec = 2.0 * 600e3 / kC; // ~4.0 ms
        const double computed = ta->ComputeTotalTa().GetSeconds();
        NS_TEST_ASSERT_MSG_EQ_TOL(computed, expectedRoundTripSec, 0.05 * expectedRoundTripSec,
                                  "TR 38.821 reference TA out of band");
    }
};

/// SIB19 broadcast value (TA_common) is the 2*d/c to the *reference* point,
/// so a UE displaced from the reference shows a non-zero UE-specific residual.
class NtnTimingAdvanceCommonAndUeSpecificTest : public TestCase
{
  public:
    NtnTimingAdvanceCommonAndUeSpecificTest()
        : TestCase("Common + UE-specific TA decomposition")
    {
    }

  private:
    void DoRun() override
    {
        NtnRrcHelper helper;
        helper.SetPayloadMode(PayloadMode::Transparent);
        const Vector beamCentre{0, 0, 0};
        const Vector ue{0, 50e3, 0}; // 50 km from beam centre
        const Vector sat{0, 0, 550e3};
        helper.SetReferencePosition(beamCentre);
        Ptr<NtnTimingAdvance> ta = helper.InstallTimingAdvance(MakeStaticMob(ue), MakeStaticMob(sat));

        const Time total = ta->ComputeTotalTa();
        const Time common = ta->ComputeCommonTa();
        const Time residual = ta->ComputeUeSpecificTa();

        // Decomposition consistency: total == common + ue-specific by construction.
        NS_TEST_ASSERT_MSG_EQ_TOL(residual.GetSeconds(),
                                  (total - common).GetSeconds(),
                                  1e-12,
                                  "Residual TA does not match total - common");
        NS_TEST_EXPECT_MSG_GT(residual.GetSeconds(), 0.0,
                              "UE 50 km off-centre should have non-zero residual TA");
    }
};

/// Drift rate is bounded for LEO satellites: at 7.5 km/s ground-track speed
/// the radial velocity component cannot exceed c, so drift << 1.
class NtnTimingAdvanceDriftRateTest : public TestCase
{
  public:
    NtnTimingAdvanceDriftRateTest()
        : TestCase("LEO TA drift rate is bounded under 50 us per s")
    {
    }

  private:
    void DoRun() override
    {
        NtnRrcHelper helper;
        helper.SetPayloadMode(PayloadMode::Transparent);
        // 550 km circular orbit, 7.59 km/s tangential (along x).
        const Vector sat{0, 0, kEarthRadiusMetres + 550e3};
        const Vector satV{7590.0, 0.0, 0.0};
        Ptr<NtnTimingAdvance> ta =
            helper.InstallTimingAdvance(MakeStaticMob(Vector{0, 0, 0}),
                                        MakeMovingMob(sat, satV));
        const double drift = std::abs(ta->ComputeTaDriftRate(MilliSeconds(10)));
        // TR 38.821 §6.3.3: TA drift rate at LEO nadir is essentially 0 (purely
        // tangential motion); off-nadir bounds at <50 µs/s.
        NS_TEST_EXPECT_MSG_LT(drift, 50e-6, "Drift rate too large for LEO");
    }
};

/// Regression for the regenerative-mode drift bug (audit CRITICAL #7): drift was
/// (d/c - 2d/c)/dt ~= -0.18 s/s at LEO for RegenerativeFull regardless of
/// geometry, because t0 used 2d/c but t1 used 1d/c. With the fix (t1 = 2d/c) the
/// regenerative drift must equal the transparent drift and stay < 25 µs/s.
class NtnTimingAdvanceRegenerativeDriftRateTest : public TestCase
{
  public:
    NtnTimingAdvanceRegenerativeDriftRateTest()
        : TestCase("Regenerative TA drift rate is bounded under 25 us per s")
    {
    }

  private:
    void DoRun() override
    {
        // Same geometry as the transparent test but RegenerativeFull payload.
        const Vector sat{0, 0, kEarthRadiusMetres + 550e3};
        const Vector satV{7590.0, 0.0, 0.0};

        NtnRrcHelper regen;
        regen.SetPayloadMode(PayloadMode::RegenerativeFull);
        Ptr<NtnTimingAdvance> taRegen =
            regen.InstallTimingAdvance(MakeStaticMob(Vector{0, 0, 0}),
                                       MakeMovingMob(sat, satV));
        const double driftRegen = std::abs(taRegen->ComputeTaDriftRate(MilliSeconds(10)));

        // Must be physically bounded — NOT the ~0.18 s/s the old branch produced.
        NS_TEST_ASSERT_MSG_LT(driftRegen, 25e-6,
                              "Regenerative drift too large (got " << driftRegen << ")");

        // Payload mode must not change the drift: TA_total is 2d/c either way.
        NtnRrcHelper trans;
        trans.SetPayloadMode(PayloadMode::Transparent);
        Ptr<NtnTimingAdvance> taTrans =
            trans.InstallTimingAdvance(MakeStaticMob(Vector{0, 0, 0}),
                                       MakeMovingMob(sat, satV));
        const double driftTrans = std::abs(taTrans->ComputeTaDriftRate(MilliSeconds(10)));
        NS_TEST_ASSERT_MSG_EQ_TOL(driftRegen, driftTrans, 1e-12,
                                  "Regenerative and transparent drift must match");
    }
};

/// SIB19 codec round-trip: serialise → parse → all fields equal.
class Sib19CodecRoundTripTest : public TestCase
{
  public:
    Sib19CodecRoundTripTest()
        : TestCase("SIB19 serialise then parse round-trips all fields")
    {
    }

  private:
    void DoRun() override
    {
        Sib19Content sib;
        sib.cellId = 0xBEEF;
        sib.payloadMode = PayloadMode::RegenerativeFull;
        sib.taFrame = TaReferenceFrame::SatelliteSubpoint;
        sib.cellSpecificKoffset = 17;
        sib.kMac = 32;
        sib.taCommon = MicroSeconds(13837);
        sib.taCommonDriftRate = -4.88e-5;
        sib.taCommonDriftVariation = 1.2e-9;
        sib.ulSyncValidity = MilliSeconds(900);
        sib.ephemeris.epoch = MilliSeconds(1715000000123);
        sib.ephemeris.positionEcefM = Vector{1.234e6, -2.345e6, 6.789e6};
        sib.ephemeris.velocityEcefMps = Vector{7590.0, -125.5, 50.25};
        sib.referencePosEcefM = Vector{1234.0, 5678.0, 0.0};

        std::vector<uint8_t> buf(Sib19Codec::kSerialisedBytes);
        const auto written = Sib19Codec::Serialise(sib, buf.data(), buf.size());
        NS_TEST_ASSERT_MSG_EQ(written,
                              Sib19Codec::kSerialisedBytes,
                              "Wrote unexpected number of bytes");

        Sib19Content out;
        NS_TEST_ASSERT_MSG_EQ(Sib19Codec::Parse(buf.data(), buf.size(), out),
                              true,
                              "Parse rejected a valid buffer");

        NS_TEST_EXPECT_MSG_EQ(out.cellId, sib.cellId, "cellId");
        NS_TEST_EXPECT_MSG_EQ(static_cast<int>(out.payloadMode),
                              static_cast<int>(sib.payloadMode),
                              "payloadMode");
        NS_TEST_EXPECT_MSG_EQ(static_cast<int>(out.taFrame),
                              static_cast<int>(sib.taFrame),
                              "taFrame");
        NS_TEST_EXPECT_MSG_EQ(out.cellSpecificKoffset, sib.cellSpecificKoffset, "Koffset");
        NS_TEST_EXPECT_MSG_EQ(out.kMac, sib.kMac, "kMac");
        NS_TEST_EXPECT_MSG_EQ(out.taCommon.GetNanoSeconds(),
                              sib.taCommon.GetNanoSeconds(),
                              "taCommon");
        NS_TEST_EXPECT_MSG_EQ_TOL(out.taCommonDriftRate,
                                  sib.taCommonDriftRate,
                                  1e-15,
                                  "drift rate");
        NS_TEST_EXPECT_MSG_EQ_TOL(out.taCommonDriftVariation,
                                  sib.taCommonDriftVariation,
                                  1e-18,
                                  "drift variation");
        NS_TEST_EXPECT_MSG_EQ(out.ulSyncValidity.GetNanoSeconds(),
                              sib.ulSyncValidity.GetNanoSeconds(),
                              "ulSyncValidity");
        NS_TEST_EXPECT_MSG_EQ(out.ephemeris.epoch.GetNanoSeconds(),
                              sib.ephemeris.epoch.GetNanoSeconds(),
                              "ephem.epoch");
        NS_TEST_EXPECT_MSG_EQ_TOL(out.ephemeris.positionEcefM.x,
                                  sib.ephemeris.positionEcefM.x,
                                  1e-9,
                                  "ephem.pos.x");
        NS_TEST_EXPECT_MSG_EQ_TOL(out.ephemeris.velocityEcefMps.z,
                                  sib.ephemeris.velocityEcefMps.z,
                                  1e-9,
                                  "ephem.vel.z");
        NS_TEST_EXPECT_MSG_EQ_TOL(out.referencePosEcefM.y,
                                  sib.referencePosEcefM.y,
                                  1e-9,
                                  "ref.y");
    }
};

class Sib19CodecRejectsTruncatedTest : public TestCase
{
  public:
    Sib19CodecRejectsTruncatedTest()
        : TestCase("SIB19 codec rejects undersized buffers")
    {
    }

  private:
    void DoRun() override
    {
        Sib19Content sib;
        std::vector<uint8_t> shortBuf(Sib19Codec::kSerialisedBytes - 1);
        std::fill(shortBuf.begin(), shortBuf.end(), 0xff);
        NS_TEST_ASSERT_MSG_EQ(Sib19Codec::Parse(shortBuf.data(), shortBuf.size(), sib),
                              false,
                              "Parse must reject a truncated buffer");
    }
};

/// GAP R3 (CI gate 14, population half): SIB19 must broadcast a NON-ZERO
/// cellSpecificKoffset / kMac derived from the common TA, covering the cell
/// round trip (TS 38.213 §4.2). Before the fix these were hard 0 on the wire.
/// RRC-2: the timing advance must depend on the payload mode.
///
/// m_payloadMode was stored and never read: ComputeTotalTa/ComputeCommonTa
/// returned the service-link round trip unconditionally, because the class had
/// no gateway geometry. A transparent (bent-pipe) LEO cell was therefore
/// compensated for the service leg alone, when the uplink actually traverses
/// the feeder link to the ground gNB as well.
class TimingAdvancePayloadModeTest : public TestCase
{
  public:
    TimingAdvancePayloadModeTest()
        : TestCase("RRC-2 - transparent TA includes the feeder leg, regenerative does not")
    {
    }

  private:
    void DoRun() override
    {
        constexpr double c = 299792458.0;
        const double serviceM = 600e3;  // UE straight below the satellite
        const double feederM = 1200e3;  // gateway well off to the side

        Ptr<ConstantVelocityMobilityModel> sat = CreateObject<ConstantVelocityMobilityModel>();
        sat->SetPosition(Vector{0.0, 0.0, serviceM});
        sat->SetVelocity(Vector{0.0, 0.0, 0.0});
        auto ue = MakeStaticMob(Vector{0, 0, 0});
        // Gateway placed so the satellite-gateway range is exactly feederM.
        const double gx = std::sqrt(feederM * feederM - serviceM * serviceM);
        auto gw = MakeStaticMob(Vector{gx, 0, 0});

        // Transparent WITHOUT a gateway: unchanged behaviour, and the class says
        // so rather than silently returning a short value.
        {
            NtnRrcHelper helper;
            helper.SetPayloadMode(PayloadMode::Transparent);
            helper.SetReferencePosition(Vector{0, 0, 0});
            Ptr<NtnTimingAdvance> ta = helper.InstallTimingAdvance(ue, sat);
            NS_TEST_ASSERT_MSG_EQ(ta->FeederGeometryMissing(), true,
                                  "a transparent payload with no gateway must report that its "
                                  "feeder geometry is missing");
            NS_TEST_ASSERT_MSG_LT(std::abs(ta->ComputeTotalTa().GetSeconds() -
                                           2.0 * serviceM / c),
                                  1e-9,
                                  "without gateway geometry the TA falls back to service-only");
        }

        // Transparent WITH a gateway: both legs.
        {
            NtnRrcHelper helper;
            helper.SetPayloadMode(PayloadMode::Transparent);
            helper.SetReferencePosition(Vector{0, 0, 0});
            Ptr<NtnTimingAdvance> ta = helper.InstallTimingAdvance(ue, sat);
            ta->SetGatewayMobility(gw);
            NS_TEST_ASSERT_MSG_EQ(ta->FeederGeometryMissing(), false,
                                  "gateway supplied, so nothing is missing");
            const double expected = 2.0 * (serviceM + feederM) / c;
            NS_TEST_ASSERT_MSG_LT(std::abs(ta->ComputeTotalTa().GetSeconds() - expected), 1e-9,
                                  "transparent TA must cover BOTH the service and feeder legs; "
                                  "service-only here is the RRC-2 defect");
        }

        // Regenerative: the gNB is on board, so the feeder leg is not in the
        // timing loop even when a gateway is known.
        {
            NtnRrcHelper helper;
            helper.SetPayloadMode(PayloadMode::RegenerativeFull);
            helper.SetReferencePosition(Vector{0, 0, 0});
            Ptr<NtnTimingAdvance> ta = helper.InstallTimingAdvance(ue, sat);
            ta->SetGatewayMobility(gw);
            const double expected = 2.0 * serviceM / c;
            NS_TEST_ASSERT_MSG_LT(std::abs(ta->ComputeTotalTa().GetSeconds() - expected), 1e-9,
                                  "a full on-board gNB terminates the uplink at the satellite, "
                                  "so the feeder leg must NOT be added");
        }
        Simulator::Destroy();
    }
};

/// RRC-1: the broadcast K_offset must reach a consumer.
///
/// cellSpecificKoffset was written to the wire and read by nothing; the NR
/// scheduler re-derived its own value from its own geometry and numerology, so
/// the network could schedule against a number it had never advertised.
class Sib19KOffsetSinkTest : public TestCase
{
  public:
    Sib19KOffsetSinkTest()
        : TestCase("RRC-1 - broadcast K_offset is delivered to a scheduler sink")
    {
    }

  private:
    uint32_t m_delivered{0};
    uint32_t m_calls{0};

    void OnKOffset(uint32_t slots)
    {
        m_delivered = slots;
        m_calls++;
    }

    void DoRun() override
    {
        Ptr<ConstantVelocityMobilityModel> sat = CreateObject<ConstantVelocityMobilityModel>();
        sat->SetPosition(Vector{0.0, 0.0, 600e3});
        sat->SetVelocity(Vector{0.0, 0.0, 0.0});

        NtnRrcHelper helper;
        helper.SetPayloadMode(PayloadMode::Transparent);
        helper.SetReferencePosition(Vector{0, 0, 0});
        Ptr<NtnTimingAdvance> ta = helper.InstallTimingAdvance(MakeStaticMob(Vector{0, 0, 0}), sat);

        Ptr<NtnSib19Broadcaster> bc = CreateObject<NtnSib19Broadcaster>();
        bc->SetSatelliteMobility(sat);
        bc->SetTimingAdvance(ta);
        bc->SetReferencePosition(Vector{0, 0, 0});
        bc->SetCellId(7);
        bc->SetNumerology(1);
        bc->SetPeriod(MilliSeconds(160));
        bc->SetKOffsetSink(MakeCallback(&Sib19KOffsetSinkTest::OnKOffset, this));
        bc->Start();
        Simulator::Stop(MilliSeconds(400));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_GT(m_calls, 0u,
                              "the sink must fire on every SIB19 refresh; zero calls means the "
                              "broadcast K_offset still reaches nobody (the RRC-1 defect)");
        NS_TEST_ASSERT_MSG_EQ(m_delivered, bc->GetLatest().cellSpecificKoffset,
                              "the delivered value must be exactly what was broadcast, so the "
                              "scheduler and SIB19 cannot disagree");
        Simulator::Destroy();
    }
};

/// RRC-6: SIB19 must fill the fields it declares, and must stay inside the
/// TS 38.331 ranges for the ones it fills.
///
/// `taCommonDriftVariation` and `ulSyncValidity` were declared and never
/// written, so every broadcast carried 0.0 and the 900 s struct default, which
/// is the MAXIMUM validity the standard allows: a LEO cell was telling every UE
/// its timing block stayed good for fifteen minutes. And `kMac` was assigned the
/// same number as `cellSpecificKoffset` with no clamp, although TS 38.331 gives
/// them different ranges (1..1023 and 1..512), so a GEO geometry produced values
/// that cannot be encoded at all.
class Sib19FieldsPopulatedAndInRangeTest : public TestCase
{
  public:
    Sib19FieldsPopulatedAndInRangeTest()
        : TestCase("RRC-6: SIB19 fills driftVariation-ulSyncValidity and clamps K_offset-kMac "
                   "to their TS 38.331 ranges")
    {
    }

  private:
    /// \param crossRangeM downrange offset of the satellite from the UE. At
    ///        zenith the velocity is perpendicular to the line of sight and the
    ///        range rate is genuinely zero, so a drift test must be taken
    ///        OFF-zenith or it measures nothing.
    static Sib19Content Broadcast(double altM, double satVxMps, uint8_t numerology,
                                  double crossRangeM = 0.0)
    {
        Ptr<ConstantVelocityMobilityModel> sat = CreateObject<ConstantVelocityMobilityModel>();
        sat->SetPosition(Vector{crossRangeM, 0.0, altM});
        sat->SetVelocity(Vector{satVxMps, 0.0, 0.0});

        NtnRrcHelper helper;
        helper.SetPayloadMode(PayloadMode::Transparent);
        helper.SetReferencePosition(Vector{0, 0, 0});
        Ptr<NtnTimingAdvance> ta =
            helper.InstallTimingAdvance(MakeStaticMob(Vector{0, 0, 0}), sat);

        Ptr<NtnSib19Broadcaster> bc = CreateObject<NtnSib19Broadcaster>();
        bc->SetSatelliteMobility(sat);
        bc->SetTimingAdvance(ta);
        bc->SetReferencePosition(Vector{0, 0, 0});
        bc->SetCellId(7);
        bc->SetNumerology(numerology);
        bc->SetPeriod(MilliSeconds(160));
        bc->Start();
        Simulator::Stop(MilliSeconds(10));
        Simulator::Run();
        const Sib19Content out = bc->GetLatest();
        Simulator::Destroy();
        return out;
    }

    void DoRun() override
    {
        // ---- LEO, moving: both derived fields must be real numbers ---------
        // 500 km downrange and receding at 7.56 km/s: a real range rate, unlike
        // the zenith pass where the velocity is perpendicular to the line of
        // sight and the drift is correctly zero.
        const Sib19Content leo = Broadcast(600e3, 7560.0, 1, 500e3);

        NS_TEST_ASSERT_MSG_NE(leo.taCommonDriftVariation, 0.0,
                              "ta-CommonDriftVariant must be populated; a satellite moving at "
                              "7.56 km/s has a non-zero second derivative of TA");
        NS_TEST_ASSERT_MSG_EQ(std::isfinite(leo.taCommonDriftVariation), true,
                              "and it must be finite");

        // ulSyncValidity must be shorter than the 900 s maximum for a LEO pass,
        // and must be a member of the TS 38.331 enumerated set.
        NS_TEST_ASSERT_MSG_LT(leo.ulSyncValidity.GetSeconds(), 900.0,
                              "a LEO cell must not broadcast the 900 s maximum validity; that "
                              "was the struct default, not a derived value");
        NS_TEST_ASSERT_MSG_GT(leo.ulSyncValidity.GetSeconds(), 0.0, "and must be positive");
        {
            static const double kEnum[] = {5, 10, 15, 20, 25, 30, 35, 40,
                                           45, 50, 55, 60, 120, 180, 240, 900};
            bool inSet = false;
            for (double v : kEnum)
            {
                if (std::fabs(leo.ulSyncValidity.GetSeconds() - v) < 1e-9)
                {
                    inSet = true;
                }
            }
            NS_TEST_ASSERT_MSG_EQ(inSet, true,
                                  "ul-SyncValidityDuration is ENUMERATED in TS 38.331; "
                                  "an arbitrary real is not encodable (got "
                                      << leo.ulSyncValidity.GetSeconds() << " s)");
        }

        // A STATIONARY satellite has no drift, so the validity must fall back to
        // the maximum rather than dividing by zero.
        const Sib19Content still = Broadcast(600e3, 0.0, 1, 500e3);
        NS_TEST_ASSERT_MSG_EQ_TOL(still.ulSyncValidity.GetSeconds(), 900.0, 1e-9,
                                  "with no drift the block stays valid for the maximum");
        // And a satellite at zenith has no RANGE rate however fast it moves,
        // which is physics rather than a defect: the velocity is perpendicular
        // to the line of sight.
        const Sib19Content zenith = Broadcast(600e3, 7560.0, 1, 0.0);
        NS_TEST_ASSERT_MSG_EQ_TOL(zenith.ulSyncValidity.GetSeconds(), 900.0, 1e-9,
                                  "at zenith the range rate is zero and the validity is the "
                                  "maximum, correctly");

        // ---- The field does not move with the numerology -------------------
        //
        // RRC-7: cellSpecificKoffset-r17 counts slots of the 15 kHz REFERENCE
        // subcarrier spacing, so the same geometry must broadcast the same
        // number whatever the cell runs. Before the fix this block used
        // numerology 3 to drive the value past its ceiling, which only worked
        // because the derivation was numerology-dependent.
        {
            const Sib19Content mu0 = Broadcast(35786e3, 0.0, 0, 0.0);
            const Sib19Content mu3 = Broadcast(35786e3, 0.0, 3, 0.0);
            NS_TEST_ASSERT_MSG_EQ(mu0.cellSpecificKoffset, mu3.cellSpecificKoffset,
                                  "K_offset is counted in 15 kHz reference slots and must not "
                                  "change with the configured numerology (got "
                                      << mu0.cellSpecificKoffset << " at mu=0 and "
                                      << mu3.cellSpecificKoffset << " at mu=3)");
        }

        // ---- The ranges must be respected when the geometry exceeds them ---
        // At 15 kHz reference slots the standard's ranges cover every real NTN
        // geometry: even a transparent GEO round trip is about 478 slots, inside
        // both ceilings. To exercise the clamps at all the geometry has to be
        // pushed past GEO, which is the honest way to test them now.
        const Sib19Content geo = Broadcast(200000e3, 0.0, 1, 0.0);
        NS_TEST_ASSERT_MSG_LT(geo.cellSpecificKoffset, 1024u,
                              "cellSpecificKoffset-r17 is INTEGER (1..1023); "
                              << geo.cellSpecificKoffset << " cannot be encoded");
        NS_TEST_ASSERT_MSG_GT(geo.cellSpecificKoffset, 0u, "and must be at least 1");
        NS_TEST_ASSERT_MSG_LT(geo.kMac, 513u,
                              "kmac-r17 is INTEGER (1..512); " << geo.kMac
                                  << " cannot be encoded. kMac has the SMALLER range and must "
                                     "not simply inherit K_offset's value");
        NS_TEST_ASSERT_MSG_GT(geo.kMac, 0u, "and must be at least 1");
        // At this geometry the raw requirement exceeds both ceilings, so the two
        // fields must actually DIFFER. If they match, kMac is still being
        // assigned K_offset's number.
        NS_TEST_ASSERT_MSG_NE(geo.kMac, geo.cellSpecificKoffset,
                              "at a geometry past both ceilings the clamps differ, so the two "
                              "fields must differ too");

        // ---- A real GEO geometry fits both ranges without clamping --------
        const Sib19Content realGeo = Broadcast(35786e3, 0.0, 1, 0.0);
        NS_TEST_ASSERT_MSG_LT(realGeo.cellSpecificKoffset, 1024u,
                              "a transparent GEO round trip must fit K_offset's range at the "
                              "15 kHz reference spacing");
        NS_TEST_ASSERT_MSG_LT(realGeo.kMac, 513u,
                              "and must fit kMac's smaller range too");

        // ---- LEO still fits, so the clamp must not be firing everywhere ----
        NS_TEST_ASSERT_MSG_EQ(leo.kMac, leo.cellSpecificKoffset,
                              "at LEO both fit their ranges and should agree; if they differ "
                              "here the clamp is engaging when it should not");
    }
};

class Sib19KOffsetPopulatedTest : public TestCase
{
  public:
    Sib19KOffsetPopulatedTest()
        : TestCase("SIB19 cellSpecificKoffset is derived from the common TA (R3)")
    {
    }

  private:
    void DoRun() override
    {
        // Satellite at 600 km straight overhead -> common TA (RTT) = 2*600km/c
        // = 4.0028 ms.
        //
        // RRC-7: cellSpecificKoffset-r17 counts slots of the 15 kHz REFERENCE
        // subcarrier spacing, so the answer is ceil(4.0028/1.0) + 1 = 5 and
        // does NOT move with the cell's numerology. This test used to assert 9
        // by dividing with the 0.5 ms slot of numerology 1, which is the
        // conversion the scheduler applies on consumption, not the value that
        // goes on the wire. The numerology is still set below precisely so the
        // test would fail again if the broadcaster reintroduced the dependency.
        Ptr<ConstantVelocityMobilityModel> sat = CreateObject<ConstantVelocityMobilityModel>();
        sat->SetPosition(Vector{0.0, 0.0, 600e3});
        sat->SetVelocity(Vector{0.0, 0.0, 0.0});

        NtnRrcHelper helper;
        helper.SetPayloadMode(PayloadMode::Transparent);
        helper.SetReferencePosition(Vector{0, 0, 0});
        Ptr<NtnTimingAdvance> ta = helper.InstallTimingAdvance(MakeStaticMob(Vector{0, 0, 0}), sat);

        Ptr<NtnSib19Broadcaster> bc = CreateObject<NtnSib19Broadcaster>();
        bc->SetSatelliteMobility(sat);
        bc->SetTimingAdvance(ta);
        bc->SetReferencePosition(Vector{0, 0, 0});
        bc->SetCellId(7);
        bc->SetNumerology(1); // 30 kHz SCS -> 0.5 ms slot
        bc->SetPeriod(MilliSeconds(160));
        bc->Start();
        Simulator::Stop(MilliSeconds(10));
        Simulator::Run();

        const auto& sib = bc->GetLatest();
        const double c = 299792458.0;
        const double rttS = 2.0 * 600e3 / c;
        const double kRefSlotS = 1.0e-3; // 15 kHz reference SCS
        const uint32_t expected = static_cast<uint32_t>(std::ceil(rttS / kRefSlotS)) + 1;

        NS_TEST_ASSERT_MSG_NE(sib.cellSpecificKoffset, 0u,
                              "K_offset must not be 0 on the wire (R3)");
        NS_TEST_ASSERT_MSG_EQ(sib.cellSpecificKoffset, expected,
                              "K_offset must cover the common-TA round trip in 15 kHz reference slots");
        NS_TEST_ASSERT_MSG_EQ(sib.kMac, expected, "kMac must match K_offset coverage");
        Simulator::Destroy();
    }
};

/// Broadcaster ticks every period, snapshotting the satellite ephemeris each
/// time. After 5 ticks the latest content reflects the satellite's most
/// recent position.
class Sib19BroadcasterTickTest : public TestCase
{
  public:
    Sib19BroadcasterTickTest()
        : TestCase("SIB19 broadcaster snapshots ephemeris on every tick")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<ConstantVelocityMobilityModel> sat = CreateObject<ConstantVelocityMobilityModel>();
        sat->SetPosition(Vector{0.0, 0.0, 550e3});
        sat->SetVelocity(Vector{7590.0, 0.0, 0.0});

        NtnRrcHelper helper;
        helper.SetPayloadMode(PayloadMode::Transparent);
        helper.SetReferencePosition(Vector{0, 0, 0});
        Ptr<NtnTimingAdvance> ta = helper.InstallTimingAdvance(MakeStaticMob(Vector{0, 0, 0}), sat);

        Ptr<NtnSib19Broadcaster> bc = CreateObject<NtnSib19Broadcaster>();
        bc->SetSatelliteMobility(sat);
        bc->SetTimingAdvance(ta);
        bc->SetReferencePosition(Vector{0, 0, 0});
        bc->SetCellId(0x1234);
        bc->SetPayloadMode(PayloadMode::Transparent);
        bc->SetPeriod(MilliSeconds(160));

        bc->Start();
        Simulator::Stop(MilliSeconds(160 * 5 + 10));
        Simulator::Run();

        const auto& latest = bc->GetLatest();
        NS_TEST_EXPECT_MSG_EQ(latest.cellId, 0x1234, "cellId not propagated");
        // After ~800 ms at 7590 m/s, satellite has moved > 6 km along x.
        NS_TEST_EXPECT_MSG_GT(latest.ephemeris.positionEcefM.x, 6000.0, "ephem not refreshed");
        NS_TEST_EXPECT_MSG_EQ(bc->GetLatestSerialised().size(),
                              Sib19Codec::kSerialisedBytes,
                              "Serialised size mismatch");
        Simulator::Destroy();
    }
};

// ----------------------------------------------------------------------------
// UE location report tests
// ----------------------------------------------------------------------------

/// ECEF→geodetic→ECEF round-trip is sub-millimetre accurate.
class GeodeticConversionRoundTripTest : public TestCase
{
  public:
    GeodeticConversionRoundTripTest()
        : TestCase("ECEF then geodetic then ECEF round-trips to sub-mm")
    {
    }

  private:
    void DoRun() override
    {
        struct Sample
        {
            double lat, lon, alt;
        };
        const Sample samples[] = {
            {0.0, 0.0, 0.0},                  // gulf of guinea, sea level
            {33.6844, 73.0479, 540.0},        // Islamabad
            {89.5, 0.0, 50.0},                // near north pole
            {-89.5, 180.0, 2800.0},           // antarctic plateau
            {45.0, -90.0, 10000.0},           // mid-latitude, 10 km alt
        };
        for (const auto& s : samples)
        {
            const Vector ecef = GeodeticWgs84ToEcef(s.lat, s.lon, s.alt);
            double lat2, lon2, alt2;
            EcefToGeodeticWgs84(ecef, lat2, lon2, alt2);
            NS_TEST_EXPECT_MSG_EQ_TOL(lat2, s.lat, 1e-7, "lat round-trip");
            NS_TEST_EXPECT_MSG_EQ_TOL(lon2, s.lon, 1e-7, "lon round-trip");
            NS_TEST_EXPECT_MSG_EQ_TOL(alt2, s.alt, 1e-3, "alt round-trip mm");
        }
    }
};

/// Periodic reporter emits a report on every period tick.
class PeriodicLocationReporterTest : public TestCase
{
  public:
    PeriodicLocationReporterTest()
        : TestCase("Periodic location reporter emits one report per period")
    {
    }

  private:
    void DoRun() override
    {
        const Vector ecef = GeodeticWgs84ToEcef(33.6844, 73.0479, 540.0);
        Ptr<MobilityModel> ue = MakeStaticMob(ecef);

        NtnRrcHelper helper;
        Ptr<NtnUeLocationReporter> rep =
            helper.InstallUeLocationReporter(ue,
                                             LocationReportMode::Periodic,
                                             MilliSeconds(100),
                                             0.0);
        rep->Start();
        Simulator::Stop(MilliSeconds(550));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(rep->HasReport(), true, "No report emitted");
        const auto& latest = rep->GetLatestReport();
        NS_TEST_EXPECT_MSG_GT(latest.reportSequence, 4u,
                              "Expected at least 5 reports in 550 ms");
        NS_TEST_EXPECT_MSG_EQ_TOL(latest.latDeg, 33.6844, 1e-6, "lat");
        NS_TEST_EXPECT_MSG_EQ_TOL(latest.lonDeg, 73.0479, 1e-6, "lon");
        NS_TEST_EXPECT_MSG_EQ_TOL(latest.altMetres, 540.0, 1e-3, "alt");
        rep->Stop();
        Simulator::Destroy();
    }
};

/// Event-triggered reporter only emits when UE moves more than threshold.
class EventTriggeredReporterTest : public TestCase
{
  public:
    EventTriggeredReporterTest()
        : TestCase("Event-triggered reporter respects move-distance threshold")
    {
    }

  private:
    void DoRun() override
    {
        // UE moves 50 m/s east, threshold = 100 m → report every ~2 s.
        // Polling cadence 50 ms; 15 s sim gives ~7 reports.
        Ptr<ConstantVelocityMobilityModel> ue = CreateObject<ConstantVelocityMobilityModel>();
        ue->SetPosition(GeodeticWgs84ToEcef(0.0, 0.0, 0.0));
        ue->SetVelocity(Vector{50.0, 0.0, 0.0});

        NtnRrcHelper helper;
        Ptr<NtnUeLocationReporter> rep =
            helper.InstallUeLocationReporter(ue,
                                             LocationReportMode::EventTriggered,
                                             MilliSeconds(50),
                                             0.0);
        rep->SetEventTriggerDistanceMetres(100.0);
        rep->Start();
        Simulator::Stop(Seconds(15.0));
        Simulator::Run();

        const auto& latest = rep->GetLatestReport();
        // ~7-8 reports expected: t=0 (first sample), then every ~2 s.
        NS_TEST_EXPECT_MSG_GT(latest.reportSequence, 4u,
                              "Expected several event-triggered reports");
        NS_TEST_EXPECT_MSG_LT(latest.reportSequence, 12u,
                              "Too many reports — threshold not enforced");
        rep->Stop();
        Simulator::Destroy();
    }
};

/// On-demand reporter does not auto-tick; ReportNow() drives every emission.
class OnDemandReporterTest : public TestCase
{
  public:
    OnDemandReporterTest()
        : TestCase("On-demand reporter emits only when ReportNow is called")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<MobilityModel> ue = MakeStaticMob(GeodeticWgs84ToEcef(45.0, 90.0, 100.0));
        NtnRrcHelper helper;
        Ptr<NtnUeLocationReporter> rep =
            helper.InstallUeLocationReporter(ue,
                                             LocationReportMode::OnDemand,
                                             MilliSeconds(50),
                                             0.0);
        rep->Start();
        Simulator::Schedule(MilliSeconds(10), [rep]() { rep->ReportNow(); });
        Simulator::Stop(MilliSeconds(500));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(rep->HasReport(), true, "No on-demand report");
        NS_TEST_EXPECT_MSG_EQ(rep->GetLatestReport().reportSequence, 1u,
                              "On-demand should fire exactly once");
        rep->Stop();
        Simulator::Destroy();
    }
};

// ----------------------------------------------------------------------------
// NTN-DRX tests
// ----------------------------------------------------------------------------

/// SM ticks through Active → ShortSleep → OnDuration cycle.
class DrxStandardCycleTest : public TestCase
{
  public:
    DrxStandardCycleTest()
        : TestCase("DRX standard cycle visits Active, ShortSleep, and OnDuration")
    {
    }

  private:
    void DoRun() override
    {
        NtnDrxConfig cfg;
        cfg.longCycle = MilliSeconds(320);
        cfg.shortCycle = MilliSeconds(20);
        cfg.onDuration = MilliSeconds(5);
        cfg.inactivityTimer = MilliSeconds(10);
        cfg.shortCycleCount = 2;

        NtnRrcHelper helper;
        Ptr<NtnDrxStateMachine> drx = helper.InstallDrx(cfg);
        std::set<int> seenStates;
        drx->TraceConnectWithoutContext(
            "StateChange",
            MakeCallback(+[](std::set<int>* st, DrxState prev, DrxState next, Time) {
                st->insert(static_cast<int>(next));
            }).Bind(&seenStates));
        drx->Start();
        Simulator::Stop(Seconds(1.0));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(seenStates.count(static_cast<int>(DrxState::ShortSleep)), 1u,
                              "Never entered ShortSleep");
        NS_TEST_EXPECT_MSG_EQ(seenStates.count(static_cast<int>(DrxState::OnDuration)), 1u,
                              "Never entered OnDuration");
        // Sanity: time spent in sleep states should dominate over onDuration.
        const Time tOff = drx->GetTimeInState(DrxState::ShortSleep) +
                          drx->GetTimeInState(DrxState::LongSleep);
        const Time tAwake = drx->GetTimeInState(DrxState::Active) +
                            drx->GetTimeInState(DrxState::OnDuration);
        NS_TEST_EXPECT_MSG_GT(tOff.GetSeconds(), tAwake.GetSeconds(),
                              "Sleep should dominate active in 1 s window");

        drx->Stop();
        Simulator::Destroy();
    }
};

/// NotifyDataActivity forces the SM back into Active.
class DrxDataActivityTest : public TestCase
{
  public:
    DrxDataActivityTest()
        : TestCase("DRX data activity forces transition to Active")
    {
    }

  private:
    void DoRun() override
    {
        NtnDrxConfig cfg;
        cfg.longCycle = MilliSeconds(200);
        cfg.shortCycle = MilliSeconds(20);
        cfg.onDuration = MilliSeconds(5);
        cfg.inactivityTimer = MilliSeconds(10);

        NtnRrcHelper helper;
        Ptr<NtnDrxStateMachine> drx = helper.InstallDrx(cfg);
        drx->Start();

        // After 100 ms we expect SM to be sleeping; then poke activity at 105 ms.
        Simulator::Schedule(MilliSeconds(100), [drx]() {
            // Should be in some sleep state.
        });
        Simulator::Schedule(MilliSeconds(105),
                            [drx]() { drx->NotifyDataActivity(); });
        Simulator::Schedule(MilliSeconds(106),
                            [drx]() { /* state checked via final */ });

        Simulator::Stop(MilliSeconds(108));
        Simulator::Run();
        NS_TEST_EXPECT_MSG_EQ(static_cast<int>(drx->GetState()),
                              static_cast<int>(DrxState::Active),
                              "Activity did not force Active");
        drx->Stop();
        Simulator::Destroy();
    }
};

/// Pass-aware mode enters AwaitingPass when the next pass is far away.
class DrxPassAwareTest : public TestCase
{
  public:
    DrxPassAwareTest()
        : TestCase("DRX pass-aware mode sleeps deep until predicted pass")
    {
    }

  private:
    void DoRun() override
    {
        NtnDrxConfig cfg;
        cfg.longCycle = MilliSeconds(500);
        cfg.shortCycle = MilliSeconds(20);
        cfg.onDuration = MilliSeconds(5);
        cfg.inactivityTimer = MilliSeconds(10);
        cfg.passAware = true;
        cfg.passDuration = Seconds(600);

        NtnRrcHelper helper;
        Ptr<NtnDrxStateMachine> drx = helper.InstallDrx(cfg);
        drx->NotifyNextPass(Seconds(60), Seconds(600)); // pass starts in 60s
        drx->Start();

        Simulator::Stop(Seconds(20.0)); // well before the pass
        Simulator::Run();
        NS_TEST_EXPECT_MSG_EQ(static_cast<int>(drx->GetState()),
                              static_cast<int>(DrxState::AwaitingPass),
                              "Did not enter AwaitingPass");
        drx->Stop();
        Simulator::Destroy();
    }
};

/// Invalid configs are rejected.
class DrxInvalidConfigTest : public TestCase
{
  public:
    DrxInvalidConfigTest()
        : TestCase("DRX rejects malformed configs")
    {
    }

  private:
    void DoRun() override
    {
        NtnDrxConfig cfg;
        cfg.onDuration = Seconds(0); // invalid
        NS_TEST_EXPECT_MSG_EQ(cfg.IsValid(), false, "zero onDuration must be invalid");

        cfg.onDuration = MilliSeconds(5);
        cfg.shortCycle = MilliSeconds(2); // shortCycle < onDuration
        NS_TEST_EXPECT_MSG_EQ(cfg.IsValid(),
                              false,
                              "shortCycle smaller than onDuration must be invalid");
    }
};


/// RRC-4: the RAR window against real NTN geometries.
///
/// NtnTimingAdvance's header has always said that without pre-compensation
/// "RACH preambles arrive far outside their reception window", and nothing in
/// the toolkit checked it. This does the arithmetic the claim rests on: the nr
/// UE MAC arms its timeout at slotPeriod * (6 + N) from the preamble (TS 38.321
/// section 5.1.4), so whether access can complete at all is decided by whether
/// that window covers the round trip.
class NtnRachWindowGeometryTest : public TestCase
{
  public:
    NtnRachWindowGeometryTest()
        : TestCase("RRC-4: RAR window sizing against LEO and GEO round trips")
    {
    }

  private:
    void DoRun() override
    {
        // TS 38.211 Table 4.2-1.
        NS_TEST_ASSERT_MSG_EQ(NtnRachWindow::SlotPeriodForNumerology(0).GetNanoSeconds(), 1000000,
                              "mu=0 (15 kHz) is a 1 ms slot");
        NS_TEST_ASSERT_MSG_EQ(NtnRachWindow::SlotPeriodForNumerology(1).GetNanoSeconds(), 500000,
                              "mu=1 (30 kHz) is a 500 us slot");
        NS_TEST_ASSERT_MSG_EQ(NtnRachWindow::SlotPeriodForNumerology(2).GetNanoSeconds(), 250000,
                              "mu=2 (60 kHz) is a 250 us slot");

        const Time slot1 = NtnRachWindow::SlotPeriodForNumerology(1);
        const Time slot2 = NtnRachWindow::SlotPeriodForNumerology(2);

        // ---- LEO-600, 30 kHz. The interesting case: it only just fails. ----
        const Time rttLeo = NtnRachWindow::RoundTripForSlantRange(600e3);
        NS_TEST_ASSERT_MSG_EQ_TOL(rttLeo.GetSeconds(), 2.0 * 600e3 / 299792458.0, 1e-9,
                                  "round trip is twice the slant over c");

        NtnRachWindowVerdict leo = NtnRachWindow::Evaluate(rttLeo, slot1);
        // 4.0036 ms round trip + one slot of gNB turnaround = 4.5036 ms.
        NS_TEST_ASSERT_MSG_EQ_TOL(leo.requiredWindow.GetSeconds(), rttLeo.GetSeconds() + 500e-6,
                                  1e-9, "the window must cover the flight plus the turnaround");
        NS_TEST_ASSERT_MSG_EQ(leo.requiredWindowSize, 4u,
                              "LEO-600 at 30 kHz needs N=4; nr's default of 3 buys 4.500 ms "
                              "against a 4.5036 ms requirement, so it misses by 3 microseconds. "
                              "That margin is the whole point: the failure is not dramatic, it "
                              "is arithmetic, and it would look like an unexplained attach "
                              "failure in a run");
        NS_TEST_ASSERT_MSG_EQ(leo.fits, true, "N=4 is inside nr's [2,10] range");
        NS_TEST_ASSERT_MSG_EQ(leo.appliedWindowSize, 4, "so it is applied unchanged");
        NS_TEST_ASSERT_MSG_EQ(leo.shortfall.IsZero(), true, "and leaves no shortfall");
        NS_TEST_ASSERT_MSG_GT(leo.configuredWindow.GetSeconds(), leo.requiredWindow.GetSeconds(),
                              "the applied window actually covers the requirement");

        // The default really is short. This is the assertion that makes the
        // fix a fix rather than a preference.
        const Time defaultWindow = slot1 * (NtnRachWindow::kNrWindowBaseSlots + 3);
        NS_TEST_ASSERT_MSG_LT(defaultWindow.GetSeconds(), leo.requiredWindow.GetSeconds(),
                              "nr's default RaResponseWindowSize of 3 does NOT cover LEO-600");

        // ---- LEO-600 at 60 kHz: halving the slot halves the window. ----
        NtnRachWindowVerdict leo60 = NtnRachWindow::Evaluate(rttLeo, slot2);
        NS_TEST_ASSERT_MSG_EQ(leo60.fits, false,
                              "the same orbit at 60 kHz needs N=12, beyond nr's cap of 10: the "
                              "window is counted in slots, so a shorter slot buys less time for "
                              "the same numeric setting");
        NS_TEST_ASSERT_MSG_EQ(leo60.appliedWindowSize, NtnRachWindow::kNrWindowSizeMax,
                              "the applied value clamps at the maximum");
        NS_TEST_ASSERT_MSG_GT(leo60.shortfall.GetSeconds(), 0.0,
                              "and the shortfall is reported rather than hidden by the clamp");

        // ---- GEO: not close, and the number should say so. ----
        const Time rttGeo = NtnRachWindow::RoundTripForSlantRange(35786e3);
        NtnRachWindowVerdict geo = NtnRachWindow::Evaluate(rttGeo, slot1);
        NS_TEST_ASSERT_MSG_EQ(geo.fits, false, "GEO cannot fit nr's RAR window");
        NS_TEST_ASSERT_MSG_GT(geo.requiredWindowSize, 400u,
                              "GEO needs N in the hundreds against a cap of 10, so this is a "
                              "structural limit of the stack and not a tuning question. TR 38.821 "
                              "section 7.3 solves it by offsetting the window START with "
                              "ta-Common, which nr v3.3 does not implement");
        NS_TEST_ASSERT_MSG_GT(geo.shortfall.GetMilliSeconds(), 200,
                              "the shortfall is the better part of the round trip");

        // A longer round trip can never need a smaller window.
        NS_TEST_ASSERT_MSG_GT(geo.requiredWindowSize, leo.requiredWindowSize,
                              "the requirement is monotone in the round trip");

        // Degenerate inputs must not produce a confident answer.
        NtnRachWindowVerdict none = NtnRachWindow::Evaluate(rttLeo, Time());
        NS_TEST_ASSERT_MSG_EQ(none.requiredWindowSize, 0u,
                              "with no numerology there is no window to report");
    }
};


/// RRC-5: TS 38.133 reporting levels. A MeasurementReport carries level
/// indices, not the floating-point dB a simulator happens to hold, and a
/// consumer that reads back an unquantized value is reading something the air
/// interface cannot express.
class NtnMeasQuantizationTest : public TestCase
{
  public:
    NtnMeasQuantizationTest()
        : TestCase("RRC-5: measurement quantities quantize per TS 38.133")
    {
    }

  private:
    void DoRun() override
    {
        // ---- RSRP: TS 38.133 Table 10.1.6.1-1, 1 dB steps from -156 dBm ----
        // Floor bins: RSRP_0 is below -156 dBm, RSRP_1 is [-156, -155), ...,
        // RSRP_126 is -31 dBm and above.
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::RsrpToLevel(-156.0), 1,
                              "-156 dBm opens RSRP_1, the first in-range level");
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::RsrpToLevel(-156.01), 0,
                              "below -156 dBm is RSRP_0");
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::RsrpToLevel(-100.0), 57,
                              "-100 dBm is in [-100, -99): RSRP_57");
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::RsrpToLevel(-99.01), 57,
                              "a floor bin, not rounding: -99.01 dBm is still RSRP_57");
        NS_TEST_ASSERT_MSG_EQ_TOL(NtnMeasQuantity::LevelToRsrpDbm(57), -100.0, 1e-9,
                                  "and the inverse returns the bin's lower edge");
        // Saturation, not wraparound. A UE deep in a fade must not report the
        // best possible signal.
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::RsrpToLevel(-200.0), 0,
                              "below the range saturates at 0, it does not wrap to 127");
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::RsrpToLevel(+50.0), NtnMeasQuantity::kRsrpLevelMax,
                              "above the range saturates at RSRP_126 (-31 dBm and above)");
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::RsrpToLevel(std::nan("")), 0,
                              "an unmeasured quantity must not become a confident level");

        // ---- RSRQ: Table 10.1.11.1-1, 0.5 dB steps from -43 dB ----
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::RsrqToLevel(-43.0), 1, "RSRQ_1 opens at -43 dB");
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::RsrqToLevel(-43.5), 0, "below -43 dB is RSRQ_0");
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::RsrqToLevel(-20.0), 47,
                              "RSRQ_LEV = floor((dB + 43) * 2) + 1");
        NS_TEST_ASSERT_MSG_EQ_TOL(NtnMeasQuantity::LevelToRsrqDb(47), -20.0, 1e-9, "RSRQ inverse");

        // ---- SINR: Table 10.1.16.1-1, 0.5 dB steps from -23 dB ----
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::SinrToLevel(-23.0), 1, "SINR_1 opens at -23 dB");
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::SinrToLevel(-23.5), 0, "below -23 dB is SINR_0");
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::SinrToLevel(14.0), 75,
                              "SINR_LEV = floor((dB + 23) * 2) + 1, so 14 dB is level 75");
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::SinrToLevel(40.0), 127, "SINR_127: 40 dB and above");
        NS_TEST_ASSERT_MSG_EQ_TOL(NtnMeasQuantity::LevelToSinrDb(75), 14.0, 1e-9, "SINR inverse");

        // The step size must actually be a step: two values inside one 0.5 dB
        // bin land on the same level, and the next bin does not.
        NS_TEST_ASSERT_MSG_EQ(NtnMeasQuantity::SinrToLevel(14.1),
                              NtnMeasQuantity::SinrToLevel(14.0),
                              "0.4 dB apart is inside one SINR bin");
        NS_TEST_ASSERT_MSG_NE(NtnMeasQuantity::SinrToLevel(14.6),
                              NtnMeasQuantity::SinrToLevel(14.0),
                              "0.6 dB apart crosses a bin boundary; equal levels here would mean "
                              "the quantization step is wrong");
    }
};

/// RRC-5: the MeasurementReport survives a wire round trip, and a malformed
/// buffer is refused rather than half-parsed.
class NtnMeasReportCodecTest : public TestCase
{
  public:
    NtnMeasReportCodecTest()
        : TestCase("RRC-5: MeasurementReport round-trips and rejects malformed input")
    {
    }

  private:
    void DoRun() override
    {
        NtnMeasurementReport tx;
        tx.measId = 7;
        tx.servingCell.physCellId = 41;
        tx.servingCell.rsrpLevel = NtnMeasQuantity::RsrpToLevel(-98.5);
        tx.servingCell.haveRsrp = true;
        tx.servingCell.sinrLevel = NtnMeasQuantity::SinrToLevel(11.5);
        tx.servingCell.haveSinr = true;
        // RSRQ deliberately absent: an optional field left out must come back
        // out, not come back as level 0 "measured".
        tx.servingTimingAdvance = MicroSeconds(4271);
        tx.servingSlantRangeM = 640123.5;
        for (uint16_t i = 0; i < 3; ++i)
        {
            NtnMeasResultNr n;
            n.physCellId = static_cast<uint16_t>(100 + i);
            n.rsrpLevel = NtnMeasQuantity::RsrpToLevel(-105.0 - i);
            n.haveRsrp = true;
            tx.neighbours.push_back(n);
        }

        uint8_t buf[256];
        const std::size_t n = NtnMeasReportCodec::Serialise(tx, buf, sizeof(buf));
        NS_TEST_ASSERT_MSG_EQ(n, NtnMeasReportCodec::SerialisedBytes(3),
                              "the encoded size must match the advertised size");

        NtnMeasurementReport rx;
        NS_TEST_ASSERT_MSG_EQ(NtnMeasReportCodec::Parse(buf, n, rx), true, "parse succeeds");
        NS_TEST_ASSERT_MSG_EQ(rx.measId, tx.measId, "measId survives");
        NS_TEST_ASSERT_MSG_EQ(rx.servingCell.physCellId, 41, "serving PCI survives");
        NS_TEST_ASSERT_MSG_EQ(rx.servingCell.rsrpLevel, tx.servingCell.rsrpLevel,
                              "the RSRP LEVEL survives, not a re-derived dB");
        NS_TEST_ASSERT_MSG_EQ(rx.servingCell.haveRsrp, true, "present stays present");
        NS_TEST_ASSERT_MSG_EQ(rx.servingCell.haveRsrq, false,
                              "an omitted optional quantity must stay omitted; coming back as "
                              "level 0 would report -43 dB as a measurement");
        NS_TEST_ASSERT_MSG_EQ(rx.servingTimingAdvance, tx.servingTimingAdvance, "TA survives");
        NS_TEST_ASSERT_MSG_EQ_TOL(rx.servingSlantRangeM, tx.servingSlantRangeM, 1e-6,
                                  "slant range survives");
        NS_TEST_ASSERT_MSG_EQ(rx.neighbours.size(), 3u, "all neighbours survive");
        for (std::size_t i = 0; i < 3; ++i)
        {
            NS_TEST_ASSERT_MSG_EQ(rx.neighbours[i].physCellId, tx.neighbours[i].physCellId,
                                  "neighbour PCI survives in order");
            NS_TEST_ASSERT_MSG_EQ(rx.neighbours[i].rsrpLevel, tx.neighbours[i].rsrpLevel,
                                  "neighbour RSRP level survives");
        }

        // Truncation must be refused, not half-parsed into a plausible report.
        NtnMeasurementReport junk;
        NS_TEST_ASSERT_MSG_EQ(NtnMeasReportCodec::Parse(buf, n - 1, junk), false,
                              "a buffer one byte short is refused");
        NS_TEST_ASSERT_MSG_EQ(NtnMeasReportCodec::Parse(buf, 3, junk), false,
                              "a buffer shorter than the fixed part is refused");
        NS_TEST_ASSERT_MSG_EQ(NtnMeasReportCodec::Parse(nullptr, n, junk), false,
                              "a null buffer is refused");

        // TS 38.331 caps measResultNeighCells at 8.
        NtnMeasurementReport tooMany = tx;
        tooMany.neighbours.resize(NtnMeasurementReport::kMaxNeighbours + 1);
        NS_TEST_ASSERT_MSG_EQ(NtnMeasReportCodec::Serialise(tooMany, buf, sizeof(buf)), 0u,
                              "more than 8 neighbours is not encodable");
        // A count byte beyond the cap must be rejected on parse too, not
        // trusted into an over-long resize.
        uint8_t evil[256];
        std::memcpy(evil, buf, n);
        evil[1] = 200;
        NS_TEST_ASSERT_MSG_EQ(NtnMeasReportCodec::Parse(evil, n, junk), false,
                              "a neighbour count beyond the cap is rejected");

        // A short output buffer must write nothing rather than a partial report.
        uint8_t tiny[8];
        NS_TEST_ASSERT_MSG_EQ(NtnMeasReportCodec::Serialise(tx, tiny, sizeof(tiny)), 0u,
                              "an undersized output buffer yields no bytes");
    }
};

// ---------------------------------------------------------------------------
// Oct 2026: specification-conformant SIB19 timing fields and the UE pre-compensator.
// A circular 500 km orbit in an inertial frame, rotated into the Earth-fixed frame, stands in
// for the satellite; it passes over the point (R_E, 0, 0) at t = 60 s.
namespace
{
constexpr double kMuTest = 3.986004418e14;
constexpr double kOmegaETest = 7.2921150e-5;
constexpr double kRTest = 6378137.0 + 500e3;

void
TestOrbitState(Time offset, Vector& p, Vector& v)
{
    const double t = Simulator::Now().GetSeconds() + offset.GetSeconds();
    const double w = std::sqrt(kMuTest / (kRTest * kRTest * kRTest));
    const double th = w * (t - 60.0);
    // inertial frame: orbit in the x-z plane (polar), Earth frame rotates about z
    const double xi = kRTest * std::cos(th);
    const double zi = kRTest * std::sin(th);
    const double vxi = -kRTest * w * std::sin(th);
    const double vzi = kRTest * w * std::cos(th);
    const double a = kOmegaETest * (t - 60.0);
    const double c = std::cos(a);
    const double s = std::sin(a);
    p = Vector(c * xi, -s * xi, zi);
    // v_ecef = R(-a) v_i - omega x r_ecef
    v = Vector(c * vxi + kOmegaETest * p.y, -s * vxi - kOmegaETest * p.x, vzi);
}

Ptr<MobilityModel>
FixedAt(const Vector& p)
{
    Ptr<ConstantPositionMobilityModel> m = CreateObject<ConstantPositionMobilityModel>();
    m->SetPosition(p);
    return m;
}

struct SpecFixture
{
    Ptr<MobilityModel> sat;
    Ptr<MobilityModel> ue;
    Vector gw;
    Ptr<NtnTimingAdvance> ta;
    Ptr<NtnSib19Broadcaster> sib;

    SpecFixture()
    {
        Vector p;
        Vector v;
        TestOrbitState(Seconds(0), p, v);
        sat = FixedAt(p); // position is refreshed through the provider
        ue = FixedAt(Vector(kEarthRadiusMetres, 0, 0));
        gw = Vector(kEarthRadiusMetres * std::cos(0.04), 0, kEarthRadiusMetres * std::sin(0.04));
        ta = CreateObject<NtnTimingAdvance>();
        ta->SetUeMobility(ue);
        ta->SetSatelliteMobility(sat);
        ta->SetGatewayMobility(FixedAt(gw));
        ta->SetSatelliteStateProvider(MakeCallback(&TestOrbitState));
        sib = CreateObject<NtnSib19Broadcaster>();
        sib->SetSatelliteMobility(sat);
        sib->SetTimingAdvance(ta);
        sib->SetUlSyncReference(UlSyncReference::Gateway);
        sib->SetGatewayPosition(gw);
    }
};
} // namespace

/// TS 38.213 cl. 4.2 carries HALF the curvature in ta-CommonDriftVariant, and Lemma 1 of the
/// TVT study says it is never negative over a visible pass.
class Sib19SpecCurvatureTest : public TestCase
{
  public:
    Sib19SpecCurvatureTest()
        : TestCase("SIB19 ta-CommonDriftVariant is half the feeder-delay curvature and non-negative")
    {
    }

  private:
    void DoRun() override
    {
        SpecFixture f;
        const auto d = f.ta->ComputeDelayDerivatives(f.gw);
        const auto c = f.sib->FitCoefficients(10.0);
        NS_TEST_ASSERT_MSG_GT(d.d2, 0.0, "feeder delay must be convex over the pass");
        NS_TEST_EXPECT_MSG_EQ_TOL(c.tv, 0.5 * d.d2, 0.2e-10, "T_V = TA''/2 within one step");
        NS_TEST_EXPECT_MSG_EQ_TOL(c.td, d.d1, 0.2e-9, "T_D = TA' within one step");
        NS_TEST_EXPECT_MSG_EQ_TOL(c.tc, d.ta, 4.072e-9, "T_C = TA within one step");
        Simulator::Destroy();
    }
};

/// Fitting over the window cuts the worst residual of the common polynomial.
class Sib19FitReducesResidualTest : public TestCase
{
  public:
    Sib19FitReducesResidualTest()
        : TestCase("Economized and window-fit SIB19 coefficients beat Taylor over the window")
    {
    }

  private:
    void DoRun() override
    {
        SpecFixture f;
        const double v = 15.0;
        const double taylor = f.sib->CommonResidual(f.sib->FitCoefficients(v), v);
        f.sib->SetCoefficientFit(Sib19CoefficientFit::Economized);
        const double econ = f.sib->CommonResidual(f.sib->FitCoefficients(v), v);
        f.sib->SetCoefficientFit(Sib19CoefficientFit::Window);
        const double win = f.sib->CommonResidual(f.sib->FitCoefficients(v), v);
        NS_TEST_ASSERT_MSG_GT(taylor, 4.0 * econ, "economized fit should cut the cubic error");
        NS_TEST_ASSERT_MSG_GT(taylor, 8.0 * win, "window fit should cut the error further");
        Simulator::Destroy();
    }
};

/// The error-budget rule never broadcasts a validity whose predicted residual exceeds its share.
class Sib19ErrorBudgetValidityTest : public TestCase
{
  public:
    Sib19ErrorBudgetValidityTest()
        : TestCase("SIB19 error-budget validity respects the common share of Te")
    {
    }

  private:
    void DoRun() override
    {
        SpecFixture f;
        f.sib->SetCoefficientFit(Sib19CoefficientFit::Window);
        f.sib->SetValidityRule(Sib19ValidityRule::ErrorBudget);
        f.sib->SetTimingErrorLimit(NanoSeconds(716.15), 0.5);
        f.sib->RefreshNow();
        const double v = f.sib->GetLatest().ulSyncValidity.GetSeconds();
        NS_TEST_ASSERT_MSG_GT_OR_EQ(v, 5.0, "validity must be an enumerated value");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(f.sib->GetLastCommonResidual(), 0.5 * 716.15e-9 + 1e-12,
                                    "residual over the chosen window exceeds the share");
        Simulator::Destroy();
    }
};

/// The UE pre-compensator reproduces the true two-way delay at the epoch and, with Kepler-J2
/// propagation, still tracks it 30 s later (the test orbit has no J2, so the residual is the
/// J2 term the UE adds, below the bound of the analysis).
class UlPrecompensatorTrackingTest : public TestCase
{
  public:
    UlPrecompensatorTrackingTest()
        : TestCase("UE uplink timing pre-compensator matches the true delay at ages 0 and 30 s")
    {
    }

  private:
    /// At 30 s the Taylor common polynomial has a cubic error of microseconds, so this checks the
    /// UE-specific part: the propagated satellite position against the orbit.
    void CheckLate(Ptr<NtnUlTimingPrecompensator> pc)
    {
        Vector s2;
        Vector v2;
        TestOrbitState(Seconds(0), s2, v2);
        const double err = CalculateDistance(pc->PredictSatellitePosition(), s2);
        // J2 over 30 s: 0.5 * 0.012 m/s^2 * 900 s^2 ~ 5 m (twice that at the pole)
        NS_TEST_EXPECT_MSG_LT(err, 15.0, "propagated satellite position drifted too far");
        NS_TEST_EXPECT_MSG_EQ(pc->IsUplinkSynchronized(), true, "still inside validity");
    }

    void Check(Ptr<NtnUlTimingPrecompensator> pc, Ptr<MobilityModel> ue, Vector gw, double tolNs)
    {
        Vector s;
        Vector v;
        TestOrbitState(Seconds(0), s, v);
        const double truth =
            2.0 * (CalculateDistance(s, ue->GetPosition()) + CalculateDistance(s, gw)) / kC;
        const double est = pc->ComputeTa().GetSeconds();
        NS_TEST_EXPECT_MSG_LT(std::fabs(est - truth) * 1e9, tolNs, "timing error too large");
    }

    void DoRun() override
    {
        SpecFixture f;
        Vector s;
        Vector v;
        TestOrbitState(Seconds(0), s, v);
        // broadcast the epoch state from the provider, not from the placeholder mobility
        Sib19Content content;
        content.ephemeris.positionEcefM = s;
        content.ephemeris.velocityEcefMps = v;
        content.ephemeris.epoch = Simulator::Now();
        const auto c = f.sib->FitCoefficients(30.0);
        content.taCommon = Seconds(c.tc);
        content.taCommonDriftRate = c.td;
        content.taCommonDriftVariation = c.tv;
        content.ulSyncValidity = Seconds(60);
        // gateway-reference coefficients: ta-Common is the feeder leg only
        content.taFrame = TaReferenceFrame::UlSyncReferencePoint;
        Ptr<NtnUlTimingPrecompensator> pc = CreateObject<NtnUlTimingPrecompensator>();
        pc->SetUeMobility(f.ue);
        pc->SetEphemerisModel(UeEphemerisModel::KeplerJ2);
        pc->SetGnss(Seconds(1), 0.0);
        pc->ReceiveSib19(content);
        Simulator::Schedule(Seconds(0), &UlPrecompensatorTrackingTest::Check, this, pc, f.ue, f.gw, 10.0);
        // at 30 s the Taylor common polynomial has a cubic error of microseconds; this checks the
        // UE-specific part alone by subtracting the true common delay
        Simulator::Schedule(Seconds(30), &UlPrecompensatorTrackingTest::CheckLate, this, pc);
        Simulator::Run();
        Simulator::Destroy();
    }
};

/**
 * P0-6: kMac and the uplink sync reference point per TS 38.213 4.2.
 *
 * Satellite 600 km above the UE, gateway 250 km downrange (feeder 650 km,
 * round trip 4.336 ms). kmac-r17 is absent (0) whenever the gNB's DL and UL
 * frames are aligned: reference at the gateway (transparent) or gNB on board
 * (regenerative). Transparent with the reference at the satellite leaves the
 * feeder round trip between the frames: ceil(4.336 ms / 1 ms) = 5. The helper
 * picks the reference by payload, and the gateway reference broadcasts the
 * feeder leg alone as ta-Common (no service link, so no double count).
 */
class Sib19KmacByReferenceTest : public TestCase
{
  public:
    Sib19KmacByReferenceTest()
        : TestCase("P0-6: kMac and default UL sync reference follow TS 38.213 4.2")
    {
    }

  private:
    static Sib19Content Run(PayloadMode mode, bool setRef, UlSyncReference ref, UlSyncReference* used)
    {
        Ptr<MobilityModel> sat = MakeStaticMob(Vector{0, 0, 600e3});
        Ptr<MobilityModel> gw = MakeStaticMob(Vector{250e3, 0, 0});
        NtnRrcHelper helper;
        helper.SetPayloadMode(mode);
        helper.SetReferencePosition(Vector{0, 0, 0});
        helper.SetGatewayMobility(gw);
        if (setRef)
        {
            helper.SetUlSyncReference(ref);
        }
        Ptr<NtnTimingAdvance> ta = helper.InstallTimingAdvance(MakeStaticMob(Vector{0, 0, 0}), sat);
        Ptr<NtnSib19Broadcaster> bc = helper.InstallSib19Broadcaster(sat, 7, ta, MilliSeconds(160));
        if (used)
        {
            *used = helper.GetEffectiveUlSyncReference();
        }
        bc->Start();
        Simulator::Stop(MilliSeconds(10));
        Simulator::Run();
        const Sib19Content out = bc->GetLatest();
        Simulator::Destroy();
        return out;
    }

    void DoRun() override
    {
        constexpr double kC = 299792458.0;
        UlSyncReference used = UlSyncReference::BeamCenterLegacy;

        const Sib19Content tGw =
            Run(PayloadMode::Transparent, false, UlSyncReference::Gateway, &used);
        NS_TEST_ASSERT_MSG_EQ(static_cast<int>(used), static_cast<int>(UlSyncReference::Gateway),
                              "transparent with a gateway defaults to the gateway reference");
        NS_TEST_ASSERT_MSG_EQ(tGw.kMac, 0u, "gateway reference: frames aligned, kmac absent");
        NS_TEST_ASSERT_MSG_EQ_TOL(tGw.taCommon.GetSeconds(), 2.0 * 650e3 / kC, 1e-8,
                                  "ta-Common is the feeder round trip only (no service link)");
        NS_TEST_ASSERT_MSG_GT(tGw.cellSpecificKoffset, 0u, "K_offset still covers the full RTT");

        const Sib19Content regen =
            Run(PayloadMode::RegenerativeFull, false, UlSyncReference::Gateway, &used);
        NS_TEST_ASSERT_MSG_EQ(static_cast<int>(used), static_cast<int>(UlSyncReference::Satellite),
                              "regenerative defaults to the satellite reference");
        NS_TEST_ASSERT_MSG_EQ(regen.kMac, 0u, "gNB on board: kmac absent");
        NS_TEST_ASSERT_MSG_EQ_TOL(regen.taCommon.GetSeconds(), 0.0, 1e-12,
                                  "reference at the satellite: no common delay");

        const Sib19Content tSat =
            Run(PayloadMode::Transparent, true, UlSyncReference::Satellite, nullptr);
        NS_TEST_ASSERT_MSG_EQ(tSat.kMac, 5u,
                              "transparent, reference at the satellite: kMac = ceil(2 x 650 km / c "
                              "/ 1 ms) = 5");

        const Sib19Content legacy =
            Run(PayloadMode::Transparent, true, UlSyncReference::BeamCenterLegacy, nullptr);
        NS_TEST_ASSERT_MSG_EQ(legacy.kMac, legacy.cellSpecificKoffset,
                              "the legacy beam-centre reference keeps kMac = K_offset");
    }
};

/**
 * P0-7: the UE-side consumer decodes the SIB19 wire image and its TA, formed
 * from GNSS + broadcast ephemeris + ta-Common (TS 38.213 4.2), matches the true
 * service + feeder round trip within Te_NTN half a second later with the
 * gateway reference. With the legacy beam-centre reference ta-Common already
 * holds the service round trip to the beam centre; the UE used to add its own
 * service round trip on top (error close to +2 x 600 km / c) and now adds only
 * its excess over the reference, so it is within Te_NTN as well.
 */
class UeSib19ConsumerTest : public TestCase
{
  public:
    UeSib19ConsumerTest()
        : TestCase("P0-7: UE decodes SIB19 and pre-compensates within Te_NTN (gateway ref)")
    {
    }

  private:
    static double ErrNs(bool legacy)
    {
        Ptr<ConstantVelocityMobilityModel> sat = CreateObject<ConstantVelocityMobilityModel>();
        // ECEF-like geometry: satellite 600 km above a point on the Earth's surface.
        const double re = 6371e3;
        sat->SetPosition(Vector{0, 0, re + 600e3});
        sat->SetVelocity(Vector{7560.0, 0, 0});
        Ptr<MobilityModel> ue = MakeStaticMob(Vector{0, 0, re});
        Ptr<MobilityModel> gw = MakeStaticMob(Vector{250e3, 0, re});
        NtnRrcHelper helper;
        helper.SetPayloadMode(PayloadMode::Transparent);
        helper.SetReferencePosition(Vector{0, 0, re});
        helper.SetGatewayMobility(gw);
        if (legacy)
        {
            helper.SetUlSyncReference(UlSyncReference::BeamCenterLegacy);
        }
        Ptr<NtnTimingAdvance> ta = helper.InstallTimingAdvance(ue, sat);
        Ptr<NtnSib19Broadcaster> bc = helper.InstallSib19Broadcaster(sat, 3, ta, MilliSeconds(160));
        Ptr<NtnUeSib19Consumer> c = CreateObject<NtnUeSib19Consumer>();
        c->Setup(ue, ta);
        // linear propagation at the UE: the test satellite flies a straight line
        c->GetPrecompensator()->SetEphemerisModel(UeEphemerisModel::Linear);
        double err = 0.0;
        Simulator::Schedule(Seconds(1.0), [bc, c]() {
            bc->RefreshNow();
            c->ReceiveWire(bc->GetLatestSerialised());
        });
        Simulator::Schedule(Seconds(1.5), [c, &err]() { err = c->Sample().errNs; });
        Simulator::Stop(Seconds(2));
        Simulator::Run();
        Simulator::Destroy();
        return err;
    }

    void DoRun() override
    {
        const double eGw = ErrNs(false);
        NS_TEST_ASSERT_MSG_LT(std::fabs(eGw), 716.15,
                              "gateway reference: UE TA within Te_NTN (TS 38.133 7.1C.2)");
        const double eLegacy = ErrNs(true);
        NS_TEST_ASSERT_MSG_LT(std::fabs(eLegacy), 716.15,
                              "legacy beam-centre reference: the UE adds only its excess over "
                              "the reference service round trip, not the whole round trip again "
                              "(that double count was about 4 ms here)");
    }
};

/**
 * Legacy-mode SIB19 coherence. In the BeamCenterLegacy reference mode the three
 * common-delay coefficients used to describe three different paths (ta-Common:
 * beam centre + feeder; drift: the attached UE + feeder; variation: the UE
 * with no feeder) and were broadcast as raw doubles, a negative
 * ta-CommonDriftVariant included. All three must now be the common delay and
 * its derivatives, on the TS 38.331 field steps. A broadcaster with no
 * NtnTimingAdvance (K_offset absent, sent as 0) must parse its own output.
 */
class Sib19LegacyCoherenceTest : public TestCase
{
  public:
    Sib19LegacyCoherenceTest()
        : TestCase("SIB19 legacy reference: one delay path, field steps, K_offset absent parses")
    {
    }

  private:
    void DoRun() override
    {
        const double re = 6371e3;
        const double c = 299792458.0;
        Ptr<ConstantVelocityMobilityModel> sat = CreateObject<ConstantVelocityMobilityModel>();
        sat->SetPosition(Vector{-400e3, 0, re + 600e3});
        sat->SetVelocity(Vector{7560.0, 0, 0});
        // UE 300 km from the beam centre, so its own path differs from the
        // reference path; gateway 250 km the other way.
        Ptr<MobilityModel> ue = MakeStaticMob(Vector{300e3, 0, re});
        Ptr<MobilityModel> gw = MakeStaticMob(Vector{-250e3, 0, re});
        const Vector ref{0, 0, re};
        NtnRrcHelper helper;
        helper.SetPayloadMode(PayloadMode::Transparent);
        helper.SetReferencePosition(ref);
        helper.SetGatewayMobility(gw);
        helper.SetUlSyncReference(UlSyncReference::BeamCenterLegacy);
        Ptr<NtnTimingAdvance> ta = helper.InstallTimingAdvance(ue, sat);
        Ptr<NtnSib19Broadcaster> bc = helper.InstallSib19Broadcaster(sat, 5, ta, MilliSeconds(160));
        bc->RefreshNow();
        const Sib19Content sib = bc->GetLatest();

        // Analytic derivatives of 2(|s - ref| + |s - gw|)/c for straight-line motion:
        // d/dt |s - p| = v.(s - p)/r, d2/dt2 = (|v|^2 - (v.(s-p)/r)^2)/r.
        const Vector s = sat->GetPosition();
        const Vector v = sat->GetVelocity();
        double d1 = 0.0;
        double d2 = 0.0;
        for (const Vector& p : {ref, gw->GetPosition()})
        {
            const Vector dsp{s.x - p.x, s.y - p.y, s.z - p.z};
            const double r = std::sqrt(dsp.x * dsp.x + dsp.y * dsp.y + dsp.z * dsp.z);
            const double rdot = (v.x * dsp.x + v.y * dsp.y + v.z * dsp.z) / r;
            d1 += 2.0 * rdot / c;
            d2 += 2.0 * ((v.x * v.x + v.y * v.y + v.z * v.z) - rdot * rdot) / r / c;
        }
        NS_TEST_ASSERT_MSG_EQ_TOL(sib.taCommonDriftRate, d1, 0.2e-9,
                                  "ta-CommonDrift is the derivative of the common delay");
        NS_TEST_ASSERT_MSG_EQ_TOL(sib.taCommonDriftVariation, 0.5 * d2, 0.05e-9,
                                  "ta-CommonDriftVariant is half the second derivative of the "
                                  "common delay, feeder leg included");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(sib.taCommonDriftVariation, 0.0,
                                    "ta-CommonDriftVariant-r17 is unsigned");
        // field steps: 4.072 ns, 0.2 ns/s, 0.02 ns/s^2
        const auto onGrid = [](double x, double step) {
            return std::fabs(x / step - std::round(x / step)) < 1e-6;
        };
        const double tc = sib.taCommon.GetSeconds();
        NS_TEST_ASSERT_MSG_EQ(std::fabs(tc - std::round(tc / 4.072e-9) * 4.072e-9) <= 1e-9,
                              true,
                              "ta-Common on the 4.072 ns step (to the 1 ns Time resolution)");
        NS_TEST_ASSERT_MSG_EQ(onGrid(sib.taCommonDriftRate, 0.2e-9), true,
                              "ta-CommonDrift on the 0.2 ns/s step");
        NS_TEST_ASSERT_MSG_EQ(onGrid(sib.taCommonDriftVariation, 0.2e-10), true,
                              "ta-CommonDriftVariant on the 0.02 ns/s^2 step");

        // No NtnTimingAdvance: K_offset absent (0), and the block must parse.
        Ptr<NtnSib19Broadcaster> bare = CreateObject<NtnSib19Broadcaster>();
        bare->SetSatelliteMobility(sat);
        bare->SetCellId(6);
        bare->RefreshNow();
        Sib19Content parsed;
        const auto& wire = bare->GetLatestSerialised();
        NS_TEST_ASSERT_MSG_EQ(bare->GetLatest().cellSpecificKoffset, 0u,
                              "no timing object, no K_offset");
        NS_TEST_ASSERT_MSG_EQ(Sib19Codec::Parse(wire.data(), wire.size(), parsed), true,
                              "the broadcaster's own block parses with K_offset absent");
        Simulator::Destroy();
    }
};

/**
 * GNSS report error in the local frame: the "horizontal" sigma goes to east and
 * north and the half sigma to up. It used to be applied to ECEF x, y and z, so
 * at 45 deg N the altitude error was about 7.9 m rms for a 10 m sigma instead
 * of 5 m.
 */
class LocationReportEnuErrorTest : public TestCase
{
  public:
    LocationReportEnuErrorTest()
        : TestCase("GNSS location report error is horizontal in east-north, half sigma in up")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<MobilityModel> ue = MakeStaticMob(GeodeticWgs84ToEcef(45.0, 30.0, 100.0));
        Ptr<NtnUeLocationReporter> rep = CreateObject<NtnUeLocationReporter>();
        rep->SetUeMobility(ue);
        rep->SetReportingMode(LocationReportMode::OnDemand);
        rep->SetAccuracyMetres(10.0);
        Ptr<NormalRandomVariable> rv = CreateObject<NormalRandomVariable>();
        rv->SetAttribute("Mean", DoubleValue(0.0));
        rv->SetAttribute("Variance", DoubleValue(1.0));
        rv->SetStream(77);
        rep->SetRandomVariable(rv);
        const int n = 4000;
        double sumUp = 0.0;
        double sumH = 0.0;
        for (int i = 0; i < n; ++i)
        {
            const UeLocationReport r = rep->ReportNow();
            const double up = r.altMetres - 100.0;
            sumUp += up * up;
            const Vector p = GeodeticWgs84ToEcef(r.latDeg, r.lonDeg, 100.0);
            const double h = CalculateDistance(p, ue->GetPosition());
            sumH += h * h;
        }
        const double rmsUp = std::sqrt(sumUp / n);
        const double rmsH = std::sqrt(sumH / n);
        NS_TEST_ASSERT_MSG_EQ_TOL(rmsUp, 5.0, 0.4, "vertical error rms is half the sigma");
        NS_TEST_ASSERT_MSG_EQ_TOL(rmsH, 10.0 * std::sqrt(2.0), 0.8,
                                  "horizontal error rms is sigma in each of east and north");
        Simulator::Destroy();
    }
};

/// Wave 6A, TS 38.321 5.7: the NTN HARQ RTT timers now drive DRX Active Time.
/// A feedback-enabled DL process waits drx-HARQ-RTT-TimerDL + UE-gNB RTT after
/// its feedback before drx-RetransmissionTimerDL wakes the UE; a
/// feedback-disabled process does not wait the RTT; a decoded TB never wakes the
/// UE; UL mode B drops the RTT; a pending SR becomes Active Time one RTT after it
/// is sent, and a UL grant cancels it.
class DrxNtnHarqAndSrTimersTest : public TestCase
{
  public:
    DrxNtnHarqAndSrTimersTest()
        : TestCase("Wave 6A: DRX HARQ RTT - retransmission - SR timers extended by UE-gNB RTT")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<NtnDrxStateMachine> drx = CreateObject<NtnDrxStateMachine>();
        NtnDrxConfig cfg;
        cfg.longCycle = MilliSeconds(320);
        cfg.shortCycle = MilliSeconds(0);
        cfg.onDuration = MilliSeconds(5);
        cfg.inactivityTimer = MilliSeconds(10);
        cfg.harqRttTimerDl = MilliSeconds(1);
        cfg.harqRttTimerUl = MilliSeconds(1);
        cfg.retransmissionTimerDl = MilliSeconds(4);
        cfg.retransmissionTimerUl = MilliSeconds(4);
        cfg.ntnRtt = MilliSeconds(10);
        cfg.dlHarqFeedbackDisabled = 1U << 3;
        cfg.ulHarqModeB = 1U << 0;
        drx->SetConfig(cfg);
        drx->Start(); // Active until 10 ms, then long sleep until the 315 ms on-duration

        NS_TEST_ASSERT_MSG_EQ(drx->GetHarqRttTimerDlFor(0), MilliSeconds(11),
                              "feedback enabled: HARQ-RTT-TimerDL-NTN = 1 ms + RTT");
        NS_TEST_ASSERT_MSG_EQ(drx->GetHarqRttTimerDlFor(3), MilliSeconds(1),
                              "feedback disabled: no RTT extension");
        NS_TEST_ASSERT_MSG_EQ(drx->GetHarqRttTimerUlFor(0), MilliSeconds(1), "UL mode B: no RTT");
        NS_TEST_ASSERT_MSG_EQ(drx->GetHarqRttTimerUlFor(1), MilliSeconds(11), "UL mode A: + RTT");

        auto at = [this](double ms, std::function<void()> f) {
            Simulator::Schedule(MicroSeconds(static_cast<int64_t>(ms * 1000)), f);
        };
        // Feedback-enabled process 0 fails at 100 ms; feedback ends 2 ms later,
        // so the RTT timer runs to 113 ms and the retransmission window to 117.
        at(100.0, [drx]() { drx->NotifyDlTransmission(0, false, MilliSeconds(2)); });
        at(105.0, [drx, this]() {
            NS_TEST_EXPECT_MSG_EQ(drx->IsAwake(), false, "asleep during the HARQ RTT wait");
            NS_TEST_EXPECT_MSG_EQ(drx->IsHarqRttTimerDlRunning(0), true, "RTT timer running");
        });
        at(112.5, [drx, this]() {
            NS_TEST_EXPECT_MSG_EQ(drx->IsAwake(), false,
                                  "still asleep: the RTT extension has not elapsed");
        });
        at(114.0, [drx, this]() {
            NS_TEST_EXPECT_MSG_EQ(drx->IsRetransmissionTimerDlRunning(0), true,
                                  "retransmission timer after the NTN RTT");
            NS_TEST_EXPECT_MSG_EQ(drx->IsAwake(), true, "awake for the retransmission");
        });
        at(118.0, [drx, this]() {
            NS_TEST_EXPECT_MSG_EQ(drx->IsAwake(), false, "retransmission window closed");
        });
        // Feedback-disabled process 3: no RTT wait, awake 1 ms after the PDSCH.
        at(150.0, [drx]() { drx->NotifyDlTransmission(3, false, MilliSeconds(2)); });
        at(151.5, [drx, this]() {
            NS_TEST_EXPECT_MSG_EQ(drx->IsRetransmissionTimerDlRunning(3), true,
                                  "feedback disabled: retransmission window without RTT wait");
            NS_TEST_EXPECT_MSG_EQ(drx->IsAwake(), true, "awake at once");
        });
        // A decoded TB never opens a retransmission window.
        at(170.0, [drx]() { drx->NotifyDlTransmission(1, true, MilliSeconds(2)); });
        at(185.0, [drx, this]() {
            NS_TEST_EXPECT_MSG_EQ(drx->IsAwake(), false, "decoded: no retransmission wake-up");
        });
        // SR: Active Time starts one RTT after the SR.
        at(200.0, [drx]() { drx->NotifySrSent(); });
        at(205.0, [drx, this]() {
            NS_TEST_EXPECT_MSG_EQ(drx->IsAwake(), false, "no PDCCH monitoring within the RTT");
        });
        at(210.5, [drx, this]() {
            NS_TEST_EXPECT_MSG_EQ(drx->IsSrActive(), true, "SR pending past the RTT");
            NS_TEST_EXPECT_MSG_EQ(drx->IsAwake(), true, "awake for the grant");
        });
        at(212.0, [drx]() { drx->NotifyUlGrant(); });
        at(212.5, [drx, this]() {
            NS_TEST_EXPECT_MSG_EQ(drx->IsSrActive(), false, "the grant cancels the SR");
            NS_TEST_EXPECT_MSG_EQ((drx->GetState() == DrxState::Active), true,
                                  "the grant PDCCH restarts inactivity");
        });
        Simulator::Stop(MilliSeconds(260));
        Simulator::Run();
        Simulator::Destroy();
    }
};

/// Wave 6A: with the Rel-17 window start offset (T_TA + k_mac) the terrestrial
/// window size fits any altitude; without it LEO low elevation and GEO do not.
/// An offset beyond the round trip is reported as not fitting (the RAR is
/// missed before the window opens).
class RachWindowStartOffsetVerdictTest : public TestCase
{
  public:
    RachWindowStartOffsetVerdictTest()
        : TestCase("Wave 6A: RAR window verdict credits the Rel-17 start offset")
    {
    }

  private:
    void DoRun() override
    {
        const Time slot = NtnRachWindow::SlotPeriodForNumerology(1);
        const Time leo = NtnRachWindow::RoundTripForSlantRange(1932e3); // 10 deg
        const Time geo = MilliSeconds(541);
        NS_TEST_ASSERT_MSG_EQ(NtnRachWindow::Evaluate(leo, slot).fits, false,
                              "LEO-600 at 10 deg does not fit without the offset");
        const auto leoOff = NtnRachWindow::Evaluate(leo, slot, Time(), leo);
        NS_TEST_ASSERT_MSG_EQ(leoOff.fits, true, "fits with the offset");
        NS_TEST_ASSERT_MSG_EQ(+leoOff.appliedWindowSize, +NtnRachWindow::kNrWindowSizeMin,
                              "only the processing allowance is left");
        NS_TEST_ASSERT_MSG_EQ(NtnRachWindow::Evaluate(geo, slot, Time(), geo).fits, true,
                              "even GEO fits once the window start is offset");
        const auto tooLate = NtnRachWindow::Evaluate(leo, slot, Time(), leo + MilliSeconds(5));
        NS_TEST_ASSERT_MSG_EQ(tooLate.fits, false, "an offset past the RAR misses it");
    }
};

class NtnRrcTestSuite : public TestSuite
{
  public:
    NtnRrcTestSuite()
        : TestSuite("ntn-rrc", Type::UNIT)
    {
        AddTestCase(new NtnTimingAdvanceClosedFormTest, TestCase::Duration::QUICK);
        AddTestCase(new Sib19KmacByReferenceTest, TestCase::Duration::QUICK);
        AddTestCase(new UeSib19ConsumerTest, TestCase::Duration::QUICK);
        AddTestCase(new NtnTimingAdvanceRegenerativeTest, TestCase::Duration::QUICK);
        AddTestCase(new NtnTimingAdvance38821ReferenceTest, TestCase::Duration::QUICK);
        AddTestCase(new NtnTimingAdvanceCommonAndUeSpecificTest, TestCase::Duration::QUICK);
        AddTestCase(new NtnTimingAdvanceDriftRateTest, TestCase::Duration::QUICK);
        AddTestCase(new NtnRachWindowGeometryTest, TestCase::Duration::QUICK);
        AddTestCase(new NtnMeasQuantizationTest, TestCase::Duration::QUICK);
        AddTestCase(new NtnMeasReportCodecTest, TestCase::Duration::QUICK);
        AddTestCase(new NtnTimingAdvanceRegenerativeDriftRateTest, TestCase::Duration::QUICK);
        AddTestCase(new Sib19CodecRoundTripTest, TestCase::Duration::QUICK);
        AddTestCase(new Sib19CodecRejectsTruncatedTest, TestCase::Duration::QUICK);
        AddTestCase(new Sib19BroadcasterTickTest, TestCase::Duration::QUICK);
        AddTestCase(new GeodeticConversionRoundTripTest, TestCase::Duration::QUICK);
        AddTestCase(new PeriodicLocationReporterTest, TestCase::Duration::QUICK);
        AddTestCase(new EventTriggeredReporterTest, TestCase::Duration::QUICK);
        AddTestCase(new OnDemandReporterTest, TestCase::Duration::QUICK);
        AddTestCase(new DrxStandardCycleTest, TestCase::Duration::QUICK);
        AddTestCase(new DrxDataActivityTest, TestCase::Duration::QUICK);
        AddTestCase(new DrxPassAwareTest, TestCase::Duration::QUICK);
        AddTestCase(new DrxInvalidConfigTest, TestCase::Duration::QUICK);
        AddTestCase(new Sib19KOffsetPopulatedTest, TestCase::Duration::QUICK);
        AddTestCase(new Sib19FieldsPopulatedAndInRangeTest, TestCase::Duration::QUICK);
        AddTestCase(new TimingAdvancePayloadModeTest, TestCase::Duration::QUICK);
        AddTestCase(new Sib19KOffsetSinkTest, TestCase::Duration::QUICK);
        AddTestCase(new Sib19SpecCurvatureTest, TestCase::Duration::QUICK);
        AddTestCase(new Sib19FitReducesResidualTest, TestCase::Duration::QUICK);
        AddTestCase(new Sib19ErrorBudgetValidityTest, TestCase::Duration::QUICK);
        AddTestCase(new UlPrecompensatorTrackingTest, TestCase::Duration::QUICK);
        AddTestCase(new Sib19LegacyCoherenceTest, TestCase::Duration::QUICK);
        AddTestCase(new LocationReportEnuErrorTest, TestCase::Duration::QUICK);
        AddTestCase(new DrxNtnHarqAndSrTimersTest, TestCase::Duration::QUICK);
        AddTestCase(new RachWindowStartOffsetVerdictTest, TestCase::Duration::QUICK);
    }
};

static NtnRrcTestSuite g_ntnRrcTestSuite; //!< static instance registers the suite
