// Copyright (c) 2026 Muhammad Uzair
// SPDX-License-Identifier: GPL-2.0-only
//
// In-depth thz-ntn validation (18 Nov 2026 test campaign).
//
// References asserted here:
//   - ETSI EN 302 307-1 Table 13: DVB-S2 spectral efficiency and ideal Es/N0
//     per MODCOD; ACM picks the most efficient MODCOD that closes;
//   - pointing loss L = 12 (theta / theta_3dB)^2 dB (ITU-R S.1528 parabolic
//     main lobe) and the Gaussian-beam law 10 log10(e) 4 ln2 = 12.04;
//   - Rayleigh-distributed radial pointing error, E[theta] = sigma sqrt(pi/2);
//   - PA distortion that shrinks with input back-off;
//   - hardware-limited SNR = SNR / (1 + SNR kappa^2) (Schenk 2008);
//   - TS 38.321 clause 5.17 beam-failure detection on consecutive low-SINR
//     instances, then recovery.
// The cross-module case flies the THz packet link over an SGP4 pass from
// ntn-constellation in the Earth-fixed frame, measured with FlowMonitor.

#include "ns3/applications-module.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/double.h"
#include "ns3/flow-monitor-helper.h"
#include "ns3/internet-module.h"
#include "ns3/ntn-geocentric-mobility-adapter.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/random-variable-stream.h"
#include "ns3/simulator.h"
#include "ns3/string.h"
#include "ns3/uinteger.h"
#include "ns3/test.h"
#include "ns3/thz-ntn-beam-tracking.h"
#include "ns3/thz-ntn-isac.h"
#include "ns3/thz-ntn-phy-sat.h"
#include "ns3/thz-ntn-ris.h"
#include "ns3/constant-velocity-mobility-model.h"
#include "ns3/spectrum-value.h"
#include "ns3/thz-ntn-hardware-impairments.h"
#include "ns3/thz-ntn-isl-link.h"
#include "ns3/thz-ntn-link-error-model.h"
#include "ns3/thz-ntn-mac.h"
#include "ns3/thz-ntn-molecular-absorption.h"
#include "ns3/thz-ntn-packet-link.h"
#include "ns3/thz-ntn-pointing-error.h"
#include "ns3/walker-constellation.h"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <vector>

using namespace ns3;
using namespace ns3::thzntn;

// ---------------------------------------------------------------------------
/// DVB-S2 MODCOD table and ACM selection. Spectral efficiencies match ETSI
/// EN 302 307-1 Table 13 (normal frames, no pilots) to 1e-3; required Es/N0
/// rises with efficiency and sits within 1.5 dB of the table's ideal value;
/// ACM picks the most efficient MODCOD whose requirement plus margin is met,
/// and refuses an Es/N0 below the lowest MODCOD (failure path).
class ThzDvbS2TableAcmTest : public TestCase
{
  public:
    ThzDvbS2TableAcmTest()
        : TestCase("DVB-S2 MODCOD table (EN 302 307-1 Table 13) and ACM selection")
    {
    }

  private:
    void DoRun() override
    {
        struct Row
        {
            SatEnums::SatModcod_t m;
            double eff;
            double esno;
        };

        const std::vector<Row> table = {
            {SatEnums::SAT_MODCOD_QPSK_1_TO_2, 0.988858, 1.00},
            {SatEnums::SAT_MODCOD_QPSK_3_TO_4, 1.487473, 4.03},
            {SatEnums::SAT_MODCOD_8PSK_3_TO_4, 2.228124, 7.91},
            {SatEnums::SAT_MODCOD_16APSK_3_TO_4, 2.966728, 10.21},
            {SatEnums::SAT_MODCOD_32APSK_3_TO_4, 3.703295, 12.73},
        };
        double lastReq = -1e9;
        for (const auto& r : table)
        {
            NS_TEST_ASSERT_MSG_EQ_TOL(ThzNtnPacketLink::SpectralEfficiency(r.m), r.eff, 2e-3,
                                      "Table 13 spectral efficiency");
            const double req = ThzNtnLinkErrorModel::DvbS2RequiredEsNoDb(r.m, 1e-4);
            NS_TEST_ASSERT_MSG_EQ_TOL(req, r.esno, 1.5, "required Es/N0 near the ideal value");
            NS_TEST_ASSERT_MSG_GT(req, lastReq, "requirement grows with efficiency");
            lastReq = req;
            // BLER falls through the waterfall around the requirement
            NS_TEST_ASSERT_MSG_GT(ThzNtnLinkErrorModel::DvbS2Bler(r.m, req - 1.0), 1e-3,
                                  "1 dB below: in the waterfall");
            NS_TEST_ASSERT_MSG_LT(ThzNtnLinkErrorModel::DvbS2Bler(r.m, req + 1.0), 1e-4,
                                  "1 dB above: quasi error free");
        }

        Ptr<ThzNtnPacketLink> link = CreateObject<ThzNtnPacketLink>();
        ThzNtnPacketLink::Config c;
        c.acmMarginDb = 1.0;
        link->SetConfig(c);
        double lastEff = 0;
        for (double esno = -1.0; esno <= 20.0; esno += 0.5)
        {
            SatEnums::SatModcod_t m;
            const bool ok = link->SelectModcod(esno, m);
            if (!ok)
            {
                continue;
            }
            const double eff = ThzNtnPacketLink::SpectralEfficiency(m);
            NS_TEST_ASSERT_MSG_GT_OR_EQ(eff, lastEff, "ACM never steps down as Es/N0 rises");
            NS_TEST_ASSERT_MSG_LT_OR_EQ(ThzNtnLinkErrorModel::DvbS2RequiredEsNoDb(m, c.blerTarget) + 1.0,
                                        esno + 1e-9, "the chosen MODCOD closes with margin");
            for (auto o : ThzNtnPacketLink::DvbS2ModcodSet())
            {
                if (ThzNtnPacketLink::SpectralEfficiency(o) > eff + 1e-9)
                {
                    NS_TEST_ASSERT_MSG_GT(ThzNtnLinkErrorModel::DvbS2RequiredEsNoDb(o, c.blerTarget) + 1.0,
                                          esno, "no more efficient MODCOD would close");
                }
            }
            lastEff = eff;
        }
        SatEnums::SatModcod_t m;
        NS_TEST_ASSERT_MSG_EQ(link->SelectModcod(-10.0, m), false, "-10 dB closes no MODCOD");
    }
};

// ---------------------------------------------------------------------------
/// Cross-module: the THz packet link (140 GHz, DVB-S2 ACM) from an SGP4
/// satellite (ntn-constellation) to a WGS-84 ground station, both in the
/// Earth-fixed frame, from culmination down the pass. Delay floor = altitude
/// over c, ACM adapts as the elevation falls, the ACM-sized BLER keeps PDR
/// high, and the same stream reproduces the run exactly.
class ThzPacketLinkSgp4PassTest : public TestCase
{
  public:
    ThzPacketLinkSgp4PassTest()
        : TestCase("THz packet link over an Earth-fixed SGP4 pass: delay floor, ACM, PDR, determinism")
    {
    }

  private:
    struct Out
    {
        uint64_t tx{0};
        uint64_t rx{0};
        double minDelayMs{0};
        double minElev{0};
        double maxElev{0};
        uint64_t changes{0};
        double alt{0};
        double fmDelayMs{0};
    };

    Out RunOnce(int64_t stream)
    {
        ntncon::WalkerConfig w;
        w.total_sats = 10;
        w.num_planes = 1;
        w.altitude_km = 550.0;
        w.epoch_unix_s = 1767225600.0;
        auto el = ntncon::WalkerConstellation::BuildDelta(w);
        Ptr<ntncon::Sgp4MobilityModel> sat = CreateObject<ntncon::Sgp4MobilityModel>();
        sat->SetElementsSgp4(el[0]);
        double lat;
        double lon;
        double alt;
        sat->GetGeodetic(lat, lon, alt);
        Ptr<ConstantPositionMobilityModel> gnd = CreateObject<ConstantPositionMobilityModel>();
        gnd->SetPosition(ntncon::NtnGeocentricMobilityAdapter::GeodeticToEcef(Vector(lat, lon, 0.0)));
        NodeContainer n;
        n.Create(2);
        n.Get(0)->AggregateObject(sat);
        n.Get(1)->AggregateObject(gnd);
        Ptr<ThzNtnPacketLink> link = CreateObject<ThzNtnPacketLink>();
        ThzNtnPacketLink::Config c;
        c.freqHz = 140e9;
        c.txPowerDbm = 30.0;
        c.spaceGainDbi = 50.0;
        c.groundGainDbi = 50.0;
        c.bandwidthHz = 400e6;
        link->SetConfig(c);
        NetDeviceContainer d = link->Install(n.Get(0), n.Get(1), sat, gnd);
        link->AssignStreams(stream);
        InternetStackHelper inet;
        inet.Install(n);
        Ipv4AddressHelper ip;
        ip.SetBase("10.140.0.0", "255.255.255.252");
        Ipv4InterfaceContainer ifs = ip.Assign(d);
        OnOffHelper src("ns3::UdpSocketFactory", InetSocketAddress(ifs.GetAddress(1), 9));
        src.SetConstantRate(DataRate("4Mbps"), 1000);
        ApplicationContainer sa = src.Install(n.Get(0));
        sa.Start(Seconds(0.2));
        sa.Stop(Seconds(150.0));
        PacketSinkHelper sink("ns3::UdpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), 9));
        sink.Install(n.Get(1));
        FlowMonitorHelper fmh;
        Ptr<FlowMonitor> fm = fmh.InstallAll();
        Simulator::Stop(Seconds(151.0));
        Simulator::Run();
        Out o;
        double delaySum = 0;
        for (const auto& [id, st] : fm->GetFlowStats())
        {
            o.tx += st.txPackets;
            o.rx += st.rxPackets;
            delaySum += st.delaySum.GetSeconds();
        }
        o.fmDelayMs = o.rx ? delaySum / o.rx * 1e3 : 0;
        o.minDelayMs = link->GetMinDelayMs();
        o.minElev = link->GetMinElevationDeg();
        o.maxElev = link->GetMaxElevationDeg();
        o.changes = link->GetModcodChanges();
        o.alt = alt;
        Simulator::Destroy();
        return o;
    }

    void DoRun() override
    {
        const Out a = RunOnce(5);
        NS_TEST_ASSERT_MSG_GT(a.tx, 70000u, "4 Mb/s offered for 150 s");
        NS_TEST_ASSERT_MSG_EQ_TOL(a.minDelayMs, a.alt / 299792458.0 * 1e3, 0.01,
                                  "delay floor = altitude / c at culmination");
        NS_TEST_ASSERT_MSG_GT(a.fmDelayMs, a.minDelayMs, "measured mean delay above the floor");
        NS_TEST_ASSERT_MSG_GT(a.maxElev, 85.0, "starts near zenith in the ECEF frame");
        NS_TEST_ASSERT_MSG_LT(a.minElev, 45.0, "descends the pass");
        NS_TEST_ASSERT_MSG_GT(a.changes, 0u, "ACM follows the falling elevation");
        NS_TEST_ASSERT_MSG_GT(double(a.rx) / a.tx, 0.98, "ACM sized for BLER 1e-4 keeps PDR high");
        const Out b = RunOnce(5);
        NS_TEST_ASSERT_MSG_EQ(b.rx, a.rx, "same stream, same deliveries");
        NS_TEST_ASSERT_MSG_EQ(b.changes, a.changes, "same stream, same MODCOD history");
    }
};

// ---------------------------------------------------------------------------
/// Pointing: the parabolic main-lobe law and the Gaussian-beam law at known
/// offsets, and the vibration jitter sampled every 10 ms inside a run is
/// Rayleigh with E[theta] = sigma sqrt(pi/2), reproducible per stream.
class ThzPointingStatisticsTest : public TestCase
{
  public:
    ThzPointingStatisticsTest()
        : TestCase("Pointing loss laws and Rayleigh jitter statistics under a running clock")
    {
    }

  private:
    std::vector<double> Sample(int64_t stream, double sigma)
    {
        Ptr<ThzNtnPointingError> p = CreateObject<ThzNtnPointingError>();
        p->SetVibrationRms_deg(sigma);
        p->AssignStreams(stream);
        std::vector<double> v;
        for (int k = 0; k < 6000; ++k)
        {
            Simulator::Schedule(MilliSeconds(10 * k), [&v, p]() { v.push_back(p->GetPointingErrorSample_deg()); });
        }
        Simulator::Run();
        Simulator::Destroy();
        return v;
    }

    void DoRun() override
    {
        Ptr<ThzNtnPointingError> p = CreateObject<ThzNtnPointingError>();
        NS_TEST_ASSERT_MSG_EQ_TOL(p->ComputePointingLoss_dB(0.05, 0.1), 3.0, 1e-9,
                                  "half the 3 dB beamwidth costs 3 dB (12 x 0.25)");
        NS_TEST_ASSERT_MSG_EQ_TOL(p->ComputePointingLoss_dB(0.1, 0.1), 12.0, 1e-9, "12 dB at theta_3dB");
        NS_TEST_ASSERT_MSG_EQ_TOL(p->ComputeGaussianPointingLoss_dB(0.05, 0.1),
                                  10.0 * std::log10(std::exp(1.0)) * 4.0 * std::log(2.0) * 0.25, 0.01,
                                  "Gaussian beam: 3.01 dB at half the beamwidth");
        NS_TEST_ASSERT_MSG_EQ(p->ComputePointingLoss_dB(0.05, 0.0), 0.0, "invalid beamwidth: no loss");

        const double sigma = 0.01;
        auto a = Sample(3, sigma);
        auto b = Sample(3, sigma);
        auto c = Sample(4, sigma);
        NS_TEST_ASSERT_MSG_EQ((a == b), true, "same stream, same jitter");
        NS_TEST_ASSERT_MSG_EQ((a == c), false, "another stream, other jitter");
        double sum = 0;
        double sum2 = 0;
        for (double x : a)
        {
            NS_TEST_ASSERT_MSG_GT_OR_EQ(x, 0.0, "a radial error is non-negative");
            sum += x;
            sum2 += x * x;
        }
        const double mean = sum / a.size();
        NS_TEST_ASSERT_MSG_EQ_TOL(mean, sigma * std::sqrt(M_PI / 2.0), 0.03 * sigma * std::sqrt(M_PI / 2.0),
                                  "Rayleigh mean sigma sqrt(pi/2)");
        NS_TEST_ASSERT_MSG_EQ_TOL(sum2 / a.size(), 2.0 * sigma * sigma, 0.06 * 2.0 * sigma * sigma,
                                  "Rayleigh second moment 2 sigma^2");
    }
};

// ---------------------------------------------------------------------------
/// Hardware impairments: PA distortion against input back-off, the
/// hardware-limited SNR ceiling 1 / kappa^2, and capacity that saturates
/// instead of growing without bound. Evaluated along a running SNR ramp.
class ThzHardwareCeilingTest : public TestCase
{
  public:
    ThzHardwareCeilingTest()
        : TestCase("PA back-off and the SNR - capacity ceiling set by EVM")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<ThzNtnHardwareImpairments> h = CreateObject<ThzNtnHardwareImpairments>();
        // PA distortion falls as the input back-off grows (Saleh/Rapp AM/AM
        // compression is weaker further from saturation)
        double lastEvm = 1e9;
        for (double ibo : {0.0, 3.0, 6.0, 10.0})
        {
            const double e = h->ComputePaNonlinearityEvm(ibo);
            NS_TEST_ASSERT_MSG_GT_OR_EQ(e, 0.0, "EVM is non-negative");
            NS_TEST_ASSERT_MSG_LT(e, lastEvm, "more back-off, less PA distortion");
            lastEvm = e;
        }

        const double kappa = h->ComputeEvmTotal();
        NS_TEST_ASSERT_MSG_GT(kappa, 0.0, "some EVM");
        NS_TEST_ASSERT_MSG_LT(kappa, 0.5, "a plausible EVM");
        const double ceiling = -20.0 * std::log10(kappa);
        std::vector<double> eff;
        std::vector<double> cap;
        for (int k = 0; k <= 12; ++k)
        {
            Simulator::Schedule(Seconds(k), [&, k]() {
                const double snr = -10.0 + 5.0 * k;
                eff.push_back(h->ComputeEffectiveSnr_dB(snr));
                cap.push_back(h->ComputeHardwareLimitedCapacity(std::pow(10.0, snr / 10.0)));
            });
        }
        Simulator::Run();
        Simulator::Destroy();
        for (size_t i = 0; i < eff.size(); ++i)
        {
            const double snr = -10.0 + 5.0 * i;
            const double s = std::pow(10.0, snr / 10.0);
            NS_TEST_ASSERT_MSG_EQ_TOL(eff[i], 10.0 * std::log10(s / (1.0 + s * kappa * kappa)), 1e-9,
                                      "SNR / (1 + SNR kappa^2)");
            NS_TEST_ASSERT_MSG_LT(eff[i], std::min(snr, ceiling) + 1e-9, "below both limits");
            if (i > 0)
            {
                NS_TEST_ASSERT_MSG_GT_OR_EQ(cap[i], cap[i - 1], "capacity non-decreasing in SNR");
            }
        }
        NS_TEST_ASSERT_MSG_EQ_TOL(eff.back(), ceiling, 0.5, "50 dB ideal SNR is pinned near 1 / kappa^2");
        NS_TEST_ASSERT_MSG_LT(cap.back(), std::log2(1.0 + 1.0 / (kappa * kappa)) + 1e-6,
                              "capacity bounded by log2(1 + 1 / kappa^2)");
    }
};

// ---------------------------------------------------------------------------
/// EKF beam tracking of a satellite sweeping 0.6 deg/s in elevation and
/// 0.3 deg/s in azimuth, with 0.05 deg measurement noise at 10 Hz: the
/// one-step prediction error stays well below the raw measurement noise.
/// Then a blockage drives the SINR below the failure threshold: beam failure
/// is declared after exactly ConsecutiveFailures instances (TS 38.321 5.17),
/// and recovery returns to tracking on the first good measurement.
class ThzBeamTrackingEkfTest : public TestCase
{
  public:
    ThzBeamTrackingEkfTest()
        : TestCase("EKF beam tracking error, beam-failure declaration and recovery (TS 38.321 5.17)")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<ThzNtnBeamTracking> bt = CreateObject<ThzNtnBeamTracking>();
        bt->SetAttribute("TrackingMode", StringValue("EKF"));
        bt->SetAttribute("MeasurementNoise", DoubleValue(0.05));
        bt->SetAttribute("BeamFailureThreshold_dB", DoubleValue(0.0));
        bt->SetAttribute("ConsecutiveFailures", UintegerValue(4));
        Ptr<NormalRandomVariable> noise = CreateObject<NormalRandomVariable>();
        noise->SetAttribute("Variance", DoubleValue(0.05 * 0.05));
        noise->SetStream(77);
        auto truth = [](double t) { return std::make_pair(30.0 + 0.6 * t, 100.0 + 0.3 * t); };
        double se = 0;
        uint32_t ne = 0;
        std::vector<ThzBeamTrackingState> states;
        for (int k = 0; k <= 400; ++k)
        {
            Simulator::Schedule(MilliSeconds(100 * k), [&, k]() {
                const double t = Simulator::Now().GetSeconds();
                if (k > 50 && k <= 300)
                {
                    // score the prediction made before this measurement
                    const auto p = bt->PredictBeamDirection(t);
                    const auto tr = truth(t);
                    se += std::pow(p.first - tr.first, 2) + std::pow(p.second - tr.second, 2);
                    ++ne;
                }
                const bool blocked = k > 300 && k <= 306;
                const auto tr = truth(t);
                bt->UpdateMeasurement(tr.first + noise->GetValue(), tr.second + noise->GetValue(),
                                      blocked ? -10.0 : 20.0, t);
                if (k == 304)
                {
                    states.push_back(bt->GetTrackingState()); // after 4 low instances
                    bt->TriggerBeamRecovery();
                    states.push_back(bt->GetTrackingState());
                }
                if (k == 303)
                {
                    states.push_back(bt->GetTrackingState()); // after 3 low instances
                }
                if (k == 307)
                {
                    states.push_back(bt->GetTrackingState()); // first good after blockage
                }
            });
        }
        Simulator::Run();
        Simulator::Destroy();
        const double rms = std::sqrt(se / ne);
        // raw 2-D measurement error RMS would be 0.05 sqrt(2) = 0.071 deg
        NS_TEST_ASSERT_MSG_LT(rms, 0.05, "EKF prediction beats the raw measurement noise");
        NS_TEST_ASSERT_MSG_EQ(states.size(), 4u, "four state probes");
        NS_TEST_ASSERT_MSG_EQ((states[0] == ThzBeamTrackingState::TRACKING), true,
                              "3 low instances: not yet a failure");
        NS_TEST_ASSERT_MSG_EQ((states[1] == ThzBeamTrackingState::BEAM_FAILURE), true,
                              "4th consecutive low instance declares beam failure");
        NS_TEST_ASSERT_MSG_EQ((states[2] == ThzBeamTrackingState::RECOVERY), true, "recovery triggered");
        NS_TEST_ASSERT_MSG_EQ((states[3] == ThzBeamTrackingState::TRACKING), true,
                              "first good measurement after recovery returns to tracking");
        NS_TEST_ASSERT_MSG_EQ(bt->GetTrackingMetrics().beamFailureCount, 1u, "one failure counted");
    }
};

// ---------------------------------------------------------------------------
/// Absorption-aware sub-band selection on a 270-330 GHz grid during a run:
/// with the link geometry of a 30 deg slant path, the sub-band holding the
/// 325.15 GHz water-vapour line is excluded at a 60 dB threshold while part
/// of the 270-300 GHz window (about 10 dB at zenith, twice that at 30 deg)
/// stays usable; every returned sub-band respects the
/// threshold, and a 0 dB threshold leaves nothing (failure path).
class ThzMacAbsorptionAwareTest : public TestCase
{
  public:
    ThzMacAbsorptionAwareTest()
        : TestCase("MAC excludes sub-bands on the 325 GHz water line and keeps the window")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<ThzNtnMac> mac = CreateObject<ThzNtnMac>();
        mac->SetAttribute("MaxAbsorptionThreshold_dB", DoubleValue(60.0)); // DAMC filter
        mac->ConfigureResourceGrid(60e9, 1e9, 300e9);
        mac->SetMolecularAbsorptionModel(CreateObject<ThzNtnMolecularAbsorption>());
        Ptr<ConstantPositionMobilityModel> gnd = CreateObject<ConstantPositionMobilityModel>();
        Ptr<ConstantPositionMobilityModel> sat = CreateObject<ConstantPositionMobilityModel>();
        sat->SetPosition(Vector(500e3 * std::cos(M_PI / 6), 0, 500e3 * std::sin(M_PI / 6)));
        std::vector<ThzNtnSubBand> avail;
        std::vector<ThzNtnSubBand> none;
        Simulator::Schedule(Seconds(1), [&]() {
            mac->UpdateSubBandAvailability(gnd, sat);
            avail = mac->GetAvailableSubBands(60.0);
            none = mac->GetAvailableSubBands(0.0);
        });
        Simulator::Run();
        Simulator::Destroy();
        NS_TEST_ASSERT_MSG_GT(avail.size(), 5u, "part of the 270-300 GHz window is usable");
        NS_TEST_ASSERT_MSG_LT(avail.size(), 60u, "something is excluded");
        bool lineKept = false;
        bool windowKept = false;
        for (const auto& s : avail)
        {
            NS_TEST_ASSERT_MSG_LT_OR_EQ(s.absorptionLoss_dB, 60.0, "threshold respected");
            lineKept |= std::abs(s.centerFreqHz - 325.15e9) < 0.5 * s.bandwidthHz;
            windowKept |= std::abs(s.centerFreqHz - 285e9) < 0.6 * s.bandwidthHz;
        }
        NS_TEST_ASSERT_MSG_EQ(lineKept, false, "the 325.15 GHz H2O line sub-band is dropped");
        NS_TEST_ASSERT_MSG_EQ(windowKept, true, "285 GHz stays");
        NS_TEST_ASSERT_MSG_EQ(none.size(), 0u, "a slant path through the air is never lossless");
    }
};

// ---------------------------------------------------------------------------
/// Cross-module: a THz ISL ring over a 12-satellite SGP4 plane
/// (ntn-constellation). Every neighbour pair (chord 2 a sin 15 deg = 3586 km)
/// is established; the opposite satellite (13 856 km) and an unknown id are
/// refused, and so is a duplicate. Links stay ESTABLISHING for LinkSetupTime
/// (50 ms) and carry no route until UP; then the minimum-delay route 0 -> 3
/// is 3 hops of light time, it survives a topology refresh a minute later,
/// and tearing one ring link reroutes the long way round (9 hops).
class ThzIslRingSgp4Test : public TestCase
{
  public:
    ThzIslRingSgp4Test()
        : TestCase("THz ISL ring over an SGP4 plane: setup latency, light-time routes, teardown reroute")
    {
    }

  private:
    void DoRun() override
    {
        ntncon::WalkerConfig w;
        w.total_sats = 12;
        w.num_planes = 1;
        w.altitude_km = 550.0;
        w.epoch_unix_s = 1767225600.0;
        auto el = ntncon::WalkerConstellation::BuildDelta(w);
        std::map<uint32_t, Ptr<MobilityModel>> sats;
        for (uint32_t i = 0; i < 12; ++i)
        {
            Ptr<ntncon::Sgp4MobilityModel> m = CreateObject<ntncon::Sgp4MobilityModel>();
            m->SetElementsSgp4(el[i]);
            sats[i] = m;
        }
        Ptr<ThzNtnIslLink> isl = CreateObject<ThzNtnIslLink>();
        const double chordMs = 2.0 * (6378137.0 + 550e3) * std::sin(M_PI / 12.0) / 299792458.0 * 1e3;
        uint32_t established = 0;
        bool far = true;
        bool unknown = true;
        bool dup = true;
        ThzNtnIslRoute early;
        ThzNtnIslRoute r3;
        ThzNtnIslRoute r3late;
        ThzNtnIslRoute rTorn;
        size_t earlyActive = 99;
        size_t lateActive = 0;
        Simulator::Schedule(Seconds(0), [&]() {
            isl->UpdateTopology(sats);
            for (uint32_t i = 0; i < 12; ++i)
            {
                established += isl->EstablishLink(i, (i + 1) % 12);
            }
            far = isl->EstablishLink(0, 6);
            unknown = isl->EstablishLink(0, 99);
            dup = isl->EstablishLink(1, 0);
        });
        Simulator::Schedule(MilliSeconds(10), [&]() {
            earlyActive = isl->GetActiveLinkIds().size();
            early = isl->ComputeRoute(0, 3, ThzNtnRoutingAlgorithm::MINIMUM_DELAY);
        });
        Simulator::Schedule(MilliSeconds(100), [&]() {
            r3 = isl->ComputeRoute(0, 3, ThzNtnRoutingAlgorithm::MINIMUM_DELAY);
        });
        Simulator::Schedule(Seconds(60), [&]() {
            isl->UpdateTopology(sats);
            r3late = isl->ComputeRoute(0, 3, ThzNtnRoutingAlgorithm::MINIMUM_DELAY);
            const auto ids = isl->GetActiveLinkIds();
            lateActive = ids.size();
            if (ids.size() == 12)
            {
                isl->TeardownLink(ids[2]); // the (2, 3) link
            }
            rTorn = isl->ComputeRoute(0, 3, ThzNtnRoutingAlgorithm::MINIMUM_DELAY);
        });
        Simulator::Run();
        Simulator::Destroy();

        NS_TEST_ASSERT_MSG_EQ(established, 12u, "every ring neighbour within 5000 km");
        NS_TEST_ASSERT_MSG_EQ(far, false, "the opposite satellite is beyond MaxLinkDistance");
        NS_TEST_ASSERT_MSG_EQ(unknown, false, "unknown satellite refused");
        NS_TEST_ASSERT_MSG_EQ(dup, false, "an existing link is not duplicated");
        NS_TEST_ASSERT_MSG_EQ(earlyActive, 0u, "10 ms after the request no link is active yet");
        NS_TEST_ASSERT_MSG_EQ(lateActive, 12u, "after the 50 ms setup all 12 are active");
        NS_TEST_ASSERT_MSG_EQ(early.numHops, 0u, "no route over links that are not up");
        NS_TEST_ASSERT_MSG_EQ(r3.numHops, 3u, "0 -> 3 is three hops");
        NS_TEST_ASSERT_MSG_EQ_TOL(r3.totalDelay_ms, 3.0 * chordMs, 0.02 * chordMs, "three chords of light time");
        NS_TEST_ASSERT_MSG_EQ_TOL(r3late.totalDelay_ms, r3.totalDelay_ms, 0.01 * r3.totalDelay_ms,
                                  "in-plane spacing holds a minute later");
        NS_TEST_ASSERT_MSG_EQ(rTorn.numHops, 9u, "with (2, 3) torn down the route goes the long way");
        NS_TEST_ASSERT_MSG_EQ_TOL(rTorn.totalDelay_ms, 9.0 * chordMs, 0.02 * 9.0 * chordMs, "nine chords");
    }
};

// ---------------------------------------------------------------------------
/// Audit 2 regressions for the thz-ntn classes outside the gaseous engine:
///  (a) EKF beam tracking with ephemeris-aided rates through a pass that
///      crosses north (azimuth 359 -> 1 deg) under Simulator::Run(): the
///      azimuth innovation wraps, and the estimate follows the measurements
///      (a 0.5 deg elevation bias is tracked) instead of the ground truth;
///  (b) ISAC range and velocity CRB with the RMS bandwidth / duration;
///  (c) TS 38.214 Table 5.1.3.1-1 spectral efficiency of MCS 17 and 28;
///  (d) hardware distortion is signal-proportional: SINR saturates at
///      1 / kappa^2 at high SNR;
///  (e) an RIS with zero phases reflects specularly, not back to the source;
///  (f) the bundled absorption table is not used within 4 GHz of a line.
class ThzAudit2RegressionTest : public TestCase
{
  public:
    ThzAudit2RegressionTest()
        : TestCase("Audit 2: EKF azimuth wrap, CRB, MCS table, HW distortion, RIS specular, LUT lines")
    {
    }

  private:
    void DoRun() override
    {
        // (a) UE on the equator at x; satellite 600 km up, offset west and
        // north, flying east: its azimuth passes through north.
        const double re = 6371e3;
        Ptr<ConstantPositionMobilityModel> ue = CreateObject<ConstantPositionMobilityModel>();
        ue->SetPosition(Vector(re, 0.0, 0.0));
        Ptr<ConstantVelocityMobilityModel> sat = CreateObject<ConstantVelocityMobilityModel>();
        sat->SetPosition(Vector(re + 600e3, -300e3, 400e3));
        sat->SetVelocity(Vector(0.0, 7000.0, 0.0));
        Ptr<ThzNtnBeamTracking> bt = CreateObject<ThzNtnBeamTracking>();
        bt->SetAttribute("TrackingMode", StringValue("EKF"));
        bt->SetAttribute("MeasurementNoise", DoubleValue(0.05));
        bt->SetSatelliteMobility(sat);
        bt->SetUeMobility(ue);
        double maxAzErr = 0.0;
        double lastElErr = 0.0;
        double azFirst = 0.0;
        double azLast = 0.0;
        for (int k = 0; k <= 900; ++k)
        {
            Simulator::Schedule(MilliSeconds(100 * k), [&, k]() {
                const auto truth = bt->PredictFromMobility();
                const double t = Simulator::Now().GetSeconds();
                const double measEl = truth.first + 0.5; // biased elevation sensor
                if (k == 0)
                {
                    azFirst = truth.second;
                    bt->Initialize(measEl, truth.second, 0.0, 0.0);
                    return;
                }
                bt->UpdateMeasurement(measEl, truth.second, 20.0, t);
                const auto est = bt->PredictBeamDirection(t);
                double dAz = std::fmod(est.second - truth.second + 540.0, 360.0) - 180.0;
                if (k > 50)
                {
                    maxAzErr = std::max(maxAzErr, std::abs(dAz));
                }
                lastElErr = est.first - truth.first;
                azLast = truth.second;
            });
        }
        Simulator::Run();
        Simulator::Destroy();
        NS_TEST_ASSERT_MSG_GT(azFirst, 270.0, "pass starts north-west");
        NS_TEST_ASSERT_MSG_LT(azLast, 90.0, "and ends north-east: it crossed north");
        NS_TEST_ASSERT_MSG_LT(maxAzErr, 0.5, "azimuth innovation wraps across 0/360 deg");
        NS_TEST_ASSERT_MSG_EQ_TOL(lastElErr, 0.5, 0.1,
                                  "the estimate follows the (biased) measurements, not the truth");

        // (b) CRB: sqrt(3) c / (2 pi B sqrt(2 SNR)) and sqrt(3) lambda / (2 pi T sqrt(2 SNR)).
        Ptr<ThzNtnIsac> isac = CreateObject<ThzNtnIsac>();
        const double c = 299792458.0;
        NS_TEST_ASSERT_MSG_EQ_TOL(isac->ComputeCramerRaoBound_range(100.0, 1e9),
                                  std::sqrt(3.0) * c / (2.0 * M_PI * 1e9 * std::sqrt(200.0)),
                                  1e-9, "range CRB with the RMS bandwidth B/sqrt(12)");
        NS_TEST_ASSERT_MSG_EQ_TOL(isac->ComputeCramerRaoBound_velocity(100.0, 300e9, 1e-3),
                                  std::sqrt(3.0) * (c / 300e9) / (2.0 * M_PI * 1e-3 * std::sqrt(200.0)),
                                  1e-12, "velocity CRB with the RMS duration T/sqrt(12)");

        // (h) ISAC processing gain and its consistent use. 1 ms dwell, 10 GHz:
        // no migration -> 10 log10(T B) = 70 dB; at 100 m/s the CPI is
        // limited to dR / v = 1.5 cm / 100 m/s = 150 us (61.76 dB coherent)
        // and the 6.67 CPIs add 5 log10(6.67) = 4.12 dB non-coherently.
        {
            Ptr<ThzNtnIsac> rad = CreateObject<ThzNtnIsac>();
            rad->SetAttribute("IntegrationTime_s", DoubleValue(1e-3));
            NS_TEST_ASSERT_MSG_EQ_TOL(rad->ComputeIntegrationGain_dB(10e9), 70.0, 1e-9,
                                      "coherent over the whole dwell");
            rad->SetAttribute("TargetRadialSpeed_m_s", DoubleValue(100.0));
            const double tc = c / 2e10 / 100.0;
            NS_TEST_ASSERT_MSG_EQ_TOL(rad->ComputeIntegrationGain_dB(10e9),
                                      10.0 * std::log10(tc * 10e9) + 5.0 * std::log10(1e-3 / tc),
                                      1e-9, "range-migration limited CPI + non-coherent");
            // The max detection range and the sensing result use the same SNR:
            // at the max range for 13 dB the detector sees 13 dB.
            Ptr<ThzNtnPhySat> rphy = CreateObject<ThzNtnPhySat>();
            rphy->SetCenterFrequency(300e9);
            rphy->SetBandwidth(10e9);
            rphy->SetTxPower(30.0);
            rad->SetPhy(rphy);
            rad->SetIsacMode(SENSING_ONLY);
            const double rMax = rad->ComputeMaxDetectionRange_km(1.0, 13.0) * 1e3;
            NS_TEST_ASSERT_MSG_GT(rMax, 100.0, "a 1 m2 target is visible beyond 100 m");
            NS_TEST_ASSERT_MSG_EQ_TOL(rad->PerformSensing(nullptr, rMax, 1.0).snr_dB, 13.0, 0.01,
                                      "sensing SNR at the max range equals the threshold");
            // The noise figure of the PHY enters the per-sample SNR.
            const double s10 = rad->ComputeRadarSnr_dB(300e9, 30.0, 70.0, 1e3, 1.0, 10e9);
            rphy->SetNoiseFigure(0.0);
            NS_TEST_ASSERT_MSG_EQ_TOL(rad->ComputeRadarSnr_dB(300e9, 30.0, 70.0, 1e3, 1.0, 10e9) - s10,
                                      10.0, 1e-9, "10 dB PHY noise figure in the radar equation");
        }

        // (c) and (d) on a satellite PHY without an AMC model.
        Ptr<ThzNtnPhySat> phy = CreateObject<ThzNtnPhySat>();
        NS_TEST_ASSERT_MSG_EQ_TOL(phy->GetSpectralEfficiencyFromMcs(17), 2.5664, 1e-9, "MCS 17");
        NS_TEST_ASSERT_MSG_EQ_TOL(phy->GetSpectralEfficiencyFromMcs(28), 5.5547, 1e-9, "MCS 28");
        Ptr<ThzNtnHardwareImpairments> hw = CreateObject<ThzNtnHardwareImpairments>();
        phy->SetHardwareImpairments(hw);
        Ptr<SpectrumValue> noise = phy->CreateNoisePsd();
        Ptr<SpectrumValue> rx = Create<SpectrumValue>(noise->GetSpectrumModel());
        *rx = *noise;
        *rx *= 1e6; // 60 dB SNR
        const double kappa = hw->ComputeEvmTotal();
        const double sinr = phy->ComputeSinrFromSpectrum(rx, noise, nullptr);
        NS_TEST_ASSERT_MSG_EQ_TOL(sinr, -10.0 * std::log10(1e-6 + kappa * kappa), 0.05,
                                  "SINR saturates at 1/kappa^2 (distortion scales with the signal)");

        // (e) zero phases: the panel is a mirror.
        Ptr<ThzNtnRis> ris = CreateObject<ThzNtnRis>();
        ris->SetAttribute("PhaseModel", StringValue("CONTINUOUS"));
        ris->Configure(16, 16, 300e9, RisDeployment::GROUND);
        ris->SetPhaseProfile(std::vector<double>(256, 0.0));
        const double specular = ris->ComputeRisGain_dB(30.0, 0.0, 30.0, 180.0);
        const double retro = ris->ComputeRisGain_dB(30.0, 0.0, 30.0, 0.0);
        NS_TEST_ASSERT_MSG_EQ_TOL(specular, ris->ComputeRisGain_dB(0.0, 0.0, 0.0, 0.0), 1e-6,
                                  "specular reflection at full array gain");
        NS_TEST_ASSERT_MSG_LT(retro, specular - 20.0, "no coherent retro-reflection");
        ris->ComputeOptimalPhases(30.0, 0.0, 45.0, 90.0);
        NS_TEST_ASSERT_MSG_EQ_TOL(ris->ComputeRisGain_dB(30.0, 0.0, 45.0, 90.0),
                                  10.0 * std::log10(256.0 * 0.8) + 5.0, 1e-6,
                                  "designed beam: 10 log10(N eta) + element gain");

        // (f) the bundled table near the 380.2 GHz water line, from 15 km.
        std::string lut;
        const char* env = std::getenv("THZ_NTN_DATA_DIR");
        for (const std::string& cand :
             {std::string(env && *env ? env : ".") + "/hitran2024-lut-subthz.csv",
              std::string("contrib/thz-ntn/data/hitran2024-lut-subthz.csv")})
        {
            if (std::ifstream(cand).good())
            {
                lut = cand;
                break;
            }
        }
        NS_TEST_ASSERT_MSG_EQ(lut.empty(), false, "bundled LUT found");
        Ptr<ThzNtnMolecularAbsorption> kernel = CreateObject<ThzNtnMolecularAbsorption>();
        Ptr<ThzNtnMolecularAbsorption> table = CreateObject<ThzNtnMolecularAbsorption>();
        NS_TEST_ASSERT_MSG_EQ(table->LoadAtmosphericLut(lut), true, "load");
        NS_TEST_ASSERT_MSG_EQ(table->LutResolvesFrequency(300e9), true, "window: table used");
        NS_TEST_ASSERT_MSG_EQ(table->LutResolvesFrequency(380.2e9), false, "line: kernel used");
        for (double f : {380.2e9, 557.7e9, 300e9})
        {
            const double k = kernel->ComputeSlantPathAbsorption(f, 90.0, 15.0, 600.0);
            const double t = table->ComputeSlantPathAbsorption(f, 90.0, 15.0, 600.0);
            NS_TEST_ASSERT_MSG_EQ_TOL(t, k, 0.02 * k, "table path within 2 % of the kernel");
        }

        // (g) MAC sub-band absorption on the WGS-84 ellipsoid: a terminal on
        // the equator at sea level sees the whole atmosphere (about 9 dB at
        // 300 GHz, zenith), not the 0.18 dB left above 7.1 km, which is
        // where the spherical 6371 km radius put it.
        Ptr<ThzNtnMac> mac = CreateObject<ThzNtnMac>();
        mac->SetMolecularAbsorptionModel(kernel);
        mac->ConfigureResourceGrid(1e9, 1e9, 300e9);
        Ptr<ConstantPositionMobilityModel> gnd = CreateObject<ConstantPositionMobilityModel>();
        gnd->SetPosition(Vector(6378137.0, 0.0, 0.0));
        Ptr<ConstantPositionMobilityModel> leo = CreateObject<ConstantPositionMobilityModel>();
        leo->SetPosition(Vector(6378137.0 + 600e3, 0.0, 0.0));
        mac->UpdateSubBandAvailability(leo, gnd);
        const auto sbs = mac->GetAvailableSubBands(1e9);
        NS_TEST_ASSERT_MSG_EQ(sbs.size(), 1u, "one 1 GHz sub-band at 300 GHz");
        NS_TEST_ASSERT_MSG_EQ_TOL(sbs[0].absorptionLoss_dB,
                                  kernel->ComputeAbsorptionLoss_dB(300e9, 600e3, 600.0, 0.0, 90.0),
                                  0.01, "sea-level terminal: full-atmosphere absorption");
        NS_TEST_ASSERT_MSG_GT(sbs[0].absorptionLoss_dB, 5.0, "not the 7 km residual");
    }
};

class ThzNtnInDepthTestSuite : public TestSuite
{
  public:
    ThzNtnInDepthTestSuite()
        : TestSuite("thz-ntn-indepth", Type::UNIT)
    {
        AddTestCase(new ThzDvbS2TableAcmTest, Duration::QUICK);
        AddTestCase(new ThzPacketLinkSgp4PassTest, Duration::QUICK);
        AddTestCase(new ThzPointingStatisticsTest, Duration::QUICK);
        AddTestCase(new ThzHardwareCeilingTest, Duration::QUICK);
        AddTestCase(new ThzBeamTrackingEkfTest, Duration::QUICK);
        AddTestCase(new ThzAudit2RegressionTest, Duration::QUICK);
        AddTestCase(new ThzMacAbsorptionAwareTest, Duration::QUICK);
        AddTestCase(new ThzIslRingSgp4Test, Duration::QUICK);
    }
};

static ThzNtnInDepthTestSuite g_thzNtnInDepthTestSuite;
