/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-only
 * Author: Muhammad Uzair
 *
 * Physics regression cases with absolute reference values. Every expected
 * number below was computed outside the module (closed form or a separate
 * script that re-implements the Recommendation), and the computation is
 * stated next to the assertion.
 */

#include "ns3/constant-position-mobility-model.h"
#include "ns3/constant-velocity-mobility-model.h"
#include "ns3/core-module.h"
#include "ns3/test.h"
#include "ns3/thz-ntn-cloud-attenuation.h"
#include "ns3/thz-ntn-free-space-loss.h"
#include "ns3/thz-ntn-isl-channel.h"
#include "ns3/thz-ntn-itu-recommendations.h"
#include "ns3/thz-ntn-link-budget.h"
#include "ns3/thz-ntn-molecular-absorption.h"
#include "ns3/thz-ntn-pointing-error.h"
#include "ns3/thz-ntn-propagation-loss-model.h"
#include "ns3/thz-ntn-scintillation.h"
#include "ns3/thz-ntn-spectrum.h"
#include "ns3/thz-ntn-weather-attenuation.h"

#include <cmath>
#include <vector>

using namespace ns3;

namespace
{

Ptr<ConstantPositionMobilityModel>
PosAt(double x, double y, double z)
{
    Ptr<ConstantPositionMobilityModel> m = CreateObject<ConstantPositionMobilityModel>();
    m->SetPosition(Vector(x, y, z));
    return m;
}

/// Cloud above 200 GHz, scintillation frequency term and time percentage
/// factor, circular-polarization alpha.
class ThzNtnItuFormulaRegressionTest : public TestCase
{
  public:
    ThzNtnItuFormulaRegressionTest()
        : TestCase("Regression: P.840 above 200 GHz, P.618 scintillation, P.838 circular alpha")
    {
    }

  private:
    void DoRun() override
    {
        // P.840-9 double-Debye K_l(f, 273.75 K) times the eq. (13) correction
        // held at its 200 GHz value 1.0172610:
        //   K_l(300) = 14.376839 -> 14.624997, K_l(850) = 31.861001 -> 32.410954.
        // The unheld correction gave 14.256 at 300 GHz and 0 at 850 GHz.
        NS_TEST_ASSERT_MSG_EQ_TOL(itu::P840CloudMassAbsorptionCoefficient(300.0),
                                  14.624997,
                                  2e-3,
                                  "K_L at 300 GHz");
        NS_TEST_ASSERT_MSG_EQ_TOL(itu::P840CloudMassAbsorptionCoefficient(850.0),
                                  32.410954,
                                  4e-3,
                                  "K_L at 850 GHz must not vanish");

        // P.618-13 Sec. 2.4.1, point receiver (g = 1), defaults T = 293 K and
        // RH = 50 %: e_s = 6.1121 exp(17.502 t / (240.97 + t)) with
        // t = 19.85 C, e = 0.5 e_s, N_wet = 72 e / T + 3.75e5 e / T^2 = 53.4208,
        // sigma_ref = 3.6e-3 + 1e-4 N_wet = 8.94208e-3 dB,
        // sigma = sigma_ref * 300^(7/12) / sin(30 deg)^1.2 = 0.57235 dB.
        // Normalizing the frequency to 4 GHz gave 0.25495 dB.
        Ptr<ThzNtnScintillation> sc = CreateObject<ThzNtnScintillation>();
        sc->SetAntennaDiameter(0.0);
        const double sigma = sc->ComputeAmplitudeScintillation_dB(300e9, 30.0);
        NS_TEST_ASSERT_MSG_EQ_TOL(sigma, 0.57235, 5e-4, "sigma at 300 GHz, 30 deg");
        // Step 9: a(p) = -0.061 L^3 + 0.072 L^2 - 1.71 L + 3.0 with
        // L = log10(0.1) = -1 gives 0.061 + 0.072 + 1.71 + 3.0 = 4.843.
        NS_TEST_ASSERT_MSG_EQ_TOL(sc->ComputeScintillationFadeDepth_dB(300e9, 30.0, 0.1) / sigma,
                                  4.843,
                                  1e-6,
                                  "a(0.1 %) of P.618 step 9");

        // P.838-3 eqs. (4), (5) at 20 GHz, circular: with the Table values
        // k_H = 0.09164, alpha_H = 1.0568, k_V = 0.09611, alpha_V = 0.9847,
        // k = 0.093877 and alpha = (k_H a_H + k_V a_V) / (2 k) = 1.019878.
        // The arithmetic mean of alpha_H and alpha_V is 1.020736.
        const auto ka = itu::Itu838RainModel::GetKAlpha(20e9, itu::Polarization::circular);
        NS_TEST_ASSERT_MSG_EQ_TOL(ka.first, 0.093877, 2e-5, "k, circular, 20 GHz");
        NS_TEST_ASSERT_MSG_EQ_TOL(ka.second, 1.019878, 2e-5, "alpha, circular, 20 GHz");
    }
};

/// Packet-path rain is P.618 and stops at the lower-end altitude.
class ThzNtnRainPathRegressionTest : public TestCase
{
  public:
    ThzNtnRainPathRegressionTest()
        : TestCase("Regression: packet-path rain is P.618-13 and is bounded by the lower end")
    {
    }

  private:
    void DoRun() override
    {
        // P.618-13 Sec. 2.2.1.1 steps 1 to 9 re-implemented in a script with
        // P.838-3 circular coefficients, h_R = 3.5 km, sea-level station,
        // latitude 45 deg, 30 deg elevation, 25 mm/h:
        //   30 GHz: gamma_R = 4.7006 dB/km, r = 0.7245, v = 1.2489,
        //           L_E = 6.3339 km, A = 29.773 dB
        //   300 GHz: gamma_R = 12.2923 dB/km, r = 0.9913, v = 1.4619,
        //           L_E = 10.1444 km, A = 124.698 dB
        // The former terrestrial path reduction gave 26.2 and 68.7 dB.
        Ptr<ThzNtnWeatherAttenuation> w = CreateObject<ThzNtnWeatherAttenuation>();
        NS_TEST_ASSERT_MSG_EQ_TOL(w->ComputeRainAttenuation_dB(30e9, 30.0, 25.0),
                                  29.773,
                                  0.02,
                                  "P.618 rain at 30 GHz");
        NS_TEST_ASSERT_MSG_EQ_TOL(w->ComputeRainAttenuation_dB(300e9, 30.0, 25.0),
                                  124.698,
                                  0.05,
                                  "P.618 rain at 300 GHz");
        // A lower end above the 3.5 km rain height sees no rain.
        NS_TEST_ASSERT_MSG_EQ(w->ComputeRainAttenuation_dB(300e9, 30.0, 25.0, 20.0),
                              0.0,
                              "no rain above the rain height");

        // Same through the packet-path loss model, flat frame, zenith path.
        // Ground end at z = 0: 77.904 dB (same script, 90 deg elevation).
        // HAPS end at z = 20 km: 0 dB; it used to be charged the full column.
        Ptr<ThzNtnPropagationLossModel> pl = CreateObject<ThzNtnPropagationLossModel>();
        pl->SetFrequency(300e9);
        pl->SetRainRate(25.0);
        pl->SetAttribute("ApparentElevation", BooleanValue(false));
        pl->CalcRxPower(0.0, PosAt(0, 0, 0), PosAt(0, 0, 550e3));
        NS_TEST_ASSERT_MSG_EQ_TOL(pl->GetLastRainDb(), 77.904, 0.05, "zenith rain from the ground");
        pl->CalcRxPower(0.0, PosAt(0, 0, 20e3), PosAt(0, 0, 550e3));
        NS_TEST_ASSERT_MSG_EQ(pl->GetLastRainDb(), 0.0, "a 20 km HAPS is above the rain");
    }
};

/// Link-budget presets at their own carrier, ECEF elevation and altitude.
class ThzNtnLinkBudgetGeometryRegressionTest : public TestCase
{
  public:
    ThzNtnLinkBudgetGeometryRegressionTest()
        : TestCase("Regression: link-budget preset frequency, ECEF elevation and altitude")
    {
    }

  private:
    void DoRun() override
    {
        const double a = 6378137.0; // WGS-84 equatorial radius (m)
        Ptr<ThzNtnLinkBudget> lb = CreateObject<ThzNtnLinkBudget>();

        // ISL preset, 1000 km apart, DefaultFrequency left at 225 GHz:
        // FSPL = 20 log10(4 pi d f / c) = 201.990 dB at 300 GHz
        // (199.491 dB at 225 GHz, which the preset used to return).
        auto isl = lb->ComputeIslBudget(PosAt(a + 550e3, 0, 0), PosAt(a + 550e3, 1000e3, 0), 300e9);
        NS_TEST_ASSERT_MSG_EQ_TOL(isl.fspl_dB, 201.990, 0.01, "ISL preset uses its freqHz");

        // ECEF ground site on the equator at sea level and a satellite placed
        // at exactly 10 deg elevation, d = 1500 km along (sin el) up +
        // (cos el) east: sat = (a + d sin 10, d cos 10, 0). The former
        // 90 deg minus nadir angle returned 22.545 deg for this pair.
        const double d = 1500e3;
        const double el = 10.0 * M_PI / 180.0;
        Ptr<MobilityModel> gnd = PosAt(a, 0, 0);
        Ptr<MobilityModel> sat = PosAt(a + d * std::sin(el), d * std::cos(el), 0);
        auto r = lb->ComputeLinkBudget(sat, gnd, 30.0, 40.0, 40.0, 1e9, 8.0, 300e9);
        NS_TEST_ASSERT_MSG_EQ_TOL(r.elevationDeg, 10.0, 1e-6, "ECEF elevation");
        // FSPL at 1500 km: 201.990 + 20 log10(1.5) = 205.512 dB at 300 GHz,
        // and 195.370 + 3.522 = 198.892 dB at the 140 GHz of the D-band preset.
        NS_TEST_ASSERT_MSG_EQ_TOL(r.fspl_dB, 205.512, 0.01, "explicit-frequency overload");
        NS_TEST_ASSERT_MSG_EQ_TOL(lb->ComputeDbandLeoBudget(sat, gnd).fspl_dB,
                                  198.892,
                                  0.01,
                                  "D-band preset runs at 140 GHz");

        // ECEF altitude: a sea-level equatorial site has |r| = 6378.137 km. A
        // spherical |r| - 6371 km starts the gas integral at +7.14 km and
        // returns 0.18 dB of zenith loss at 300 GHz; the WGS-84 altitude is 0
        // and the P.676-13 zenith loss is about 9.0 dB (mean annual global).
        Ptr<ThzNtnMolecularAbsorption> gas = CreateObject<ThzNtnMolecularAbsorption>();
        Ptr<ThzNtnFreeSpaceLoss> fsl = CreateObject<ThzNtnFreeSpaceLoss>();
        fsl->SetMolecularAbsorptionModel(gas);
        fsl->EnableMolecularAbsorption(true);
        fsl->GetFsldB(gnd, PosAt(a + 550e3, 0, 0), 300e9);
        const double zen = fsl->GetLastMolecularAbsorption_dB();
        NS_TEST_ASSERT_MSG_GT(zen, 8.0, "zenith gas from an ECEF sea-level site");
        NS_TEST_ASSERT_MSG_LT(zen, 10.0, "zenith gas from an ECEF sea-level site");
        NS_TEST_ASSERT_MSG_EQ_TOL(zen,
                                  gas->ComputeAbsorptionLoss_dB(300e9, 550e3, 0.0, 550.0, 90.0),
                                  0.01 * zen,
                                  "and equal to the engine from 0 km");
    }
};

/// ISL Doppler sign, refraction term of the pointing error, window table.
class ThzNtnDopplerPointingWindowRegressionTest : public TestCase
{
  public:
    ThzNtnDopplerPointingWindowRegressionTest()
        : TestCase("Regression: ISL Doppler sign, P.834 pointing refraction, window table")
    {
    }

  private:
    void DoRun() override
    {
        // Two satellites 1000 km apart closing at 7.5 km/s, 300 GHz:
        // f_d = +f v / c = 300e9 * 7500 / 299792458 = +7 505 192 Hz.
        Ptr<ConstantVelocityMobilityModel> sa = CreateObject<ConstantVelocityMobilityModel>();
        sa->SetPosition(Vector(7.0e6, 0, 0));
        sa->SetVelocity(Vector(0, 0, 0));
        Ptr<ConstantVelocityMobilityModel> sb = CreateObject<ConstantVelocityMobilityModel>();
        sb->SetPosition(Vector(8.0e6, 0, 0));
        sb->SetVelocity(Vector(-7500.0, 0, 0));
        Ptr<ThzNtnIslChannel> isl = CreateObject<ThzNtnIslChannel>();
        isl->SetAttribute("Frequency", DoubleValue(300e9));
        NS_TEST_ASSERT_MSG_EQ_TOL(isl->ComputeRelativeDoppler_Hz(sa, sb),
                                  7505192.0,
                                  2.0,
                                  "closing satellites give a positive Doppler shift");

        // Refraction term at 10 deg: P.834-9 eq. (14), sea level,
        // tau = 1 / (1.728 + 0.5411 * 10 + 0.03723 * 100) = 0.092064 deg, of
        // which 10 % is the residual: 0.0092064 deg. The terms are
        // RSS-combined, so the term is recovered from the totals with the
        // refraction switched on and off. The former expression gave 5.3e-4.
        Ptr<ThzNtnPointingError> on = CreateObject<ThzNtnPointingError>();
        on->SetAttribute("EnableAtmosphericRefraction", BooleanValue(true));
        Ptr<ThzNtnPointingError> off = CreateObject<ThzNtnPointingError>();
        off->SetAttribute("EnableAtmosphericRefraction", BooleanValue(false));
        const double eOn = on->ComputePointingError_deg(10.0, 7.5);
        const double eOff = off->ComputePointingError_deg(10.0, 7.5);
        NS_TEST_ASSERT_MSG_EQ_TOL(std::sqrt(eOn * eOn - eOff * eOff),
                                  0.0092064,
                                  1e-6,
                                  "refraction residual at 10 deg");

        // Window table: computed by the gas engine, not tabulated. Zenith
        // loss at the window centers from an independent P.676-13 script
        // (mean annual global atmosphere): 1.64 dB at 140 GHz and 15.9 dB at
        // 340 GHz. The table used to carry 1.2 and 4.8 dB.
        const auto win = ThzNtnSpectrum::GetStandardWindows();
        NS_TEST_ASSERT_MSG_EQ(win.size(), 5u, "five windows");
        Ptr<ThzNtnMolecularAbsorption> gas = CreateObject<ThzNtnMolecularAbsorption>();
        for (const auto& w : win)
        {
            const double center =
                gas->ComputeSlantPathAbsorption(w.centerFreqGHz * 1e9, 90.0, 0.0, 100.0);
            NS_TEST_ASSERT_MSG_GT(w.maxZenithAttenuation_dB + 1e-9, center, "worst in-band sample");
            NS_TEST_ASSERT_MSG_GT(w.peakTransmittance + 1e-12,
                                  std::pow(10.0, -center / 10.0),
                                  "best in-band sample");
            NS_TEST_ASSERT_MSG_LT(w.peakTransmittance, 1.0, "a transmittance");
        }
        NS_TEST_ASSERT_MSG_GT(win[0].maxZenithAttenuation_dB, 1.5, "140 GHz window");
        NS_TEST_ASSERT_MSG_LT(win[0].maxZenithAttenuation_dB, 3.0, "140 GHz window");
        NS_TEST_ASSERT_MSG_GT(win[2].maxZenithAttenuation_dB, 15.0, "340 GHz window");
        NS_TEST_ASSERT_MSG_LT(win[2].peakTransmittance, 0.1, "340 GHz transmittance");
        NS_TEST_ASSERT_MSG_EQ(win[4].suitableForSatGround, false, "460 GHz is not viable");
    }
};

/// ISL Earth blockage and grazing flag, window transmittance off zenith,
/// scintillation extrapolation counter.
class ThzNtnIslBlockageWindowRegressionTest : public TestCase
{
  public:
    ThzNtnIslBlockageWindowRegressionTest()
        : TestCase("Regression: ISL Earth blockage, window transmittance, scintillation range")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<ThzNtnFreeSpaceLoss> fsl = CreateObject<ThzNtnFreeSpaceLoss>();
        // Two satellites on opposite sides of the Earth (radius 7000 km): the
        // chord passes through the geocenter. FSPL alone at 14000 km and
        // 300 GHz is 20 log10(4 pi 1.4e7 3e11 / c) = 224.9 dB; the blocked ray
        // adds kIslBlockedLossDb on top.
        const double blocked = fsl->GetFsldB(PosAt(7.0e6, 0, 0), PosAt(-7.0e6, 0, 0), 300e9);
        NS_TEST_ASSERT_MSG_EQ(fsl->GetIslEarthBlockedCount(), 1u, "Earth-blocked ISL counted");
        NS_TEST_ASSERT_MSG_GT(blocked,
                              fsl->GetLastBaseFspl_dB() + ThzNtnFreeSpaceLoss::kIslBlockedLossDb -
                                  1e-6,
                              "blocked ray carries the blockage loss");
        // Tangent height 50 km: endpoints at x = Re + 50 km, y = +-2000 km
        // (about 355 km altitude each), ray clear of the Earth but inside the
        // atmosphere.
        const double re = 6378137.0;
        fsl->GetFsldB(PosAt(re + 50e3, -2.0e6, 0), PosAt(re + 50e3, 2.0e6, 0), 300e9);
        NS_TEST_ASSERT_MSG_EQ(fsl->GetIslGrazingCount(), 1u, "grazing ISL counted");
        NS_TEST_ASSERT_MSG_EQ(fsl->GetIslEarthBlockedCount(), 1u, "grazing is not blocked");
        // Clear cross-plane pair: neither counter moves.
        fsl->GetFsldB(PosAt(6.921e6, 0, 0), PosAt(6.921e6, 6.0e5, 0), 300e9);
        NS_TEST_ASSERT_MSG_EQ(fsl->GetIslGrazingCount() + fsl->GetIslEarthBlockedCount(),
                              2u,
                              "a clear ISL is neither blocked nor grazing");

        // Window transmittance: T(el) = T_zenith^(1 / sin el) for a frequency
        // inside the window (same best-case sample at every elevation).
        Ptr<ThzNtnSpectrum> sp = CreateObject<ThzNtnSpectrum>();
        const auto win = ThzNtnSpectrum::GetStandardWindows();
        const double t90 = sp->GetWindowTransmittance(140.0, 90.0);
        NS_TEST_ASSERT_MSG_EQ_TOL(t90, win[0].peakTransmittance, 1e-12, "zenith value");
        NS_TEST_ASSERT_MSG_EQ_TOL(sp->GetWindowTransmittance(140.0, 30.0),
                                  std::pow(win[0].peakTransmittance, 2.0),
                                  1e-12,
                                  "30 deg: twice the zenith optical depth");

        // Scintillation: P.618-13 Sec. 2.4.1 is validated to about 20 GHz.
        Ptr<ThzNtnScintillation> sc = CreateObject<ThzNtnScintillation>();
        sc->ComputeAmplitudeScintillation_dB(12e9, 30.0);
        NS_TEST_ASSERT_MSG_EQ(sc->GetExtrapolatedEvaluations(), 0u, "12 GHz is in range");
        sc->ComputeAmplitudeScintillation_dB(300e9, 30.0);
        NS_TEST_ASSERT_MSG_EQ(sc->GetExtrapolatedEvaluations(), 1u, "300 GHz is extrapolated");
    }
};

} // namespace

std::vector<TestCase*>
MakeThzNtnPhysicsRegressionTests()
{
    return {new ThzNtnItuFormulaRegressionTest,
            new ThzNtnRainPathRegressionTest,
            new ThzNtnLinkBudgetGeometryRegressionTest,
            new ThzNtnDopplerPointingWindowRegressionTest,
            new ThzNtnIslBlockageWindowRegressionTest};
}
