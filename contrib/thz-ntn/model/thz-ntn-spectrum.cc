/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-only
 * Author: Muhammad Uzair
 *
 * THz-NTN Spectrum Model -- Atmospheric Window Identification
 */

#include "thz-ntn-spectrum.h"

#include "thz-ntn-molecular-absorption.h"

#include <ns3/log.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("ThzNtnSpectrum");
NS_OBJECT_ENSURE_REGISTERED(ThzNtnSpectrum);

TypeId
ThzNtnSpectrum::GetTypeId()
{
    static TypeId tid = TypeId("ns3::ThzNtnSpectrum")
                            .SetParent<Object>()
                            .SetGroupName("ThzNtn")
                            .AddConstructor<ThzNtnSpectrum>();
    return tid;
}

ThzNtnSpectrum::ThzNtnSpectrum()
{
    NS_LOG_FUNCTION(this);
    InitWindowDatabase();
}

ThzNtnSpectrum::~ThzNtnSpectrum()
{
    NS_LOG_FUNCTION(this);
}

void
ThzNtnSpectrum::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_windows.clear();
    Object::DoDispose();
}

void
ThzNtnSpectrum::InitWindowDatabase()
{
    NS_LOG_FUNCTION(this);
    m_windows = GetStandardWindows();
}

std::vector<ThzNtnSpectrum::AtmosphericWindow>
ThzNtnSpectrum::GetStandardWindows()
{
    // Five candidate transmission windows for satellite-ground THz links.
    // The center frequencies and nominal bandwidths are design choices. The
    // attenuation and transmittance columns are NOT tabulated: they are
    // computed once, on first use, by the module's own gaseous engine
    // (ThzNtnMolecularAbsorption, ITU-R P.676-13 Annex 1 line-by-line on the
    // ITU-R P.835-6 Sec. 1.1 mean annual global reference atmosphere, zenith
    // path from sea level to 100 km), sampled at the lower edge, the center
    // and the upper edge of each window:
    //   maxZenithAttenuation_dB = largest of the three samples,
    //   peakTransmittance       = 10^(-smallest of the three / 10),
    //   suitableForSatGround    = maxZenithAttenuation_dB <= 20 dB (20 dB at
    //                             zenith is already 40 dB at 30 deg elevation).
    // An earlier revision carried hand-written values (1.2, 2.5, 4.8, 6.5,
    // 8.2 dB) attributed to HITRAN simulations; the engine gives about 1.6,
    // 4.3, 15.9, 30.4 and 76.7 dB at the five centers.
    static const std::vector<AtmosphericWindow> cached = []() {
        struct Nominal
        {
            double centerGHz;
            double bandwidthGHz;
        };
        // 140 GHz D-band, 220 GHz, 340 GHz, 410 GHz, 460 GHz.
        const Nominal nominal[] = {{140.0, 20.0},
                                   {220.0, 30.0},
                                   {340.0, 25.0},
                                   {410.0, 15.0},
                                   {460.0, 10.0}};
        Ptr<ThzNtnMolecularAbsorption> gas = CreateObject<ThzNtnMolecularAbsorption>();
        std::vector<AtmosphericWindow> w;
        for (const auto& n : nominal)
        {
            double aMin = std::numeric_limits<double>::max();
            double aMax = 0.0;
            for (double off : {-0.5, 0.0, 0.5})
            {
                const double fHz = (n.centerGHz + off * n.bandwidthGHz) * 1e9;
                const double a = gas->ComputeSlantPathAbsorption(fHz, 90.0, 0.0, 100.0);
                aMin = std::min(aMin, a);
                aMax = std::max(aMax, a);
            }
            w.push_back({n.centerGHz, n.bandwidthGHz, std::pow(10.0, -aMin / 10.0), aMax, aMax <= 20.0});
        }
        return w;
    }();
    std::vector<AtmosphericWindow> windows = cached;

    return windows;
}

std::vector<ThzNtnSpectrum::AtmosphericWindow>
ThzNtnSpectrum::GetAvailableWindows(double minBandwidthGHz,
                                    double maxAttenuation_dB) const
{
    NS_LOG_FUNCTION(this << minBandwidthGHz << maxAttenuation_dB);

    std::vector<AtmosphericWindow> result;
    for (const auto& w : m_windows)
    {
        if (w.bandwidthGHz >= minBandwidthGHz &&
            w.maxZenithAttenuation_dB <= maxAttenuation_dB &&
            w.suitableForSatGround)
        {
            result.push_back(w);
        }
    }

    NS_LOG_INFO("Found " << result.size() << " windows with BW >= "
                          << minBandwidthGHz << " GHz and atten <= "
                          << maxAttenuation_dB << " dB");
    return result;
}

ThzNtnSpectrum::AtmosphericWindow
ThzNtnSpectrum::GetBestWindow(double requiredBandwidthGHz) const
{
    NS_LOG_FUNCTION(this << requiredBandwidthGHz);

    const AtmosphericWindow* best = nullptr;
    double bestAtten = std::numeric_limits<double>::max();

    // Find the lowest-attenuation window that meets the bandwidth requirement
    for (const auto& w : m_windows)
    {
        if (w.bandwidthGHz >= requiredBandwidthGHz &&
            w.suitableForSatGround &&
            w.maxZenithAttenuation_dB < bestAtten)
        {
            best = &w;
            bestAtten = w.maxZenithAttenuation_dB;
        }
    }

    // Fallback: return window with largest bandwidth
    if (!best)
    {
        NS_LOG_WARN("No window meets bandwidth requirement of "
                    << requiredBandwidthGHz << " GHz; using largest-bandwidth fallback");
        double maxBw = 0.0;
        for (const auto& w : m_windows)
        {
            if (w.bandwidthGHz > maxBw)
            {
                best = &w;
                maxBw = w.bandwidthGHz;
            }
        }
    }

    NS_ASSERT_MSG(best, "Window database is empty");
    NS_LOG_INFO("Best window: " << best->centerFreqGHz << " GHz, BW="
                                << best->bandwidthGHz << " GHz, atten="
                                << best->maxZenithAttenuation_dB << " dB");
    return *best;
}

double
ThzNtnSpectrum::GetWindowTransmittance(double freqGHz, double elevationDeg) const
{
    NS_LOG_FUNCTION(this << freqGHz << elevationDeg);

    // Clamp elevation to avoid singularity at horizon
    double elev = std::max(elevationDeg, 5.0);

    // Find the closest atmospheric window
    const AtmosphericWindow* win = FindClosestWindow(freqGHz);
    if (!win)
    {
        NS_LOG_WARN("No window data available; returning zero transmittance");
        return 0.0;
    }

    // Scale the zenith attenuation of the best in-band sample (the one
    // peakTransmittance is computed from) by 1/sin(elevation). The worst-case
    // column was used here before, so the result mixed the best-case
    // transmittance at zenith with the worst-case growth off zenith.
    double elevRad = elev * M_PI / 180.0;
    const double zenithBest_dB = -10.0 * std::log10(std::max(win->peakTransmittance, 1e-300));
    double slantAtten_dB = zenithBest_dB / std::sin(elevRad);

    // Compute frequency-dependent transmittance scaling
    // Transmittance rolls off away from window centre
    double freqOffset = std::abs(freqGHz - win->centerFreqGHz);
    double halfBw = win->bandwidthGHz / 2.0;
    double freqFactor = 1.0;
    if (freqOffset > halfBw)
    {
        // Outside the window: rapid transmittance drop-off
        double excess = (freqOffset - halfBw) / halfBw;
        freqFactor = std::exp(-2.0 * excess * excess);
    }

    // Convert slant attenuation to transmittance
    double transmittance = freqFactor * std::pow(10.0, -slantAtten_dB / 10.0);

    // Clamp to [0, 1]
    transmittance = std::max(0.0, std::min(1.0, transmittance));

    NS_LOG_DEBUG("Transmittance at " << freqGHz << " GHz, elev=" << elev
                                     << " deg: " << transmittance);
    return transmittance;
}

bool
ThzNtnSpectrum::IsInAtmosphericWindow(double freqGHz) const
{
    NS_LOG_FUNCTION(this << freqGHz);

    for (const auto& w : m_windows)
    {
        double halfBw = w.bandwidthGHz / 2.0;
        if (freqGHz >= (w.centerFreqGHz - halfBw) &&
            freqGHz <= (w.centerFreqGHz + halfBw))
        {
            return true;
        }
    }
    return false;
}

std::string
ThzNtnSpectrum::GetBandName(double freqGHz) const
{
    NS_LOG_FUNCTION(this << freqGHz);

    if (freqGHz >= 110.0 && freqGHz < 140.0)
    {
        return "D_BAND_LOW";
    }
    else if (freqGHz >= 140.0 && freqGHz < 170.0)
    {
        return "D_BAND_HIGH";
    }
    else if (freqGHz >= 170.0 && freqGHz < 220.0)
    {
        return "G_BAND";
    }
    else if (freqGHz >= 220.0 && freqGHz < 325.0)
    {
        return "H_BAND";
    }
    else if (freqGHz >= 100.0 && freqGHz < 300.0)
    {
        // Overlapping classification: general sub-THz
        return "SUB_THZ";
    }
    else if (freqGHz >= 300.0 && freqGHz < 500.0)
    {
        return "THZ_LOW";
    }
    else if (freqGHz >= 500.0 && freqGHz < 1000.0)
    {
        return "THZ_MID";
    }
    else if (freqGHz >= 1000.0 && freqGHz <= 10000.0)
    {
        return "THZ_HIGH";
    }
    else
    {
        return "ISL_ANY";
    }
}

const ThzNtnSpectrum::AtmosphericWindow*
ThzNtnSpectrum::FindClosestWindow(double freqGHz) const
{
    if (m_windows.empty())
    {
        return nullptr;
    }

    const AtmosphericWindow* closest = &m_windows[0];
    double minDist = std::abs(freqGHz - closest->centerFreqGHz);

    for (size_t i = 1; i < m_windows.size(); ++i)
    {
        double dist = std::abs(freqGHz - m_windows[i].centerFreqGHz);
        if (dist < minDist)
        {
            minDist = dist;
            closest = &m_windows[i];
        }
    }
    return closest;
}

} // namespace ns3
