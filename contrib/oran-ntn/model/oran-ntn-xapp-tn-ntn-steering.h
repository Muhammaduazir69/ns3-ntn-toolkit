/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-only
 * Author: Muhammad Uzair
 *
 * TN-NTN Traffic Steering xApp - Terrestrial/Satellite traffic routing
 *
 * Steers UE traffic between terrestrial (TN) and non-terrestrial (NTN)
 * networks based on coverage, capacity, latency, and QoS requirements.
 * Implements multi-criteria decision making with A1 policy guidance
 * for optimal network selection.
 *
 * Scenarios:
 *   - Urban: TN primary, NTN for coverage gaps / overload
 *   - Rural: NTN primary, TN when available
 *   - Maritime/Aviation: NTN only
 *   - Emergency: NTN backup when TN infrastructure fails
 */

#ifndef ORAN_NTN_XAPP_TN_NTN_STEERING_H
#define ORAN_NTN_XAPP_TN_NTN_STEERING_H

#include "oran-ntn-xapp-base.h"

#include <limits>
#include <map>
#include <vector>

namespace ns3
{

/**
 * \brief UE network selection state
 */
enum class NetworkSelection : uint8_t
{
    TERRESTRIAL = 0,
    SATELLITE = 1,
    DUAL_CONNECTED = 2,    //!< Simultaneous TN+NTN (split bearer)
};

/**
 * \ingroup oran-ntn
 * \brief TN-NTN Traffic Steering xApp
 */
class OranNtnXappTnNtnSteering : public OranNtnXappBase
{
  public:
    static TypeId GetTypeId();
    OranNtnXappTnNtnSteering();
    ~OranNtnXappTnNtnSteering() override;

    // ---- Configuration ----
    void SetSteeringMode(const std::string& mode);
        // "latency-optimal", "throughput-optimal", "reliability-optimal", "cost-optimal"
    void SetTnPreferenceFactor(double factor);  //!< 0-1, higher = prefer TN
    void SetNtnLatencyPenalty(double ms);        //!< Extra latency from NTN
    void SetMinSinrForTn(double dB);
    void SetMinSinrForNtn(double dB);

    // ---- Query ----
    NetworkSelection GetUeNetworkSelection(uint32_t ueId) const;
    double GetTnTrafficFraction() const;
    double GetNtnTrafficFraction() const;

    // ---- Metrics ----
    struct SteeringMetrics
    {
        uint32_t tnToNtnSwitches;
        uint32_t ntnToTnSwitches;
        uint32_t dualConnSetups;
        double avgTnUtilization;
        double avgNtnUtilization;
        double avgSteeredLatency_ms;
        double avgSteeredThroughput_Mbps;
        uint32_t coverageGapEvents;
    };

    SteeringMetrics GetSteeringMetrics() const;

    TracedCallback<uint32_t, uint8_t, uint8_t> m_steeringDecision;
    //!< ueId, oldNetwork, newNetwork

  protected:
    void ProcessKpmReport(const E2KpmReport& report) override;
    void DecisionCycle() override;
    E2Subscription GetRequiredSubscription() const override;

  private:
    struct UeSteeringState
    {
        NetworkSelection currentNetwork = NetworkSelection::SATELLITE; // NTN default
        double tnSinr = -999.0;     // Mark as no-data initially
        double ntnSinr = -999.0;
        double tnLoad = 0.0;
        double ntnLoad = 0.0;
        double tnThroughput = 0.0;
        double ntnThroughput = 0.0;
        /// Time-to-exit of the NTN cell from the latest NTN report (s); NaN = none.
        double ntnTte = std::numeric_limits<double>::quiet_NaN();
        uint32_t tnGnbId = 0;  //!< TN cell of the latest TN report (0 = none)
        uint32_t ntnGnbId = 0; //!< NTN cell of the latest NTN report (0 = none)
        uint8_t sliceId = 0;
        Time lastSwitchTime = Time(0);
    };

    NetworkSelection ComputeOptimalNetwork(uint32_t ueId,
                                            const UeSteeringState& state) const;
    double ComputeSteeringScore(const UeSteeringState& state,
                                 NetworkSelection candidate) const;

    std::map<uint32_t, UeSteeringState> m_ueSteeringStates;

    // Configuration
    std::string m_steeringMode;
    double m_tnPreferenceFactor;
    double m_ntnLatencyPenalty;
    double m_minSinrTn;
    double m_minSinrNtn;
    double m_expectedRateBwMhz{20.0}; //!< bandwidth for the SINR-derived expected rate

    /// Measured rate when the report carries one, else the expected rate of the
    /// cell from its SINR: B log2(1 + SINR), capped at the TS 38.214 Table
    /// 5.1.3.1-2 maximum spectral efficiency (7.4063 b/s/Hz, 256QAM 948/1024).
    double RateOf(const E2KpmReport& r) const;

    SteeringMetrics m_steeringMetrics;
};

} // namespace ns3

#endif // ORAN_NTN_XAPP_TN_NTN_STEERING_H
