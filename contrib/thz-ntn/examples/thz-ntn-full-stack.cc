/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-only
 * Author: Muhammad Uzair
 *
 * Example: Full THz-NTN Stack Integration Demo
 *
 * Complete scenario combining all THz-NTN module components:
 *   - 2 LEO satellites with THz downlink (225 GHz) and ISL (300 GHz)
 *   - 1 ground terminal with Cassegrain antenna
 *   - Ground-deployed RIS (64x64 elements) assisting downlink
 *   - ISAC debris sensing on Satellite 1
 *   - EKF beam tracking following satellite motion
 *   - MAC layer with DAMC resource allocation
 *
 * Simulates a 30-second scenario and prints aggregate results.
 *
 * Analysis-only example: link budgets / sensing / tracking evaluated over
 * real SGP4 orbital geometry, no packet transmission. Both satellites are
 * slot-0 spacecraft of two ADJACENT planes of a Starlink-class Walker delta
 * shell (72 x 22, 53 deg, 550 km), projected into one local ENU frame, so
 * the downlink elevation profile and the ISL separation come from genuine
 * orbital dynamics rather than the old sin()-shaped pass.
 */

#include "ns3/ntn-dataset-writer.h"
#include <ns3/command-line.h>
#include <ns3/core-module.h>
#include <ns3/mobility-module.h>
#include <ns3/node-container.h>

#include "ns3/ntn-tr38811-mobility-model.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/walker-constellation.h"

#include <cmath>
#include <iomanip>
#include <iostream>

// Forward declarations
namespace ns3
{
class ThzNtnHelper;
class ThzNtnChannelModel;
class ThzNtnPhySat;
class ThzNtnPhyGround;
class ThzNtnLinkBudget;
class ThzNtnIslChannel;
class ThzNtnRis;
class ThzNtnIsac;
class ThzNtnBeamTracking;
class ThzNtnBeamforming;
class ThzNtnAntennaArray;
class ThzNtnMac;
} // namespace ns3

#include "ns3/thz-ntn-helper.h"
#include "ns3/thz-ntn-channel-model.h"
#include "ns3/thz-ntn-phy-sat.h"
#include "ns3/thz-ntn-phy-ground.h"
#include "ns3/thz-ntn-link-budget.h"
#include "ns3/thz-ntn-isl-channel.h"
#include "ns3/thz-ntn-ris.h"
#include "ns3/thz-ntn-isac.h"
#include "ns3/thz-ntn-beam-tracking.h"
#include "ns3/thz-ntn-beamforming.h"
#include "ns3/thz-ntn-antenna-array.h"
#include "ns3/thz-ntn-mac.h"
// Needed for the complete type behind CreateMac()'s defaulted
// Ptr<ThzNtnMolecularAbsorption> argument.
#include "ns3/thz-ntn-molecular-absorption.h"

#include <cstdio>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("ThzNtnFullStack");

/**
 * \brief True elevation / azimuth (deg) and slant range (m) of the satellite
 *        seen from the ground terminal, from the live ENU geometry.
 */
static void
LiveGeometry(const Vector& gnd,
             const Vector& sat,
             double& elevDeg,
             double& azimDeg,
             double& slantRangeM)
{
    const double dx = sat.x - gnd.x;
    const double dy = sat.y - gnd.y;
    const double dz = sat.z - gnd.z;
    const double horiz = std::max(std::sqrt(dx * dx + dy * dy), 1e-3);
    elevDeg = std::atan2(dz, horiz) * 180.0 / M_PI;
    azimDeg = std::fmod(std::atan2(dx, dy) * 180.0 / M_PI + 360.0, 360.0);
    slantRangeM = std::sqrt(dx * dx + dy * dy + dz * dz);
}

int
main(int argc, char* argv[])
{
    std::printf("[analytic-tool] This example drives the module's physics/calibration APIs\n"
                "directly (link budgets, scaling laws, comparisons); it does NOT simulate a\n"
                "packet data plane. For measured end-to-end KPIs on a real radio, see this\n"
                "module's *-traffic / *-real-stack examples.\n\n");
    // ---- Default parameters ----
    double duration = 30.0;                // seconds
    std::string preset = "TeraLink-225GHz";
    double downlinkFreq = 225e9;           // 225 GHz
    double islFreq = 300e9;                // 300 GHz
    // 1 GHz with the 58 dBi (0.45 m) ground reflector below closes the
    // downlink: about +7.8 dB at zenith (EIRP 74.8 dBm, FSPL 194.3 dB, gas
    // 4.4 dB, noise -74 dBm). 10 GHz with a 45 dBi dish gave about -15 dB,
    // below the tracker's -10 dB beam-failure threshold for the whole run.
    double downlinkBw = 1e9;               // 1 GHz
    double islBw = 20e9;                   // 20 GHz
    double altitude = 550.0;               // km
    double debrisRangeKm = 0.5;            // ISAC debris target range

    // ---- Parse command-line arguments ----
    CommandLine cmd(__FILE__);
    cmd.AddValue("duration", "Simulation duration in seconds [default: 30]", duration);
    cmd.AddValue("preset", "Configuration preset [default: TeraLink-225GHz]", preset);
    cmd.AddValue("debrisRangeKm", "ISAC debris target range in km [default: 0.5]",
                 debrisRangeKm);
    double trackMeasNoiseDeg = 0.03;       // angle-of-arrival estimator std (deg)
    cmd.AddValue("trackMeasNoiseDeg",
                 "Beam-tracker angle measurement noise std in deg [default: 0.03]",
                 trackMeasNoiseDeg);
    cmd.Parse(argc, argv);
    // Zero-mean Gaussian angle-measurement noise drawn from the ns-3 RNG
    // (seed/run controlled by RngSeed/RngRun). It replaces a deterministic
    // 0.03*sin(7.3 t) / 0.03*cos(5.1 t) pair, which is a fixed waveform, not
    // estimator noise.
    Ptr<NormalRandomVariable> angleNoise = CreateObject<NormalRandomVariable>();
    angleNoise->SetAttribute("Mean", DoubleValue(0.0));
    angleNoise->SetAttribute("Variance",
                             DoubleValue(trackMeasNoiseDeg * trackMeasNoiseDeg));

    std::cout << "=============================================================\n";
    std::cout << "  THz-NTN Full Stack Integration Demo\n";
    std::cout << "=============================================================\n";
    std::cout << "  Preset:        " << preset << "\n";
    std::cout << "  Duration:      " << duration << " s\n";
    std::cout << "  Downlink:      " << downlinkFreq / 1e9 << " GHz, "
              << downlinkBw / 1e9 << " GHz BW\n";
    std::cout << "  ISL:           " << islFreq / 1e9 << " GHz, "
              << islBw / 1e9 << " GHz BW\n";
    std::cout << "  Altitude:      " << altitude << " km\n";
    std::cout << "  ISL:           cross-plane (adjacent Walker planes, live SGP4 range)\n";
    std::cout << "-------------------------------------------------------------\n\n";

    // ---- Create nodes ----
    NodeContainer satNodes;
    satNodes.Create(2);

    NodeContainer gtNodes;
    gtNodes.Create(1);

    NodeContainer risNodes;
    risNodes.Create(1);

    // Mobility: REAL SGP4 orbits. Sat1 = plane 0 / slot 0 (zenith at t=0,
    // recedes with genuine orbital dynamics); Sat2 = plane 1 / slot 0 (the
    // cross-plane ISL neighbour, RAAN 5 deg away). Both are projected into a
    // common local ENU frame at Sat1's initial sub-point. Sanity: in ECEF
    // |position| = Re + altitude (~6921 km for 550 km), so Sat1 starts
    // ~altitude*1000 m straight "up" in ENU.
    ns3::ntncon::WalkerConfig wcfg;
    wcfg.num_planes = 72;
    wcfg.total_sats = 72 * 22;
    wcfg.altitude_km = altitude;
    wcfg.inclination_deg = 53.0;
    wcfg.epoch_unix_s = 1735689600.0;
    const auto elements = ns3::ntncon::WalkerConstellation::BuildDelta(wcfg);

    Ptr<ns3::ntncon::Sgp4MobilityModel> sat1Sgp4 =
        CreateObject<ns3::ntncon::Sgp4MobilityModel>();
    sat1Sgp4->SetElementsSgp4(elements[0]); // plane 0, slot 0
    Ptr<ns3::ntncon::Sgp4MobilityModel> sat2Sgp4 =
        CreateObject<ns3::ntncon::Sgp4MobilityModel>();
    sat2Sgp4->SetElementsSgp4(elements[22]); // plane 1, slot 0

    double refLat;
    double refLon;
    double refAlt;
    sat1Sgp4->GetGeodetic(refLat, refLon, refAlt);

    Ptr<NtnEnuProjectionMobilityModel> sat1Mob = CreateObject<NtnEnuProjectionMobilityModel>();
    sat1Mob->SetSource(sat1Sgp4);
    sat1Mob->SetReference(refLat, refLon, 0.0);
    satNodes.Get(0)->AggregateObject(sat1Mob);

    Ptr<NtnEnuProjectionMobilityModel> sat2Mob = CreateObject<NtnEnuProjectionMobilityModel>();
    sat2Mob->SetSource(sat2Sgp4);
    sat2Mob->SetReference(refLat, refLon, 0.0);
    satNodes.Get(1)->AggregateObject(sat2Mob);

    Ptr<ConstantPositionMobilityModel> gtMob = CreateObject<ConstantPositionMobilityModel>();
    gtMob->SetPosition(Vector(0.0, 0.0, 0.0));
    gtNodes.Get(0)->AggregateObject(gtMob);

    Ptr<ConstantPositionMobilityModel> risMob = CreateObject<ConstantPositionMobilityModel>();
    risMob->SetPosition(Vector(150.0, 0.0, 8.0)); // 150m from GT, 8m height
    risNodes.Get(0)->AggregateObject(risMob);

    // ---- Create THz-NTN components using helper ----
    Ptr<ThzNtnHelper> helper = CreateObject<ThzNtnHelper>();

    // Install full stack on satellites
    helper->InstallOnSatellite(satNodes.Get(0), preset);
    helper->InstallOnSatellite(satNodes.Get(1), preset);

    // Install full stack on ground terminal
    helper->InstallOnGroundTerminal(gtNodes.Get(0), preset);

    // Create individual components for analysis
    Ptr<ThzNtnChannelModel> dlChannel = helper->CreateChannelModel(preset);
    dlChannel->EnableMolecularAbsorption(true);
    dlChannel->EnableWeatherEffects(true);
    dlChannel->EnableScintillation(true);
    dlChannel->EnablePointingError(true);

    Ptr<ThzNtnPhySat> satPhy = helper->CreateSatellitePhy(preset);
    satPhy->SetSatelliteClass(SAT_CUBESAT);
    satPhy->SetPayloadMode(PAYLOAD_REGENERATIVE);

    Ptr<ThzNtnPhyGround> gtPhy = helper->CreateGroundPhy(preset);
    gtPhy->SetReceiverType(RX_HETERODYNE);
    gtPhy->SetPolarization(POL_DUAL_CIRCULAR);

    Ptr<ThzNtnLinkBudget> linkBudget = helper->CreateLinkBudget();
    Ptr<ThzNtnIslChannel> islChannel = helper->CreateIslChannel("ISL-300GHz");

    // RIS: 64x64 ground-deployed
    Ptr<ThzNtnRis> ris = CreateObject<ThzNtnRis>();
    ris->Configure(64, 64, downlinkFreq, RisDeployment::GROUND);

    // ISAC on Satellite 1
    Ptr<ThzNtnIsac> isac = CreateObject<ThzNtnIsac>();
    isac->SetIsacMode(JOINT_ISAC);
    isac->SetResourceSplit(0.2); // 20% for sensing

    // Beam tracking
    Ptr<ThzNtnBeamTracking> tracker = helper->CreateBeamTracking();

    // Antenna array
    Ptr<ThzNtnAntennaArray> array = helper->CreateAntennaArray(preset);
    array->Configure(32, 32, downlinkFreq, ThzArrayType::UPA);

    // Wire the satellite's real PHY and UM-MIMO array into the ISAC so the
    // radar SNR uses the actual TX power, bandwidth and array gain rather than
    // the standalone defaults.
    isac->SetPhy(satPhy);
    isac->SetAntennaArray(array);

    // Beamforming
    Ptr<ThzNtnBeamforming> beamforming = helper->CreateBeamforming(64);

    // MAC layer
    Ptr<ThzNtnMac> mac = helper->CreateMac(preset);

    // ---- Print component configuration ----
    std::cout << "  Component Configuration:\n";
    std::cout << "    Sat PHY:     CubeSat, regenerative, 3W\n";
    std::cout << "    Ground PHY:  Heterodyne, dual-circular pol\n";
    std::cout << "    Array:       32x32 UM-MIMO (boresight "
              << std::fixed << std::setprecision(1) << array->ComputeMaxGain_dBi()
              << " dBi)\n";
    std::cout << "    Beamwidth:   " << std::setprecision(3) << array->ComputeBeamwidth3dB_deg()
              << " deg\n";
    std::cout << "    RIS:         64x64 = " << ris->GetTotalElements() << " elements\n";
    std::cout << "    RIS array factor: " << std::setprecision(1)
              << ris->ComputeArrayFactorGain_dB(true)
              << " dB over a single element (perfect CSI); not a gain over the direct link\n";
    std::cout << "    ISAC mode:   JOINT (20% sensing)\n";
    std::cout << "    Beam track:  EKF\n";
    helper->PrintConfiguration();
    std::cout << "\n";

    // ---- Simulate 30-second scenario ----
    double dt = 1.0; // 1-second time steps
    uint32_t numSteps = static_cast<uint32_t>(duration / dt);

    // Initialize beam tracker from the REAL t=0 geometry, with angular rates
    // estimated one second along the real ephemeris velocity.
    {
        double e0;
        double a0;
        double r0;
        LiveGeometry(gtMob->GetPosition(), sat1Mob->GetPosition(), e0, a0, r0);
        const Vector satNow = sat1Mob->GetPosition();
        const Vector satVel = sat1Mob->GetVelocity();
        const Vector satSoon(satNow.x + satVel.x, satNow.y + satVel.y,
                             satNow.z + satVel.z); // +1 s along the real velocity
        double e1;
        double a1;
        double r1;
        LiveGeometry(gtMob->GetPosition(), satSoon, e1, a1, r1);
        tracker->Initialize(e0, a0, e1 - e0, a1 - a0);
    }

    // ISAC target: a 10 cm debris fragment at the configured range. Detection
    // is decided by the radar equation in PerformSensing (TX power, array gain,
    // RCS, coherent-integration gain) -- a short envelope is expected at THz
    // for a cm-scale target, so the range is a CLI knob (--debrisRangeKm).
    DebrisModel debris = isac->GetDebrisModel("medium_10cm");
    double debrisRcs_m2 = std::pow(10.0, debris.rcs_dBsm / 10.0);
    double debrisRange_m = debrisRangeKm * 1000.0;
    double lastSensingPd = 0.0; // last scan's detection probability (for report)

    // Accumulators
    double totalThroughput = 0.0;
    double totalTrackingError = 0.0;
    uint32_t validSteps = 0;
    uint32_t isacScans = 0;
    uint32_t isacDetections = 0;

    std::cout << "  Time-Series Simulation Results:\n";
    std::cout << "  " << std::string(90, '-') << "\n";
    std::cout << std::setw(6) << "Time"
              << std::setw(8) << "Elev"
              << std::setw(10) << "DL SNR"
              << std::setw(10) << "DL Rate"
              << std::setw(12) << "ISL Cap"
              << std::setw(10) << "RIS Gain"
              << std::setw(10) << "TrkErr"
              << std::setw(10) << "ISAC"
              << std::setw(10) << "SpecEff"
              << "\n";
    std::cout << std::setw(6) << "(s)"
              << std::setw(8) << "(deg)"
              << std::setw(10) << "(dB)"
              << std::setw(10) << "(Gbps)"
              << std::setw(12) << "(Gbps)"
              << std::setw(10) << "(dB)"
              << std::setw(10) << "(deg)"
              << std::setw(10) << ""
              << std::setw(10) << "(b/Hz)"
              << "\n";
    std::cout << "  " << std::string(90, '-') << "\n";

    // Each step is a scheduled simulator event so the SGP4 mobility models
    // advance with simulation time (the pass recedes from zenith for real).
    auto stepFn = [&](uint32_t step) {
        double t = step * dt;
        double elev;
        double azim;
        double slantRange;
        LiveGeometry(gtMob->GetPosition(), sat1Mob->GetPosition(), elev, azim,
                     slantRange);

        if (elev < 5.0)
        {
            return; // Below minimum elevation
        }
        validSteps++;

        // ---- 1. Downlink: Sat1 -> Ground Terminal ----
        ThzNtnLinkBudget::LinkBudgetResult dlResult = linkBudget->ComputeLinkBudget(
            ThzNtnLinkBudget::SAT_TO_GROUND,
            downlinkFreq,
            slantRange,
            elev,
            34.77,  // 3W CubeSat
            40.0,   // Tx gain
            58.0,   // Rx gain (0.45 m reflector)
            downlinkBw,
            10.0);  // NF

        // ---- 2. RIS-assisted SNR improvement ----
        ris->ComputeOptimalPhases(elev, azim, 0.0, 0.0);
        // RIS ray relative to the direct ray from the live geometry
        // (sat -> RIS at 150 m -> GT), far-field cascaded loss; the two rays add
        // in power. "dlSnr + 20 log10(N)" treated the gain over one element as a
        // gain over the direct link and overstated the RIS benefit by ~50 dB.
        const double risRelDb =
            dlResult.fspl_dB - ris->ComputeCascadedPathLoss_dB(sat1Mob, risMob, gtMob);
        double risSnr =
            dlResult.snr_dB + 10.0 * std::log10(1.0 + std::pow(10.0, risRelDb / 10.0));

        // Communication share = 1 - the ISAC sensing split configured on the
        // ISAC object (a single source instead of a repeated 0.8 literal).
        double commBw = downlinkBw * (1.0 - isac->GetResourceSplit());
        double effectiveSnrLin = std::pow(10.0, risSnr / 10.0);
        double dlRate = commBw * std::log2(1.0 + effectiveSnrLin) / 1e9;
        totalThroughput += dlRate * dt; // Gbit

        // ---- 3. ISL: Sat1 <-> Sat2 ----
        // SNR and capacity come from the two satellites' actual MobilityModels
        // (distance/Doppler from positions, FSPL + configured TX/gains/noise).
        double islSnr = islChannel->ComputeIslSnr_dB(sat1Mob, sat2Mob);
        double islCap = islChannel->ComputeIslCapacity_Gbps(islSnr);

        // ---- 4. Beam tracking ----
        double noisyElev = elev + angleNoise->GetValue();
        double noisyAzim = azim + angleNoise->GetValue();
        tracker->UpdateMeasurement(noisyElev, noisyAzim, risSnr, t);
        // A declared beam failure freezes the filter until recovery is
        // started. Nothing started it, so after the first failure the
        // estimate stayed where it was while the satellite moved on, and the
        // reported error grew to several degrees.
        if (tracker->GetTrackingState() == ThzBeamTrackingState::BEAM_FAILURE)
        {
            tracker->TriggerBeamRecovery();
        }
        // Estimate for the CURRENT epoch, compared with the current truth
        // (the t + dt prediction was compared with the truth at t, which
        // added one second of satellite motion to the error).
        std::pair<double, double> pred = tracker->PredictBeamDirection(t);
        // Angular pointing error (deg): wrap the azimuth difference into
        // [-180, 180] and scale it by cos(elevation), the great-circle factor;
        // an unwrapped difference across the 0/360 seam read as 117 to 236 deg.
        double dAz = std::fmod(pred.second - azim + 540.0, 360.0) - 180.0;
        double trackError = std::sqrt(std::pow(pred.first - elev, 2.0) +
                                      std::pow(dAz * std::cos(elev * M_PI / 180.0), 2.0));
        totalTrackingError += trackError;

        // ---- 5. ISAC sensing (periodic, every 5 seconds) ----
        std::string isacStatus = "-";
        if (step % 5 == 0)
        {
            // Radar SNR follows the radar equation (range, RCS, ISAC split,
            // coherent-integration gain) using Sat1's MobilityModel.
            ++isacScans;
            SensingResult sensing =
                isac->PerformSensing(sat1Mob, debrisRange_m, debrisRcs_m2);
            lastSensingPd = sensing.detectionProbability;
            if (sensing.targetDetected)
            {
                isacDetections++;
                isacStatus = "DET";
            }
            else
            {
                isacStatus = "scan";
            }
        }

        // ---- 6. Achievable spectral efficiency from the live link ----
        // Adaptive coding tracks the channel: report the Shannon-achievable
        // spectral efficiency for the current (RIS-assisted) SNR. (A discrete
        // DVB ModCod table can be driven via ThzNtnPhySat::SelectWaveformId()
        // when a SatWaveformConf is wired in.)
        double spectralEff = std::log2(1.0 + effectiveSnrLin);

        // Print every other step for readability
        if (step % 2 == 0)
        {
            std::cout << std::fixed << std::setprecision(1)
                      << std::setw(6) << t
                      << std::setw(8) << elev
                      << std::setw(10) << risSnr
                      << std::setprecision(2)
                      << std::setw(10) << dlRate
                      << std::setw(12) << islCap
                      << std::setprecision(1)
                      << std::setw(10) << (risSnr - dlResult.snr_dB)
                      << std::setprecision(4)
                      << std::setw(10) << trackError
                      << std::setw(10) << isacStatus
                      << std::setprecision(2)
                      << std::setw(10) << spectralEff
                      << "\n";
        }
    };

    for (uint32_t step = 0; step < numSteps; step++)
    {
        Simulator::Schedule(Seconds(step * dt), [&stepFn, step] { stepFn(step); });
    }

    // ---- Run ns-3 simulation (drives the SGP4 mobility) ----
    Simulator::Stop(Seconds(duration));
    // Globe scene of the pass: the two SGP4 satellites, the terminal and the RIS panel in
    // the ENU frame the steps above evaluate (the recorder maps it back onto the Earth).
    ns3::ntnobs::StartSceneFromNodeList(".");
    Simulator::Run();

    // ---- Summary ----
    std::cout << "\n  " << std::string(60, '=') << "\n";
    std::cout << "  SIMULATION SUMMARY (" << duration << " seconds)\n";
    std::cout << "  " << std::string(60, '=') << "\n";

    // Downlink
    double avgRate = (validSteps > 0) ? totalThroughput / (validSteps * dt) : 0.0;
    std::cout << "\n  Downlink (Sat1 -> Ground Terminal):\n";
    std::cout << "    Total data transferred: " << std::fixed << std::setprecision(2)
              << totalThroughput << " Gbit\n";
    std::cout << "    Average throughput:     " << avgRate << " Gbps\n";
    std::cout << "    Active time:            " << validSteps << " s / "
              << numSteps << " s\n";

    // ISL (final live SGP4 separation at t = duration)
    double islSnr = islChannel->ComputeIslSnr_dB(sat1Mob, sat2Mob);
    double islCap = islChannel->ComputeIslCapacity_Gbps(islSnr);
    double islSepKm = sat1Mob->GetDistanceFrom(sat2Mob) / 1000.0;
    std::cout << "\n  ISL (Sat1 <-> Sat2):\n";
    std::cout << "    Distance:      " << std::setprecision(1) << islSepKm
              << " km (live cross-plane separation)\n";
    std::cout << "    SNR:           " << std::setprecision(1) << islSnr << " dB\n";
    std::cout << "    Capacity:      " << std::setprecision(2) << islCap << " Gbps\n";

    // Beam tracking
    double avgTrackErr = (validSteps > 0) ? totalTrackingError / validSteps : 0.0;
    ThzTrackingMetrics metrics = tracker->GetTrackingMetrics();
    std::cout << "\n  Beam Tracking:\n";
    std::cout << "    Avg tracking error: " << std::setprecision(4)
              << avgTrackErr << " deg\n";
    std::cout << "    Beam failures:      " << metrics.beamFailureCount << "\n";
    std::cout << "    Beamwidth:          " << std::setprecision(3)
              << array->ComputeBeamwidth3dB_deg() << " deg\n";

    // RIS
    std::cout << "\n  RIS-Assisted Link:\n";
    std::cout << "    Panel size:   64x64 = " << ris->GetTotalElements() << " elements\n";
    std::cout << "    N^2 array factor vs one element: " << std::setprecision(1)
              << ris->ComputeArrayFactorGain_dB(true) << " dB (not a link gain)\n";
    std::cout << "    Link SNR gain over the unblocked direct path (end geometry, "
                 "Tang 2021 cascaded law): "
              << std::setprecision(2)
              << ris->ComputeLinkSnrGain_dB(sat1Mob->GetPosition(),
                                            risMob->GetPosition(),
                                            gtMob->GetPosition())
              << " dB\n";
    std::cout << "    Quant loss:   " << std::setprecision(2)
              << ris->ComputeQuantizationLoss_dB() << " dB\n";

    // ISAC
    std::cout << "\n  ISAC (Space Debris Sensing):\n";
    std::cout << "    Target:         10 cm debris (" << std::setprecision(1)
              << debris.rcs_dBsm << " dBsm)\n";
    std::cout << "    Target range:   " << std::setprecision(2)
              << debrisRange_m / 1000.0 << " km\n";
    std::cout << "    Detection prob: " << std::setprecision(3)
              << lastSensingPd << "\n";
    std::cout << "    Sensing scans:  " << isacScans << "\n";
    std::cout << "    Detections:     " << isacDetections << "\n";
    std::cout << "    Resource split: 20% sensing / 80% comms\n";

    // Satellite processing
    double procDelay = satPhy->ComputeOnBoardProcessingDelay().GetMicroSeconds();
    std::cout << "\n  Satellite Processing:\n";
    std::cout << "    Payload mode:     Regenerative\n";
    std::cout << "    Processing delay: " << std::setprecision(0)
              << procDelay << " us\n";

    // Ground terminal
    double rxSensitivity = gtPhy->ComputeReceiverSensitivity_dBm();
    std::cout << "\n  Ground Terminal:\n";
    std::cout << "    Receiver:     Heterodyne\n";
    std::cout << "    Polarization: Dual-circular\n";
    std::cout << "    Sensitivity:  " << std::setprecision(1)
              << rxSensitivity << " dBm\n";
    // ntn-dataset@1: standard manifest + sim_health for this analytic example
    // (plan/MASTER_PLAN_GLOBE_DATASET_E2E_2026-11.md).
    ns3::ntnobs::WriteDatasetRecord(".", "thz-ntn-full-stack", "analytic", argc, argv);

    Simulator::Destroy();

    std::cout << "\n  ns-3 simulation complete.\n";
    std::cout << "=============================================================\n";

    return 0;
}
