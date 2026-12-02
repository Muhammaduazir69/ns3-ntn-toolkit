/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-only
 * Author: Muhammad Uzair
 *
 * O-RAN NTN Types - Core data structures for the O-RAN NTN framework
 *
 * Defines E2-KPM reports, E2-RC actions, A1 policies, xApp conflict
 * records, and all shared types used across the Space-O-RAN architecture.
 *
 * Based on:
 *   - O-RAN.WG3.E2SM-KPM R004 v06.00 (ETSI TS 104 040 v4.0.0, 2025) (KPM Service Model)
 *   - O-RAN.WG3.E2SM-RC R004 v07.00 (2025) (RAN Control Service Model)
 *   - O-RAN.WG2.A1-v03.01 (A1 Interface)
 *   - Space-O-RAN (IEEE CommMag 2026)
 *   - O-RAN NTN White Paper (April 2025)
 */

#ifndef ORAN_NTN_TYPES_H
#define ORAN_NTN_TYPES_H

#include <cstdint>
#include <limits>
#include <map>
#include <string>
#include <vector>

namespace ns3
{

// ============================================================================
//  E2-KPM: Key Performance Metrics (O-RAN WG3 E2SM-KPM)
// ============================================================================

/**
 * \brief E2 KPM report from an NTN gNB (satellite or terrestrial)
 *
 * Contains radio measurements and performance metrics reported
 * to the Near-RT RIC via the E2 interface every reporting period.
 */
struct E2KpmReport
{
    double timestamp{0.0};              //!< Simulation time (s)
    uint32_t gnbId{0};                //!< gNB/satellite ID
    bool isNtn{false};                    //!< true = satellite, false = terrestrial

    // Per-UE measurements (latest)
    uint32_t ueId{0};
    double rsrp_dBm{0.0};              //!< Reference Signal Received Power
    double rsrq_dB{0.0};               //!< Reference Signal Received Quality
    double sinr_dB{0.0};                //!< Signal-to-Interference+Noise Ratio
    uint8_t cqi{0};                   //!< Channel Quality Indicator (0-15)
    double throughput_Mbps{0.0};        //!< Instantaneous DL throughput
    double latency_ms{0.0};             //!< E2E latency

    // NTN-specific metrics
    double elevation_deg{0.0};          //!< Satellite elevation angle
    double doppler_Hz{0.0};             //!< Doppler shift
    double propagationDelay_ms{0.0};    //!< One-way delay
    double tte_s{0.0};                  //!< Time-to-Exit (beam coverage remaining)
    uint32_t beamId{0};               //!< Active beam ID
    double beamGain_dB{0.0};            //!< Antenna gain at UE position

    // Cell-level metrics
    double prbUtilization{0.0};         //!< PRB usage ratio (0-1)
    uint32_t activeUes{0};            //!< Number of connected UEs
    double cellThroughput_Mbps{0.0};    //!< Total cell throughput

    // Slice metrics
    uint8_t sliceId{0};               //!< 0=eMBB, 1=URLLC, 2=mMTC
    double sliceThroughput_Mbps{0.0};
    double sliceLatency_ms{0.0};
    double sliceReliability{0.0};       //!< Packet delivery ratio

    // === Deep satellite integration fields (Phase 1) ===
    uint8_t modCod{0};                    //!< DVB-S2X ModCod index
    double spectralEfficiency{0.0};         //!< bps/Hz from mutual information table
    double fadingGain_dB{0.0};              //!< Current channel fading gain
    uint8_t markovState{0};               //!< Markov fading state (0=clear,1=shadow,2=blocked)
    double interBeamInterference_dBm{0.0};  //!< Adjacent beam interference power
    double cno_dBHz{0.0};                   //!< Carrier-to-noise density ratio

    // === mmWave PHY integration fields (Phase 2) ===
    uint8_t mcs{0};                       //!< MCS index from mmWave AMC
    double wbCqi{0.0};                      //!< Wideband CQI from mmWave PHY
    double harqBler{0.0};                   //!< HARQ block error rate
    uint32_t harqRetx{0};                 //!< HARQ retransmission count
    double beamTrackingError_deg{0.0};      //!< Beamforming tracking error

    // === Dual connectivity fields (Phase 2) ===
    bool dualConnected{false};                //!< UE is in DC mode
    double tnSinr_dB{0.0};                  //!< Terrestrial link SINR
    double ntnSinr_dB{0.0};                 //!< NTN link SINR
    double tnThroughput_Mbps{0.0};          //!< Terrestrial throughput
    double ntnThroughput_Mbps{0.0};         //!< NTN throughput
    double bearerSplitRatio{0.0};           //!< Fraction routed via TN (0-1)

    // === Energy/power fields (Phase 4) ===
    double batteryStateOfCharge{0.0};       //!< Satellite battery SoC (0-1)
    double solarPower_W{0.0};               //!< Current solar panel output
    bool inEclipse{false};                    //!< Satellite in Earth shadow

    // === THz-NTN metrics (Phase 5: THz integration) ===
    double thzCenterFreq_GHz{0.0};              //!< Operating THz frequency
    double molecularAbsorption_dB{0.0};         //!< Current molecular absorption loss
    double pointingError_deg{0.0};              //!< Beam pointing error
    double thzSnr_dB{0.0};                      //!< THz link SNR
    uint16_t umMimoElements{0};               //!< Active UM-MIMO elements
    double risGain_dB{0.0};                     //!< RIS-assisted gain
    double hardwareImpairmentLoss_dB{0.0};      //!< PA + phase noise + ADC losses
    double atmosphericWindow_GHz{0.0};          //!< Current atmospheric window center
    bool isacSensingActive{false};                //!< ISAC mode flag
    double debrisDetectionRange_km{0.0};        //!< ISAC debris detection range
    double beamSquintLoss_dB{0.0};              //!< Wideband beam squint loss
    std::string activeWaveform;            //!< Current waveform (OFDM/OTFS/AFDM/etc)

    // === Provenance flags (TS 28.552 / measured-plane mandate) ===
    // Default false = the headline KPI was NOT taken from a real data plane, so
    // the canonical exporter labels it "derived" (link-budget estimate) or
    // "synthesized" (fabrication suppressed to NaN) rather than "measured".
    // InjectKpmReport() sets these true only when a measured value was supplied.
    /// ORAN-03: sinr_dB came from a PHY trace, not a link-budget estimate.
    ///
    /// The canonical KPM writer used to stamp BOTH SINR metrics
    /// (CARR.AvgSINR and L1M.RS-SINR.Mean) with provenance=measured
    /// unconditionally, while throughput and PRB correctly carried a flag. A
    /// candidate-cell SINR injected closed-form therefore reached the KPM CSV
    /// labelled as a measurement, which is the one thing the provenance column
    /// exists to prevent. Defaults false so a caller must claim the
    /// measurement rather than inherit the claim.
    bool sinrMeasured = false;
    /// Wave 4: false when no PHY/RRC measurement exists for this UE yet (for example before its
    /// first transport block). rsrp/rsrq/sinr/cqi then carry no information and should be NaN.
    /// The E2 node never evaluates a SINR event trigger on such a report, the near-RT RIC keeps it
    /// in the SDL, the xApp base class drops it before any decision, and the canonical KPM marks its SINR entries as
    /// not present. Before this flag a producer had to put a sentinel (-100 dB) in sinr_dB, which
    /// reached xApps, and fired "SINR below threshold" event triggers, as if it were measured.
    bool radioValid = true;
    bool throughputMeasured = false;   //!< throughput_Mbps came from FlowMonitor/RX bytes
    bool prbMeasured = false;          //!< prbUtilization came from the real scheduler
    bool blerMeasured = false;         //!< harqBler came from measured HARQ NACKs
    /// ORAN-06: true when cqi/mcs came from the FEED, false when this extractor
    /// derived them from the measured SINR through TS 38.214's tables. Both are
    /// legitimate; conflating them is not, and before this the fields were
    /// simply always 0 while carrying the standards' names.
    bool cqiMeasured = false;
    bool mcsMeasured = false;
    /// ORAN-06: false means no DVB-S2 MODCOD in ETSI EN 302 307-1 Table 13
    /// closes at this Es/N0 and `modCod` is the weakest entry reported for
    /// reference, NOT a scheme the link can actually run.
    bool modCodCloses = false;

    // === Measured RAN counters (Wave 2 M2: one measured KPM producer) ===
    // Filled only by OranNtnRealStackBinding from the NR stack's own counters
    // (MAC/PHY/RLC/PDCP and RRC measurement reports). Every field defaults to
    // "unknown" so a report built anywhere else exports these as present=false
    // instead of inheriting an invented value.
    /// RRU.PrbAvailDl: PRBs configured on the cell's DL BWP (TS 38.101-1
    /// Table 5.3.2-1 / TS 38.101-5), e.g. 51 at 20 MHz and 30 kHz. <0 = unknown.
    double prbAvailDl = -1.0;
    /// RRU.PrbUsedDl (TS 28.552 5.1.1.2.5): mean DL PRBs used per slot over the
    /// granularity period, from the PHY TB trace. NaN = not measured.
    double prbUsedDl = std::numeric_limits<double>::quiet_NaN();
    /// TB.TotNbrDl / TB.ErrTotNbrDl (TS 28.552 5.1.1.7.3 / 5.1.1.7.4): DL transport blocks
    /// received and received in error in the period (integer counts). <0 = unknown.
    double tbTotDl = -1.0;
    double tbErrDl = -1.0;
    /// DRB.RlcSduDelayDl (TS 28.552 5.1.3.3.3): mean DL RLC SDU delay in ms
    /// (gNB RLC ingress to UE PDCP delivery) over the period. NaN = not measured.
    double rlcSduDelayDl_ms = std::numeric_limits<double>::quiet_NaN();
    /// DRB.PdcpSduVolumeDL (TS 28.552 5.1.2.1.1.1): DL PDCP SDU volume in Mbit
    /// over the period, from the delivered bytes. NaN = not measured.
    double pdcpVolumeDl_Mbit = std::numeric_limits<double>::quiet_NaN();
    /// This UE's share of the cell's DL PRBs in the period (PRB x symbol/14 of
    /// its TBs over configured PRBs x slots), measured. NaN = not measured.
    double uePrbShareDl = std::numeric_limits<double>::quiet_NaN();
    /// Granularity period of the counters above (s); 0 = unknown.
    double granularityPeriod_s = 0.0;
    /// rsrp_dBm / rsrq_dB came from an RRC MeasurementReport (TS 38.331
    /// measResults, TS 38.133 mapping), not from a formula.
    bool rsrpMeasured = false;
    bool rsrqMeasured = false;
    /// latency_ms is the measured DRB delay above, not slant/c plus a constant.
    bool latencyMeasured = false;
};

// ============================================================================
//  E2-RC: RAN Control Actions (O-RAN WG3 E2SM-RC)
// ============================================================================

/**
 * \brief Types of RAN control actions an xApp can issue
 */
enum class E2RcActionType : uint8_t
{
    HANDOVER_TRIGGER = 0,          //!< Trigger handover to target cell
    HANDOVER_CANCEL = 1,           //!< Cancel pending handover
    BEAM_SWITCH = 2,               //!< Switch beam within same satellite
    BEAM_HOP_SCHEDULE = 3,         //!< Set beam allocation matrix
    SLICE_PRB_ALLOCATION = 4,      //!< Adjust PRB allocation per slice
    TIMING_ADVANCE_UPDATE = 5,     //!< Update TA for NTN link
    DOPPLER_COMP_UPDATE = 6,       //!< Update Doppler compensation
    CCA_THRESHOLD_ADJUST = 7,      //!< Adjust CCA threshold
    TX_POWER_CONTROL = 8,          //!< Adjust transmission power
    MCS_OVERRIDE = 9,              //!< Override MCS selection
    MODCOD_OVERRIDE = 10,          //!< Override DVB-S2X ModCod selection
    ISL_ROUTE_UPDATE = 11,         //!< Update ISL routing table
    REGEN_MODE_SWITCH = 12,        //!< Switch satellite regeneration mode
    BEAM_SHUTDOWN = 13,            //!< Shutdown low-priority beam (energy saving)
    COMPUTE_THROTTLE = 14,         //!< Throttle Space RIC compute budget
    DC_SETUP = 15,                 //!< Activate dual connectivity for UE
    DC_TEARDOWN = 16,              //!< Deactivate dual connectivity
    BEARER_SPLIT = 17,             //!< Adjust TN/NTN bearer split ratio
    INTERFERENCE_NULLING = 18,     //!< Apply beam nulling for interference mitigation
    PRB_RESERVATION = 19,          //!< Proactive PRB reservation from traffic prediction
    FL_MODEL_PUSH = 20,            //!< Push federated learning model update
    ENERGY_PROFILE_UPDATE = 21,    //!< Update satellite energy profile/mode
    ACTION_THZ_FREQ_SELECT = 22,        //!< Switch THz operating band
    ACTION_THZ_BEAM_CODEBOOK = 23,      //!< Update beam codebook
    ACTION_THZ_RIS_CONFIG = 24,         //!< Configure RIS phase profile
    ACTION_THZ_WAVEFORM_SELECT = 25,    //!< Switch waveform (OFDM/OTFS/AFDM)
    ACTION_THZ_ISAC_MODE = 26,         //!< Enable/disable ISAC sensing
    ACTION_THZ_POWER_BACKOFF = 27,     //!< PA backoff for linearity
    ACTION_THZ_WINDOW_HOP = 28,        //!< Hop to different atmospheric window
};

/**
 * \brief E2 RC action issued by an xApp to control the RAN
 */
struct E2RcAction
{
    // ORAN-08 follow-on: every scalar here now has a default initializer.
    //
    // They did not, and `E2RcAction a;` therefore left them INDETERMINATE. That
    // was harmless only for as long as nothing read a field the caller had not
    // set. Widening conflict detection to index by targetUeId read exactly such
    // a field, and a long-standing test that built an action with `E2RcAction
    // action3;` and set only gnb/beam began failing - its targetUeId picked up
    // 42 from the stack slot of the action built just before it, so a
    // deliberately NON-conflicting action collided with the earlier one.
    //
    // The test was reading uninitialized memory all along; it passed by luck,
    // and the luck changed when adding fields to this struct moved the stack
    // layout. Defaulting the members fixes the class of bug rather than the one
    // instance, and makes `E2RcAction a;` mean what every call site assumed.
    double timestamp{0.0};
    uint32_t xappId{0};            //!< xApp that issued the action
    std::string xappName;          //!< Human-readable xApp name
    E2RcActionType actionType{};
    uint32_t targetGnbId{0};       //!< Target gNB/satellite
    /// E2 node currently serving targetUeId (0 = unknown). E2SM-RC Control
    /// Style 3 Action 1 (Handover Control) is sent to the E2 node that SERVES
    /// the UE, with the target cell as a RAN parameter; the termination routes
    /// handover actions on this id when it is set and falls back to
    /// targetGnbId otherwise.
    uint32_t servingGnbId{0};
    uint32_t targetUeId{0};        //!< Target UE (0 = cell-wide)
    uint32_t targetBeamId{0};      //!< Target beam
    uint8_t targetSliceId{0};      //!< Target slice
    double confidence{0.0};        //!< Agent confidence (0-1)
    double parameter1{0.0};        //!< Action-specific parameter
    double parameter2{0.0};        //!< Action-specific parameter
    bool executed{false};          //!< Whether action was executed
    std::string rejectionReason;   //!< Why rejected (if not executed)

    /// ORAN-10: the E2SM-RC ControlMessage bytes this action was carried as.
    ///
    /// The simulated control path used to hand this raw C++ struct straight
    /// from the RIC to the E2 node, so the service models were a parallel
    /// encode-only universe: nothing in the module ever DECODED an RC control
    /// into an action, and the Style-3 semantics were untested against any
    /// consumer. The termination now encodes into this field and the E2 node
    /// decodes it before actuating, which makes the codec load-bearing - a
    /// round-trip failure becomes a simulation failure instead of going
    /// unnoticed.
    ///
    /// Empty when the action type has no Style-3 mapping (only HANDOVER_TRIGGER
    /// and HANDOVER_CANCEL do), in which case the struct is delivered directly
    /// and that is stated rather than implied.
    std::vector<uint8_t> smControlMessage;

    /// AI-06: the beamforming weights this action carries, interleaved
    /// real/imaginary, shape (num_tx, num_layers) in tx-major order.
    ///
    /// The mMIMO precoder xApp composed hybrid weights and then dropped them:
    /// the action it emitted carried only a codebook index, so final_weights
    /// died at the xApp boundary and no CSI influenced any transmitted
    /// waveform anywhere in the toolkit. Carrying them here gives them a
    /// destination that can be inspected and tested.
    std::vector<float> beamformingWeights;
};

// ============================================================================
//  A1 Interface: Policies from Non-RT RIC (O-RAN WG2)
// ============================================================================

/**
 * \brief A1 policy types
 */
enum class A1PolicyType : uint8_t
{
    HO_THRESHOLD = 0,              //!< Handover SINR/TTE thresholds
    SLICE_SLA = 1,                 //!< Slice SLA requirements
    BEAM_PRIORITY = 2,             //!< Beam allocation priorities
    TN_NTN_STEERING = 3,          //!< TN vs NTN traffic steering weight
    LOAD_BALANCE = 4,              //!< Load balancing parameters
    ENERGY_SAVING = 5,             //!< Energy saving mode policy
    INTERFERENCE_LIMIT = 6,        //!< Max inter-beam interference threshold
    DC_PREFERENCE = 7,             //!< Dual connectivity activation criteria
    FL_PARTICIPATION = 8,          //!< Federated learning participation policy
    MODCOD_RANGE = 9,              //!< Allowed ModCod range per beam/slice
    PREDICTIVE_ALLOC = 10,         //!< Predictive allocation lookahead policy
};

/**
 * \brief A1 policy from Non-RT RIC to Near-RT RIC
 */
struct A1Policy
{
    double timestamp{0.0};
    uint32_t policyId{0};
    A1PolicyType type{};
    std::string scope;             //!< "global", "satellite:<id>", "slice:<id>"
    uint8_t priority{0};              //!< 0=highest, 255=lowest
    double param1{0.0};                 //!< Policy-specific parameter
    double param2{0.0};
    double param3{0.0};
    bool active{false};
};

// ============================================================================
//  xApp Conflict Management
// ============================================================================

/**
 * \brief WG3-aligned conflict taxonomy (Roadmap §4.1.10).
 *
 * Per O-RAN.WG3 conflict-mitigation terminology three categories matter:
 *   - DIRECT   two xApps target the same parameter on the same UE/cell
 *   - INDIRECT two xApps target different parameters but in the same
 *              resource family on the same gNB (e.g. PRB reservation vs
 *              slice PRB share)
 *   - IMPLICIT actions are coupled through a shared KPI; here flagged
 *              when both target the same UE but the action types and
 *              resource families differ
 *   - UNKNOWN  classifier could not place the pair (kept so non-WG3
 *              conflicts still log without losing taxonomy)
 */
enum class ConflictType : uint8_t
{
    UNKNOWN = 0,
    DIRECT = 1,
    INDIRECT = 2,
    IMPLICIT = 3,
};

inline const char*
ConflictTypeName(ConflictType c)
{
    switch (c)
    {
    case ConflictType::DIRECT:   return "direct";
    case ConflictType::INDIRECT: return "indirect";
    case ConflictType::IMPLICIT: return "implicit";
    default:                     return "unknown";
    }
}

/**
 * \brief Record of a conflict between two xApps
 */
struct XappConflict
{
    double timestamp{0.0};
    uint32_t xapp1Id{0};
    std::string xapp1Name;
    uint32_t xapp2Id{0};
    std::string xapp2Name;
    std::string resourceType;      //!< "beam", "prb", "handover", "power"
    uint32_t resourceId{0};           //!< Which specific resource
    std::string resolution;        //!< "priority", "merge", "reject_lower"
    uint32_t winnerId{0};             //!< Which xApp's action was executed
    ConflictType conflictType{ConflictType::UNKNOWN}; //!< WG3 taxonomy (Roadmap §4.1.10)
};

// ============================================================================
//  Beam Allocation Matrix (for Beam Hopping)
// ============================================================================

/**
 * \brief Single entry in the beam allocation matrix
 */
struct BeamAllocationEntry
{
    uint32_t satId{0};
    uint32_t beamId{0};
    uint32_t timeSlot{0};             //!< Slot index within hopping frame
    uint32_t allocatedCellId{0};      //!< Which cell gets this beam-slot
    double trafficLoad{0.0};            //!< Predicted traffic load (0-1)
    bool isSignaling{false};              //!< true = signaling, false = data
};

// ============================================================================
//  Network Slice Configuration
// ============================================================================

/**
 * \brief Network slice definition per 3GPP TS 23.501
 */
struct SliceConfig
{
    uint8_t sliceId{0};               //!< 0=eMBB, 1=URLLC, 2=mMTC
    std::string name;              //!< "eMBB", "URLLC", "mMTC"
    double minThroughput_Mbps{0.0};     //!< Guaranteed minimum
    double maxLatency_ms{0.0};          //!< Maximum tolerable latency
    double reliabilityTarget{0.0};      //!< Target PDR (e.g., 0.99999)
    double prbShare{0.0};               //!< Allocated PRB fraction (0-1)
    bool harqEnabled{false};              //!< HARQ for this slice
    uint8_t priority{0};              //!< Scheduling priority
};

// ============================================================================
//  O-RAN Node Types
// ============================================================================

/**
 * \brief Type of O-RAN node
 */
enum class OranNodeType : uint8_t
{
    O_CU_CP = 0,                  //!< Central Unit - Control Plane
    O_CU_UP = 1,                  //!< Central Unit - User Plane
    O_DU = 2,                     //!< Distributed Unit
    O_RU = 3,                     //!< Radio Unit
    NEAR_RT_RIC = 4,              //!< Near-Real-Time RIC
    NON_RT_RIC = 5,               //!< Non-Real-Time RIC / SMO
    SPACE_RIC = 6,                //!< Space RIC (on-orbit, Space-O-RAN)
    D_APP = 7,                    //!< Distributed App (on-satellite)
};

/**
 * \brief Deployment mode for NTN O-RAN
 */
enum class NtnDeploymentMode : uint8_t
{
    TRANSPARENT = 0,               //!< O-RU on satellite, rest on ground
    REGENERATIVE_DU = 1,           //!< O-DU + O-RU on satellite
    REGENERATIVE_FULL = 2,         //!< Full gNB on satellite (Rel-19)
};

// ============================================================================
//  ISL Link State (for Space RIC coordination)
// ============================================================================

struct IslLinkState
{
    uint32_t satId1{0};
    uint32_t satId2{0};
    double distance_km{0.0};
    double delay_ms{0.0};
    double dataRate_Mbps{0.0};
    double utilization{0.0};              //!< Link utilization (0-1)
    bool active{false};                     //!< ISL link is operational
};

// ============================================================================
//  Regeneration Mode Mapping
// ============================================================================

struct NtnRegenerationConfig
{
    NtnDeploymentMode oranMode{};
    uint8_t satRegenMode{0};            //!< 0=TRANSPARENT, 1=REGEN_PHY, 2=REGEN_LINK, 3=REGEN_NETWORK
    bool onBoardScheduling{false};          //!< Satellite performs MAC scheduling
    bool onBoardRouting{false};             //!< Satellite performs IP routing
};

// ============================================================================
//  Federated Learning Round State
// ============================================================================

struct FederatedLearningRound
{
    uint32_t roundId{0};
    std::string modelName;
    double timestamp{0.0};
    uint32_t numParticipants{0};
    uint32_t numGradientsReceived{0};
    std::string aggregationStrategy;  //!< "FedAvg", "FedProx", "FedNova"
    double aggregationLoss{0.0};           //!< Global loss after aggregation
    bool completed{false};
};

// ============================================================================
//  Energy Harvesting State
// ============================================================================

struct SatelliteEnergyState
{
    uint32_t satId{0};
    double timestamp{0.0};
    double batteryCapacity_Wh{0.0};
    double batteryLevel_Wh{0.0};
    double solarPanelArea_m2{0.0};
    double solarEfficiency{0.0};
    double currentSolarPower_W{0.0};
    double currentConsumption_W{0.0};
    bool inEclipse{false};
    double timeToEclipse_s{0.0};          //!< Time until next eclipse entry
    double eclipseDuration_s{0.0};        //!< Duration of next eclipse
    uint32_t activeBeams{0};            //!< Number of active beams
    double computeLoad{0.0};              //!< OBP compute utilization (0-1)
};

// ============================================================================
//  Interference Map Entry
// ============================================================================

struct InterferenceMapEntry
{
    uint32_t victimSatId{0};
    uint32_t victimBeamId{0};
    uint32_t aggressorSatId{0};
    uint32_t aggressorBeamId{0};
    double interference_dBm{0.0};
    double couplingLoss_dB{0.0};          //!< Antenna pattern overlap
    double angularSeparation_deg{0.0};
};

// ============================================================================
//  Traffic Prediction State
// ============================================================================

struct TrafficPrediction
{
    uint32_t beamId{0};
    double timestamp{0.0};
    std::vector<double> predictedLoad;    //!< Predicted load for next N steps
    std::vector<double> confidence;       //!< Per-step confidence
    double mse{0.0};                           //!< Prediction error (last round)
    uint32_t horizonSteps{0};
};

// ============================================================================
//  Dual Connectivity Session
// ============================================================================

struct DualConnSession
{
    uint32_t ueId{0};
    uint32_t tnGnbId{0};               //!< Terrestrial gNB ID
    uint32_t ntnSatId{0};              //!< NTN satellite ID
    uint32_t ntnBeamId{0};             //!< NTN beam ID
    double tnSplitRatio{0.0};            //!< Fraction via TN (0-1)
    double activationTime{0.0};
    bool splitBearerActive{false};
    uint8_t primaryPath{0};            //!< 0=TN, 1=NTN
};

} // namespace ns3

#endif // ORAN_NTN_TYPES_H
