/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Muhammad Uzair
 *
 * NTN Conditional Handover Algorithm
 *
 * Implements the 3GPP TS 38.331 CHO state machine with a novel TTE-aware
 * candidate cell selection mechanism for non-terrestrial networks.
 *
 * The algorithm:
 * 1. Network configures CHO with candidate cells and trigger type
 * 2. UE periodically monitors conditions (D1 location, signal quality)
 * 3. When conditions are met, TTE is computed for each candidate
 * 4. NOVEL: Candidate with longest TTE (above minimum) and sufficient
 *    signal quality is selected
 * 5. Handover executes to pre-selected candidate when serving cell degrades
 *
 * Standards positioning of the trigger classes (precise):
 *   - CondEvents A4, T1 (time) and D1 (distance) are Rel-17 NORMATIVE
 *     (TS 38.331 §5.5.4); in Rel-17 T1/D1 are configured TOGETHER WITH A4,
 *     not standalone (see ChoConfig::combineWithA4).
 *   - CondEvent D2 (distance with MOVING reference locations derived from
 *     the broadcast ephemeris) is Rel-18 (TS 38.331 §5.5.4.15a).
 *   - The elevation and timing-advance triggers are TR 38.821 §6 STUDIED
 *     mechanisms, not standardized CondEvents.
 *
 * Scope of the event conditions against TS 38.331 5.5.4 (what is NOT modeled):
 *   - A3 has an offset (a3Offset_dB) and a time-to-trigger but no separate
 *     hysteresis term, and the time-to-trigger restarts as soon as the
 *     entering inequality stops holding (there is no leaving condition with
 *     hysteresis).
 *   - D1 and D2 are evaluated without timeToTrigger, and an admitted
 *     candidate is dropped when the entering inequality stops holding, not on
 *     the leaving condition.
 *   - combineWithA4 times the A4 leg with a3TimeToTrigger; there is no
 *     separate A4 time-to-trigger.
 *   - The whole evaluation is a network-side decision model. No conditional
 *     reconfiguration is signalled and no UE-side procedure evaluates it.
 *
 * Reference: 3GPP TS 38.331 Section 5.3.5.8
 */

#ifndef NTN_CHO_ALGORITHM_H
#define NTN_CHO_ALGORITHM_H

#include "ntn-cho-cond-event-ie.h"
#include "ntn-orbit-predictor.h"
#include "ntn-tte-estimator.h"

#include <ns3/callback.h>
#include <ns3/event-id.h>
#include <ns3/nstime.h>
#include <ns3/object.h>
#include <ns3/traced-callback.h>

#include <map>
#include <limits>
#include <vector>

namespace ns3
{

/**
 * \ingroup ntn-cho
 * \brief 3GPP Rel-17 Conditional Handover algorithm with TTE-aware candidate selection
 */
class NtnChoAlgorithm : public Object
{
  public:
    /**
     * \brief CHO state machine states per 3GPP TS 38.331
     */
    enum ChoState
    {
        CHO_IDLE,                  //!< No CHO configured
        CHO_PREPARED,              //!< Candidate cells configured, monitoring not started
        CHO_CONDITION_MONITORING,  //!< Actively evaluating trigger conditions
        CHO_EXECUTING,             //!< Handover in progress to selected target
        CHO_COMPLETED              //!< Handover completed successfully
    };

    /**
     * \brief Types of CHO triggers supported
     */
    enum TriggerType
    {
        TRIGGER_EVENT_A3,          //!< Traditional RSRP offset trigger
        TRIGGER_LOCATION_D1,       //!< 3GPP condEventD1: distance to the fixed reference
                                   //!< locations (ChoConfig::d1UseFixedReferenceLocations),
                                   //!< or to the live beam center when none are configured
        TRIGGER_TIME_BASED,        //!< Timer-based beam dwell trigger
        TRIGGER_TTE_AWARE,         //!< NOVEL: TTE + location + quality
        TRIGGER_THZ_BEAM_QUALITY,  //!< Handover when THz beam tracking error exceeds threshold
        /**
         * NOVEL (3GPP Rel-19 conditional LTM): L1/L2-Triggered Mobility combined
         * with CHO reliability. Candidates are admitted on L1-filtered (moving-
         * average) low-latency measurements crossing serving + hysteresis for N
         * consecutive L1 reports AND passing the TTE stability filter; execution
         * is a MAC-CE-style fast cell switch (ltmSwitchDelay, tens of ms) instead
         * of the full RRC reconfiguration (t304-scale). Refs: 3GPP Rel-19 NR
         * mobility WI (conditional LTM); Ericsson Technology Review, "Reducing
         * handover interruption with L1/L2-Triggered Mobility".
         *
         * SCOPE (audit CHO-12), because "MAC-CE-style fast cell switch" reads
         * as a MAC-layer mechanism and is not one. There is no MAC CE, no TCI
         * state and no L1 measurement period distinct from the per-second SINR
         * samples the other triggers use. What differs between LTM and classic
         * CHO in this module is which constant is added to the interruption
         * accounting - ltmSwitchDelay instead of choExecutionDelay - and which
         * counter is incremented. The admission logic is real; the execution is
         * latency bookkeeping.
         */
        TRIGGER_LTM_CONDITIONAL,
        /**
         * NOVEL (PCHO — trajectory-prediction CHO for LEO): per-candidate SINR
         * trajectories are forecast over predictionHorizon by a linear-trend
         * predictor over the measurement history (documented stand-in for the
         * GRU predictor of Yang et al., "A Conditional Handover Strategy Based
         * on Trajectory Prediction for High-Speed Terminals in LEO Satellite
         * Networks") and fused with the ephemeris TTE; the handover triggers
         * BEFORE the predicted serving outage, toward the candidate that
         * maximizes the predicted time-of-stay.
         */
        TRIGGER_TRAJECTORY_PREDICTIVE,
        /**
         * 3GPP Rel-17 NTN CondEventT1 (time-based CHO). With a non-zero
         * ChoConfig::t1ThresholdEpoch this is the standardized condition: the
         * UE's UTC time lies inside [t1-Threshold, t1-Threshold + duration].
         * With t1ThresholdEpoch left at zero it is a NON-STANDARD fallback:
         * when the SERVING cell's remaining time-of-service (TTE from the
         * orbit predictor) drops inside t1WindowDuration, quality-passing
         * candidates are admitted. The paper's "time-based" trigger class
         * (Deng 2026 Sec. VI).
         */
        TRIGGER_TIME_T1,
        /**
         * Elevation-based NTN trigger: serving elevation (derived from the
         * ephemeris/GNSS slant range at the configured orbit altitude) falls
         * below elevationMinDeg while a candidate is above it plus
         * hysteresis. The paper's "elevation" trigger class.
         */
        TRIGGER_ELEVATION,
        /**
         * Timing-advance-based NTN trigger (Rel-18 discussion): the UE-side
         * TA (2 x slant/c from ephemeris+GNSS) exceeds taServingMax, or a
         * candidate offers at least taAdvantage less TA. The paper's
         * "timing-advance" trigger class.
         */
        TRIGGER_TIMING_ADVANCE,
        /**
         * 3GPP Rel-18 NTN CondEventD2 (TS 38.331 §5.5.4.15a): distance-based
         * CHO with MOVING reference locations derived from the broadcast
         * ephemeris. Entering condition: distance(UE, serving moving ref)
         * - hysteresisLocation > d2Thresh1_m AND distance(UE, candidate
         * moving ref) + hysteresisLocation < d2Thresh2_m. The moving
         * references are the live beam centers from the orbit predictor, so
         * they track the satellites (Earth-moving cells), unlike D1's fixed
         * reference semantics.
         */
        TRIGGER_DISTANCE_D2
    };

    /**
     * \brief CHO configuration parameters
     */
    struct ChoConfig
    {
        TriggerType triggerType = TRIGGER_TTE_AWARE;
        double d1Threshold_m = 50000.0;       //!< D1 distance threshold (50 km default)
        double qualityThreshold_dB = -3.0;    //!< Min SINR for candidate admission
        Time tteMinimum = Seconds(15.0);      //!< Min acceptable TTE
        Time conditionMonitorPeriod = Seconds(1.0); //!< Condition check interval
        uint8_t maxCandidates = 4;            //!< Max simultaneous prepared candidates
        Time t304Timer = Seconds(2.0);        //!< CHO execution timer
        double gainThreshold_dB = -3.0;       //!< Beam gain threshold for TTE computation
        Time tteEpsilon = Seconds(2.0);       //!< TTE tie-breaking window

        /// A19: require a candidate to BEAT the serving cell's own time-to-exit
        /// before handing over, so an equal predicted time-of-stay does not pay
        /// for the cost of a handover.
        ///
        /// The selection rule never read the serving cell's TTE at all, and the
        /// serving cell is excluded from the candidate map, so the comparison
        /// could not happen even implicitly. Measured consequence on
        /// ntn-cho-full-constellation: at the first decision tick the terminal
        /// left a satellite at 87 degrees elevation for one at 51 degrees with
        /// 1.8 dB less SINR, with tte_target and tte_serving BOTH saturated at
        /// the 120 s prediction horizon. Facing a tie it could not see, the
        /// policy switched.
        ///
        /// Set false to reproduce the pre-2026-09-02 behaviour for comparison.
        bool requireBetterThanServing = true;
        /**
         * Gate time-to-exit admission on the D1 location condition.
         *
         * TRIGGER_TTE_AWARE was built as "D1 plus a time-to-exit filter", so a
         * candidate had to satisfy CondEventD1 before its exit time was even
         * computed. D1 measures the terminal against a FIXED reference location
         * (TS 38.331 5.5.4.15), which suits quasi-Earth-fixed cells and does
         * not describe an Earth-moving cell at all. Set false to admit on
         * quality and time-to-exit alone. Default true keeps the original
         * behaviour.
         */
        bool tteRequireD1 = true;
        /**
         * Execute only when the SERVING cell is about to be lost.
         *
         * With this false, the time-to-exit rule switches as soon as some
         * candidate is predicted to outlast the serving cell, which hands over
         * early and repeatedly while the terminal is still well served. With it
         * true the rule waits until the serving cell's own predicted
         * time-to-exit falls to tteExitMargin (or its quality falls below
         * qualityThreshold_dB) and then takes the admissible candidate with the
         * longest predicted time-to-exit. Under exact prediction that greedy
         * choice covers a pass with the fewest handovers, which is why it is
         * offered as a policy rather than as a tuning of the eager rule.
         */
        bool tteExitTriggered = false;
        /**
         * Serving time-to-exit at or below which an exit-triggered handover is
         * executed. It has to cover the execution latency plus the prediction
         * error of the ephemeris in use; a margin that only covers the former
         * converts every early prediction error into a radio link failure.
         */
        Time tteExitMargin = Seconds(5.0);
        /**
         * The network's own ephemeris uncertainty, one sigma per RTN axis, in
         * metres. When any is non-zero the exit-triggered margin grows by
         * tteMarginZ standard deviations of the serving cell's predicted exit
         * time (NtnTteEstimator::ComputeTteSigma), computed for the pass the
         * terminal is actually on. Zero (the default) leaves the margin at
         * tteExitMargin.
         */
        double ephSigmaRadialM = 0.0;
        double ephSigmaAlongM = 0.0;
        double ephSigmaCrossM = 0.0;
        /// One-sided confidence multiplier on the exit-time sigma (2 covers ~97.7 %).
        double tteMarginZ = 2.0;
        /**
         * Serving quality below which an exit-triggered rule hands over at
         * once, whatever the predicted exit says. This is a link-loss safety
         * net, not the candidate quality floor: tying it to qualityThreshold_dB
         * makes a demanding floor fire on a perfectly usable serving cell at
         * every evaluation, and the rule degenerates into ping-pong. The default
         * sits at the radio-link Qin level.
         */
        double tteServingFloor_dB = -6.0;
        /**
         * How long the serving cell must stay below tteServingFloor_dB before
         * the safety net fires. Blockage is not predictable from an ephemeris,
         * so an exit-triggered rule has to fall back on measurements for it,
         * and a measurement trigger without a time-to-trigger reacts to every
         * shadowing dip. Zero keeps the immediate behaviour.
         */
        Time tteServingFloorTtt = Seconds(0);
        /**
         * N1: rank candidates by the EXPECTED USABLE time to exit, the
         * integral of the line-of-sight probability along the predicted pass
         * (NtnTteEstimator::SetLosProbabilityTable), instead of by the
         * geometric time to exit. With no LOS table configured, or under line
         * of sight, the two are equal and the rule is unchanged.
         */
        bool rankByUsableTime = false;
        /**
         * F3b: reuse a candidate's predicted exit between full recomputations.
         * Zero (the default) recomputes at every evaluation. When positive, a
         * candidate's time to exit (and usable time) is recomputed when this
         * long has passed or the terminal moved more than tteCacheMoveM since
         * the last computation, and otherwise aged by the elapsed time. The
         * serving cell's exit and its sigma are always recomputed.
         */
        Time tteCacheRefresh = Seconds(0);
        double tteCacheMoveM = 100.0;
        /**
         * N3: after a safety-net escape, the cell left is not a target for
         * this long unless it is the only one available. Zero disables it.
         */
        Time escapeHoldoff = Seconds(0);
        /**
         * Escape target margin: when the safety net fires, rank only the
         * candidates whose filtered quality is within this many dB of the
         * strongest one (negative = rank every candidate above the floor).
         */
        double escapeNearBestDb = -1.0;
        /**
         * R2 (escape target): when the safety net fires, take the prepared
         * candidate with the highest filtered quality that is above the floor
         * AND above the serving cell's filtered quality, the rule the
         * measurement fallback of the standardized conditions applies. The
         * default (false) keeps the earlier ranking by the predicted score,
         * ties by quality, which picked candidates just above the floor whose
         * filtered value lagged a fresh blockage.
         */
        bool escapeByQuality = false;
        double a3Offset_dB = 3.0;             //!< A3 event offset (for baseline)
        Time a3TimeToTrigger = MilliSeconds(160); //!< A3 TTT (for baseline)

        // ---- Rel-19 conditional LTM (TRIGGER_LTM_CONDITIONAL) ----
        uint8_t ltmL1FilterK = 4;             //!< L1 moving-average window (reports)
        /**
         * CHO-12: the L1 measurement PERIOD, distinct from the report cadence.
         *
         * The L1 filter used to advance on every UpdateMeasurement call, i.e.
         * on exactly the per-second SINR samples every other trigger consumes -
         * so "L1-filtered low-latency measurements" and the L3-rate
         * measurements were the same samples under two names, and there was no
         * L1 measurement period at all. Rel-19 LTM rests on L1 reporting being
         * FASTER than the L3 cadence; without a separate period there is
         * nothing faster about it.
         *
         * When non-zero, the L1 filter advances at most once per period and
         * ignores reports arriving inside it, so a scenario feeding
         * measurements at one rate and configuring another can show the two
         * cadences are genuinely different. GetL1SampleCount() against
         * GetMeasurementReportCount() makes that observable.
         *
         * Zero (the default) preserves the previous behaviour: every report
         * advances the filter.
         */
        Time ltmL1MeasurementPeriod = Seconds(0);
        double ltmHysteresis_dB = 1.0;        //!< L1 SINR hysteresis over serving
        uint8_t ltmConsecutiveReports = 2;    //!< consecutive L1 reports to trigger
        Time ltmSwitchDelay = MilliSeconds(25); //!< MAC-CE cell-switch latency

        // ---- Trajectory-predictive CHO (TRIGGER_TRAJECTORY_PREDICTIVE) ----
        Time predictionHorizon = Seconds(8.0);  //!< SINR forecast horizon
        uint8_t predictionMinSamples = 4;       //!< min history for a forecast
        Time minPredictedTos = Seconds(5.0);    //!< min predicted time-of-stay
        /// CHO-14: dwell before TRIGGER_TIME_BASED will admit a candidate.
        ///
        /// This is a POLICY trigger, not a 3GPP event: it hands over once the
        /// UE has been on its serving beam for this long and a candidate meets
        /// the quality threshold. The standardized time condition is
        /// TRIGGER_TIME_T1 (TS 38.331 condEventT1), which is a separate arm.
        Time beamDwellThreshold = Seconds(10.0);
        /// CHO-14: margin a candidate must beat the serving beam by before the
        /// dwell trigger admits it. A dwell timer with no margin churns the UE
        /// around a ring of equally poor beams each time it expires.
        double beamDwellHysteresis_dB = 1.0;
        double pchoHysteresis_dB = 1.0;         //!< predicted best-server margin

        // ---- Standardized NTN triggers (TIME_T1 / ELEVATION / TA) ----
        Time t1WindowDuration = Seconds(10.0); //!< CondEventT1 window duration
        /**
         * CHO-16: the ABSOLUTE epoch TS 38.331 condEventT1 actually keys on.
         *
         * CondEventT1 enters while the UE's own time lies inside
         * [t1-Threshold, t1-Threshold + duration], where t1-Threshold is an
         * absolute epoch broadcast in the conditional reconfiguration. What
         * this class implemented under that name was a SERVING-CELL
         * time-to-exit test: ephemeris-derived, useful, and not condEventT1.
         *
         * Set this to a non-zero epoch to evaluate the standardized condition.
         * Left at zero (the default) the trigger keeps the time-to-exit
         * behaviour every committed result was measured with, and warns once
         * that it is running a non-standard condition under a 3GPP name.
         */
        Time t1ThresholdEpoch = Seconds(0.0);
        /**
         * Wave 6A: UTC (Unix seconds) of simulation time 0, e.g. the SGP4
         * scenario epoch. condEventT1 is signalled as an absolute UTC instant
         * in 10 ms units since 1900 (TS 38.331 t1-Threshold-r17) and the UE
         * compares its own UTC time against it; t1ThresholdEpoch (sim time)
         * plus this offset is what gets encoded. 0 keeps sim time = Unix time.
         */
        double utcEpochUnixS = 0.0;
        /**
         * Wave 6A: condEventD1 hysteresisLocation-r17 in metres (sent in 10 m
         * steps). 0 (default) keeps the previous candidate-leg test.
         */
        double d1HysteresisLocation_m = 0.0;
        /**
         * Wave 6A: distanceThreshFromReference1 (serving reference) in metres.
         * TS 38.331 5.5.4.15 enters D1 when Ml1 - Hys > Thresh1 AND Ml2 + Hys <
         * Thresh2. Negative (default) evaluates only the candidate leg (Ml2,
         * d1Threshold_m), as before; set it to evaluate both legs.
         */
        double d1ServingThreshold_m = -1.0;
        /**
         * condEventD1 FIXED reference locations (TS 38.331 5.5.4.15,
         * referenceLocation1 for the serving leg Ml1 and referenceLocation2
         * for the candidate leg Ml2), as ECEF vectors in metres in the same
         * frame as the UE position given to UpdateUeKinematics().
         *
         * Set d1UseFixedReferenceLocations = true to measure D1 against these
         * two fixed points, which is what the standard specifies (D2 is the
         * event with moving references). One pair is held per algorithm
         * instance, so it applies to every candidate of that instance, as one
         * condEventD1 configuration does; after a handover the scenario has to
         * Configure() the pair for the new serving cell, as the network would
         * with a new conditional reconfiguration.
         *
         * DOCUMENTED FALLBACK when left false (the default): D1 measures the
         * distance to the candidate's (and, with d1ServingThreshold_m set, the
         * serving cell's) LIVE beam center from the orbit predictor, which
         * moves with the satellite for an Earth-moving cell. That is the
         * behavior every earlier result was produced with, but it is the D2
         * reference under D1 thresholds, not condEventD1. The algorithm logs a
         * warning once when it takes this fallback, and
         * IsD1ReferenceFixed() reports which reference is in use.
         */
        bool d1UseFixedReferenceLocations = false;
        Vector d1ReferenceLocation1; //!< referenceLocation1 (serving leg), ECEF m
        Vector d1ReferenceLocation2; //!< referenceLocation2 (candidate leg), ECEF m
        double elevationMinDeg = 10.0;         //!< serving-elevation handover floor
        double elevationHystDeg = 2.0;         //!< candidate must clear floor + hyst
        double orbitAltitudeKm = 550.0;        //!< shell altitude for elevation from slant
        Time taServingMax = MilliSeconds(8);   //!< max acceptable serving TA (2*slant/c)
        Time taAdvantage = MilliSeconds(1);    //!< min TA gain to admit a candidate

        // ---- Rel-18 CondEventD2 (TRIGGER_DISTANCE_D2) ----
        double d2Thresh1_m = 600000.0;  //!< serving moving-ref distance must EXCEED this
        double d2Thresh2_m = 500000.0;  //!< candidate moving-ref distance must be BELOW this
        double d2HysteresisLocation_m = 10000.0; //!< hysteresisLocation (TS 38.331)

        /**
         * Rel-17 combination semantics (per TS 38.331 §5.5.4): a CHO execution
         * condition may use ONE or TWO conditional events. D1/T1/D2 are valid
         * STANDALONE conditional triggers (CondEventD1/T1/D2). The quality
         * precondition (sinr >= qualityThreshold_dB) already implements the A4
         * entering condition with Thresh = qualityThreshold_dB; combineWithA4 =
         * true additionally enforces the A4 time-to-trigger (a3TimeToTrigger) as
         * a SECOND execution condition: the candidate must satisfy the quality
         * threshold CONTINUOUSLY for the TTT before a T1/D1/D2 admission fires.
         *
         * Default FALSE: a single-event CHO trigger is standards-valid, so the
         * D-event fires on its own geometry semantics; set true to require the
         * A4 quality-TTT as an optional second execution condition for added
         * robustness (a valid two-event config, but not mandatory).
         */
        bool combineWithA4 = false;

        // ---- RACH-less execution (RCHO; orthogonal to the trigger) ----
        bool rachLess = false;                  //!< skip RACH using ephemeris TA
        /**
         * P0-8: a RACH-less handover still sends RRCReconfigurationComplete to
         * the target on the pre-allocated uplink grant (TS 38.300 9.2.3.2,
         * Rel-18 RACH-less handover), one service-link traversal. When true (the
         * default) the modeled interruption of a RACH-less execution includes
         * that leg, slant / c, whenever the target slant range is known. False
         * reproduces the earlier pricing, which omitted it; the paper campaign
         * examples set it false explicitly to keep their published outputs.
         */
        bool countRachLessCompletion = true;
        /**
         * Fallback NTN RACH duration when no slant range is known for the
         * target. When the target's slant range IS known, the RACH cost is
         * computed slant-dependently instead of using this constant (a fixed
         * 80 ms misprices the RACH across a LEO pass where the slant RTT
         * varies by several ms).
         */
        Time rachDuration = MilliSeconds(80);
        Time rachProcessingDelay = MilliSeconds(20); //!< gNB/UE RACH processing on top of slant RTT
        Time choExecutionDelay = MilliSeconds(50); //!< RRC reconfig execution time

        /**
         * Number of one-way air-interface traversals the random-access
         * procedure costs.
         *
         * CHO-10. The slant-dependent RACH cost used to be 2*slant/c, i.e. a
         * SINGLE round trip, for a procedure that is four messages long. The
         * TS 38.321 section 5.1 contention-based four-step procedure is
         *
         *   msg1  preamble              UE  -> gNB   one way
         *   msg2  random-access response gNB -> UE   one way
         *   msg3  scheduled transmission UE  -> gNB   one way
         *   msg4  contention resolution  gNB -> UE   one way
         *
         * so it costs FOUR one-way traversals, or two slant round trips, plus
         * the RAR window and processing. Charging one round trip under-counted
         * every NTN handover by a full slant RTT: about 10 ms at a 1500 km
         * slant, which is the same order as the interruption being reported.
         *
         * Set to 2 for the two-step (msgA/msgB) procedure of the same clause.
         * Any other value is accepted so a study can price a variant, but the
         * count is written into the mechanism stats so a result always records
         * which procedure it assumed.
         */
        uint8_t rachOneWayTraversals = 4;
        /**
         * Random-access response window (TS 38.321 section 5.1.4,
         * ra-ResponseWindow). The UE monitors for msg2 across this window, so
         * it is part of the interruption whether or not the response arrives
         * early. Kept separate from rachProcessingDelay so the two can be
         * reported and varied independently.
         */
        Time rachResponseWindow = MilliSeconds(10);
    };

    /**
     * \brief Counters/latencies for the novel 6G handover mechanisms.
     */
    struct MechanismStats
    {
        uint32_t ltmSwitches = 0;        //!< LTM fast cell switches executed
        uint32_t pchoTriggers = 0;       //!< trajectory-predicted handovers
        uint32_t rachLessExecutions = 0; //!< handovers executed without RACH
        uint32_t rachExecutions = 0;     //!< handovers paying the full RACH
        /**
         * CHO-10: the one-way traversal count used to price the last RACH, so
         * a result records which random-access procedure it assumed rather
         * than leaving it implicit in a configuration that is not exported.
         */
        uint8_t lastRachTraversals = 0;
        /// CHO-10: the propagation share of the last RACH, in ms.
        double lastRachPropagationMs = 0.0;
        double lastInterruptionMs = 0.0; //!< interruption of the last handover
        double totalInterruptionMs = 0.0;//!< cumulative interruption
        /// Last ephemeris-pre-computed TA (us).
        ///
        /// CHO-12: this used to be written here and read only by example print
        /// statements - no code path fed it to a UE MAC or to N_TA, so
        /// "RACH-less" changed a counter and an interruption total and nothing
        /// about uplink transmit timing. SetPreCompensationSink now forwards it
        /// to a consumer on every RACH-less execution, so the value can be
        /// applied where timing advance actually lives.
        double lastPreCompTaUs = 0.0;
        uint32_t handoverFailures = 0;   //!< H2: real failures (T304 expiry / RRC failure).
                                         //!< Was structurally impossible before: T304 was
                                         //!< cancelled in the same call that armed it.
    };

    /**
     * \brief Information tracked for each candidate cell
     */
    struct CandidateInfo
    {
        uint16_t cellId = 0;
        uint32_t satId = 0;
        uint32_t beamId = 0;
        bool d1Met = false;               //!< D1 condition currently satisfied
        double sinr_dB = -100.0;          //!< Latest SINR measurement
        double gain_dB = -100.0;          //!< Latest beam gain
        Time tte = Seconds(0);            //!< Estimated time-to-exit
        Time d1MetSince = Seconds(0);     //!< When D1 was first met
        bool admitted = false;            //!< Passed TTE + quality filter
        Time lastUpdate = Seconds(0);     //!< Last measurement update time
        Time a4MetSince = Seconds(-1.0);  //!< When the A4 quality condition was first met (-1 = not met)
        Time a3MetSince = Seconds(-1.0);  //!< When the A3 entering inequality was first met (-1 = not met)

        // ---- Rel-19 conditional LTM state ----
        /**
         * CHO-12: what the D2 moving reference resolves to for this candidate.
         *
         * The only reference was the candidate's GROUND beam centre, so every
         * CondEventD2 evaluation was a ground-cell handover however the
         * scenario was framed, and a satellite-to-satellite CHO - the Rel-19
         * NTN-NTN case for Earth-moving cells - could not be expressed at all.
         *
         * SatelliteEphemeris resolves the reference to the TARGET SATELLITE's
         * own propagated position instead. For a spaceborne terminal, or an
         * inter-satellite handover, that is the distance the D2 thresholds are
         * about; the ground beam centre is a different quantity that happens to
         * be derived from the same ephemeris.
         */
        enum class ReferenceKind : uint8_t
        {
            GroundBeamCentre = 0, //!< default, unchanged behaviour
            SatelliteEphemeris,   //!< NTN-NTN: the target satellite itself
        };
        ReferenceKind referenceKind = ReferenceKind::GroundBeamCentre;

        double l1Filtered_dB = -100.0;
        /// CHO-12: when the L1 filter last advanced for this candidate.
        Time lastL1Sample{};              //!< when the L1 filter last advanced
        uint8_t l1AboveCount = 0;         //!< consecutive L1 reports above thresh
        uint32_t l1SampleSeq = 0;         //!< L1 filter advances seen so far
        uint32_t l1CountedSeq = 0;        //!< last L1 advance folded into l1AboveCount

        // ---- Trajectory-predictive CHO state ----
        std::vector<std::pair<double, double>> sinrHistory; //!< (t_s, sinr_dB)
        double predictedSinr_dB = -100.0; //!< forecast SINR at +horizon
        Time predictedTos = Seconds(0);   //!< predicted time-of-stay

        // ---- RACH-less execution state ----
        double slantRangeM = 0.0;         //!< ephemeris/GNSS slant range to sat

        /// F7: topocentric elevation fed by the scenario (NaN = not known; the
        /// elevation trigger then falls back to the slant-range relation).
        double elevationDeg = std::numeric_limits<double>::quiet_NaN();
        /// N1: expected usable time to exit (equals tte without a LOS table).
        Time usable = Seconds(0);
        /// F3b: prediction cache.
        Time tteAt = Seconds(0);
        Time usableAt = Seconds(0);
        Time tteComputedAt = Seconds(-1);
        Vector tteUeEcef;
    };

    static TypeId GetTypeId();
    NtnChoAlgorithm();
    ~NtnChoAlgorithm() override;

    /**
     * \brief Configure the CHO algorithm
     */
    void Configure(ChoConfig config);

    /**
     * \brief Get current CHO configuration
     */
    ChoConfig GetConfig() const;

    /**
     * \brief Set the TTE estimator
     */
    void SetTteEstimator(Ptr<NtnTteEstimator> estimator);

    /**
     * \brief Set the orbit predictor
     */
    void SetOrbitPredictor(Ptr<NtnOrbitPredictor> predictor);

    /**
     * \brief Add a candidate cell for CHO preparation
     * \param cellId Logical cell identifier
     * \param satId Satellite identifier
     * \param beamId Beam identifier
     */
    void AddCandidateCell(uint16_t cellId, uint32_t satId, uint32_t beamId);

    /**
     * \brief Remove a candidate cell
     */
    void RemoveCandidateCell(uint16_t cellId);

    /**
     * \brief Clear all candidate cells
     */
    void ClearCandidates();

    /**
     * \brief Update measurement for a candidate cell
     * \param cellId Cell identifier
     * \param sinr_dB Measured SINR
     * \param gain_dB Measured beam gain. Stored in CandidateInfo::gain_dB for
     *        tracing only: no trigger or selection rule reads it.
     */
    void UpdateMeasurement(uint16_t cellId, double sinr_dB, double gain_dB);

    /**
     * \brief Update the MEASURED serving-cell SINR (drives the LTM hysteresis
     *        comparison and the trajectory-predicted serving outage).
     */
    void UpdateServingMeasurement(double sinr_dB);

    /**
     * \brief Set the serving cell (initial attach or after an external HO).
     */
    void SetServingCell(uint16_t cellId);

    /**
     * \brief Cell currently serving the UE according to the CHO state machine.
     * H2: this is committed by NotifyHandoverComplete() on CONFIRMED radio
     * completion, so it reflects where the UE actually is — not where a
     * decision hoped to send it.
     */
    uint16_t GetServingCellId() const { return m_servingCellId; }

    /**
     * \brief Feed the live ephemeris/GNSS slant range (m) for a candidate's
     *        satellite. Enables RACH-less execution: TA = 2*slant/c is
     *        pre-compensated (TS 38.821 §6.3.3) so the RACH is skipped.
     */
    void UpdateCandidateSlantRange(uint16_t cellId, double slantRangeM);

    /// F7: feed the true topocentric elevation (deg) of a candidate or the
    /// serving cell, as the terminal's own GNSS and the ephemeris give it.
    void UpdateCandidateElevation(uint16_t cellId, double elevationDeg);

    /// N2/F3b: seed a candidate's prediction cache with a time to exit (and
    /// usable time) the network has just computed, e.g. while choosing the
    /// prepared set, so the next evaluation does not recompute it.
    void SeedCandidatePrediction(uint16_t cellId, Time tte, Time usable);

    /// N3: true when the last SelectBestCandidate() chose through the safety net.
    bool LastSelectionViaSafetyNet() const { return m_lastSelectViaNet; }

    /// F3b: number of full time-to-exit evaluations performed so far.
    uint64_t GetTteEvaluationCount() const { return m_tteEvalCount; }

    /// CHO-4: true when the serving cell's own geometry is known, i.e. the
    /// standardized triggers that compare candidate against serving can run.
    bool HaveServingState() const { return m_haveServingState; }

    /// Wave 6A: condEventT1-r17 exactly as the configured T1 window would be
    /// signalled (10 ms UTC threshold since 1900, 100 ms duration steps).
    CondEventT1Ie GetCondEventT1Ie() const;
    /// Wave 6A: condEventD1-r17 distance fields as signalled (50 m / 10 m steps).
    CondEventD1Ie GetCondEventD1Ie() const;
    /// True when D1 is measured against the fixed referenceLocation1/2 of the
    /// configuration (TS 38.331 5.5.4.15); false when it runs the documented
    /// moving-beam-center fallback (see ChoConfig::d1UseFixedReferenceLocations).
    bool IsD1ReferenceFixed() const { return m_config.d1UseFixedReferenceLocations; }

    /// CHO-5: true when \p t cannot evaluate without an orbit predictor and a
    /// TTE estimator. Selecting such a trigger without calling
    /// NtnChoHelper::SetupConstellation() leaves it permanently unable to fire.
    /// TRIGGER_LOCATION_D1 answers true here because its default reference is
    /// the predictor's beam center; configured with fixed reference locations
    /// it needs no predictor, which EvaluateConditions() accounts for.
    static bool TriggerNeedsOrbitPredictor(TriggerType t);
    /// CHO-5: true when \p t cannot evaluate without a time-to-exit estimator.
    /**
     * \brief Whether the trigger's condition is evaluated from a time-to-exit.
     *
     * CHO-16 caveat: TRIGGER_TIME_T1 answers true here because its default
     * (non-standard) arm runs on a time-to-exit. Configured with a non-zero
     * ChoConfig::t1ThresholdEpoch it evaluates the TS 38.331 absolute-epoch
     * window instead and needs no estimator, which EvaluateConditions()
     * accounts for at the guard.
     */
    static bool TriggerNeedsTteEstimator(TriggerType t);

    /**
     * \brief Counters/latencies of the novel mechanisms (LTM/PCHO/RACH-less).
     */
    MechanismStats GetMechanismStats() const;

    /// CHO-12: L1 filter advances, and total measurement reports consumed.
    /// Equal counts mean the L1 cadence is the report cadence - which is what
    /// "no distinct L1 measurement period" looks like from outside.
    uint64_t GetL1SampleCount() const { return m_l1Samples; }
    uint64_t GetMeasurementReportCount() const { return m_measReports; }

    /**
     * \brief Start condition monitoring
     *
     * Evaluates once and then every ChoConfig::conditionMonitorPeriod. The
     * loop pauses while a handover is executing and resumes when it completes
     * or fails (T304), for as long as candidates remain, until
     * StopMonitoring(), CancelHandover() or ClearCandidates(). Calling it
     * again restarts the loop; it does not start a second one. The UE
     * position is the one given here until UpdateUeKinematics() refreshes it.
     *
     * \param uePosition Current UE position
     * \param ueVelocity UE velocity vector
     */
    void StartMonitoring(GeoCoordinate uePosition, Vector ueVelocity);

    /**
     * \brief Refresh the UE kinematics the geometric triggers evaluate against.
     *
     * StartMonitoring() also seeds these, but it transitions state and starts a
     * self-scheduling evaluation loop, so a scenario that drives
     * EvaluateConditions() on its own cadence cannot use it to keep the UE
     * position current. Without a call to one of the two, D1, D2, T1 and the
     * TTE estimator evaluate against a default-constructed position while the
     * radio flies the real one.
     *
     * \param uePosition current UE position
     * \param ueVelocity current UE velocity
     */
    void UpdateUeKinematics(GeoCoordinate uePosition, Vector ueVelocity);

    /**
     * \brief Stop condition monitoring
     */
    void StopMonitoring();

    /**
     * \brief Evaluate all conditions and update candidates
     *
     * Called periodically during CHO_CONDITION_MONITORING state.
     * For each candidate:
     *   1. Check D1 condition (distance to beam center < threshold)
     *   2. Check signal quality (SINR > quality threshold)
     *   3. Compute TTE if both conditions met
     *   4. Admit candidate if TTE >= minimum
     */
    void EvaluateConditions();

    /**
     * \brief Select the best candidate using TTE-aware algorithm (NOVEL)
     *
     * THE CORE NOVEL ALGORITHM:
     * 1. Filter: remove candidates with SINR < Q_threshold
     * 2. Filter: remove candidates with TTE < TTE_minimum
     * 3. Select: candidate with maximum TTE
     * 4. Tie-break: if multiple candidates within epsilon, pick highest SINR
     *
     * \return Cell ID of best candidate (0 if none available)
     */
    /**
     * Sentinel returned by the selectors when no candidate qualifies.
     *
     * SelectBestCandidate, SelectBaselineA3 and SelectBaselineLocationOnly are
     * public and all three return this when nothing is admissible, so a caller
     * has to be able to name it. It was private, which left every caller
     * comparing against a bare 0.
     */
    static constexpr uint16_t INVALID_CELL_ID = 0;

    uint16_t SelectBestCandidate() const;

    /**
     * \brief Test-only seam: set the admission state a candidate would have
     *        reached through EvaluateConditions.
     *
     * CHO-9. SelectBestCandidate admits on `admitted && d1Met && sinr >=
     * qualityThreshold && tte >= tteMinimum`, and the first three of those are
     * produced by the trigger machinery from live geometry. A unit test of the
     * SELECTION rule cannot get there without standing up an orbit predictor
     * and a TTE estimator, which is why the test that carried this module's
     * name asserted object construction instead and left the ranking, the
     * quality filter, the TTE-minimum filter and the epsilon tie-break with no
     * coverage at all.
     *
     * This sets that state directly so the selection rule can be exercised on
     * hand-computed inputs. It deliberately does not touch SINR: use
     * UpdateMeasurement for that, so a test still goes through the normal path
     * for the quantity the normal path owns.
     *
     * Not for scenario use. Calling this outside a test makes the selector act
     * on a TTE nothing measured.
     *
     * \param cellId   candidate to modify
     * \param tte      time-to-exit to attribute to it
     * \param admitted whether the trigger admitted it
     * \param d1Met    whether its D1 geometric condition holds
     */
    void SetCandidateStateForTest(uint16_t cellId, Time tte, bool admitted, bool d1Met);

    /// CHO-12: mark a candidate as NTN-NTN, so its D2 moving reference is the
    /// target SATELLITE's ephemeris rather than its ground beam centre.
    /// \return false if the cell is not a registered candidate.
    bool SetCandidateReferenceIsSatellite(uint16_t cellId, bool isSatellite);
    /// What a candidate's D2 reference currently resolves to.
    bool GetCandidateReferenceIsSatellite(uint16_t cellId) const;

    /**
     * \brief The algorithm's own admission verdict for one candidate.
     *
     * Reports what EvaluateConditions() actually decided, so a scenario can log
     * the algorithm's state instead of recomputing an admission rule beside it.
     * A parallel oracle cannot disagree with itself, which is how a run can
     * write a file full of admitted candidates while the algorithm admitted
     * none.
     *
     * \param cellId candidate cell
     * \return true if the candidate is currently admitted
     */
    bool IsCandidateAdmitted(uint16_t cellId) const;

    /**
     * \brief The time-to-exit the algorithm currently holds for a candidate.
     *
     * \param cellId candidate cell
     * \return the stored TTE, or zero if the cell is not a candidate
     */
    Time GetCandidateTte(uint16_t cellId) const;
    /// Test seam: the D2 moving-reference distance for a candidate, so the
    /// reference KIND can be checked without standing up a full D2 evaluation.
    double DistanceToMovingReferenceForTest(uint16_t cellId) const;

    /**
     * \brief Consumer for the pre-compensated timing advance (CHO-12).
     *
     * Fired on every RACH-less execution with the target's round-trip
     * propagation and the amount the UE pre-compensates - which, when
     * pre-compensation is applied from ephemeris and GNSS (TS 38.821 section
     * 6.3.3), are the same value, leaving no residual for the gNB to correct.
     *
     * Point this at something that owns timing advance -
     * NtnFapiSapBridge::SetNtnTimingAdvance is the consumer in this tree - and
     * the decision stops being bookkeeping: the residual TA reported in the
     * FAPI RACH.indication drops to zero when RACH-less is on and is the whole
     * round trip when it is off.
     */
    typedef Callback<void, Time, Time> PreCompensationSink;
    void SetPreCompensationSink(PreCompensationSink cb) { m_preCompSink = cb; }

    /**
     * \brief Select using baseline A3 algorithm (for comparison)
     * \return Cell ID of best candidate per A3 criterion
     */
    uint16_t SelectBaselineA3(double servingSinr_dB) const;

    /**
     * \brief Select using baseline location-only algorithm (for comparison)
     * \return Cell ID based on D1 condition only (no TTE)
     */
    uint16_t SelectBaselineLocationOnly() const;

    /**
     * \brief Execute handover to a target cell
     *
     * Ignored (with a warning) while a previous execution is still in flight
     * (state CHO_EXECUTING, T304 running): TS 38.331 5.3.5.8.3 has one
     * reconfiguration-with-sync at a time.
     *
     * \param targetCellId Target cell identifier
     */
    void ExecuteHandover(uint16_t targetCellId);

    /**
     * \brief Cancel ongoing CHO
     */
    void CancelHandover();

    /**
     * \brief Report the OUTCOME of a handover that ExecuteHandover() requested.
     *
     * H2: the outcome of a handover is not knowable at request time — it is
     * decided by the radio, one X2 round trip later. Wire this to the stack's
     * RRC completion trace (NrGnbRrc HandoverEndOk via
     * NtnRealStackHelper::GetHandoverCount()/TriggerHandover) so that:
     *   - success stops T304 (TS 38.331 5.3.5.8.3), commits the serving cell,
     *     and RE-ARMS the remaining candidates (Rel-17 attemptCondReconfig);
     *   - no report before T304 expires = a real handover failure.
     * If no handover callback is registered the model self-completes and says
     * so, for standalone decision-model / unit-test use.
     *
     * \param cellId  target cell the UE actually landed on
     * \param success true if the RRC reported completion
     */
    void NotifyHandoverComplete(uint16_t cellId, bool success);

    /**
     * \brief Get current CHO state
     */
    ChoState GetState() const;

    /// Exit margin the last exit-triggered evaluation applied (base + z sigma).
    Time GetLastExitMargin() const { return m_lastExitMargin; }

    /// R2 (signaling count): serving-cell time to exit computed by the last
    /// exit-triggered evaluation, and the candidate that would be the planned
    /// target at that instant (INVALID_CELL_ID when none is admissible). A
    /// network that signals the rule as a CondEventT1 window on one candidate
    /// has to re-send the window whenever either of them moves.
    Time GetLastServingTte() const { return m_lastServingTte; }
    uint16_t GetPlannedTarget() const { return m_plannedTarget; }

    /**
     * \brief Get information about all candidates
     */
    std::map<uint16_t, CandidateInfo> GetCandidates() const;

    /**
     * \brief Get number of admitted candidates
     */
    uint32_t GetNumAdmittedCandidates() const;

    // Callback types
    typedef Callback<void, uint16_t, uint16_t> HandoverExecutionCallback;
    //                    sourceCellId, targetCellId
    typedef Callback<void, uint16_t, double, Time> CandidateAdmittedCallback;
    //                    cellId,  sinr,  tte

    /**
     * \brief Set callback for handover execution
     */
    void SetHandoverExecutionCallback(HandoverExecutionCallback cb);

    /**
     * \brief Set callback for candidate admission
     */
    void SetCandidateAdmittedCallback(CandidateAdmittedCallback cb);

    /**
     * Per-satellite ephemeris sigmas for the exit margin, as (radial, along,
     * cross) in metres, indexed by satellite id. When set, the exit-triggered
     * margin uses these sigmas for the serving satellite instead of the
     * config's single triple, so the network can budget, for instance, each
     * satellite by the age of its element set. Null (the default) keeps the
     * config sigmas.
     */
    typedef Callback<Vector, uint32_t> EphSigmaProvider;
    void SetEphSigmaProvider(EphSigmaProvider cb);

    // Trace sources
    TracedCallback<uint16_t, uint16_t, Time> m_handoverExecutedTrace;
    //              source,  target,  timeOfStay
    TracedCallback<uint16_t, bool, std::string> m_handoverOutcomeTrace;
    //              cellId,  success, reason
    TracedCallback<uint16_t, double, Time, bool> m_candidateEvalTrace;
    //              cellId,  sinr,   tte,   admitted
    TracedCallback<ChoState, ChoState> m_stateTransitionTrace;
    //              oldState, newState

  protected:
    void DoDispose() override;

  private:
    /**
     * \brief Periodic condition evaluation callback
     */
    void DoEvaluateConditions();

    /**
     * \brief Transition CHO state machine
     */
    void TransitionState(ChoState newState);

    /**
     * \brief Leave CHO_EXECUTING / CHO_COMPLETED for the state the candidate
     *        set calls for.
     *
     * No candidates: CHO_IDLE. Candidates and a monitoring loop that was
     * started: CHO_CONDITION_MONITORING, with the periodic evaluation
     * rescheduled. Candidates and no loop: CHO_PREPARED.
     */
    void ReturnToRest();

    /**
     * \brief Check D1 condition for a candidate
     *
     * Against the fixed reference locations of the configuration when
     * ChoConfig::d1UseFixedReferenceLocations is set, otherwise against the
     * live beam centers (documented fallback).
     */
    bool CheckD1Condition(const CandidateInfo& cand) const;

    /**
     * \brief Distance (m) from the UE to a cell's MOVING reference location
     * (the live ephemeris-derived beam center), used by CondEventD2.
     * \return distance in meters, or -1 when no orbit predictor / snapshot.
     */
    double DistanceToMovingReference(const CandidateInfo& cand) const;

    ChoState m_state;                                  //!< Current state
    mutable Time m_servingBelowFloorSince{Seconds(-1)}; //!< serving below tteServingFloor_dB since
    mutable Time m_lastExitMargin{Seconds(0)}; //!< last exit-triggered margin applied
    EphSigmaProvider m_ephSigmaProvider; //!< per-satellite margin sigmas (null: config)
    mutable bool m_lastSelectViaNet{false};    //!< N3: last selection used the safety net
    mutable Time m_lastServingTte{Seconds(-1)}; //!< R2: last serving time to exit
    mutable uint16_t m_plannedTarget{0};        //!< R2: planned target at the last evaluation
    uint16_t m_escapedCell{0};                 //!< N3: cell left through the safety net
    Time m_escapedAt{Seconds(-1e9)};           //!< N3: when
    mutable uint64_t m_tteEvalCount{0};        //!< F3b: full TTE evaluations
    /// F3b/N1: refresh (or age) a candidate's predicted exit and usable time.
    void RefreshPrediction(CandidateInfo& cand);
    ChoConfig m_config;                                //!< Configuration
    std::map<uint16_t, CandidateInfo> m_candidates;    //!< cellId -> CandidateInfo
    uint16_t m_servingCellId;                          //!< Current serving cell
    /// CHO-14: when the UE attached to m_servingCellId, for the dwell trigger.
    Time m_servingSince{Seconds(0)};
    /// CHO-16: warn once when T1 runs the non-standard fallback.
    mutable bool m_t1FallbackWarned{false};
    mutable bool m_t1ClampWarned{false};
    /// CHO-4: the serving cell's own geometry, kept OUTSIDE m_candidates.
    ///
    /// Rel-17 CHO keeps prepared candidates across an execution, and the cell
    /// just moved to is no longer a candidate, so NotifyHandoverComplete
    /// correctly erases it from the candidate map. But four standardized
    /// triggers (T1, elevation, timing-advance, D2) read the SERVING cell's
    /// satId/beamId/slantRange out of that same map to compare against a
    /// candidate. After the first successful handover the lookup missed and
    /// every one of them returned early, so they were permanently dead for the
    /// rest of the run while still being reported as the active trigger.
    CandidateInfo m_servingState;
    bool m_haveServingState{false};
    bool m_predicateCheckDone{false}; ///< CHO-5: one-shot trigger/predictor sanity check
    GeoCoordinate m_uePosition;                        //!< Latest UE position
    Vector m_ueVelocity;                               //!< UE velocity

    Ptr<NtnTteEstimator> m_tteEstimator;              //!< TTE computation engine
    Ptr<NtnOrbitPredictor> m_orbitPredictor;           //!< Orbit prediction engine

    EventId m_monitorEvent;                            //!< Periodic monitor event
    bool m_monitoringActive{false};                    //!< StartMonitoring() loop requested
    mutable bool m_d1FallbackWarned{false};            //!< D1 moving-reference fallback warned
    EventId m_t304Event;                               //!< T304 timer event
    Time m_lastHoTime;                                 //!< Time of last handover (for ToS)
    uint16_t m_lastSourceCell;                         //!< Last source cell (for ping-pong)
    uint16_t m_pendingTargetCell{0};                   //!< H2: target of the in-flight handover
    bool m_pendingPingPong{false};                     //!< H2: was the in-flight HO a ping-pong

    HandoverExecutionCallback m_hoCallback;
    CandidateAdmittedCallback m_admitCallback;

    // ---- Novel 6G mechanism state (LTM / PCHO / RACH-less) ----
    double m_servingSinr_dB{-100.0};   //!< latest MEASURED serving SINR
    std::vector<std::pair<double, double>> m_servingSinrHistory; //!< (t_s, sinr)
    MechanismStats m_mechStats;
    uint64_t m_l1Samples{0};
    uint64_t m_measReports{0};
    PreCompensationSink m_preCompSink;        //!< novel-mechanism counters

    /**
     * \brief Linear-trend forecast of a SINR history at +horizon seconds
     *        (documented stand-in for the PCHO GRU predictor).
     * \return forecast SINR (dB), or the last sample if history is too short.
     */
    double ForecastSinr(const std::vector<std::pair<double, double>>& history,
                        double horizonS) const;

    /// Evaluate the Rel-19 conditional-LTM admission for one candidate. The
    /// consecutive-report count advances once per L1 filter advance (see
    /// UpdateMeasurement and ChoConfig::ltmL1MeasurementPeriod), not once per
    /// call, so the evaluation cadence does not shorten the report count.
    void EvaluateLtmConditional(CandidateInfo& cand);
    /// Standardized NTN trigger classes (TIME_T1 / ELEVATION / TIMING_ADVANCE).
    void EvaluateStandardNtnTrigger(CandidateInfo& cand);

    /**
     * \brief Evaluate the TS 38.331 CondEventA3 entering condition for one candidate.
     *
     * Mn + Ofn + Ocn - Hys > Mp + Ofp + Ocp + Off, held for a3TimeToTrigger.
     * A3 is a pure measurement event: it does not involve the D1 location
     * condition and it computes no time-to-exit.
     *
     * \param cand the candidate to evaluate, admitted in place
     */
    void EvaluateEventA3(CandidateInfo& cand);
    /// CHO-14: TRIGGER_TIME_BASED. Admit once the UE has dwelt on its serving
    /// beam for Config::beamDwellThreshold and the candidate is usable.
    void EvaluateBeamDwell(CandidateInfo& cand);
    /// Elevation (deg) from an ephemeris/GNSS slant range at the configured
    /// shell altitude (spherical-Earth relation); NaN if range is invalid.
    double ElevationFromSlantDeg(double slantRangeM) const;
    /// CHO-4: the serving cell's geometry, wherever it currently lives.
    const CandidateInfo* ServingState() const;

    /// Evaluate the trajectory-predictive (PCHO) admission for one candidate.
    void EvaluateTrajectoryPredictive(CandidateInfo& cand);

    /**
     * \brief Evaluate THz beam quality for a candidate
     * \param candidateIdx Cell ID of the candidate
     * \return true if pointing error and THz SNR are within thresholds
     */
    bool EvaluateThzBeamQuality(uint32_t candidateIdx) const;

    /**
     * \brief Compute TTE for a THz narrow beam
     * \param candidateIdx Cell ID of the candidate
     * \return TTE in seconds based on THz beam footprint
     */
    double ComputeThzBeamTte(uint32_t candidateIdx) const;

    /**
     * \brief Prepare multi-band (Ka + THz) candidate sets
     *
     * For each candidate, evaluate both Ka-band and THz quality.
     * THz is used as primary when available, Ka-band as fallback.
     */
    void PrepareMultiBandCandidates();

    double m_thzBeamTrackingThreshold_deg; //!< Max pointing error before HO trigger (default 0.3 deg)
    double m_thzSnrThreshold_dB;           //!< Min THz SNR for candidate admission (default 0 dB)
    bool m_enableMultiBandCho;             //!< Enable Ka+THz dual candidate sets
    double m_thzBeamwidth_deg;             //!< THz beam 3dB beamwidth for TTE calc (default 0.5 deg)

};

} // namespace ns3

#endif // NTN_CHO_ALGORITHM_H
