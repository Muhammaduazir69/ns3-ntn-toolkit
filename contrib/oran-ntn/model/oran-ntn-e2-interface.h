/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-only
 * Author: Muhammad Uzair
 *
 * O-RAN E2 Interface for NTN
 *
 * Implements E2AP protocol between E2 Nodes (NTN gNBs / satellites)
 * and the Near-RT RIC. Supports E2SM-KPM (monitoring) and E2SM-RC
 * (control) service models per O-RAN.WG3.E2AP R004 v07.00 (ETSI TS 104 038 v4.1.0, 2025).
 *
 * Adaptations for NTN:
 *   - Feeder-link-aware E2 message scheduling (batch during visibility)
 *   - Propagation-delay-tolerant subscription management
 *   - On-board buffering for store-and-forward E2 reports
 *   - Multi-hop (ISL) E2 delay only through OranNtnE2Path or the packet
 *     transport; the E2 node itself has no ISL relay logic
 *
 * Transport abstraction (read before citing this model):
 *   E2AP-over-SCTP is NOT simulated. Indications and RC actions are
 *   delay-modeled simulator events: each direction is delivered via
 *   Simulator::Schedule(FeederLinkDelay), i.e. one feeder-link delay on
 *   the measurement uplink (node -> RIC) and one on the control downlink
 *   (RIC -> node). ns-3 mainline applies the same substitution for the
 *   S1-AP/X2-AP control planes (UDP or direct calls instead of SCTP).
 *   Wire-level E2 (E2AP/ASN.1-PER over SCTP) via flexric-bridge is
 *   roadmapped (W8, gated on the FlexRIC Docker run).
 */

#ifndef ORAN_NTN_E2_INTERFACE_H
#define ORAN_NTN_E2_INTERFACE_H

#include "oran-ntn-loop-latency-probe.h"
#include "oran-ntn-types.h"

#include <ns3/callback.h>
#include <ns3/event-id.h>
#include <ns3/nstime.h>
#include <ns3/object.h>
#include <ns3/traced-callback.h>

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace ns3
{

class OranNtnE2Transport;

// ============================================================================
//  E2 Subscription Management
// ============================================================================

/**
 * \brief Subscription request from Near-RT RIC to E2 Node
 */
struct E2Subscription
{
    // Every scalar has a default initializer so `E2Subscription sub;` followed by
    // a partial fill never hands an indeterminate value to the E2 node.
    uint32_t subscriptionId{0};
    uint32_t ricRequestorId{0};
    uint32_t ranFunctionId{0};     //!< 2 = KPM, 3 = RC
    Time reportingPeriod;          //!< KPM reporting interval
    bool eventTrigger{false};      //!< true = event-driven, false = periodic
    double eventThreshold{0.0};    //!< Threshold for event trigger

    // NTN extensions
    /// ORAN-05: buffer indications on board while the feeder link is down and
    /// deliver them when it returns.
    ///
    /// Defaults TRUE. It used to default false and all thirteen shipped xApps
    /// set it false explicitly, so the on-board buffer this class implements was
    /// unreachable in every shipped configuration and a feeder outage silently
    /// discarded telemetry. Store-and-forward across a visibility gap is the
    /// correct behaviour for an orbiting E2 node, and is what the buffer, its
    /// size limit and its drop counters exist for.
    bool batchOnVisibility = true;
    Time maxBufferAge;             //!< Max age before discarding buffered reports
    /// Requested by several xApps but NOT consumed by OranNtnE2Node: the node has
    /// no ISL relay path of its own. A multi-hop E2 path is modeled only when the
    /// scenario installs OranNtnE2Path (which sets the feeder delay from the ISL
    /// route) or the packet transport.
    bool useIslRelay{false};
};

/**
 * \brief E2 indication (report or insert) sent from E2 Node to Near-RT RIC
 */
struct E2Indication
{
    uint32_t subscriptionId{0};
    uint32_t ranFunctionId{0};
    double timestamp{0.0};
    E2KpmReport kpmReport;          //!< Populated if ranFunctionId == 2
    bool isBuffered{false};         //!< Was this report buffered (NTN delay)
    Time originalTimestamp;         //!< When the indication was produced (measurement time: kpmReport.timestamp)
    Time deliveryDelay;             //!< Feeder link + processing delay
};

// ============================================================================
//  E2 Node (runs on each NTN gNB / satellite)
// ============================================================================

/**
 * \ingroup oran-ntn
 * \brief E2 Node agent running on NTN gNB or on-board satellite processor
 *
 * Manages E2 subscriptions, collects KPM metrics, executes RC actions,
 * and handles NTN-specific challenges (buffering, ISL relay, timing).
 *
 * E2 transport abstraction: E2AP-over-SCTP is NOT simulated.
 * Indications and RC actions are delay-modeled events — feeder-link
 * delay applied on EACH direction (uplink indications through
 * SubmitKpmMeasurement(), downlink actions through ReceiveRcAction()).
 * This is the same substitution ns-3 mainline uses for S1/X2 control.
 * Wire-level E2 via flexric-bridge is roadmapped (W8).
 *
 * Loop-timing realism knobs:
 *   - Attribute "AlignToControlLoop" (default false): when true,
 *     indications that have crossed the feeder link are queued and
 *     dispatched to the RIC/xApp callback only on the next Near-RT RIC
 *     control-loop tick ("ControlLoopPeriod"), so the modeled loop is
 *     measure -> feeder -> loop tick -> feeder -> apply instead of the
 *     optimistic inline execution.
 *   - Attribute "UnixEpochOffset" (default 0 = pure simulation time):
 *     when nonzero, indication timestamps are offset + sim-time so
 *     external consumers (e.g. the FlexRIC bridge) see Unix-like stamps.
 */
class OranNtnE2Node : public Object
{
  public:
    static TypeId GetTypeId();
    OranNtnE2Node();
    ~OranNtnE2Node() override;

    // ---- Configuration ----
    void SetNodeId(uint32_t gnbId);
    void SetIsNtn(bool isNtn);
    void SetFeederLinkDelay(Time delay);
    void SetOnBoardBufferSize(uint32_t maxReports);

    uint32_t GetNodeId() const;
    bool IsNtn() const;
    Time GetFeederLinkDelay() const;

    // ---- E2 Setup ----
    /**
     * \brief Register supported RAN functions (KPM, RC)
     */
    void RegisterRanFunction(uint32_t functionId, const std::string& description);

    // ---- Subscription handling ----
    /**
     * \brief Process incoming E2 subscription request from RIC
     */
    bool HandleSubscriptionRequest(const E2Subscription& sub);
    void HandleSubscriptionDelete(uint32_t subscriptionId);
    std::vector<E2Subscription> GetActiveSubscriptions() const;

    // ---- KPM Reporting ----
    /**
     * \brief Submit a KPM measurement from the local gNB/satellite stack
     *
     * The E2 Node will buffer and deliver according to subscription config.
     */
    void SubmitKpmMeasurement(const E2KpmReport& report);

    /**
     * \brief Force flush all buffered reports (e.g., feeder link just became available)
     */
    void FlushBufferedReports();

    // ---- RC Action execution ----
    typedef Callback<bool, E2RcAction> RcActionCallback;

    /**
     * \brief Register callback for executing RC actions from xApps
     */
    void SetRcActionCallback(RcActionCallback cb);

    /**
     * \brief Execute an RC action received from the RIC
     * \return true if action was executed successfully
     */
    bool ExecuteRcAction(const E2RcAction& action);
    /// ORAN-10: how many RC controls arrived as E2SM-RC bytes and decoded
    /// successfully. Zero on a run that routed handover actions means the
    /// service model has fallen off the control path again.
    uint64_t GetRcControlsDecoded() const { return m_rcControlsDecoded; }

    /**
     * \brief Deliver an RC action from the RIC over the RETURN feeder path.
     *
     * The action executes after FeederLinkDelay, mirroring the uplink
     * indication delay — so a full control loop costs one feeder delay in
     * each direction (E2AP-over-SCTP is not simulated; see class doc).
     *
     * \return false when the feeder link is down: the action is not delivered
     *         (RIC Control is not stored and forwarded), the RcActionExecuted
     *         trace fires with success = false, and nothing is scheduled.
     */
    bool ReceiveRcAction(const E2RcAction& action);
    /// RC actions that could not be delivered because the feeder link was down.
    uint64_t GetRcActionsLostToOutage() const
    {
        return m_rcActionsLostToOutage;
    }
    /**
     * \brief Drop the stored latest measurement of a UE (it left this cell).
     *
     * With periodic reporting on, the node republishes each UE's latest
     * measurement every period; call this on handover or detach so the old
     * cell stops reporting the UE.
     */
    void ForgetUe(uint32_t ueId);

    // ---- NTN-specific ----
    /**
     * \brief Notify E2 node that feeder link is available/unavailable
     */
    void SetFeederLinkAvailable(bool available);

    /**
     * \brief ORAN-14: make the subscription reporting period actually report.
     *
     * When enabled, each KPM subscription's timer publishes the node's most
     * recent measurement at its own reportingPeriod, which is what E2SM-KPM
     * periodic report style means. When disabled (the default) the timer only
     * re-arms, which is the behaviour every committed result was measured
     * under.
     */
    void SetPeriodicReporting(bool enable) { m_periodicReporting = enable; }
    bool GetPeriodicReporting() const { return m_periodicReporting; }
    /// Indications emitted by the periodic timer (ORAN-14), as distinct from
    /// those emitted by a SubmitKpmMeasurement call.
    uint64_t GetPeriodicIndicationCount() const { return m_periodicIndications; }
    bool IsFeederLinkAvailable() const;

    /**
     * \brief Get buffer occupancy (fraction 0-1)
     */
    double GetBufferOccupancy() const;

    // ---- Callbacks to RIC ----
    typedef Callback<void, E2Indication> IndicationCallback;
    void SetIndicationCallback(IndicationCallback cb);

    // ---- Control-loop latency instrumentation (reviewer response R2.7) ----
    /**
     * \brief Attach a latency probe so this node contributes its share of the
     *        end-to-end control-loop breakdown.
     *
     * Stages recorded here:
     *   e2_indication_construct       (cpu)       SubmitKpmMeasurement body:
     *                                             E2Indication construction +
     *                                             delivery-event enqueue. NOT a
     *                                             wire serializer -- E2AP/SCTP
     *                                             is not simulated.
     *   e2_indication_feeder_uplink   (simulated) measurement -> DeliverReport
     *   ric_tick_align_wait           (simulated) DeliverReport -> xApp dispatch
     *                                             (zero unless AlignToControlLoop)
     *   e2_indication_transport       (simulated) measurement -> xApp dispatch
     *   rc_action_transport           (simulated) ReceiveRcAction -> actuation
     *   actuation                     (cpu)       the RC action callback itself
     *
     * Passing a null Ptr (the default) disables every probe hook; the node's
     * behaviour is bit-identical with and without the probe.
     */
    void SetLoopLatencyProbe(Ptr<OranNtnLoopLatencyProbe> probe);
    Ptr<OranNtnLoopLatencyProbe> GetLoopLatencyProbe() const;

    // ---- Wave 2 M2 (P0-4): E2 as packets over the feeder (opt-in) ----
    /**
     * \brief Bind a packet transport. While bound, indications and RC actions
     * no longer travel as Simulator::Schedule(FeederLinkDelay) events: they are
     * handed to the transport, which sends them as packets over this node's
     * feeder link and calls DeliverFromTransport / ExecuteFromTransport on
     * arrival. Without a transport (the default) behaviour is unchanged.
     */
    void SetPacketTransport(Ptr<OranNtnE2Transport> t);
    Ptr<OranNtnE2Transport> GetPacketTransport() const;
    /// RIC-side arrival of an indication that crossed the feeder as a packet.
    void DeliverFromTransport(const E2Indication& indication);
    /// Agent-side arrival of a RIC Control sent at `routedAt`.
    void ExecuteFromTransport(const E2RcAction& action, Time routedAt);

    // ---- Trace sources ----
    TracedCallback<uint32_t, E2KpmReport> m_kpmReportSent;
    TracedCallback<uint32_t, E2RcAction, bool> m_rcActionExecuted;
    TracedCallback<uint32_t, uint32_t> m_reportBuffered;   //!< gnbId, bufferSize
    TracedCallback<uint32_t, uint32_t> m_reportDropped;    //!< gnbId, droppedCount

  protected:
    void DoDispose() override;

  private:
    void PeriodicReportTimer(uint32_t subscriptionId);
    /// ORAN-14: build and deliver one indication for `sub` from `report`,
    /// honouring the feeder link and buffering. Shared by the submit path and
    /// the periodic timer so the two cannot diverge.
    void EmitIndication(const E2Subscription& sub, const E2KpmReport& report);
    void DeliverReport(const E2Indication& indication);
    void DispatchIndication(const E2Indication& indication);
    void DispatchAlignedIndications();
    /**
     * \brief Deferred actuation of an RC action.
     * \param routedAt simulated instant the action entered ReceiveRcAction --
     *        carried through the event so the downlink feeder leg
     *        (rc_action_transport) is measured, not assumed.
     */
    void ExecuteRcActionEvent(E2RcAction action, Time routedAt);
    void CheckBufferAge();
    /// Remember a delivery event scheduled on `this` so DoDispose can cancel it.
    void TrackEvent(EventId ev);

    uint32_t m_gnbId;
    bool m_isNtn;
    Time m_feederLinkDelay;
    bool m_feederLinkAvailable;
    /// ORAN-14: the most recent measurement this node holds, for the periodic
    /// report timer to publish at the subscription's cadence.
    std::map<uint32_t, E2KpmReport> m_latestReport; //!< keyed by ueId
    std::map<uint32_t, Time> m_latestReportAt;      //!< when each entry was last refreshed
    Time m_periodicReportMaxAge{Seconds(10)};       //!< see attribute PeriodicReportMaxAge
    std::deque<EventId> m_pendingEvents;            //!< feeder-delayed deliveries in flight
    uint64_t m_rcActionsLostToOutage{0};
    bool m_haveLatestReport{false};
    /// ORAN-14: whether the periodic timer actually emits.
    ///
    /// PeriodicReportTimer looked up its subscription and did nothing but
    /// re-arm itself, so every xApp's reportingPeriod (100-500 ms) had no
    /// effect and indications appeared only when a scenario happened to call
    /// SubmitKpmMeasurement. Defaults FALSE, which is exactly today's
    /// behaviour: every shipped xApp requests a period, so emitting by default
    /// would change the indication count of every existing scenario at once.
    bool m_periodicReporting{false};
    uint64_t m_periodicIndications{0};
    uint32_t m_maxBufferSize;
    bool m_alignToControlLoop;
    Time m_controlLoopPeriod;
    double m_unixEpochOffset;

    std::map<uint32_t, E2Subscription> m_subscriptions;
    std::map<uint32_t, EventId> m_reportTimers;
    std::deque<E2Indication> m_reportBuffer;
    std::map<uint32_t, std::string> m_ranFunctions;

    RcActionCallback m_rcActionCb;
    IndicationCallback m_indicationCb;
    Ptr<OranNtnLoopLatencyProbe> m_loopProbe; //!< null = instrumentation off
    Ptr<OranNtnE2Transport> m_transport;      //!< null = event-delay delivery

    std::deque<E2Indication> m_alignedQueue; //!< Held for the next loop tick
    EventId m_alignedDispatchEvent;
    EventId m_bufferCheckEvent;
    uint32_t m_totalReportsSent;
    uint32_t m_totalReportsDropped;
    uint32_t m_totalActionsExecuted;
    uint64_t m_rcControlsDecoded{0};
};

// ============================================================================
//  E2 Termination (runs on Near-RT RIC side)
// ============================================================================

/**
 * \ingroup oran-ntn
 * \brief E2 Termination point at the Near-RT RIC
 *
 * Receives E2 indications from all E2 Nodes, forwards to subscribed xApps,
 * and routes RC actions from xApps back to appropriate E2 Nodes.
 */
class OranNtnE2Termination : public Object
{
  public:
    static TypeId GetTypeId();
    OranNtnE2Termination();
    ~OranNtnE2Termination() override;

    // ---- E2 Node management ----
    void RegisterE2Node(Ptr<OranNtnE2Node> node);
    void DeregisterE2Node(uint32_t gnbId);
    Ptr<OranNtnE2Node> GetE2Node(uint32_t gnbId) const;
    std::vector<uint32_t> GetConnectedNodeIds() const;

    // ---- Subscription management ----
    /**
     * \brief Create E2 subscription (called by xApps via RIC)
     * \return subscription ID, 0 on failure
     */
    uint32_t CreateSubscription(uint32_t gnbId, const E2Subscription& sub);
    void DeleteSubscription(uint32_t subscriptionId);

    /**
     * \brief Create subscription to ALL connected E2 nodes
     */
    std::vector<uint32_t> CreateGlobalSubscription(const E2Subscription& sub);

    // ---- Indication routing ----
    typedef Callback<void, uint32_t, E2Indication> XappIndicationCallback;

    /**
     * \brief Register xApp to receive indications for a subscription
     */
    void RegisterXappCallback(uint32_t subscriptionId, uint32_t xappId,
                               XappIndicationCallback cb);

    // ---- RC action routing ----
    /**
     * \brief Route an RC action from an xApp to the target E2 Node.
     *
     * Delivery goes over the RETURN feeder path (OranNtnE2Node::ReceiveRcAction),
     * so the action actuates one FeederLinkDelay after this call, not inline.
     * A handover action with a known servingGnbId is delivered to that
     * (serving) node, as E2SM-RC Style 3 requires; any other action goes to
     * targetGnbId. A cell-wide action (target 0) fans out to every registered node.
     * A node whose feeder link is down does not receive the action; if that
     * leaves no recipient the call returns false.
     *
     * \return true if the action was ACCEPTED/SCHEDULED for delivery -- NOT that
     *         it executed successfully, which cannot be known before the feeder
     *         delay elapses. Subscribe to OranNtnE2Node's "RcActionExecuted"
     *         trace for the actual execution outcome. Returns false only when
     *         the action could not be routed at all (unknown target gNB, or no
     *         E2 nodes registered for a cell-wide action).
     */
    bool RouteRcAction(const E2RcAction& action);

    // ---- Metrics ----
    uint32_t GetTotalIndicationsReceived() const;
    /// Whether a subscription id is still routed (not deleted or released).
    bool HasSubscription(uint32_t subscriptionId) const
    {
        return m_subscriptionRoutes.count(subscriptionId) > 0;
    }
    /// Number of active subscriptions held by this termination.
    uint32_t GetSubscriptionCount() const
    {
        return static_cast<uint32_t>(m_subscriptionRoutes.size());
    }

    /**
     * \brief Number of RC actions accepted for delivery to E2 nodes.
     * \return count of ROUTED (accepted/scheduled) actions, not executed ones.
     */
    uint32_t GetTotalActionsRouted() const;

    TracedCallback<uint32_t, E2Indication> m_indicationReceived;
    //! Fired by RegisterE2Node with the node's gNB id.
    TracedCallback<uint32_t> m_nodeRegistered;
    //! Fired when an RC action is accepted for delivery. bool = accepted/
    //! scheduled, NOT executed (see RouteRcAction).
    TracedCallback<E2RcAction, bool> m_actionRouted;

  protected:
    void DoDispose() override;

  private:
    void HandleIndication(E2Indication indication);

    std::map<uint32_t, Ptr<OranNtnE2Node>> m_e2Nodes;

    struct SubscriptionRoute
    {
        uint32_t gnbId;
        E2Subscription subscription;
        std::map<uint32_t, XappIndicationCallback> xappCallbacks;
    };
    std::map<uint32_t, SubscriptionRoute> m_subscriptionRoutes;
    uint32_t m_nextSubscriptionId;

    uint32_t m_totalIndications;
    uint32_t m_totalActions;
};

} // namespace ns3

#endif // ORAN_NTN_E2_INTERFACE_H
