// SPDX-License-Identifier: GPL-2.0-only
//
// NtnOranApplication — QoS-flow-aware traffic source of the AI-Native
// ORAN-NTN suite (AI-Native ORAN-NTN adoption WS1). Replaces bare
// OnOffHelper in every toolkit example: each packet carries an
// NtnOranPayloadHeader (5QI / S-NSSAI / QFI / seq / TX timestamp as real
// bytes), so the receiving NtnOranSink measures one-way delay, RFC 3550
// jitter and seq-gap loss from the payload itself, end-to-end through the
// GTP tunnel of the real EPC.
//
// Attribute-driven 3GPP traffic profiles (TS 23.501 Table 5.7.4-1 classes):
//   ConversationalVoice  5QI 1   deterministic 20 ms vocoder cadence
//   EmbbVideo            5QI 2   frame bursts at FrameRate, bytes from DataRate
//   UrllcPeriodic        5QI 82  deterministic small-period command/measurement
//   MmtcPeriodic         5QI 9*  NB-IoT-style periodic sensor report
//   PoissonBackground    5QI 9   exponential inter-arrival best effort
//   CbrSaturating        5QI 2   back-to-back CBR at DataRate (eMBB full-buffer)
// The profile presets 5QI/QFI/payload type; explicit attributes override.

#ifndef NTN_ORAN_APPLICATION_H
#define NTN_ORAN_APPLICATION_H

#include "ntn-oran-payload-header.h"

#include "ns3/address.h"
#include "ns3/application.h"
#include "ns3/buffer.h"
#include "ns3/callback.h"
#include "ns3/data-rate.h"
#include "ns3/event-id.h"
#include "ns3/nstime.h"
#include "ns3/ptr.h"
#include "ns3/random-variable-stream.h"
#include "ns3/traced-callback.h"

#include <cstdint>

namespace ns3
{

class Socket;
class Packet;

class NtnOranApplication : public Application
{
  public:
    enum Profile : uint8_t
    {
        CONVERSATIONAL_VOICE = 0,
        EMBB_VIDEO = 1,
        URLLC_PERIODIC = 2,
        MMTC_PERIODIC = 3,
        POISSON_BACKGROUND = 4,
        CBR_SATURATING = 5,
    };

    static TypeId GetTypeId();
    NtnOranApplication();
    ~NtnOranApplication() override;

    void SetRemote(const Address& addr) { m_remote = addr; }
    /// Destination set by SetRemote().
    const Address& GetRemote() const { return m_remote; }
    void SetProfile(Profile p) { m_profile = p; }
    void SetFlowIdentity(uint8_t fiveQi, uint8_t sst, uint32_t sd, uint16_t srcId, uint16_t dstId);

    /// Optional application-payload builder. When set, it fills the packet BODY
    /// (the bytes after the in-band NtnOranPayloadHeader) with an
    /// application-defined structure — e.g. a SAE J2735 BSM populated from a
    /// vehicle's mobility. The in-band header (which the sink parses for
    /// measured delay/jitter/loss) is still prepended on top, so the measured
    /// KPI plane is unaffected; the body simply carries real content instead of
    /// opaque padding. Receives (body buffer start, body size in bytes).
    typedef Callback<void, Buffer::Iterator, uint32_t> PayloadBuilder;
    void SetPayloadBuilder(PayloadBuilder cb) { m_payloadBuilder = cb; }

    /// Runtime transmit gate.
    ///
    /// Suppresses transmission while leaving the flow scheduled, so a control
    /// decision can take a terminal off the air and put it back without
    /// destroying and rebuilding the application. ns-3's start/stop times are
    /// not usable for this: an Application that has been stopped cannot be
    /// restarted cleanly mid-run.
    ///
    /// The sequence number is NOT advanced while gated, so the receiver's
    /// sequence-gap loss counts the packets that were genuinely dropped by the
    /// channel and does not also charge the terminal for the ones the control
    /// plane deliberately never sent.
    void SetTransmitEnabled(bool enabled) { m_txEnabled = enabled; }
    bool GetTransmitEnabled() const { return m_txEnabled; }

    /// Fix the random stream of the Poisson inter-arrival variable (POISSON_BACKGROUND).
    /// \return the number of streams used (1)
    int64_t AssignStreams(int64_t stream) override;

    uint32_t GetTxPackets() const { return m_seq; }
    uint64_t GetTxBytes() const { return m_txBytes; }

  protected:
    void DoDispose() override;

  private:
    void StartApplication() override;
    void StopApplication() override;

    /// Apply the profile's 5QI / payload-type / cadence presets where the
    /// user left attributes at their sentinel defaults.
    void ResolveProfile();
    void ScheduleNext();
    void SendOne(uint32_t bytes);
    void SendFrameBurst();

    Address m_remote;
    Profile m_profile{CBR_SATURATING};
    PayloadBuilder m_payloadBuilder;
    uint8_t m_fiveQi{0};   // 0 = auto from profile
    uint8_t m_sst{1};
    uint32_t m_sd{0x000001};
    uint8_t m_qfi{0};      // 0 = auto (= 5QI)
    uint16_t m_srcId{0};
    uint16_t m_dstId{0};
    NtnOranPayloadHeader::PayloadType m_payloadType{NtnOranPayloadHeader::EMBB_VIDEO};

    DataRate m_dataRate{DataRate("5Mb/s")};
    uint32_t m_packetSize{1400};
    Time m_period{Seconds(0)}; // 0 = auto from profile
    double m_frameRate{30.0};

    Ptr<Socket> m_socket;
    EventId m_sendEvent;
    uint32_t m_seq{0};
    bool m_txEnabled{true}; ///< runtime transmit gate (SetTransmitEnabled)
    uint64_t m_txBytes{0};
    Time m_resolvedPeriod{Seconds(0)};
    Ptr<ExponentialRandomVariable> m_expVar;
    int64_t m_expStream{-1}; ///< stream set by AssignStreams (-1: automatic)

    TracedCallback<Ptr<const Packet>> m_txTrace;
};

} // namespace ns3

#endif // NTN_ORAN_APPLICATION_H
