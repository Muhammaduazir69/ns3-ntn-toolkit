// SPDX-License-Identifier: GPL-2.0-only
//
// NtnRealStackHelper — the Phase-0 keystone of 2026-06 protocol-fidelity audit.
//
// Unlike NtnRealisticTrafficHelper (a plain PointToPoint star whose packets
// never touch any radio physics), this helper installs a REAL NR-style air
// interface — the in-tree `mmwave` module: SpectrumPhy + MAC scheduler + HARQ +
// AMC + RLC/PDCP + RRC + EPC — between caller-supplied satellite (gNB) and
// ground (UE) nodes that already carry their own ns-3 MobilityModel (SGP4,
// HAPS, OpenSky, ...). The link is NTN-ized: free-space (Friis) path loss valid
// at LEO range, a mmWave-NR PHY at an S-band carrier (FR2 numerology, 60 kHz
// SCS — NOT a 3GPP NR-NTN FR1 band/numerology: 2.0 GHz has no assigned 3GPP
// band number, it sits in the n256 uplink, and the 50 MHz default BW exceeds
// the 20/30 MHz NTN-FR1 max). The "satellite EIRP" is a conducted Tx-power
// scalar on a terrestrial 8x8 UniformPlanarArray gNB with SVD beamforming
// (array gain added separately, not a reflector beam / 3 dB footprint).
// HARQ off by default (terrestrial HARQ timers break over the slant), and the
// 3GPP terrestrial spatial-fading channel disabled (invalid at LEO geometry).
//
// Crucially, every headline KPI is MEASURED, not computed:
//   * DL SINR / TBLER / corrupt-fraction come from the mmwave SpectrumPhy
//     RxPacketTraceUe trace (struct ns3::mmwave::RxPacketTraceParams).
//   * Throughput / one-way delay / jitter / loss come from NtnOranSink: every
//     NtnOranApplication packet carries an in-band NtnOranPayloadHeader
//     (seq + TX timestamp + 5QI/S-NSSAI as real bytes inside the GTP tunnel),
//     so the app-layer KPIs are computed from received bytes (WS1 suite).
// WriteHealthReport() emits an HONEST sim_health.csv whose gates assert that the
// packets actually traversed the radio stack and that the KPIs have trace
// provenance — replacing the cosmetic "clock advanced over a P2P link" gates.
//
// Typical use (in any example):
//   NtnRealStackHelper rs;
//   rs.SetSimTime(Seconds(simTime));
//   rs.SetOutputDir(outputDir);
//   rs.Build(satNodes /*gNB, with MobilityModel*/, ueNodes /*ground, with MobilityModel*/);
//   rs.InstallTraffic(NtnRealStackHelper::TrafficProfile::EmbbStreaming,
//                     Seconds(1.0), Seconds(simTime - 1.0));
//   Simulator::Stop(Seconds(simTime));
//   Simulator::Run();
//   rs.Collect();              // pull measured KPIs from FlowMonitor + PHY sink
//   rs.WriteHealthReport();    // honest sim_health.csv
//   Simulator::Destroy();
//
// Module logic (CHO/RIC/slice) reads measured per-UE/per-cell SINR via
// GetMeanDlSinrDb()/GetCellMeanSinrDb() instead of a closed-form formula.

#ifndef NTN_REAL_STACK_HELPER_H
#define NTN_REAL_STACK_HELPER_H

#include "ns3/propagation-loss-model.h"
#include "ns3/phased-array-spectrum-propagation-loss-model.h"
#include "ns3/ntn-scene-recorder.h"
#include "ns3/application-container.h"
#include "ns3/data-rate.h"
#include "ns3/event-id.h"
#include "ns3/ipv4-address.h"
#include "ns3/net-device-container.h"
#include "ns3/node-container.h"
#include "ns3/nstime.h"
#include "ns3/ntn-rach-window.h"
#include "ns3/ptr.h"

// CHO-6: the neighbour-RSRP sink takes NrRrcSap::MeasurementReport by value,
// which the nr RecvMeasurementReport trace signature fixes, so this one nr
// header is needed here rather than forward-declared like the rest.
#include "ns3/nr-rrc-sap.h"

#include "ns3/ntn-earth-blockage-loss-model.h"
#include "ns3/vector.h"

#include <cstdint>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <set>
#include <vector>

namespace ns3
{

class Node;
class Packet;
class Address;
class MobilityModel;
class PropagationLossModel;
class SpectrumPropagationLossModel;
class SpectrumChannel;
class NtnOranAiFlowMonitor;
class NtnEarthBlockageLossModel;
class SeqTsSizeHeader;
struct BandwidthPartInfo;
// nr (5G-LENA) backend types — see SetRadioBackend / RadioBackend::Nr.
class NrHelper;
class NrPointToPointEpcHelper;
class NrHandoverAlgorithm;
class IdealBeamformingHelper;
struct RxPacketTraceParams; // ns3::RxPacketTraceParams (nr); != mmwave::RxPacketTraceParams

namespace mmwave
{
class MmWaveHelper;
class MmWavePointToPointEpcHelper;
struct RxPacketTraceParams;
} // namespace mmwave

/**
 * \brief Installs a real mmwave (NR) NTN air interface and measures KPIs from
 *        the live data plane. See file header for rationale.
 */
class NtnRealStackHelper
{
  public:
    /// Pre-canned downlink traffic mixes (remote-host -> UE over the radio).
    /// Backed by NtnOranApplication QoS flows (AI_NATIVE_ORAN_NTN plan WS1):
    /// every packet carries an in-band NtnOranPayloadHeader (5QI/S-NSSAI/seq/
    /// timestamp), so delay/jitter/loss are measured from received bytes.
    enum class TrafficProfile : uint8_t
    {
        NbIotPeriodic,       ///< mMTC 128 B / 64 ms (5QI 9)
        EmbbStreaming,       ///< saturating UDP, 1400 B (5QI 2)
        UrllcPings,          ///< 256 B / 10 ms (5QI 82)
        ConversationalVoice, ///< vocoder 20 ms cadence (5QI 1)
        MixedBouquet,        ///< NB-IoT / eMBB / URLLC, 1/3 each across UEs
    };

    /// Which in-tree NR PHY/MAC stack carries the air interface.
    ///   Mmwave (DEFAULT, zero-regression): the vendored NYU `mmwave` module,
    ///           FR2 numerology (60 kHz SCS). This is what all existing examples
    ///           get unless they opt in to Nr.
    ///   Nr:     5G-LENA `nr`, FR1 numerology (15/30 kHz SCS via SetNumerology),
    ///           the S-band NTN-FR1 regime mmwave cannot reach (closes A5(i)).
    /// Both backends feed the SAME measured-KPI accumulators (per-UE/cell SINR,
    /// TBLER, throughput, health gates, ORAN/AI flow monitor), so all downstream
    /// logic is backend-agnostic.
    enum class RadioBackend : uint8_t
    {
        Mmwave,
        Nr,
    };

    /// Satellite payload architecture (Deng 2026 Sec. II-B2; WS4). Selects
    /// where the gNB functions live and therefore which legs the user plane
    /// crosses; the extra one-way delay is computed from the LIVE feeder
    /// slant range when SetFeederGeometry() is wired:
    ///   Transparent      bent-pipe, gNB at the gateway: the user plane
    ///                    crosses the feeder once -> slant/c, no on-board
    ///                    processing (TR 38.821 Table 4.2-2)
    ///   RegenerativeRu   O-RU on sat, O-DU/O-CU ground: Open-FH (7.2x) over
    ///                    the feeder -> slant/c + 0.25 ms lower-PHY budget
    ///   RegenerativeRuDu O-DU on sat: F1 midhaul over the feeder ->
    ///                    slant/c + 0.15 ms
    ///   FullGnb          full gNB on sat: GTP backhaul to the ground core ->
    ///                    slant/c + 0.05 ms (default option)
    enum class PayloadOption : uint8_t
    {
        Transparent,
        RegenerativeRu,
        RegenerativeRuDu,
        FullGnb,
    };

    /// Honest realism floors asserted at end of run.
    struct HealthGates
    {
        uint64_t minPhyRxTb = 50;     ///< transport blocks decoded at the UE PHY
        double minRxThroughputMbps = 0.05; ///< measured app throughput floor
        bool requireSinrProvenance = true; ///< SINR must come from a PHY trace
        /// The error model must actually RUN. Checked by probing for a
        /// strictly-positive TBLER sample: a live model always reports a finite
        /// value (~1e-8 even on a pristine link), a disabled one writes exactly
        /// 0.0 forever. (Before gap S9 this was the same predicate as
        /// requireSinrProvenance and could not detect a disabled error model.)
        bool requireErrorModelActive = true;
        /// Measured app one-way delay must respect the speed of light: at least
        /// satellite-altitude/c + backhaul. Catches a zero-delay air interface
        /// (gap S2). Disable only for non-satellite topologies.
        bool requireOwdFloor = true;
        /// The effective radiated EIRP must respect the declared budget: either
        /// the total the scenario asked for, or TR 38.821 Set-1 for an S-band
        /// NTN carrier. Catches the array-gain double-count (NT-02), where a
        /// standard's EIRP figure is fed into the CONDUCTED-power setter and the
        /// antenna adds its gain on top. Where no budget can be established the
        /// gate reports "not asserted" rather than passing silently.
        bool requireEirpBudget = true;
        /// NT-05. Minimum fraction of transmitted application packets that must
        /// arrive. Zero disables the gate.
        ///
        /// app_delivery_ratio, app_loss_ratio, app_jitter_ms and
        /// dl_corrupt_frac all wrote a hardcoded pass=1 with a "-" floor, so
        /// they read as gates in a file called sim_health.csv while being
        /// incapable of failing. A run that delivered nothing reported
        /// app_delivery_ratio=0 and passed. These give the delivery side a real
        /// floor; a scenario that legitimately expects heavy loss should lower
        /// it and say so rather than leave a gate that cannot fire.
        double minAppDeliveryRatio = 0.10;
        /// NT-05: maximum tolerable measured DL transport-block corruption.
        /// 1.0 disables the gate.
        double maxDlCorruptFraction = 0.95;
    };

    NtnRealStackHelper();
    ~NtnRealStackHelper();

    // ---- Configuration (call before Build) ------------------------------
    void SetSimTime(Time t) { m_simTime = t; }
    void SetOutputDir(std::string d) { m_outputDir = std::move(d); }
    void SetRunTag(std::string t) { m_runTag = std::move(t); }
    /// Select the radio backend (default Mmwave). Call before Build().
    void SetRadioBackend(RadioBackend b) { m_backend = b; }

    /// S2: request a REAL ConstantSpeedPropagationDelayModel on the radio
    /// channel (nr backend). DEFAULT OFF.
    ///
    /// Use it with SetKOffsetConsumption(true). The UE then applies the
    /// TS 38.213 4.2 uplink timing advance (ntn-patch 27,
    /// NrUePhy::NtnUplinkTimingAdvance, on by default): N_TA = 2 x its own
    /// slant / c, recomputed for every PUSCH, PUCCH and SRS from the live
    /// geometry, with K2 + K_offset counted from the downlink slot that carried
    /// the DCI, so the uplink of every UE reaches the gNB in the slot it was
    /// scheduled for (ntn-real-stack-ul-timing-advance: two UEs at 600 and
    /// 632 km, zero misaligned or orphan receptions, offered load carried).
    /// Not modeled: N_TA,offset, the TA command granularity, and K_offset on
    /// the PUCCH HARQ-ACK (the ACK goes out on the first PUCCH occasion K1
    /// slots after the PDSCH).
    ///
    /// On a TDD carrier the UE is half-duplex: its advanced uplink is on air
    /// while downlink control sent about one round trip later by the gNB
    /// reaches it, and it gives that downlink control up (TS 38.213 11.1;
    /// health row halfduplex_dlctrl_rx_drops). With nr's all-flexible default
    /// pattern this costs DCIs; a pattern whose period equals the round trip
    /// in slots (e.g. "DL|DL|DL|DL|UL|UL|UL|UL|" at LEO-600, mu = 1) avoids it.
    ///
    /// Before ntn-patch 27 (and with NtnUplinkTimingAdvance=false) the UE
    /// transmitted unadvanced, the uplink landed one round trip late, and runs
    /// with two UEs at different slants aborted in nr-spectrum-phy (WF-03).
    /// When off (the default) the service-link slant is carried on the
    /// backhaul, so the measured end-to-end OWD is still physically correct;
    /// what is missing is the delay being borne by the air interface itself.
    void SetAirInterfaceDelay(bool enable) { m_airIfaceDelayRequested = enable; }

    /// R1/R3 CONSUMPTION: add the SIB19 cell-specific K_offset to every gNB PHY's
    /// N2Delay (the DCI->PUSCH gap, in slots). DEFAULT OFF.
    ///
    /// This is the gNB half of TS 38.213 4.2. The UE half is the timing
    /// advance of ntn-patch 27 (see SetAirInterfaceDelay): the UE counts
    /// K2 + K_offset from the downlink slot that carried the DCI and sends the
    /// PUSCH 2 x slant / c ahead of the downlink frame, so it reaches the gNB
    /// in the slot the gNB reserved. Misses are counted in sim_health.csv
    /// (ul_data_rx_no_expected_tb, data_rx_misaligned_drops,
    /// ul_timing_advance_late_grants). Without the air-interface delay the
    /// offset only lengthens the grant-to-PUSCH gap.
    void SetKOffsetConsumption(bool enable) { m_kOffsetConsumption = enable; }

    /// RRC-4: size the random-access response window for the cell geometry.
    ///
    /// The nr UE MAC gives up on a RAR after slotPeriod * (6 + N) from the
    /// instant it sends the preamble (NrUeMac::SendRaPreamble, TS 38.321
    /// section 5.1.4). Over a terrestrial cell the flight time is negligible
    /// against that; over an NTN cell it is the whole story, and a window that
    /// expires while the response is still in the air makes access fail for a
    /// reason that has nothing to do with the radio.
    ///
    /// When enabled, N is computed from the real service-link round trip and
    /// the configured numerology and written to every gNB MAC's
    /// RaResponseWindowSize, which is the value the UE receives in its RACH
    /// configuration. TR 38.821 section 7.3.
    ///
    /// DEFAULT OFF, so existing scenarios keep the stack's own value. Note the
    /// attribute is capped at 10 by nr's own checker: for geometries beyond
    /// LEO the required window cannot be expressed at all, and
    /// GetRachWindowVerdict() reports the shortfall rather than clamping
    /// silently.
    void SetNtnRachWindow(bool enable) { m_ntnRachWindow = enable; }
    bool GetNtnRachWindow() const { return m_ntnRachWindow; }
    /// The verdict computed at Build() when SetNtnRachWindow(true). Zeroed
    /// otherwise.
    const NtnRachWindowVerdict& GetRachWindowVerdict() const { return m_rachVerdict; }

    /// Wave 6A: TS 38.321 5.1.4 (Rel-17) ra-ResponseWindow start offset.
    ///
    /// An NTN UE opens its RAR window T_TA + k_mac after the preamble (the
    /// UE-gNB RTT), so the terrestrial window size covers any altitude. nr
    /// v3.3 opened the window one slot after the preamble whatever the
    /// geometry, which is why SetNtnRachWindow had to stretch the window size
    /// instead (and could not reach GEO). With this on (default) and a real
    /// air-interface delay (SetAirInterfaceDelay), every UE MAC gets
    /// NrUeMac::RaResponseWindowStartOffset = 2 x slant / c to its serving
    /// satellite (T_TA; k_mac = 0, since the gNB is on board: the model's DL
    /// and UL frames are aligned at the satellite) and the value is refreshed
    /// every second as the satellite moves. Without the air-interface delay the
    /// MAC sees no propagation delay at all, so the offset is 0 there: the
    /// offset always equals the round trip the MAC actually experiences.
    void SetNtnRaWindowStartOffset(bool on) { m_ntnRaWindowOffset = on; }
    bool GetNtnRaWindowStartOffset() const { return m_ntnRaWindowOffset; }
    /// The ra-ResponseWindow start offset programmed on UE \p ueIndex (BWP 0),
    /// read back from its NrUeMac. Zero when not applied.
    Time GetRaWindowStartOffset(uint32_t ueIndex) const;
    /// UE-gNB RTT (T_TA + k_mac, TS 38.321 3) of UE \p ueIndex to its serving
    /// satellite, from the live geometry.
    Time ComputeUeGnbRtt(uint32_t ueIndex) const;
    /// RARs ignored because they arrived before the UE's ra-ResponseWindow
    /// opened (NrUeMac RarOutsideWindow trace), and RAR timeouts
    /// (RaResponseTimeout trace), summed over UEs. Counted when the offset is
    /// applied.
    uint32_t GetRarOutsideWindowCount() const { return m_rarOutsideWindow; }
    uint32_t GetRaResponseTimeoutCount() const { return m_raResponseTimeouts; }

    /// Wave 6A: Rel-17 downlinkHARQ-FeedbackDisabled-r17 (TS 38.331), as a
    /// bitmap over DL HARQ process IDs (bit i = process i). The nr scheduler
    /// releases such a process when it schedules the TB instead of holding it
    /// one HARQ round trip for an ACK/NACK, so the process never stalls on the
    /// satellite RTT and is never retransmitted by HARQ (TS 38.321 5.3.2). 0
    /// (default) keeps feedback on every process. Call before Build().
    ///
    /// Nothing replaces the lost reliability: nr has no blind retransmission
    /// or pdsch-AggregationFactor (TS 38.214 5.1.2.1), the outer-loop link
    /// adaptation receives no ACK/NACK for these processes, and the bearers are
    /// RLC UM unless SetRlcAmEnabled(true). A TB lost on a disabled process is
    /// lost end to end, at about the first-transmission BLER (10 % CQI target).
    void SetDlHarqFeedbackDisabled(uint32_t processBitmap) { m_dlHarqFbDisabled = processBitmap; }
    uint32_t GetDlHarqFeedbackDisabled() const { return m_dlHarqFbDisabled; }
    /// DL TBs sent on feedback-disabled processes, summed over gNBs and BWPs.
    uint64_t GetDlHarqFeedbackDisabledTxCount() const;
    /// Wave 7A (nr patch 15): HARQ-ACK reports the UEs did NOT send on PUCCH
    /// because the process has feedback disabled, summed over UEs and BWPs.
    uint64_t GetDlHarqFeedbackSuppressedCount() const;
    /// TS 38.321 5.4.5 retxBSR-Timer value. NOT A TIMER on this stack:
    /// 5G-LENA v5.x has no retxBSR-Timer (the ns-3.43 toolkit patch 15c that
    /// added one was not ported; the v5.x UE re-arms the SR natively through
    /// SrProhibitTimer / SrTransMax). The value is only kept and returned by
    /// GetRetxBsrTimer(). Its one effect: when it is positive (the default
    /// outside the Legacy link-budget profile, max(80 ms, 2 x the worst-case
    /// service-link RTT)), Build() sets the UE sr-ProhibitTimer to
    /// max(10 ms, RTT + 1 ms) per the Rel-17 NTN rule; Time(0) leaves nr's
    /// sr-ProhibitTimer untouched. Call before Build().
    void SetRetxBsrTimer(Time t)
    {
        m_retxBsrTimer = t;
        m_retxBsrTimerSet = true;
    }
    /// The retxBSR-Timer value resolved at Build() (0 = off). No timer runs on it.
    Time GetRetxBsrTimer() const { return m_retxBsrTimerApplied; }
    /// Always 0: 5G-LENA v5.x has no retxBSR-Timer and keeps no re-trigger
    /// counter. Kept for source compatibility only; do not assert on it.
    uint64_t GetBsrRetriggerCount() const;

    /// Wave 8 (nr patch 16): uplink power control and power-headroom-aware
    /// PUSCH allocation. Each UE runs TS 38.213 7.1.1 PUSCH power control
    /// (P_CMAX = the UE Tx power, P_O_NOMINAL_PUSCH from the target SNR below,
    /// alpha = 1, PL from its SS-RSRP), reports its type 1 power headroom in a
    /// TS 38.321 5.4.6 PHR (phr-PeriodicTimer 20 ms, phr-ProhibitTimer 10 ms,
    /// phr-Tx-PowerFactorChange 1 dB), and the scheduler grants no more PRBs
    /// than the headroom can power at the target PSD. Without it a 23 dBm
    /// handheld spread its power over the whole 53-PRB band and the PUSCH ran
    /// at about -11 dB SINR. Default: on for the nr backend, off under the
    /// Legacy link-budget profile or with GlobalValue
    /// NtnRealStackUlPhrPrbLimit=false. Call before Build().
    void SetUlPowerHeadroomPrbLimit(bool enable)
    {
        m_ulPhrLimit = enable;
        m_ulPhrLimitSet = true;
    }
    /// Target per-PRB PUSCH SNR (dB) the open-loop P0 is derived from. Call
    /// before Build().
    void SetUlTargetSnrDb(double snrDb) { m_ulTargetSnrDb = snrDb; }
    double GetUlTargetSnrDb() const { return m_ulTargetSnrDb; }
    /// Whether Build() enabled the uplink power control and the PHR PRB limit.
    bool IsUlPowerHeadroomPrbLimitActive() const { return m_ulPhrLimitApplied; }
    /// P_O_NOMINAL_PUSCH (dBm) programmed at Build() (NaN when inactive).
    double GetUlP0NominalPuschDbm() const { return m_ulP0Applied; }
    /// PHR MAC CEs the UEs sent, summed over UEs and BWPs.
    uint64_t GetPhrSentCount() const;
    /// PHR MAC CEs the gNB schedulers received, summed over gNBs and BWPs.
    uint64_t GetPhrReceivedCount() const;
    /// Always 0: 5G-LENA v5.x flushes a stale DL soft buffer natively when a new
    /// transmission (rv 0) arrives on the process (TS 38.321 5.3.2.2) and keeps
    /// no counter. Kept for source compatibility only; do not assert on it.
    uint64_t GetDlSoftBufferFlushCount() const;

    /// Wave 9: duplex mode of the nr carrier.
    ///  - Auto (default): paired FDD when the carrier is the downlink of an
    ///    FDD NTN band (TS 38.101-5 Table 5.2-1: n255, n256), the link budget
    ///    profile is Tr38821Set1, no TDD pattern was set, the air-interface
    ///    delay is off and there are at most two slices (nr allows five BWPs
    ///    per device); otherwise the single shared-slot carrier nr built
    ///    before (TDD).
    ///  - Fdd: paired FDD, abort if the uplink carrier cannot be derived.
    ///  - Tdd: the single carrier whose slots UL and DL share (pre-Wave 9).
    /// GlobalValue NtnRealStackDuplex (Auto | Fdd | Tdd) sets the default.
    enum class DuplexMode
    {
        Auto,
        Fdd,
        Tdd
    };
    /// Call before Build().
    void SetDuplexMode(DuplexMode m)
    {
        m_duplexMode = m;
        m_duplexModeSet = true;
    }
    /// Explicit uplink carrier for FDD (Hz); 0 (default) derives it from the
    /// band's duplex spacing (n256: DL - 190 MHz, n255: DL + 101.5 MHz).
    void SetUlCarrierFrequencyHz(double f) { m_ulFreqHzExplicit = f; }
    /// Whether Build() set up paired FDD.
    bool IsFddActive() const { return m_fddApplied; }
    /// Whether the UL BWPs run nr's OFDMA round-robin under FDD (GlobalValue
    /// NtnRealStackFddUlOfdma, default true, when the scenario kept TDMA RR).
    bool IsFddUlOfdmaActive() const { return m_fddUlOfdmaApplied; }
    /// Uplink carrier (Hz) Build() used (the DL carrier under TDD).
    double GetUlCarrierFrequencyHz() const { return m_fddApplied ? m_ulFreqHzApplied : m_freqHz; }
    /// The uplink carrier TS 38.101-5 pairs with downlink carrier dlHz (the
    /// default duplex spacing of n255/n256); 0 when dlHz is not in the
    /// downlink block of an FR1 NTN FDD band.
    static double PairedUlCarrierHz(double dlHz);
    /// BWP index carrying slice s's downlink (FDD and TDD).
    uint8_t GetDlBwpIndex(uint8_t slice = 0) const { return slice; }
    /// BWP index carrying slice s's uplink (FDD: the paired UL BWP).
    uint8_t GetUlBwpIndex(uint8_t slice = 0) const
    {
        return m_fddApplied ? static_cast<uint8_t>(m_nrDlBwpCount + slice) : slice;
    }
    /// Number of BWPs on each nr device (slices, times two under FDD).
    uint8_t GetNrBwpCount() const
    {
        return m_nrBwpTotal > 0 ? m_nrBwpTotal
                                : static_cast<uint8_t>(std::max<size_t>(1, m_slices.size()));
    }

    /// Wave 9 (nr patch 17): TS 38.321 5.4.5 BSR triggering on every UE MAC
    /// (Regular, Periodic and Padding BSR) instead of nr's SHORT_BSR in every
    /// UL TB, with periodicBSR-Timer t (0 = infinity), and a gNB scheduler that
    /// charges a UE's buffer estimate net of the MAC subheader. Default: on for
    /// the Set-1 profile with a 20 ms timer, off under Legacy or with GlobalValue
    /// NtnRealStackBsrTriggering=false. Call before Build().
    void SetBsrTriggering(bool enable, Time periodicBsrTimer = MilliSeconds(20))
    {
        m_bsrTriggering = enable;
        m_bsrTriggeringSet = true;
        m_periodicBsrTimer = periodicBsrTimer;
    }
    /// Whether Build() enabled BSR triggering.
    bool IsBsrTriggeringActive() const { return m_bsrTriggeringApplied; }

    /// Wave 10: after an X2 or conditional handover the target gNB serves the
    /// UE on a UE-directed beam, as the source did, instead of its SSB cell
    /// beam or quasi-omni (nr's NrGnbPhy chose the data beam only among UEs
    /// registered at attach), and each gNB PHY matches a scheduled RNTI only
    /// against the UEs it currently serves (nr patch 18). Default: on for the
    /// Set-1 profile, off under Legacy or with GlobalValue
    /// NtnRealStackHoTargetBeam=false. Call before Build().
    void SetHandoverTargetBeam(bool enable)
    {
        m_hoTargetBeam = enable;
        m_hoTargetBeamSet = true;
    }
    /// Whether Build() enabled the handover-target UE beam.
    bool IsHandoverTargetBeamActive() const { return m_hoTargetBeamApplied; }

    /// Wave 11: frequency reuse among the satellite cells (TR 38.821 clause
    /// 6.1.1.1, Table 6.1.1.1-5: FRF 1 and FRF 3 are the Set-1 evaluation
    /// cases; 4 is also accepted). With FRF k > 1 the carrier (each DL BWP, and
    /// the paired UL BWP under FDD) is split into k sub-bands of equal RBG
    /// count; gNB i transmits its PDSCH and its control region (PDCCH, PSS/SSB)
    /// only in sub-band GetCellReuseColor(i), and schedules its UEs' PUSCH only
    /// there, so adjacent satellites never share PRBs. The total bandwidth and
    /// the EIRP density are unchanged: each cell's conducted power is the
    /// carrier's power times its share of the RBs, so per-beam power follows
    /// the bandwidth. The UE measures every cell's SSB on its own RBs (TS
    /// 38.215 5.1.1; nr patch 19), and handover between cells of different
    /// sub-bands is an ordinary reconfiguration with sync. 0 = Auto (GlobalValue
    /// NtnRealStackFrequencyReuse, default Auto): 3 under the Set-1 budget when
    /// the run has two or more gNBs, otherwise 1; Legacy is always 1. Call
    /// before Build().
    void SetFrequencyReuse(uint8_t frf)
    {
        m_frf = frf;
        m_frfSet = true;
    }
    /// Reuse color (sub-band index) of gNB \p gnbIndex; default gnbIndex mod
    /// FRF. Call before Build().
    void SetCellReuseColor(uint32_t gnbIndex, uint8_t color)
    {
        m_cellColorExplicit[gnbIndex] = color;
    }
    /// Frequency reuse factor Build() applied (1: every cell on the full carrier).
    uint8_t GetFrequencyReuseApplied() const { return m_frfApplied; }
    /// The reuse factor Build() will apply to a run with \p nGnb gNBs (the Auto
    /// rule, the GlobalValue, the profile and SetFrequencyReuse), so a scenario
    /// can size its carrier before Build(), e.g. the whole n256 block for three
    /// 10 MHz cells.
    uint8_t ResolveFrequencyReuse(uint32_t nGnb) const;
    /// Sub-band (reuse color) gNB \p gnbIndex uses; 0 under FRF 1.
    uint8_t GetCellReuseColor(uint32_t gnbIndex) const
    {
        return gnbIndex < m_cellColor.size() ? m_cellColor[gnbIndex] : 0;
    }
    /// First RB and RB count of gNB \p gnbIndex's sub-band on DL BWP \p bwp
    /// (count 0 under FRF 1: the full BWP).
    std::pair<uint32_t, uint32_t> GetCellRbRange(uint32_t gnbIndex, uint8_t bwp = 0) const;

    /// Wave 11: SS/PBCH block beam grid for Earth-moving cells
    /// (SetSsbCellBeam(true, nullptr)). Instead of one nadir beam, each
    /// satellite sweeps its SSB over a hexagonal grid of beams fixed in its
    /// body frame (along-track oriented) that tiles the field of view down to
    /// the horizon, one SSB index per beam (TS 38.213 4.1); the UE measures
    /// SS-RSRP per SSB beam (TS 38.215 5.1.1) and takes the cell quality from
    /// the best beam (TS 38.331 5.5.3.3), and the uplink path-loss reference is
    /// the best SSB (TS 38.213 7.1.1). Spacing: the array's half-power
    /// beamwidth in direction-cosine space times sqrt(3)/2 (adjacent 3 dB
    /// contours touch). Default on (GlobalValue NtnRealStackSsbBeamGrid), off
    /// under Legacy; false restores the single Earth-moving nadir beam. No
    /// effect on Earth-fixed cells. Call before Build().
    void SetSsbBeamGrid(bool enable)
    {
        m_ssbGrid = enable;
        m_ssbGridSet = true;
    }

    /// Wave 11b: robust downlink MCS on the handover target until the UE's first
    /// CSI report there (TS 38.214 5.2.2.5: the CSI reference resource is in the
    /// serving cell; TS 38.331 5.3.5.5.2: CSI reporting restarts after the
    /// reconfigurationWithSync). Two parts (nr patch 20):
    /// (1) the UE's MAC reset ends the source downlink (TS 38.321 5.12): a
    /// source PDSCH still on the air is not delivered to the re-established RLC,
    /// and the CQI / HARQ-ACK reports derived from the source are not sent to the
    /// target (NrUePhy::HandoverRxFlush). nr delivered that last source PDU to the
    /// new RLC UM entity, whose receive window jumped to the source's sequence
    /// number and discarded the target's PDUs for up to a window (38 to 167
    /// packets per handover in ntn-nr-handover-pass under FRF 3), and the target
    /// took the source's last CQI as its first (optimistic first MCS).
    /// (2) when the target admits the UE it gets an MCS derived from the
    /// handover-time SS-RSRP the UE reported (target over co-channel cells plus
    /// noise per RE, Shannon gap of nr's AMC), used until the first DL CQI
    /// (NrMacSchedulerNs3::SetUeDlMcsUntilCsi); without a report it is nr's
    /// StartingMcsDl (MCS 0). Default on (GlobalValue NtnRealStackHoRobustMcs),
    /// off under Legacy. Call before Build().
    void SetHandoverRobustMcs(bool enable)
    {
        m_hoRobustMcs = enable;
        m_hoRobustMcsSet = true;
    }
    /// Whether Build() enabled the handover flush (nr patch 20).
    bool IsHandoverRobustMcsActive() const { return m_hoRobustMcsApplied; }
    /// Always 0: the UE-side handover RX flush (toolkit patch 20a) is not ported to
    /// 5G-LENA v5.x, so nothing is counted. Kept for source compatibility only.
    uint64_t GetHandoverAbortedDlRxCount() const;
    /// Always 0, for the same reason as GetHandoverAbortedDlRxCount().
    uint64_t GetHandoverFlushedReportCount() const;
    /// Handover targets that got an RSRP-derived MCS for the time before the first CSI.
    uint32_t GetHandoverRobustMcsCount() const { return m_hoRobustMcsCount; }
    /// The RSRP-derived MCS of each such admission, in order.
    const std::vector<uint8_t>& GetHandoverRobustMcsList() const { return m_hoRobustMcsList; }
    /// SSB beams per satellite Build() configured (0: no grid).
    uint32_t GetSsbBeamGridSize() const { return m_ssbGridSize; }
    /// Handover targets that registered a UE for its UE-directed beam.
    uint32_t GetHandoverTargetBeamRegistrations() const { return m_hoTargetBeamRegistrations; }
    /// SHORT_BSR CEs the UEs sent as NrUeMac::BsrType t, summed over UEs and BWPs.
    uint64_t GetBsrSentCount(uint8_t type) const;
    /// UL grants for a new transmission the UEs received, summed over UEs and BWPs.
    uint64_t GetUlNewTxGrantCount() const;
    bool GetKOffsetConsumption() const { return m_kOffsetConsumption; }
    /// The K_offset (in nr slots) actually applied to N2Delay after Build();
    /// 0 when consumption is off. Derived from the service-link round trip.
    uint32_t GetConsumedKOffsetSlots() const { return m_consumedKOffsetSlots; }

    /// RRC-1: supply the K_offset the network actually BROADCAST in SIB19, so
    /// the scheduler uses the value a UE would read rather than an independent
    /// re-derivation.
    ///
    /// The helper used to compute its own K_offset from its own geometry while
    /// the SIB19 broadcaster computed one from the timing-advance model's
    /// geometry and numerology. Nothing read the broadcast field, so the two
    /// could drift apart without any test noticing, and the network would then
    /// schedule against a value it had never advertised. When a broadcaster is
    /// wired through NtnSib19Broadcaster::SetKOffsetSink() this becomes the
    /// single source of truth. Reprograms N2Delay when called after Build()
    /// (at a drained boundary), so a refresh mid-pass takes effect.
    ///
    /// \param referenceSlots the broadcast cellSpecificKoffset in slots of the
    ///        15 kHz reference subcarrier spacing (mu = 0, TS 38.331), exactly
    ///        as carried in SIB19. The helper converts it to slots of the cell
    ///        numerology (x 2^mu, see ReferenceToCellSlots()) before adding it to
    ///        N2Delay, on both paths: before Build() and after it. Callers must
    ///        NOT pre-scale it.
    void SetBroadcastKOffsetSlots(uint32_t referenceSlots);

    /// The broadcast K_offset in force, in 15 kHz reference slots, or 0 when
    /// none was supplied and the local derivation is being used.
    uint32_t GetBroadcastKOffsetSlots() const { return m_broadcastKOffsetSlots; }

    /// Convert a K_offset in 15 kHz reference slots to slots of the configured
    /// numerology (x 2^mu); the unit of N2Delay and GetConsumedKOffsetSlots().
    uint32_t ReferenceToCellSlots(uint32_t referenceSlots) const;
    /// Compute the K_offset in slots from the current geometry and numerology
    /// (ceil(RTT / slot) + 1), matching the SIB19 cellSpecificKoffset derivation.
    uint32_t ComputeKOffsetSlots() const;
    /// Read back the N2Delay (UL DCI->PUSCH gap, slots) actually programmed on a
    /// built nr gNB PHY. After Build() with K_offset consumption on, this equals
    /// the stack's base N2Delay + GetConsumedKOffsetSlots(). Nr backend only.
    uint32_t GetGnbN2Delay(uint32_t gnbIdx = 0, uint8_t bwp = 0) const;

    RadioBackend GetRadioBackend() const { return m_backend; }
    /// Numerology for the Nr backend: 0 = 15 kHz, 1 = 30 kHz (default in FR1),
    /// 2 = 60 kHz, 3 = 120 kHz. Ignored by the Mmwave backend. Call before Build().
    /// When a scenario never calls this, Build() picks a numerology the carrier
    /// allows (TS 38.101-1/-2/-5): mu 1 in FR1, mu 3 in Ka-NTN and FR2.
    void SetNumerology(uint16_t n)
    {
        m_numerology = n;
        m_numerologyExplicit = true;
    }

    /**
     * \brief Subcarrier spacing in kHz implied by the configured numerology.
     *
     * NR defines SCS = 15 kHz x 2^mu (TS 38.211 Table 4.2-1), so this is derived
     * rather than stored. Present so scenarios can report the spacing they ran
     * without re-deriving it.
     */
    uint32_t GetScsKhz() const { return 15u << m_numerology; }

    /**
     * \brief Override the gNB TDD slot pattern (nr backend).
     *
     * ns-3 defaults NrGnbPhy::Pattern to "F|F|F|F|F|F|F|F|F|F|", all flexible,
     * so the scheduler decides each slot's direction. That is fine terrestrially
     * and interacts badly with the NTN cell-specific K_offset: the offset pushes
     * an uplink grant about 13 slots ahead at 780 km and 30 kHz SCS, and across
     * a window that wide the scheduler can later allocate a downlink to the same
     * UE in the slot the grant already claimed. NrSpectrumPhy answers that with
     * NS_FATAL_ERROR("Cannot TX while RX").
     *
     * An explicit pattern separates the directions and helps. Measured on
     * ntn-cho-full-constellation with "DL|DL|DL|F|UL|DL|DL|DL|F|UL|": 8 UEs go
     * from aborting to completing. It is NOT a complete fix, 30 UEs still abort,
     * so this is offered as an opt-in rather than made the default.
     *
     * Deliberately not the default for a second reason: the slot pattern changes
     * how every scenario schedules, so flipping it would silently move every
     * committed measurement to dodge an upstream scheduler limitation. See
     * SCOPE_AND_LIMITATIONS.md A9.
     */
    void SetTddPattern(std::string p) { m_tddPattern = std::move(p); }
    std::string GetTddPattern() const { return m_tddPattern; }
    uint16_t GetNumerology() const { return m_numerology; }
    void SetCarrierFrequencyHz(double f) { m_freqHz = f; }
    /// TS 38.101-5 NTN FR1 band conformance (SLICE-4 / NT-09).
    ///
    /// Table 5.2-1 defines exactly two FR1 NTN bands, and the pairing is the
    /// part that is easy to get backwards:
    ///   n255 (L-band): UL 1626.5-1660.5 MHz, DL 1525-1559 MHz (34 MHz block)
    ///   n256 (S-band): UL 1980-2010 MHz,     DL 2170-2200 MHz (30 MHz block)
    /// Table 5.3.5-1 then lists which channel bandwidths each band supports:
    /// n255 allows 5 and 10 MHz; n256 allows 5, 10, 15 and 20 MHz. Nothing
    /// wider is defined for either, so a 30 MHz NTN FR1 channel does not
    /// exist regardless of carrier.
    struct NtnFr1Band
    {
        const char* name{"none"};  //!< "n255", "n256", or "none"
        bool carrierInDownlink{false}; //!< carrier sits in the band's DL block
        bool carrierInUplink{false};   //!< carrier sits in the band's UL block
        double blockWidthHz{0.0};      //!< width of the DL block
        bool bandwidthSupported{false}; //!< bw is in the band's Table 5.3.5-1 set
        bool channelInBlock{false};     //!< [fc - bw/2, fc + bw/2] inside the DL block
        bool conformant{false};         //!< DL carrier, supported bandwidth, channel in block
    };

    /// Classify a carrier/bandwidth pair against TS 38.101-5. Static and pure,
    /// so scenarios and tests can check a configuration without building one.
    static NtnFr1Band ClassifyNtnFr1(double carrierHz, double bandwidthHz);

    /// The classification of the configuration this helper will build.
    NtnFr1Band GetNtnFr1Band() const { return ClassifyNtnFr1(m_freqHz, m_bwHz); }

    /// Set the channel bandwidth.
    ///
    /// SLICE-4: TS 38.101-5 Table 5.3.5-1 lists the channel bandwidths each
    /// NTN FR1 band supports, and 30 MHz is not among them for either band.
    /// A value outside the supported set is accepted (scenarios may explore
    /// deliberately) but warned about at Build(), and the sim_health
    /// air_interface tag reports the run as non-conformant.
    /// Declare that the carrier is the TR 38.821 calibration carrier (e.g. the
    /// 2 GHz S-band of Table 6.1.1.1-1), which lies in band n256's UPLINK range.
    /// The NTN band check is then reported for information (tag suffix
    /// "-calibration") instead of failing the run: reproducing the calibration
    /// tables requires that carrier.
    void DeclareCalibrationCarrier(bool c = true) { m_calibrationCarrier = c; }
    void SetBandwidthHz(double b) { m_bwHz = b; }
    double GetBandwidthHz() const { return m_bwHz; }
    double GetCarrierFrequencyHz() const { return m_freqHz; }
    /// gNB (satellite) CONDUCTED Tx power in dBm.
    ///
    /// WARNING (gap S7): this value is written verbatim into the PHY's TxPower,
    /// i.e. it is the power at the array input. The UPA array gain
    /// (10*log10(rows*cols), ~18 dB for the default 8x8) and any beamforming
    /// gain are added ON TOP by the antenna model, so the radiated EIRP is
    /// HIGHER than what you pass here. Passing a TR 38.821 Set-1 EIRP figure
    /// (which already includes the 30 dBi satellite antenna) therefore
    /// double-counts the antenna by ~20 dB. Prefer SetSatEirpTotalDbm() or
    /// SetSatEirpDensityDbwMhz(), which back-compute the conducted power.
    void SetSatEirpDbm(double p)
    {
        m_satEirpDbm = p;
        m_satPowerExplicit = true;
    }

    /// Set the intended TOTAL radiated EIRP in dBm (TR 38.821-style, antenna
    /// gain INCLUDED). The helper back-computes the conducted TxPower by
    /// subtracting the array gain, so the effective radiated EIRP matches \p
    /// eirpDbm. Must be called after SetMimo()/antenna config (it reads the
    /// array size) and before Build().
    void SetSatEirpTotalDbm(double eirpDbm)
    {
        m_satEirpDbm = eirpDbm - ArrayGainDb();
        m_eirpTotalDbm = eirpDbm;
        m_eirpDeclaredConducted = false;
        m_satPowerExplicit = true;
    }

    /// TR 38.821 Set-1 style EIRP DENSITY (dBW/MHz). Converts to a total EIRP
    /// over the configured bandwidth then back-computes conducted power:
    ///   EIRP_dBm = density_dBW/MHz + 10log10(BW_MHz) + 30
    /// Set the bandwidth (SetBandwidthHz) before calling.
    /// The density is STORED and converted during Build(), not at call time, so
    /// it does not matter whether the scenario sets the bandwidth before or
    /// after this call. (Converting eagerly silently used the default 30 MHz
    /// whenever SetBandwidthHz came later, which is most examples.)
    void SetSatEirpDensityDbwMhz(double densityDbwPerMhz)
    {
        m_eirpDensityDbwMhz = densityDbwPerMhz;
        m_eirpDeclaredConducted = false;
        m_satPowerExplicit = true;
        ResolveEirpDensity();
    }

    /// Convert a stored EIRP density to a total EIRP against the CURRENT
    /// bandwidth. Idempotent; called again from Build().
    void ResolveEirpDensity()
    {
        if (!std::isfinite(m_eirpDensityDbwMhz))
        {
            return;
        }
        const double bwMhz = m_bwHz / 1e6;
        SetSatEirpTotalDbm(m_eirpDensityDbwMhz +
                           10.0 * std::log10(std::max(bwMhz, 1e-9)) + 30.0);
    }

    /// Explicit CONDUCTED power at the array input, in dBm.
    ///
    /// Semantically identical to SetSatEirpDbm() but named for what it is, so a
    /// scenario that genuinely means conducted power (a short-range air-to-ground
    /// gNB, say) reads unambiguously and is not swept up by the EIRP migration.
    /// Prefer this over SetSatEirpDbm() for any non-satellite transmitter.
    void SetSatConductedPowerDbm(double dbm)
    {
        m_satEirpDbm = dbm;
        m_eirpTotalDbm = std::numeric_limits<double>::quiet_NaN();
        m_eirpDeclaredConducted = true;
        m_satPowerExplicit = true;
    }

    /// Declare the EIRP budget the run is supposed to respect, in dBm, with a
    /// tolerance. Drives the `effective_eirp_dbm` health gate.
    ///
    /// NT-02: before this existed the health report wrote the effective EIRP with
    /// floor "-" and pass hard-coded to 1, so a link budget 20 dB above any
    /// TR 38.821 figure could not be detected by any gate, and was not.
    void SetEirpBudgetDbm(double budgetDbm, double toleranceDb = 3.0)
    {
        m_eirpBudgetDbm = budgetDbm;
        m_eirpToleranceDb = toleranceDb;
    }

    /// TR 38.821 Table 6.1.1.1-1 Set-1 downlink EIRP density for the S-band
    /// LEO-600 reference payload, in dBW/MHz.
    static constexpr double kTr38821Set1SBandEirpDensityDbwMhz = 34.0;

    /// Evaluate the EIRP gate.
    /// \return 1 pass, 0 fail, -1 not asserted (no budget could be established).
    /// \param budgetOut the budget compared against, when the result is 0 or 1.
    /// \param toleranceOut the tolerance applied.
    int EvaluateEirpGate(double& budgetOut, double& toleranceOut) const;

    /**
     * \brief Is the DECLARED payload plausible against TR 38.821? (WF-08 gate 3)
     *
     * EvaluateEirpGate compares the effective EIRP against the budget the
     * SCENARIO declared, which catches an array-gain double-count - the defect
     * it was written for - but cannot catch an implausible declaration, because
     * declaring a hotter satellite moves the budget with it. A run declared 20
     * dB above the TR 38.821 Set-1 density passes that gate, which is not what
     * a reader takes "plausible-EIRP gate" to mean.
     *
     * This asks the separate question: does the effective EIRP sit within a
     * stated tolerance of the Set-1 reference (34 dBW/MHz over the configured
     * bandwidth, TR 38.821 Table 6.1.1.1-1)?
     *
     * \param[out] referenceDbm the Set-1 reference for this bandwidth.
     * \param[out] excessDb how far above it the run sits (negative = below).
     * \return 1 plausible, 0 implausible, -1 not applicable (not an S-band NTN
     *         carrier, or the scenario declared conducted power and is not
     *         claiming to model a standardized payload).
     */
    int EvaluateEirpPlausibility(double& referenceDbm, double& excessDb) const;
    /// Tolerance (dB) above the TR 38.821 Set-1 reference still called plausible.
    void SetEirpPlausibilityToleranceDb(double db) { m_eirpPlausibilityTolDb = db; }

    /// UPA array gain (dB) implied by the configured gNB antenna panel.
    double ArrayGainDb() const
    {
        const double n = static_cast<double>(m_gnbRows) * static_cast<double>(m_gnbCols);
        return 10.0 * std::log10(std::max(n, 1.0));
    }

    /// Effective radiated EIRP (dBm) the current config will actually produce:
    /// conducted TxPower + array gain, minus the per-BWP power split.
    double GetEffectiveEirpDbm() const;

    /// S8: one-way inter-gNB (X2/Xn) delay derived from the live inter-satellite
    /// geometry — a direct ISL hop for a regenerative payload, or the double
    /// feeder loop for a transparent one. Used to configure X2LinkDelay so
    /// handover preparation is not instantaneous between orbiting gNBs.
    Time ComputeX2LinkDelay() const;

    /// NT-01: the X2 delay actually programmed onto the live EPC helper, read
    /// back from the object rather than recomputed. Returns Time(0) when no X2
    /// was stood up. Exists so a test can prove the value reached the wire; the
    /// original defect logged the right number while the channel stayed at 0 s.
    Time GetAppliedX2LinkDelay() const;

    // ---- P1: actuation bridge for decision modules (CHO / RIC / xApps) -----
    /// Execute a REAL handover of UE \p ueIndex to \p targetCellId over X2/Xn.
    ///
    /// This is the bridge that turns a decision module into a control loop.
    /// Before it existed, ntn-cho's ExecuteHandover() only incremented counters
    /// and fired traces — no code path in that module ever called an RRC/X2 API,
    /// so the "conditional handover" never moved a UE, while the only handover
    /// the radio actually performed was the vendored A3 algorithm's, which
    /// ignored the CHO decision entirely (gap H2).
    ///
    /// Drives NrHelper::HandoverRequest, i.e. a genuine TS 38.331 §5.3.5.4
    /// reconfiguration-with-sync over the X2 (which now carries a real
    /// inter-satellite delay, see ComputeX2LinkDelay). Completion is reported by
    /// the NrGnbRrc HandoverEndOk trace, which GetHandoverCount() counts — so a
    /// caller can assert that its decisions equal the radio's completions.
    ///
    /// \param ueIndex     index into the UE container passed to Build()
    /// \param targetCellId cell id of the target gNB
    /// \param when        delay before issuing the request (0 = now)
    /// \return true if the request was issued (requires the nr backend, >=2
    ///         gNBs, handover enabled via SetHandover, and a UE already
    ///         attached to a DIFFERENT cell); false otherwise, with a WARN
    ///         naming the reason — never a silent no-op.
    bool TriggerHandover(uint32_t ueIndex, uint16_t targetCellId, Time when = Seconds(0));

    /// Cell id of the gNB at \p gnbIndex (0 if unavailable). Lets a decision
    /// module map its own candidate index onto a real target cell.
    uint16_t GetGnbCellId(uint32_t gnbIndex) const;

    /// S2: one-way UE<->satellite (service link) propagation delay from the
    /// live geometry. On the mmwave backend (zero-delay air interface) this is
    /// folded into the backhaul so the user-plane OWD is physically right; the
    /// nr backend carries it on the air interface instead.
    Time ComputeServiceLinkDelay() const;

    /// ntn-patch 27: true when the nr UEs apply the TS 38.213 4.2 uplink timing
    /// advance (NrUePhy::NtnUplinkTimingAdvance, default true). It only acts
    /// when the radio channel carries a propagation delay (SetAirInterfaceDelay).
    bool UeTimingAdvanceOn() const;
    /// The ntn_timing_model value written to sim_health.csv and the manifest.
    std::string NtnTimingModelTag() const;

    /**
     * \brief CVC-14: one-way feeder-link (satellite to gateway) propagation
     *        delay over the LIVE geometry, or zero if SetFeederGeometry() was
     *        never wired.
     *
     * The flagship RIC scenario set its E2 node's FeederLinkDelay to a constant
     * MilliSeconds(4) with a "~1200 km" comment, so the control-loop latency it
     * published had **zero variance across all 58 samples**: mean, median, p95,
     * p99, min and max were the same number. A loop latency that cannot move is
     * not a measurement of a loop. This gives a scenario the geometry-derived
     * value instead, re-evaluable as the satellite moves.
     */
    Time ComputeFeederLinkDelay() const;

    /// S9 / gate 1: theoretical minimum app one-way delay (ms) for this
    /// topology = satellite altitude / c (a UE directly under the sub-satellite
    /// point — no geometry can beat it) + the configured backhaul. Returns 0 if
    /// the geometry is unavailable (gate then skipped).
    double ComputeOwdFloorMs() const;

    /// S9: true when the UE PHY's DataErrorModelEnabled attribute is set, i.e.
    /// the error model really runs. Attribute check, not a TBLER value probe:
    /// both backends report TBLER 0 when the model is OFF, and a pristine link
    /// reports 0 as well, so values cannot distinguish the two.
    bool IsErrorModelEnabled() const;
    /// Configured value written verbatim into MmWaveEnbPhy::TxPower. NOTE
    /// (gap G16): mmwave adds the antenna-array gain SEPARATELY in the spectrum
    /// model, so the effective radiated EIRP = this value + array gain; treat
    /// this as the conducted Tx power budget, not the final EIRP, when comparing
    /// against a TR 38.821 EIRP-density link budget.
    double GetSatEirpDbm() const { return m_satEirpDbm; }

    /// Enable/disable the TR 38.811 large-scale EXCESS-loss terms (atmospheric
    /// gas P.676 + scintillation P.618 + clutter + elevation-dependent shadow
    /// fading) on the MEASURED radio channel, chained after Friis (gap G1).
    /// Default ON. Call before Build().
    void SetTr38811ExcessLoss(bool e) { m_tr38811 = e; }
    /// TR 38.811 scenario for the excess-loss model: 0=DenseUrban, 1=Urban,
    /// 2=Suburban (default), 3=Rural. Call before Build().
    void SetNtnScenario(uint8_t s) { m_ntnScenario = s; }
    /// NT-07: the scenario Build() actually chained, so a caller can tell a
    /// setter that took effect from one that was never called.
    uint8_t GetNtnScenario() const { return m_ntnScenario; }
    /// Enable the TR 38.811 §6.4.1 satellite beam pattern (off-boresight
    /// roll-off only; the radio array supplies the peak gain) — gap A5(ii).
    /// \p beamwidthDeg = 3 dB beamwidth (default 4.4127, TR 38.821 Set-1 LEO-600
    /// S-band). \p beamCenter = the fixed cell beam-centre mobility; if null the
    /// beam tracks each UE (roll-off 0). Call before Build().
    void SetSatelliteBeam(double beamwidthDeg = 4.4127,
                          Ptr<MobilityModel> beamCenter = nullptr);

    // ---- C1 (Wave 1): Earth occultation ---------------------------------
    /// Chain NtnEarthBlockageLossModel on every radio link (default ON): a
    /// ground end sees nothing below \p minElevationDeg about the WGS-84
    /// normal, and an air/space link whose line of sight crosses the Earth is
    /// blocked. Flat-frame scenarios are passed through. Call before Build().
    void SetEarthBlockage(bool enable, double minElevationDeg = 0.0)
    {
        m_earthBlockage = enable;
        m_minElevationDeg = minElevationDeg;
    }
    bool GetEarthBlockage() const { return m_earthBlockage; }
    /// The chained blockage model (null before Build() or when disabled).
    Ptr<NtnEarthBlockageLossModel> GetEarthBlockageModel() const { return m_blockageModel; }

    // ---- C3 (Wave 1): channel model selection ---------------------------
    /// Legacy: Friis + Ntn38811ExcessLossModel + TR 38.901 UMi LOS spatial
    /// model (today's default, kept for reproducibility).
    /// Ns3Tr38811: the ns-3 mainline TR 38.811 NTN channel on every BWP:
    /// ThreeGppNTN<Scenario>PropagationLossModel (clause 6.6: path loss, P.676
    /// gas, clause 6.6.6 scintillation incl. the S-band ionospheric term,
    /// clutter, shadow fading), ThreeGppNTN<Scenario>ChannelConditionModel
    /// (Table 6.6.1-1 LOS probability) and ThreeGppChannelModel scenario
    /// "NTN-<Scenario>" (clause 6.7.2 fast fading). Both endpoints must be
    /// GeocentricConstantPositionMobilityModel (Sgp4MobilityModel,
    /// NtnTr38811MobilityModel, or ntn-constellation's
    /// NtnGeocentricMobilityAdapter). The legacy excess-loss model is not
    /// chained in this mode (no double counting); elevation is taken about the
    /// WGS-84 normal at the lower end (src patch 0001).
    enum class ChannelModel : uint8_t
    {
        Legacy,
        Ns3Tr38811,
    };
    void SetChannelModel(ChannelModel m) { m_channelModel = m; }
    ChannelModel GetChannelModel() const { return m_channelModel; }
    /// Small-scale fading on the spatial channel (default true). false
    /// replaces the 3GPP cluster model with NtnLosPhasedArrayModel: one
    /// deterministic LOS plane wave with the real array/element gains and no
    /// multipath, which is what TR 38.821 assumes for ISLs and what a
    /// closed-form link budget assumes. Not combinable with SetMimo().
    void SetSmallScaleFading(bool f) { m_smallScaleFading = f; }
    bool GetSmallScaleFading() const { return m_smallScaleFading; }

    // ---- C4 (Wave 1): terminal and payload declarations -----------------
    /// Element gain (dBi) of every UE antenna element (IsotropicAntennaModel
    /// "Gain"). Antennas are reciprocal, so it applies to UL too. Call before
    /// Build().
    void SetUeRxAntennaGain(double dBi)
    {
        m_ueAntennaGainDbi = dBi;
        m_ueGainExplicit = true;
    }
    void SetUeAntennaGainDbi(double dBi)
    {
        m_ueAntennaGainDbi = dBi;
        m_ueGainExplicit = true;
    }
    double GetUeAntennaGainDbi() const { return m_ueAntennaGainDbi; }
    /// UE receiver noise figure (dB) on both backends. NaN keeps the stack
    /// default (nr 5 dB). Call before Build().
    void SetUeNoiseFigureDb(double nf) { m_ueNoiseFigureDb = nf; }
    /// TR 38.821 Table 6.1.1.1-1/-2 Set-1 terminal and payload:
    ///  - S band (carrier <= 7.125 GHz): handheld, 1T2R (UE panel 1x2 of
    ///    0 dBi isotropic elements, i.e. two receive branches combined by the
    ///    beamformer), NF 7 dB, Tx 23 dBm; satellite EIRP density 34, 40 or
    ///    59 dBW/MHz for LEO-600, LEO-1200 or GEO.
    ///  - Ka band: VSAT 39.7 dBi, Tx 33 dBm, G/T 15.9 dB/K expressed as the
    ///    equivalent noise figure 10 log10(T_sys / 290 K) the stack uses;
    ///    satellite EIRP density 4, 10 or 40 dBW/MHz for LEO-600, LEO-1200 or
    ///    GEO.
    /// The orbit class is read from the lowest gNB altitude at Build() (below
    /// 900 km: LEO-600; below 20000 km: LEO-1200; else GEO).
    /// Opt-in: the helper defaults are untouched so paper runs reproduce.
    /// Call before Build() and after SetCarrierFrequencyHz()/SetBandwidthHz().
    void ApplyTr38821Set1Defaults();
    bool GetTr38821Set1Applied() const { return m_set1Applied; }

    /// Wave 6A: which link budget an nr run gets when the scenario does not
    /// declare one.
    ///
    /// Tr38821Set1 (default, also GlobalValue NtnRealStackLinkBudget): TR 38.821
    /// Table 6.1.1.1-1/-3 Set-1. On an S-band carrier the terminal is the
    /// handheld (1T2R 0 dBi, NF 7 dB, 23 dBm) and the payload, unless the
    /// scenario set its power, radiates 34 dBW/MHz. Above 7.125 GHz the VSAT
    /// terminal and the 4 dBW/MHz Ka payload apply together, and only when the
    /// scenario did not set the satellite power (a VSAT antenna next to an
    /// arbitrary payload would not be a documented parameter set). Fields the
    /// scenario set explicitly are never overwritten.
    ///
    /// Legacy: the pre-Wave-6A defaults (55 dBm conducted at the array input,
    /// UE 33 dBm, nr's 5 dB noise figure), which are not a TR 38.821 set.
    /// The mmwave backend is not affected by either choice.
    enum class LinkBudgetProfile : uint8_t
    {
        Tr38821Set1,
        Legacy
    };
    void SetLinkBudgetProfile(LinkBudgetProfile p)
    {
        m_linkBudgetProfile = p;
        m_linkBudgetProfileExplicit = true;
    }
    /// The profile in force (the GlobalValue unless SetLinkBudgetProfile was called).
    LinkBudgetProfile GetLinkBudgetProfile() const;
    /// True when Build() applied the default TR 38.821 Set-1 payload EIRP.
    bool GetDefaultSet1PayloadApplied() const { return m_defaultSet1Payload; }

    // ---- C5 (Wave 1): feeder link from a real gateway --------------------
    /// Drive the backhaul delay from the live feeder geometry between the
    /// SERVING satellite of the UEs (re-resolved after every handover) and
    /// the gateway \p gwMobility, plus the payload processing term and the
    /// folded service link (ComputePayloadExtraDelay). Replaces the constant
    /// SetBackhaulDelay(). Call after Build().
    void SetFeederGateway(Ptr<MobilityModel> gwMobility);
    /// Convenience: a gateway at WGS-84 (\p latDeg, \p lonDeg, \p altM) as a
    /// ConstantPositionMobilityModel in ECEF (the frame Sgp4MobilityModel
    /// uses). Returns the model so a scenario can also hand it to a contact
    /// graph. Call after Build().
    Ptr<MobilityModel> SetFeederGatewayGeodetic(double latDeg, double lonDeg, double altM = 0.0);
    /// WGS-84 geodetic to ECEF metres (NIMA TR8350.2).
    static Vector GeodeticToEcef(double latDeg, double lonDeg, double altM);
    /// Elevation (deg) of the serving satellite seen from the gateway, NaN when
    /// no gateway is wired.
    double GetFeederElevationDeg() const;

    void SetUeTxPowerDbm(double p)
    {
        m_ueTxDbm = p;
        m_ueTxExplicit = true;
    }
    /// Feeder+core one-way delay as a fixed value. Without this call or a feeder gateway, the
    /// helper wires a gateway on the ground below UE 0 at t = 0 (TR 38.821 bent pipe: the
    /// gateway is inside the serving satellite's footprint), so the backhaul follows the live
    /// feeder slant instead of an assumed constant.
    void SetBackhaulDelay(Time t)
    {
        m_backhaulDelay = t;
        m_backhaulExplicit = true;
    }
    /// True when the feeder gateway was placed automatically (no SetFeederGateway / delay).
    bool GetFeederGatewayAuto() const { return m_feederGwAuto; }
    Time GetBackhaulDelay() const { return m_backhaulDelay; }
    void SetPayloadOption(PayloadOption p) { m_payload = p; }
    PayloadOption GetPayloadOption() const { return m_payload; }
    /// One-way user-plane extra delay of the current payload option at the
    /// given feeder slant range (see PayloadOption docs).
    Time ComputePayloadExtraDelay(double slantRangeM) const;
    /**
     * \brief Drive the EPC backhaul delay LIVE from the real feeder geometry
     *        (satellite and gateway mobility models) per the selected payload
     *        option, re-evaluated every second. Call after Build().
     */
    void SetFeederGeometry(Ptr<MobilityModel> satMobility, Ptr<MobilityModel> gwMobility);
    /// HARQ on/off. MMWAVE BACKEND ONLY (default off there, see
    /// SetNtnHarqProfile). The nr backend ignores this flag: it always runs
    /// HARQ with retransmissions, on a 16 to 32 process pool sized to the slant
    /// (GlobalValue NtnRealStackNrHarqProfile).
    void SetHarqEnabled(bool h) { m_harq = h; }
    /**
     * \brief Optional NTN-stretched HARQ profile (call before Build()).
     *
     * Default (and \p enable = false) keeps today's behavior: HARQ off, because
     * mmwave's terrestrial HARQ defaults (HarqDlTimeout = 20 slots,
     * NumHarqProcess = 20) assume a feedback round trip of a few slots and
     * break over a LEO slant. When enabled, HARQ is turned ON and the two
     * knobs the in-tree mmwave module actually exposes —
     * ns3::MmWavePhyMacCommon::HarqDlTimeout and
     * ns3::MmWavePhyMacCommon::NumHarqProcess — are stretched to
     * NTN-compatible values derived from the slant geometry of the nodes
     * passed to Build() (see ConfigureNtnHarqProfile() for the math; budget:
     * LEO-600 one-way ~2.2 ms at zenith, 4 HARQ rounds).
     *
     * Residual limitation: mmwave exposes no UE-side HARQ feedback-timing or
     * max-retransmission attribute (feedback rides the in-band control path
     * with a fixed L1L2 latency, and the retx count is bounded only by the
     * process timeout), and no Rel-17 K_offset scheduling-offset knob — so
     * this profile prevents premature HARQ-process recycling over the slant
     * but cannot reproduce the full TS 38.331 NTN timing relationships.
     */
    void SetNtnHarqProfile(bool enable);
    /// RLC AM for the data bearers (default: UM). On mmwave this is
    /// MmWaveHelper::RlcAmEnabled; on nr it sets NrGnbRrc::QosFlowToRlcMapping to
    /// RlcAmAlways on every gNB before the UEs attach. Call before Build().
    void SetRlcAmEnabled(bool a) { m_rlcAm = a; }
    void SetUplink(bool u) { m_uplink = u; }
    void SetGates(HealthGates g) { m_gates = g; }

    /// NT-08: how often the 3GPP spatial channel regenerates its clusters.
    ///
    /// The helper pinned this to 0, and ThreeGppChannelModel gates regeneration
    /// on `!m_updatePeriod.IsZero()`, so the channel matrix was drawn once at
    /// t=0 and frozen for the whole run. The per-cluster Doppler phase the
    /// spectrum model computes from relative velocity therefore never evolved,
    /// while a comment in ntn-tr38811-excess-loss-model credited the 3GPP model
    /// with applying "small-scale fading with Doppler on the same link". At
    /// 7.5 km/s that is not a small omission: the geometry that sets the
    /// cluster angles turns over completely during a pass.
    ///
    /// The default is 100 ms, the IdealBeamformingHelper BeamformingPeriodicity,
    /// so the channel and the beam that multiplies it are refreshed on the same
    /// cadence (see m_channelUpdatePeriod). Zero restores the frozen t=0
    /// channel for reproducing pre-NT-08 runs.
    ///
    /// Note what this does NOT do: there is still no carrier-frequency-offset
    /// term on the received waveform. Doppler here is the channel's own
    /// geometric evolution, not a residual CFO after pre-compensation.
    void SetChannelUpdatePeriod(Time p) { m_channelUpdatePeriod = p; }
    Time GetChannelUpdatePeriod() const { return m_channelUpdatePeriod; }
    /// WF-07: make a failed fidelity gate abort the run instead of printing.
    ///
    /// This had ZERO callers anywhere in the tree, so every gate the helper
    /// evaluates - stack depth, throughput, SINR provenance, error model,
    /// channel-in-path, the speed-of-light OWD floor, the EIRP budget, delivery
    /// and corruption - could only ever print FAIL and continue. A gate that
    /// cannot stop anything is a log line.
    ///
    /// Left defaulting to false so an existing scenario is not turned into a
    /// hard failure without being asked, but examples now expose it and CI
    /// turns it on: a gate has to be exercised somewhere or it rots.
    ///
    /// Note what this does NOT gate. The TS 38.101-5 band-conformance flag
    /// (NT-09) is deliberately outside the fatal set: it is a labelling claim
    /// about the channel, not evidence the physics is wrong, and the toolkit's
    /// own default carrier is nonconformant. Folding it in would abort every
    /// shipped example for a reason unrelated to fidelity.
    void SetStrictGates(bool s) { m_strictGates = s; }

    /**
     * \brief Add a caller-supplied provenance row to sim_health.csv.
     *
     * Modules that wrap this helper can record where a quantity came from in the
     * artifact rather than only on stdout. ntn-sionna is the case that prompted
     * it: the bridge counts ray-traced queries against free-space fallbacks and
     * offers ProvenanceLine(), four examples print it, and none of it reached the
     * health record. A reader analysing a run months later opens the CSV, not the
     * console log, and the whole point of that file is that a number carries
     * where it came from.
     *
     * \param metric row name
     * \param value row value
     * \param provenance where the value came from
     */
    void AddHealthRow(std::string metric, std::string value, std::string provenance)
    {
        m_extraHealthRows.emplace_back(std::move(metric), std::move(value),
                                       std::move(provenance));
    }
    bool GetStrictGates() const { return m_strictGates; }

    /// WF-07: the verdict of the last WriteHealthReport, so a scenario or a
    /// test can act on it without parsing the CSV back.
    bool GetLastGateVerdict() const { return m_lastGateVerdict; }

    // =====================================================================
    // NR deep-integration infrastructure (2026-07). All OFF by default, so
    // the mmwave backend and the existing nr examples are unaffected unless
    // a setter below is called. Every knob is nr-backend only.
    // =====================================================================

    // ---- Enabler D: native NR PHY/MAC/RLC/PDCP stats --------------------
    /// Turn on 5G-LENA's native stat calculators (NrHelper::EnableTraces):
    /// per-DRB PDCP/RLC throughput+delay, per-slot MAC MCS/PRB, and the PHY
    /// RxPacketTrace, written as text files under the output dir. In addition
    /// the helper always captures measured MCS / MIMO rank / PRB usage from the
    /// NR RxPacketTrace into GetMeanDlMcs()/GetMeanDlRank()/GetMeanPrbUtil()
    /// (nr backend only). Call before Build().
    void SetNrNativeTraces(bool e) { m_nrNativeTraces = e; }
    /// Measured mean DL MCS index from the NR error model (NaN if no samples).
    double GetMeanDlMcs() const;
    /// Measured mean DL MIMO rank (streams) from the NR PHY (NaN if none).
    double GetMeanDlRank() const;
    /// Measured mean DL PRB-utilisation fraction (assigned RBs / band RBs).
    double GetMeanPrbUtil() const;
    /// Per-cell measured mean DL MCS (NaN if no samples for that cell).
    double GetCellMeanMcs(uint16_t cellId) const;

    // ---- Enabler C: scheduler selection + per-slice BWP isolation --------
    /// NR MAC scheduler. Default TdmaRR reproduces the historical behaviour.
    /// OfdmaQos is the only scheduler that differentiates 5QI/QCI priorities.
    enum class Scheduler : uint8_t
    {
        TdmaRR,   ///< TDMA round-robin (NR default, historical)
        OfdmaRR,  ///< OFDMA round-robin
        OfdmaPF,  ///< OFDMA proportional-fair
        OfdmaQos, ///< OFDMA QoS-aware (differentiates 5QI)
    };
    /// Select the NR MAC scheduler (nr backend only). Call before Build().
    void SetScheduler(Scheduler s) { m_scheduler = s; }
    /// Select an NR MAC scheduler by TypeId name (nr backend only); overrides SetScheduler when non-empty.
    void SetSchedulerTypeName(const std::string& name) { m_schedulerTypeName = name; }
    Scheduler GetScheduler() const { return m_scheduler; }

    /// One network slice = a dedicated NR bandwidth part carrying one 5QI.
    struct SliceSpec
    {
        std::string label; ///< human name (eMBB / URLLC / mMTC)
        uint8_t fiveQi;    ///< 5QI carried by this slice (1,2,9,82,...)
    };
    /// Configure per-slice BWP isolation (nr backend only). Passing N>=2 slices:
    ///  (1) splits the NR band into N equal contiguous BWPs (one per slice);
    ///  (2) auto-selects the OfdmaQos scheduler unless SetScheduler() overrode it;
    ///  (3) routes each slice's 5QI to its BWP via the gNB BWP manager;
    ///  (4) activates a dedicated per-5QI EPS bearer for every matching flow.
    /// Slice isolation then EMERGES from the real MAC under contention instead
    /// of being asserted. Call before Build().
    void SetSlices(std::vector<SliceSpec> slices) { m_slices = std::move(slices); }
    /// Wave 7A: conducted power (dBm, at the array input) of each BWP, in BWP
    /// order, overriding the default split. By default the satellite's one
    /// power amplifier (SetSatConductedPowerDbm / the Set-1 density) is shared
    /// across BWPs in proportion to their bandwidth, so the EIRP density
    /// (dBW/MHz, TR 38.821 Table 6.1.1.1-1) is the same on every BWP. Must have
    /// one entry per BWP. Call before Build().
    void SetPerBwpConductedPowerDbm(std::vector<double> dbm) { m_bwpPowerExplicit = std::move(dbm); }
    /// Conducted power programmed on BWP \p b at Build() (dBm); NaN before.
    double GetBwpConductedPowerDbm(uint8_t b) const;
    /// Per-BWP (per-slice) measured mean DL SINR (dB), NaN if no samples.
    double GetBwpMeanSinrDb(uint8_t bwpId) const;
    /// Per-BWP (per-slice) transport blocks decoded at the UE PHY.
    uint64_t GetBwpRxTb(uint8_t bwpId) const;

    /// P3 (gaps L1-L3): MEASURED per-slice KPIs, aggregated over every in-band
    /// NtnOranSink flow whose 5QI belongs to \p fiveQi. These come from the real
    /// data plane — per-packet in-band timestamps and sequence numbers — not
    /// from closed-form geometry or a single-TB TBLER sample:
    ///   rxPackets  actual delivered packet COUNT (not rxBytes/1400, which is
    ///              wrong for 128 B mMTC / 256 B URLLC packets)
    ///   meanOwdMs  mean one-way delay from the in-band TX timestamp
    ///   lossRatio  sequence-gap loss (expected-from-highest-seq minus received)
    ///   thrMbps    goodput over the measured flow lifetime
    struct SliceMeasuredStats
    {
        uint64_t rxPackets{0};
        uint64_t lostPackets{0};
        double meanOwdMs{0.0};
        double maxOwdMs{0.0};
        /// SLICE-1: real percentiles of the measured one-way-delay distribution,
        /// 0.1 ms resolution up to 1 s, 1 ms beyond. NaN when the slice received nothing. A latency SLA
        /// stated as a percentile is meaningless without these: the examples
        /// used to stamp every packet with meanOwdMs, so p99 == mean by
        /// construction and no percentile bound could ever breach.
        double p50OwdMs{0.0};
        double p95OwdMs{0.0};
        double p99OwdMs{0.0};
        double lossRatio{0.0};
        double thrMbps{0.0};
        uint32_t flows{0};
    };
    SliceMeasuredStats GetSliceMeasuredStats(uint8_t fiveQi) const;

    /// SLICE-1: the pooled one-way-delay histogram for a slice, as
    /// (delay_ms_bin_lower_edge, packet_count) pairs with 1 ms bins. Empty bins
    /// are omitted. Lets a caller replay the measured DISTRIBUTION into an SLA
    /// monitor instead of stamping every packet with the mean, which made any
    /// percentile bound unbreachable.
    std::vector<std::pair<uint32_t, uint64_t>> GetSliceDelayHistogram(uint8_t fiveQi) const;

    // ---- Enabler A: multi-gNB inter-satellite handover ------------------
    /// Enable real NR inter-cell handover across the gNBs passed to Build()
    /// (nr backend, >=2 gNBs). Installs the A3-RSRP handover algorithm + X2
    /// interfaces so a UE re-selects a real neighbour cell on measured RSRP,
    /// replacing free-space-scaled candidate SINR. Call before Build().
    void SetHandover(bool enable, double hysteresisDb = 3.0, Time ttt = MilliSeconds(256));
    /// With SetHandover(true, ...) the X2 between satellites is stood up AND the
    /// vendored A3-RSRP algorithm is installed. A scenario whose own logic
    /// decides every handover (conditional handover via TriggerHandover) must
    /// call SetAutonomousHandover(false): the X2 stays, the A3 algorithm is not
    /// installed, and the RRC keeps 5G-LENA's no-op algorithm, so the two
    /// decision makers cannot fight over the same UE.
    void SetAutonomousHandover(bool a) { m_hoAutonomous = a; }

    /// WF-11: how many TriggerHandover calls were REFUSED, and why the last one
    /// was. These are members rather than log lines because the shipped build
    /// compiles NS3_LOG out, which silenced every "not actuated" warning the
    /// spine emits. Non-zero here means a decision module asked for a handover
    /// the stack could not perform.
    uint64_t GetHandoverRefusals() const { return m_handoverRefusals; }
    const std::string& GetLastHandoverRefusal() const { return m_lastHandoverRefusal; }
    /// Number of successfully completed NR handovers observed this run.
    /// P1: handovers REQUESTED through TriggerHandover(). Compare with
    /// GetHandoverCount() (completions reported by the RRC HandoverEndOk
    /// trace) to prove a decision module actually drives the radio.
    uint32_t GetHandoverRequestedCount() const { return m_hoRequested; }
    uint32_t GetHandoverCount() const { return m_hoCount; }

    // ---- C2 (Wave 1): measurement plane independent of the A3 decision ----
    /// One per-UE, per-cell measurement as the network received it in an RRC
    /// MeasurementReport (TS 38.331 5.5.5): UE-side L3-filtered (TS 38.331
    /// 5.5.3.2), quantized by the stack's report mapping, time of reception.
    struct UeCellMeasurement
    {
        double rsrpDbm{std::numeric_limits<double>::quiet_NaN()};
        double rsrqDb{std::numeric_limits<double>::quiet_NaN()};
        Time time{Seconds(0)};
        bool serving{false};
        uint32_t reports{0};
    };
    /// Configure a PERIODICAL measurement report (TS 38.331 5.5.4.1 reportType
    /// periodical, reportQuantity RSRP and RSRQ) on every gNB before attach,
    /// so the network receives per-UE serving and neighbour RSRP/RSRQ even
    /// when no A3 algorithm is installed. \p interval must be a TS 38.331
    /// ReportInterval value (120, 240, 480, 640, 1024, 2048, 5120 or 10240 ms).
    /// Turned on automatically by SetHandover(true) + SetAutonomousHandover(false).
    /// Call before Build().
    void SetPeriodicMeasurementReports(bool enable, Time interval = MilliSeconds(480));
    bool GetPeriodicMeasurementReports() const;
    /// Latest reported RSRP (dBm) of \p cellId by UE \p ueIndex, NaN if none.
    double GetUeNeighbourRsrpDbm(uint32_t ueIndex, uint16_t cellId) const;
    /// Latest reported RSRQ (dB) of \p cellId by UE \p ueIndex, NaN if none.
    double GetUeNeighbourRsrqDb(uint32_t ueIndex, uint16_t cellId) const;
    /// Latest reported serving-cell (measResultPCell) RSRP of UE \p ueIndex.
    double GetUeServingRsrpDbm(uint32_t ueIndex) const;
    /// Latest reported serving-cell RSRQ of UE \p ueIndex.
    double GetUeServingRsrqDb(uint32_t ueIndex) const;
    /**
     * Serving SS-RSRP (dBm) of UE \p ueIndex: the UE's measurement report when one
     * arrived in the last second, else derived per resource element from the UE's measured
     * SINR, RSRP = SINR + N0 B - 10 log10(N_RE) (TS 38.215 5.1.1: RSRP is the
     * power of ONE resource element). Exact when interference is negligible
     * against noise; the per-RE term is what the old "SINR - 95 dB" convention
     * in the O-RAN examples stood in for, with no bandwidth behind it.
     * \p fromReport (optional) says which of the two produced the value.
     * NaN when neither a report nor a SINR sample exists.
     */
    double GetUeRsrpDbmOrDerived(uint32_t ueIndex, bool* fromReport = nullptr) const;
    /// Age of the latest report of \p cellId by UE \p ueIndex; -1 s if none.
    Time GetUeMeasReportAge(uint32_t ueIndex, uint16_t cellId) const;
    /// Measurement reports received from UE \p ueIndex.
    uint32_t GetUeMeasurementReportCount(uint32_t ueIndex) const;
    /// All cells UE \p ueIndex has reported, keyed by cell id.
    std::map<uint16_t, UeCellMeasurement> GetUeMeasurements(uint32_t ueIndex) const;
    /// Write every received report (and the UE L1 RSRP samples) to \p csvPath:
    /// time_s,ue,imsi,cell,serving,source,rsrp_dbm,rsrq_db. Call before Run.
    void EnableMeasurementTrace(const std::string& csvPath);
    /// Per-flow mean rate of the rate-driven traffic profiles installed by
    /// InstallTraffic()/InstallOranFlow() (EmbbStreaming and the other
    /// EmbbVideo/PoissonBackground/CbrSaturating presets). Applies to flows
    /// installed after the call. Without it the NtnOranApplication DataRate
    /// attribute default applies (5 Mb/s, or whatever Config::SetDefault set).
    void SetEmbbRate(DataRate rate)
    {
        m_embbRate = rate;
        m_embbRateSet = true;
    }
    /// Write per-UE serving-cell statistics every \p period to \p csvPath:
    /// time_s,ue,serving_cell,rnti,dl_tb,dl_tb_err,recent_sinr_db,
    /// cell_mean_sinr_db,recent_tbler (GetUeServingCellId, GetUeRnti,
    /// GetUeRanCounters, GetUeRecentSinrDb, GetUeMeanSinrDb, GetUeRecentTbler).
    /// Read-only, so it does not perturb the run. Also enabled for the nr
    /// backend by the GlobalValue NtnRealStackUeStatsTrace (1 s period), e.g.
    /// --NtnRealStackUeStatsTrace=out/ue_stats.csv on any example command line.
    void EnableUeStatsTrace(const std::string& csvPath, Time period = Seconds(1));
    /// Per-UE and per-cell KPI dataset (Wave 5), written by default to <outputDir>/ue_kpi.csv and
    /// cell_kpi.csv every \p period (GlobalValue NtnRealStackUeKpiPeriod, seconds; 0 disables).
    /// Interval values: SS-RSRP/SS-RSRQ from the UE's measurement reports (TS 38.215 5.1.1/5.1.3);
    /// both columns stay EMPTY when the scenario configures no RRC measurement reporting (the
    /// single-cell examples: no neighbour, no A3/handover meas config), rather than being filled
    /// with an L1 value of a different definition,
    /// SINR as the linear mean of the received DL TBs (L1M.RS-SINR), MCS, MIMO rank, DL PRB usage
    /// as a percentage (column prb_used_dl_pct; TS 28.552 5.1.1.2.1 names the percentage
    /// RRU.PrbDl, while RRU.PrbUsedDl and RRU.PrbAvailDl are PRB counts, its numerator and
    /// denominator), DL TBs, BLER, HARQ retransmissions (TBs with RV > 0),
    /// MAC and application DL throughput, received and lost packets, and the geometry to the
    /// serving satellite: elevation, slant range, round-trip time and Doppler (from the range
    /// rate). Read-only: it consumes no decision window, so it cannot change a run.
    void EnableUeKpiDataset(Time period = Seconds(1));
    /// Cell-level SS-RSRP (TS 38.215 5.1.1): every gNB transmits its control
    /// region, including the PSS/SSB the UE measures, on a CELL beam instead
    /// of quasi-omni (nr patch 09: the predefined beam of the gNB BeamManager).
    /// The beam is the gNB array steered at \p cellCenter (Earth-fixed cell,
    /// TR 38.821 clause 7.3) or, when null, at the gNB's own sub-satellite
    /// point (Earth-moving beam), refreshed every \p refresh as the satellite
    /// moves. Data stays on per-UE beams. Also switches the UE L1 RSRP average
    /// to the linear domain the standard defines (nr patch 09). Call before
    /// Build().
    void SetSsbCellBeam(bool enable,
                        Ptr<MobilityModel> cellCenter = nullptr,
                        Time refresh = MilliSeconds(100));
    bool GetSsbCellBeam() const { return m_ssbCellBeam; }
    /// Measured A3/RSRP handover state from the RRC: completed handovers whose
    /// target equals the source of the previous one within \p window
    /// (TS 38.300 15.5.2.2 MRO ping-pong wording).
    uint32_t GetPingPongCount(Time window = Seconds(5)) const;

    // ---- Enabler B: spectrum-level channel plugin + real MIMO ------------
    /// Install a caller-supplied SpectrumPropagationLossModel onto the NR BWP
    /// spectrum channel(s). Unlike AddExtraPropagationLoss() (a scalar dB
    /// offset applied flat across the band), this is the FREQUENCY-SELECTIVE /
    /// spatial seam: a module supplies a per-RB (and, with MIMO, per-antenna)
    /// transfer function — THz per-line molecular absorption, a Sionna
    /// ray-traced CIR, a RIS response — that drives NR AMC/BLER/rank per RB.
    /// Call after Build() (the BWP channel exists once the band is initialised).
    void AddSpectrumChannelLoss(Ptr<SpectrumPropagationLossModel> loss);
    /// Enable real NR spatial multiplexing: size the gNB/UE UniformPlanarArray
    /// and turn on NrPmSearchFull rank/PMI adaptation (nr backend only), so
    /// UM-MIMO capacity and ray-traced rank become measured PHY quantities
    /// instead of a scalar array-gain offset. Call before Build().
    void SetMimo(uint8_t gnbRows,
                 uint8_t gnbCols,
                 uint8_t ueRows,
                 uint8_t ueCols,
                 uint8_t rankLimit = 2);

    // ---- Build the real radio stack -------------------------------------
    /**
     * \brief Wire mmwave gNB devices on \p gnbNodes and UE devices on
     *        \p ueNodes, attach UEs to the closest gNB, stand up the EPC +
     *        remote host, and connect the measured-KPI PHY sink. Both node
     *        sets MUST already carry a MobilityModel.
     */
    void Build(NodeContainer gnbNodes, NodeContainer ueNodes);

    /// Install downlink (and optionally uplink) traffic over the radio link.
    void InstallTraffic(TrafficProfile profile, Time start, Time stop);
    /// NT-12: the emission window the last InstallTraffic() call requested.
    /// Throughput is bytes over the time traffic was actually offered, not over
    /// the whole simulation.
    Time GetTrafficStart() const { return m_trafficStart; }
    Time GetTrafficStop() const { return m_trafficStop; }

    /**
     * \brief Install one explicit NtnOranApplication QoS flow (DL: remote host
     *        -> UE \p ueIdx) with full slice/QoS identity. \p profile is an
     *        NtnOranApplication::Profile value. Returns {client, sink}.
     */
    ApplicationContainer InstallOranFlow(uint32_t ueIdx,
                                         uint8_t fiveQi,
                                         uint8_t sst,
                                         uint32_t sd,
                                         uint8_t profile,
                                         Time start,
                                         Time stop);

    /**
     * \brief Chain an extra propagation loss model onto the real radio channel
     *        (after the built-in Friis loss). This is the channel-plugin hook:
     *        a module re-homes its physics (THz molecular absorption, Sionna RT,
     *        A2G TR 38.811, ...) as a real PropagationLossModel so it actually
     *        attenuates packets and shows up in the MEASURED SINR. Call after
     *        Build().
     */
    void AddExtraPropagationLoss(Ptr<PropagationLossModel> loss);

    /// NT-07: the TypeId names of every propagation-loss model chained AFTER the
    /// Friis head on BWP 0, in chain order.
    ///
    /// Three TR 38.811 features (the excess-loss scenario, the 6.4.1 beam
    /// pattern, the Rician term) were reachable only through setters that no
    /// scenario called, so they were documented as delivered while never
    /// executing in any run. Whether a model is IN the chain was not observable
    /// from outside the helper, which is why the gap survived: a test could
    /// assert the setter had been called but not that it had any effect.
    /// Returns an empty vector before Build().
    std::vector<std::string> GetExtraPropagationLossChain() const;

    /// NT-07: the head of the BWP-0 propagation-loss chain (the backend's Friis
    /// loss), so a caller can walk GetNext() and inspect what was chained onto
    /// it. Null before Build().
    Ptr<PropagationLossModel> GetBaseLossHead() const;

    /// Schedule a user callback on the real event queue (e.g. CHO/KPM tick).
    void RegisterPeriodicCallback(Time period, std::function<void(Time)> cb);

    /**
     * \brief Stand up the WS2 AI-native measurement layer over every ORAN
     *        flow installed so far (call AFTER InstallTraffic/InstallOranFlow):
     *        per-flow KPM time series under TS 28.552 names, AI feature
     *        windows, EWMA anomaly events, XML/CSV/Influx/E2 export. The
     *        monitor also reads this helper's PHY trace for L1M.RS-SINR.
     */
    Ptr<NtnOranAiFlowMonitor> EnableOranFlowMonitor();

    /**
     * \brief Canonical KPM wiring (audit 2026-06-12 §4.2): stand up ONE
     *        NtnOranAiFlowMonitor over this helper's flows and auto-export
     *        its KPM series at end of simulation.
     *
     * May be called any time after Build() — before or after
     * InstallTraffic()/InstallOranFlow(). Every NtnOranApplication/NtnOranSink
     * the helper has already installed is attached immediately, and any flow
     * installed later is attached automatically. The monitor reads this
     * helper's PHY trace for L1M.RS-SINR, and at Simulator::Destroy() writes
     * `<outputPrefix>_kpm_series.csv` and `<outputPrefix>_kpm_series.lp`
     * (\p outputPrefix is used verbatim as a path prefix; parent directories
     * are created if needed).
     */
    void EnableAiFlowMonitor(const std::string& outputPrefix);
    /// The monitor created by EnableAiFlowMonitor()/EnableOranFlowMonitor(),
    /// or nullptr if neither has been called yet. (Defined out-of-line so
    /// callers need not pull in the monitor header.)
    Ptr<NtnOranAiFlowMonitor> GetAiFlowMonitor() const;

    // ---- Post-run measurement (call after Simulator::Run) ----------------
    /// Aggregate FlowMonitor + PHY-sink samples into the measured KPI set.
    void Collect();

    /// Write sim_health.csv and, beside it, the run's reproducibility manifest.
    ///
    /// OBS-07: the manifest lives here because 65 of the 67 real-stack examples
    /// already call this, so attaching it takes provenance coverage from a
    /// single example to essentially all of them without any of them opting in.
    void WriteHealthReport();

    // ---- Measured KPI accessors (for module logic + reporting) -----------
    double GetMeanDlSinrDb() const { return m_dlSinrDbMean; }
    double GetMeanDlTbler() const { return m_dlTblerMean; }
    double GetDlCorruptFraction() const;
    uint64_t GetPhyRxTb() const { return m_phyRxTb; }
    /// LIVE count of decoded DL transport blocks, updated by the PHY trace on
    /// every TB. GetPhyRxTb() above is only populated by Collect() at
    /// end-of-run, so it reads 0 for the whole simulation — use THIS one for
    /// freshness gating inside a RegisterPeriodicCallback during a run (e.g.
    /// "did the PHY decode anything since the previous tick, or am I about to
    /// record a stale latched SINR?").
    uint64_t GetPhyRxTbLive() const { return m_dlGlobal.n; }
    double GetRxThroughputMbps() const { return m_rxThroughputMbps; }
    /// Measured mean one-way delay (ms) from in-band NtnOranPayloadHeader
    /// timestamps across all DL sinks (radio + GTP + backhaul, real path).
    double GetMeanDelayMs() const { return m_meanDelayMs; }
    /// Measured RFC 3550 jitter (ms) across all DL flows.
    double GetMeanJitterMs() const { return m_meanJitterMs; }
    /// Measured app-layer one-way packet loss ratio across all DL flows, in
    /// the sense of RFC 7680 (Type-P-One-way-Packet-Loss): a packet the
    /// application sent is lost when it has not arrived within the waiting
    /// time Tmax (SetAppLossWaitTime, default 1 s).
    ///
    /// The population is every packet sent up to the cutoff Tend - Tmax, where
    /// Tend is the end of the measurement (the instant Collect() runs, capped
    /// at the simulation time). Each of those packets had a full flush window
    /// of Tmax to arrive, so a backlog still queued in RLC or the scheduler
    /// when the run stops is counted as lost, and nothing sent in the last
    /// Tmax (whose fate is not yet decided) is in either term:
    ///
    ///   loss = (sent by cutoff - received within Tmax) / sent by cutoff.
    ///
    /// The ratio used to count sequence gaps among RECEIVED packets only, so
    /// an overloaded run whose excess sat in a queue at the end reported 0 %
    /// while less than half of the offered load arrived. That figure is kept
    /// as GetAppSeqGapLossRatio(). When the run is shorter than Tmax after the
    /// first packet (no packet had a full window), the population falls back to
    /// every packet sent and the deadline to Tend; GetAppLossCensored() says so.
    double GetAppLossRatio() const { return m_appLossRatio; }
    /// RFC 7680 waiting time Tmax for GetAppLossRatio(). It is the largest
    /// delay at which a packet still counts as delivered (1 s by default: above
    /// every TS 23.501 Table 5.7.4-1 PDB but 5QI 10's, plus a GEO one-way path).
    /// Each arrival is judged against Tmax when it happens, so set it before
    /// the first packet arrives; a later change aborts.
    void SetAppLossWaitTime(Time tmax);
    Time GetAppLossWaitTime() const { return m_lossTmax; }
    /// Packets in the loss population (sent by Tend - Tmax), and of those the
    /// ones received within Tmax.
    uint64_t GetAppLossSentPackets() const { return m_lossSent; }
    uint64_t GetAppLossDeliveredPackets() const { return m_lossDelivered; }
    /// Packets sent after the cutoff, excluded from the loss ratio because
    /// their waiting time had not elapsed at Tend.
    uint64_t GetAppLossPendingPackets() const { return m_lossPending; }
    /// True when the run was too short for a full Tmax window and the fallback
    /// population (everything sent, deadline Tend) was used.
    bool GetAppLossCensored() const { return m_lossCensored; }
    /// Application packets sent by the DL clients and received by the DL sinks
    /// over the whole run (the app_tx_pkts / app_rx_pkts health rows).
    uint64_t GetAppTxPackets() const { return m_appTxPackets; }
    uint64_t GetAppRxPackets() const { return m_appRxPackets; }
    /// The former sequence-gap loss: gaps / (highest seq + 1) among received
    /// packets. Blind to a tail that never arrives.
    double GetAppSeqGapLossRatio() const { return m_appSeqGapLossRatio; }
    /// Measured mean DL SINR (dB) for a given cellId, or NaN if no samples.
    double GetCellMeanSinrDb(uint16_t cellId) const;

    /// CHO-6: the most recent NEIGHBOUR RSRP the UE reported for \p cellId, in
    /// dBm, or NaN if that cell has not been reported.
    ///
    /// A UE only produces data-plane trace samples for its SERVING cell, so
    /// GetCellMeanSinrDb() has nothing for a candidate the UE has not attached
    /// to. Scenarios worked around that by extrapolating candidate quality from
    /// the serving cell's own SINR by a Friis range ratio, which carries the
    /// serving cell's fortunes into every candidate: when the serving link
    /// degrades, every candidate degrades with it and none can ever look
    /// better, so the handover the scenario exists to study cannot trigger.
    ///
    /// This exposes what the standard actually provides for neighbour
    /// evaluation: the RSRP the UE measured and reported in its RRC measurement
    /// report (TS 38.331 measResults), converted from the reported index to dBm
    /// by the TS 38.133 mapping.
    double GetNeighbourRsrpDbm(uint16_t cellId) const;

    /// Number of measurement reports received across all cells. Zero means the
    /// UE has not reported any neighbour yet.
    uint32_t GetMeasurementReportCount() const { return m_measReportCount; }

    /// OBS-09: the SERVING-cell RSRP the UE reported, in dBm, or NaN if no
    /// measurement report has arrived yet.
    ///
    /// This is the only genuinely measured RSRP the stack can produce. It is
    /// the TS 38.331 measResultPCell value, converted from the reported index
    /// by the TS 38.133 mapping (RSRP_dBm = index - 156), so it is quantized to
    /// 1 dB exactly as a real UE would report it. Exporters should prefer this
    /// over any closed-form reconstruction and label it provenance=measured.
    ///
    /// Available on the nr backend only: the mmwave backend runs ideal RRC and
    /// never emits a measurement report.
    double GetServingRsrpDbm() const;

    // ---- C6 (Wave 1): gNB-side counters for TS 28.552 KPM ----------------
    /// Cumulative per-UE counters measured inside the RAN, read by
    /// NtnOranAiFlowMonitor when SetKpmFromRanCounters(true):
    ///  - dlTb / dlTbErr: DL transport blocks decoded / failed at the UE PHY
    ///    (TS 28.552 5.1.1.8 TB.TotNbrDl, TB.ErrTotNbrDl are COUNTS);
    ///  - rlcSduDelaySumMs / rlcSdus: per DRB, the time from the RLC SDU (PDCP
    ///    PDU) entering the gNB to its delivery at the UE PDCP, i.e. queueing,
    ///    scheduling, HARQ and (when SetAirInterfaceDelay) propagation:
    ///    TS 28.552 5.1.3.3.1 DRB.RlcSduDelayDl, TS 38.314 D1 definition;
    ///  - prbSymSum: sum over this UE's DL TBs of assigned PRBs x symbols / 14,
    ///    i.e. PRB-slots used (TS 28.552 5.1.1.2 RRU.PrbUsedDl numerator).
    struct UeRanCounters
    {
        uint64_t dlTb{0};
        uint64_t dlTbErr{0};
        double rlcSduDelaySumMs{0.0};
        uint64_t rlcSdus{0};
        double prbSymSum{0.0};
        // Wave 5 (per-UE KPI dataset): interval-differenced by EnableUeKpiDataset.
        double sumMcs{0.0};      //!< sum of the MCS index of every received DL TB
        double sumRank{0.0};     //!< sum of the MIMO rank of every received DL TB
        uint64_t harqRetx{0};    //!< DL TBs received with redundancy version > 0 (HARQ retransmissions)
        double okBits{0.0};      //!< bits of DL TBs decoded without error (MAC throughput)
        double sinrLinSum{0.0};  //!< sum of the linear TB SINR (L1M.RS-SINR averaging, TS 38.215)
    };
    UeRanCounters GetUeRanCounters(uint32_t ueIndex) const;
    /// Cumulative PRB-slots used on DL in \p cellId (sum of PRB x symbols/14).
    double GetCellDlPrbSlotsUsed(uint16_t cellId) const;
    /// Slot duration of the configured numerology (for PRB-usage averaging).
    Time GetSlotDuration() const { return MilliSeconds(1) / (1 << m_numerology); }
    /// Number of PRBs of one BWP (the PRB-usage denominator).
    uint32_t GetBwpPrbs() const { return m_nrBandRb; }
    /// Make the AI flow monitor (when enabled) emit DRB.RlcSduDelayDl,
    /// TB.ErrTotNbrDl, TB.TotNbrDl and RRU.PrbUsedDl from these counters, and
    /// keep the application probes under app.OwdDl / app.TbBlerDl. Default
    /// off so published KPM series reproduce. Call before EnableAiFlowMonitor.
    void SetKpmFromRanCounters(bool e) { m_kpmFromRan = e; }
    bool GetKpmFromRanCounters() const { return m_kpmFromRan; }
    /// RFC 3393 IPDV over consecutive-sequence pairs, all DL flows (ms).
    double GetIpdvMeanAbsMs() const { return m_ipdvMeanAbsMs; }
    double GetIpdvP95AbsMs() const { return m_ipdvP95AbsMs; }
    /// One-way-delay percentiles (0.1 ms bins) and maximum over all DL flows, NaN when none was received.
    double GetOwdP95Ms() const { return m_owdP95Ms; }
    double GetOwdMaxMs() const { return m_owdMaxMs; }

    /// NT-04: how often the folded service-link delay is re-evaluated.
    ///
    /// The fold compensates for the air interface carrying no propagation delay
    /// on the vendored stack. It was computed once at Build() and never again,
    /// so it described the geometry at t=0 for the whole run. Default 1 s;
    /// set larger to trade fidelity for speed, or Seconds(0) to freeze it.
    void SetBackhaulRefresh(Time period) { m_backhaulRefresh = period; }
    Time GetBackhaulRefresh() const { return m_backhaulRefresh; }

    /// NT-04: the P2P channel the service-link delay is folded into, so a test
    /// or a scenario can read back what the fold actually applied.
    Ptr<Object> GetBackhaulChannel() const { return m_backhaulCh; }

    /// OBS-07: declare which orbital elements this run was built from.
    ///
    /// The helper writes a reproducibility manifest beside sim_health.csv for
    /// every run, but it cannot read the TLE provenance itself: doing so would
    /// make ntn-traffic depend on ntn-constellation and close a build cycle. A
    /// scenario that propagates real satellites should call this so the
    /// manifest records the epoch and catalogue numbers the run actually used.
    ///
    /// \param epochUtc ISO-8601 UTC epoch of the element set, e.g.
    ///                 "2026-01-01T00:00:00Z"
    /// \param noradIds catalogue numbers of the satellites propagated
    void SetTleProvenance(const std::string& epochUtc, const std::vector<uint32_t>& noradIds)
    {
        m_tleEpochUtc = epochUtc;
        m_noradIds = noradIds;
    }

    /// OBS-09: the UE PHY's configured noise figure in dB, read from the live
    /// PHY object rather than assumed.
    ///
    /// Returns NaN before Build(). Exporters that reconstruct a power from a
    /// measured SINR need this; hardcoding a nominal value silently biases the
    /// result whenever a scenario changes the attribute.
    double GetUeNoiseFigureDb() const;

    /// OBS-09: number of resource elements the measured SINR is averaged over,
    /// i.e. 12 subcarriers times the transmission bandwidth in resource blocks.
    ///
    /// Returns 0 before Build(). The conversion that matters is
    ///   RSRP [dBm] = RSSI_total [dBm] - 10 log10 (GetSignalResourceElements())
    /// because TS 38.215 Sec. 5.1.1 defines SS-RSRP as a PER-RESOURCE-ELEMENT
    /// power while a SINR-plus-noise-floor reconstruction recovers the TOTAL
    /// in-band power. Omitting the term overstates RSRP by ~28 dB on a 20 MHz
    /// FR1 carrier, which is the defect this accessor exists to prevent.
    ///
    /// The RB count is floor(bandwidth / (12 x SCS)); it ignores the guard
    /// bands of the TS 38.101 transmission-bandwidth-configuration table, so it
    /// is an upper bound on N_RB and the derived RSRP is correspondingly a
    /// slight lower bound. Prefer GetServingRsrpDbm() where it is available.
    uint32_t GetSignalResourceElements() const;

    // ---- Per-UE measured state (for CHO / RIC / slice logic) --------------
    /// Current RNTI assigned to the UE at index \p ueIndex (0 if not attached).
    /// NOTE: an RNTI is only unique WITHIN a cell — pair it with
    /// GetUeServingCellId() before using it as a per-UE key.
    uint16_t GetUeRnti(uint32_t ueIndex) const;
    /// Cell id currently serving the UE at \p ueIndex (0 if not attached). This
    /// tracks handovers, unlike GetServingCellId() which reports gNB[0].
    uint16_t GetUeServingCellId(uint32_t ueIndex) const;
    /// Most recent measured DL SINR (dB) for the UE, or NaN if no samples yet.
    double GetUeRecentSinrDb(uint32_t ueIndex) const;
    ///
    /// GetUeRecentSinrDb(), GetUeMeanSinrDb() and GetUeRecentTbler() are keyed
    /// by (GetUeServingCellId(), GetUeRnti()) and therefore follow the serving
    /// cell: after a handover they report the TBs received from the NEW cell
    /// (nr patch 10 labels the UE DL RX trace with the serving cell; before it,
    /// every TB after the first handover carried the attach cell and these
    /// getters went NaN). GetUeMeanSinrDb() is the mean since the UE joined its
    /// current cell. GetUeRanCounters() is keyed by the UE index and is
    /// cumulative over the run, handovers included.
    /// Run-mean measured DL SINR (dB) for the UE in its current serving cell,
    /// or NaN if no samples.
    double GetUeMeanSinrDb(uint32_t ueIndex) const;
    /// Linear mean (TS 38.215 5.1.6) of the UE's DL TB SINRs since the previous
    /// call, in dB, for a periodic decision loop (CHO, xApp). Keyed by the UE
    /// index, so it is continuous across handovers. When no TB arrived in the
    /// window it returns the last TB's SINR (older, still measured); NaN when
    /// the UE never decoded a TB. Nr backend. Resets the window.
    double TakeUeSinrWindowMeanDb(uint32_t ueIndex);
    /// Most recent measured DL TBLER for the UE (from the real error model),
    /// or NaN if no samples yet. Used by FAPI to drive a measured CRC outcome.
    double GetUeRecentTbler(uint32_t ueIndex) const;
    /// Total measured DL bytes delivered to the UE app (PacketSink).
    uint64_t GetUeRxBytes(uint32_t ueIndex) const;
    /// P3: measured delivered-packet COUNT for the UE (summed over its flows).
    /// Correct for any packet size, unlike GetUeRxBytes()/1400.
    uint64_t GetUeRxPackets(uint32_t ueIndex) const;
    /// P3: measured sequence-gap LOST packets for the UE (summed over flows).
    uint64_t GetUeLostPackets(uint32_t ueIndex) const;
    /// Number of UEs.
    uint32_t GetNumUes() const { return m_ue.GetN(); }

    /// Radio-agnostic serving cell id of the first gNB device: casts to
    /// mmwave::MmWaveEnbNetDevice (Mmwave backend) or ns3::NrGnbNetDevice (Nr
    /// backend) and returns GetCellId() (1 if unavailable). Defined out-of-line.
    uint16_t GetServingCellId() const;

    /// S3 (gate 2): the per-UE statistics key = (cellId<<16)|rnti. Two UEs on
    /// different cells that happen to share an RNTI must map to DISTINCT keys, or
    /// their measured SINR/TBLER blend (the multi-gNB corruption S3 fixes).
    /// Exposed so a unit test can pin that collision-freedom directly.
    static uint32_t UeStatsKey(uint16_t cellId, uint16_t rnti)
    {
        return (static_cast<uint32_t>(cellId) << 16) | static_cast<uint32_t>(rnti);
    }

    // ---- Handles for module-specific wiring ------------------------------
    // (defined out-of-line so callers need not pull in the mmwave headers)
    Ptr<mmwave::MmWaveHelper> GetMmWaveHelper() const;
    Ptr<mmwave::MmWavePointToPointEpcHelper> GetEpcHelper() const;
    NetDeviceContainer GetUeDevices() const { return m_ueDevs; }
    /// gNB device container for the active backend (mmwave or nr gNB devices).
    NetDeviceContainer GetEnbDevices() const { return m_enbDevs; }
    Ptr<Node> GetRemoteHost() const { return m_remoteHost; }
    /// The EPC-assigned IPv4 address of UE \p ueIndex (valid after Build()).
    Ipv4Address GetUeIpv4Address(uint32_t ueIndex) const;
    /// The remote host's address on the SGi link toward the PGW (after Build()).
    Ipv4Address GetRemoteHostIpv4Address() const { return m_remoteHostAddr; }

    /**
     * \brief Wave 7A: account for a downlink flow the caller installed itself
     *        (e.g. a CbrApplication or an NRTV server on GetRemoteHost() and a
     *        PacketSink on UE \p ueIdx), so the helper's measured KPIs cover
     *        it: per-UE received bytes and packets in ue_kpi.csv, application
     *        throughput over [\p start, \p stop], the app delivery ratio in
     *        sim_health.csv (when the client exposes a "Tx" trace and the sink
     *        an "Rx" trace), and the PDCP traces from \p start on. The flow is
     *        not modified. Call after Build().
     * \return true when both the client "Tx" and the sink "Rx" traces were
     *         connected (the delivery ratio is then measured).
     */
    bool AttachExternalDlFlow(uint32_t ueIdx,
                              Ptr<Application> client,
                              Ptr<Application> sink,
                              Time start,
                              Time stop);

  private:
    void RecordHandoverRefusal(const char* reason);
    // Create the ORAN AI flow monitor (idempotent) and wire the PHY source.
    void EnsureOranMonitor();
    // Attach every helper-installed source/sink not yet attached to the monitor.
    void AttachInstalledFlowsToMonitor();
    // End-of-sim KPM export registered by EnableAiFlowMonitor().
    void ExportAiFlowMonitor();
    // Stretch mmwave HARQ knobs to the slant geometry (NTN HARQ profile).
    void ConfigureNtnHarqProfile();
    // Relax RLC-AM / RRC timers to the slant RTT so terrestrial defaults do not
    // fire spuriously over the NTN propagation delay (gap G4). Self-gating:
    // only ever extends a timer upward, so it is a no-op at terrestrial range.
    void ConfigureNtnRlcRrcTimers();
    // Worst-case (max) gNB<->UE slant range over the built geometry, in metres;
    // returns 600 km if no usable geometry is present.
    double WorstCaseSlantM() const;
    // Backend-specific radio install (helper + EPC + remote host + devices +
    // attach + RxPacketTraceUe wiring). Build() dispatches to one of these.
    void BuildMmwaveRadio();
    void BuildNrRadio();
    // Shared post-radio NTN channel extras (TR 38.811 excess loss + sat beam),
    // chained onto whichever backend's base loss model.
    void ApplyNtnChannelExtras();
    // PHY measured-KPI sink (connected to RxPacketTraceUe). One per backend
    // because the trace struct type differs; both feed AccumulateDl().
    void DlRxTrace(mmwave::RxPacketTraceParams params);   // mmwave backend
    void DlRxTraceNr(RxPacketTraceParams params);          // nr backend (ns3::RxPacketTraceParams)
    // Single accumulation path shared by both backends, so per-UE/cell SINR,
    // TBLER, corrupt-fraction, health gates and the AI flow monitor are
    // identical regardless of which radio produced the sample.
    void AccumulateDl(double sinrLinear,
                      double tbler,
                      bool corrupt,
                      uint16_t cellId,
                      uint16_t rnti,
                      uint32_t tbSize,
                      double mcs = -1.0,     // nr: measured MCS index (<0 = n/a)
                      double rank = -1.0,    // nr: measured MIMO rank (<0 = n/a)
                      double rbFrac = -1.0,  // nr: assigned RBs / band RBs (<0 = n/a)
                      uint8_t bwpId = 0);    // nr: BWP id (slice)
    // App-layer measured counters (connected to OnOff "Tx" / PacketSink "Rx").
    void DlClientTx(Ptr<const Packet> p);
    void DlSinkRx(Ptr<const Packet> p, const Address& from);
    /// RFC 7680 loss bookkeeping for helper-installed NtnOranApplication flows:
    /// the send instant and, at the sink, the in-band TX timestamp and delay.
    void DlOranClientTx(Ptr<const Packet> p);
    void DlOranSinkRx(Ptr<const Packet> p, const Address& from);
    /// Same for an attached external flow (sender side).
    void ExtClientTx(uint32_t flow, Ptr<const Packet> p);
    /// Add one packet sent at \p tx to \p sent, or, when \p delay is within
    /// Tmax, one on-time arrival to \p rx. Bins are kLossBinS wide.
    static void LossBinAdd(std::vector<uint32_t>& bins, Time tx);
    void LossRecordRx(std::vector<uint32_t>& rx, Time tx, Time delay);
    void RunPeriodic(uint32_t idx);
    // Enabler A: NrGnbRrc "HandoverEndOk" trace sink (counts completed HOs).
    void NrHandoverEndOk(std::string ctx, uint64_t imsi, uint16_t cellId, uint16_t rnti);
    /// Point each UE's active receive beam at its CURRENT serving cell. The
    /// ideal beamforming helper replays every registered (gNB, UE) task in
    /// insertion order and leaves the UE beam on the LAST registered gNB, so
    /// after a handover back to an earlier cell the UE would listen to the
    /// wrong satellite. Rescheduled just after each beamforming pass.
    void NrReassertUeBeams();
    /**
     * Query every BWP channel's matrix-based (3GPP-style) channel once per gNB/UE pair with the
     * gNB as the first end, so each matrix carries the gNB on its s side. ns-3.48 conjugates the
     * u-side beamforming vector (#1314) and orients a matrix by its first caller; with DirectPath
     * beamforming nothing queries the channel before a UE transmits on a paired FDD uplink carrier.
     */
    void PrimeNrChannelOrientation();
    /// (cellId, IMSI) pairs that have an ideal-beamforming task registered.
    std::set<std::pair<uint16_t, uint64_t>> m_nrBfPairs;
    // Enabler D: stretch the NR HARQ process pool to the slant RTT so a
    // process is not recycled before its ACK returns (NR analogue of the
    // mmwave ConfigureNtnHarqProfile). No-op unless SetNtnHarqProfile(true).
    void ConfigureNtnHarqProfileNr();

    struct SinrAccum
    {
        double sumSinrDb = 0.0;
        // Linear-domain SINR sum. Averaging in dB is the geometric mean of the
        // linear values, which collapses toward the noise floor whenever the
        // sample set is bimodal, and then no longer describes the link the
        // decoder actually saw. Keep both so the two can be compared.
        double sumSinrLin = 0.0;
        double sumTbler = 0.0;
        uint64_t n = 0;
        uint64_t corrupt = 0;
        double sumMcs = 0.0;    // measured MCS index (nr RxPacketTrace m_mcs)
        double sumRank = 0.0;   // measured MIMO rank (nr m_rank)
        double sumRbFrac = 0.0; // measured PRB fraction (m_rbAssignedNum / bandRb)
    };

    // Config
    Time m_simTime{Seconds(30.0)};
    std::string m_outputDir{"."};
    std::string m_runTag{"run"};
    /// S-band NTN downlink carrier, TS 38.101-5 Table 5.2-1 band n256.
    ///
    /// This was 2.0e9, which sits in n256's UPLINK block (1980-2010 MHz) and was
    /// being used as the DOWNLINK carrier, so no run could be band-conformant
    /// however the channel was sized. n256's downlink block is 2170-2200 MHz and
    /// 2185 MHz is its centre. Measured cost of the move on ntn-real-stack-smoke
    /// at 60 s with 4 UEs: DL SINR 30.39 -> 29.11 dB at the same 30 MHz, which is
    /// the extra free-space loss at the higher carrier and nothing else.
    double m_freqHz{2.185e9};
    // NT-09. The comment that stood here said "30 MHz is the TS 38.101-5
    // NTN-FR1 maximum channel bandwidth (n255/n256)". That is wrong, and the
    // error is worth stating precisely because it also appears in the
    // manuscript's simulation-parameter table. 30 MHz is the total WIDTH of the
    // n255 downlink block (2170-2200 MHz); it is not a channel bandwidth that
    // can sit inside that block, since a channel needs guard bands on both
    // sides of it.
    //
    // The default is left at 30 MHz rather than changed, because changing it
    // moves every measured number the toolkit has published. What changed is
    // that the run no longer CLAIMS NTN band conformance it does not have:
    // WriteHealthReport tags a nonconformant channel as such and fails that
    // row. A scenario that needs a conformant channel should set a carrier in
    // 2170-2200 MHz (n255 DL) or 1525-1559 MHz (n256 DL) and a bandwidth that
    // fits inside it.
    //
    // The tiling constraint the old comment records is still real: at
    // numerology 1 the Cc/BWP band math asserts unless the channel divides into
    // the configured slice BWPs, and 30 MHz gives 3 x 10 MHz.
    /// SLICE-4, and the reason this is still 30 MHz.
    ///
    /// 30 MHz is NOT a TS 38.101-5 channel bandwidth for any NTN FR1 band. It
    /// is the WIDTH of the n256 downlink block (2170-2200 MHz), and the two
    /// were confused. The conformant value is 20 MHz, the widest n256 defines.
    ///
    /// Changing it was tried and reverted. At 20 MHz, ntn-cho-full-constellation
    /// aborts at t=36.2 s with nr's half-duplex assertion "Cannot TX while RX"
    /// (nr-spectrum-phy.cc:711); at 30 MHz the same run completes. It is not the
    /// carrier: 20 MHz at 2185 MHz, which is fully conformant, aborts the same
    /// way. K_offset consumption, the documented unlock for that assertion, is
    /// already enabled in that example. The narrower channel carries the same
    /// saturating eMBB load in fewer resource blocks, so more slots are
    /// occupied and a UL grant is likelier to collide with a DL transmission -
    /// the same TDD-pattern fragility SetAirInterfaceDelay's comment describes
    /// as "not a threshold" and not predictable from the geometry.
    ///
    /// Shipping a crash in a flagship example to fix a label is a bad trade, so
    /// the default stays and the non-conformance is REPORTED instead: the
    /// sim_health air_interface tag reads n256-uplinkcarrier, channel_bw_hz
    /// carries pass=0, and GetNtnFr1Band() says so programmatically. Closing
    /// this properly means fixing the half-duplex fragility, not renumbering
    /// the default.
    /// Channel bandwidth. TS 38.101-5 Table 5.3.5-1 allows 5, 10, 15 and 20 MHz
    /// on n256; 30 MHz is the WIDTH of the n256 block, not a permitted channel,
    /// and using it made every run non-conformant. 20 MHz is the widest legal
    /// choice. Measured at 2185 MHz: DL SINR 29.11 dB at 30 MHz against 31.21 dB
    /// at 20 MHz, the narrower channel winning on noise floor, with application
    /// throughput unchanged because it is offered-load limited.
    double m_bwHz{20.0e6};
    bool m_calibrationCarrier{false};
    double m_satEirpDbm{55.0};    // gNB conducted Tx power (UPA array gain added separately), Friis budget -> ~15-20 dB SINR
    double m_eirpTotalDbm{std::numeric_limits<double>::quiet_NaN()}; // S7: intended total EIRP if set via SetSatEirpTotalDbm/Density
    double m_eirpDensityDbwMhz{std::numeric_limits<double>::quiet_NaN()}; // NT-02: deferred density
    double m_eirpBudgetDbm{std::numeric_limits<double>::quiet_NaN()}; // NT-02: declared gate budget
    double m_eirpToleranceDb{3.0};
    double m_eirpPlausibilityTolDb{6.0};                                    // NT-02: gate tolerance
    bool m_eirpDeclaredConducted{false}; // NT-02: caller explicitly meant conducted power
    double m_ueTxDbm{33.0};
    bool m_tr38811{true};         // chain TR 38.811 excess loss on the measured plane (G1)
    uint8_t m_ntnScenario{2};     // 0 DenseUrban,1 Urban,2 Suburban,3 Rural
    bool m_satBeam{false};        // chain the TR 38.811 §6.4.1 beam pattern (A5(ii))
    double m_beamwidthDeg{4.4127};
    Ptr<MobilityModel> m_beamCenter;
    Time m_backhaulDelay{MilliSeconds(5)};
    bool m_backhaulExplicit{false};
    bool m_feederGwAuto{false};
    void AutoFeederGateway();
    PayloadOption m_payload{PayloadOption::FullGnb};
    Ptr<MobilityModel> m_feederSat;
    Ptr<MobilityModel> m_feederGw;
    bool m_harq{false};
    bool m_ntnHarqProfile{false};
    bool m_rlcAm{false};
    bool m_uplink{false};
    HealthGates m_gates{};
    bool m_strictGates{false};
    std::vector<std::tuple<std::string, std::string, std::string>> m_extraHealthRows;
    RadioBackend m_backend{RadioBackend::Mmwave}; // default: zero-regression mmwave
    uint16_t m_numerology{1};                     // nr backend FR1 numerology (30 kHz)
    bool m_numerologyExplicit{false};             // SetNumerology() called by the scenario
    bool m_numerologyAuto{false};                 // Build() chose it from the carrier

    // NR deep-integration config (all default-off / historical)
    bool m_nrNativeTraces{false};                 // D: EnableTraces() native stat files
    Scheduler m_scheduler{Scheduler::TdmaRR};     // C: NR MAC scheduler
    std::vector<SliceSpec> m_slices;              // C: per-slice BWPs (empty = 1 BWP)
    std::string m_schedulerTypeName;              // C: custom scheduler TypeId (empty = enum choice)
    bool m_handover{false};
    uint64_t m_handoverRefusals{0};
    std::string m_lastHandoverRefusal;                       // A: NR inter-cell handover
    double m_hoHystDb{3.0};
    Time m_hoTtt{MilliSeconds(256)};
    bool m_mimo{false};                           // B: real NR MIMO
    uint8_t m_gnbRows{8}, m_gnbCols{8}, m_ueRows{1}, m_ueCols{2}, m_mimoRank{1};
    std::vector<Ptr<SpectrumChannel>> m_nrBwpChannels; // B: BWP spectrum channels (seam)
    uint32_t m_nrBandRb{1};                       // total RBs (for PRB-util fraction)

    // ns-3 objects (mmwave backend)
    Ptr<mmwave::MmWaveHelper> m_mmwave;
    Ptr<mmwave::MmWavePointToPointEpcHelper> m_epc;
    // ns-3 objects (nr backend)
    Ptr<NrHelper> m_nr;
    Ptr<NrPointToPointEpcHelper> m_nrEpc;
    Ptr<IdealBeamformingHelper> m_nrBeamforming;
    Ptr<PropagationLossModel> m_nrBaseLoss; // Friis head for AddExtraPropagationLoss chaining
    /// S5: per-BWP Friis heads. Extra-loss chains MUST attach to every BWP —
    /// chaining only head[0] left sliced runs (N BWPs) with no NTN physics on
    /// slices 1..N-1, biasing the per-slice SINR comparison.
    std::vector<Ptr<PropagationLossModel>> m_nrBaseLossPerBwp;
    NodeContainer m_gnb;
    NodeContainer m_ue;
    NetDeviceContainer m_enbDevs;
    NetDeviceContainer m_ueDevs;
    Ptr<Node> m_remoteHost;
    Ptr<Object> m_backhaulCh; // PointToPointChannel of the PGW<->remote link
    Ipv4Address m_remoteHostAddr;
    std::vector<Ipv4Address> m_ueAddrs; // assigned UE IP per UE device
    ApplicationContainer m_clientApps;
    ApplicationContainer m_serverApps;
    ApplicationContainer m_dlSinks; // DL sinks on the UEs (authoritative rx)
    std::vector<uint32_t> m_dlSinkUe; // UE index of each DL sink, in order

    // Measured-KPI sink state
    SinrAccum m_dlGlobal;
    std::map<uint16_t, SinrAccum> m_dlPerCell;
    /// CHO-6: latest reported neighbour RSRP in dBm, keyed by physical cell id.
    std::map<uint16_t, double> m_neighbourRsrpDbm;
    // ---- Wave 1 state -----------------------------------------------------
    bool m_earthBlockage{true};
    double m_minElevationDeg{0.0};
    Ptr<NtnEarthBlockageLossModel> m_blockageModel;
    ChannelModel m_channelModel{ChannelModel::Legacy};
    bool m_smallScaleFading{true};
    double m_ueAntennaGainDbi{0.0};
    double m_ueNoiseFigureDb{std::numeric_limits<double>::quiet_NaN()};
    bool m_set1Applied{false};
    // ---- Wave 6A -------------------------------------------------------------
    bool m_satPowerExplicit{false};
    bool m_ueTxExplicit{false};
    bool m_ueGainExplicit{false};
    LinkBudgetProfile m_linkBudgetProfile{LinkBudgetProfile::Tr38821Set1};
    bool m_linkBudgetProfileExplicit{false};
    bool m_defaultSet1Payload{false};
    /// Density ApplyTr38821Set1Defaults() stored before the orbit was known (NaN: not called).
    double m_set1DefaultDensityDbwMhz{std::numeric_limits<double>::quiet_NaN()};
    /// gNB PowerAllocationType set to the bandwidth-uniform mode (constant EIRP density).
    bool m_constEirpDensityApplied{false};
    void ApplyDefaultLinkBudget();
    bool m_ntnRaWindowOffset{true};
    uint32_t m_rarOutsideWindow{0};
    uint32_t m_raResponseTimeouts{0};
    void RefreshRaWindowOffsets();
    void ApplyRaWindowOffsets();
    uint32_t m_dlHarqFbDisabled{0};
    std::vector<double> m_bwpPowerExplicit;  //!< SetPerBwpConductedPowerDbm
    std::vector<double> m_bwpPowerApplied;   //!< per-BWP conducted dBm at Build()
    Time m_retxBsrTimer{0};
    bool m_retxBsrTimerSet{false};
    Time m_retxBsrTimerApplied{0};
    // Wave 8 (nr patch 16): UL power control + PHR-aware PUSCH PRB limit.
    bool m_ulPhrLimit{true};
    bool m_ulPhrLimitSet{false};
    bool m_ulPhrLimitApplied{false};
    double m_ulTargetSnrDb{3.0};
    double m_ulP0Applied{std::numeric_limits<double>::quiet_NaN()};
    // Wave 9: paired FDD and BSR triggering (nr patch 17).
    DuplexMode m_duplexMode{DuplexMode::Auto};
    bool m_duplexModeSet{false};
    double m_ulFreqHzExplicit{0.0};
    bool m_fddApplied{false};
    bool m_nrLinkFilterApplied{false};
    ApplicationContainer m_flentApps; ///< ns-3.49 Flent benchmark (NtnRealStackFlentTest)
    /// Install the Flent benchmark when NtnRealStackFlentTest names a test.
    void InstallFlentFromGlobals(); ///< v5.2 NrSidelinkFilter installed (exact for the duplexing)
    double m_ulFreqHzApplied{0.0};
    uint8_t m_nrBwpTotal{0};
    uint8_t m_nrDlBwpCount{1};
    bool m_bsrTriggering{true};
    bool m_bsrTriggeringSet{false};
    Time m_periodicBsrTimer{MilliSeconds(20)};
    bool m_bsrTriggeringApplied{false};
    // Wave 11: frequency reuse and the SSB beam grid.
    uint8_t m_frf{0};
    bool m_frfSet{false};
    uint8_t m_frfApplied{1};
    std::map<uint32_t, uint8_t> m_cellColorExplicit;
    std::vector<uint8_t> m_cellColor;
    std::vector<std::vector<std::pair<uint32_t, uint32_t>>> m_cellRbRange; // [gnb][dl bwp]
    bool m_ssbGrid{true};
    bool m_ssbGridSet{false};
    bool m_ssbGridApplied{false};
    uint32_t m_ssbGridSize{0};
    std::vector<std::pair<double, double>> m_ssbGridUv;      // (u, v) per SSB beam
    std::vector<std::vector<Ptr<MobilityModel>>> m_ssbGridTargets; // [gnb][beam]
    void ApplyFrequencyReuse();
    void BuildSsbBeamGrid();
    bool m_hoRobustMcs{true};
    bool m_hoRobustMcsSet{false};
    bool m_hoRobustMcsApplied{false};
    uint32_t m_hoRobustMcsCount{0};
    std::vector<uint8_t> m_hoRobustMcsList;
    void NrNewUeContext(std::string ctx, uint16_t cellId, uint16_t rnti);
    void ApplyHoRobustMcs(uint16_t cellId, uint16_t rnti);
    bool m_hoTargetBeam{true};
    bool m_hoTargetBeamSet{false};
    bool m_hoTargetBeamApplied{false};
    uint32_t m_hoTargetBeamRegistrations{0};
    bool m_fddUlOfdmaApplied{false};
    std::string m_prevElevationModel;
    int m_prevRsrpLinear{-1};
    bool m_ssbCellBeam{false};
    bool m_ssbCellBeamSet{false}; ///< SetSsbCellBeam was called (else GlobalValue NtnRealStackSsbCellBeam)
    Ptr<MobilityModel> m_cellBeamCenter;
    Time m_cellBeamRefresh{MilliSeconds(100)};
    std::vector<Ptr<MobilityModel>> m_nadirCenters;
    void RefreshCellBeams();
    double SlantKmToCell(uint32_t ueIndex, uint16_t cellId) const;
    int m_prevRsrqFromRssi{-1};
    bool m_periodicMeas{false};
    bool m_periodicMeasExplicit{false};
    Time m_periodicMeasInterval{MilliSeconds(480)};
    std::map<uint32_t, std::map<uint16_t, UeCellMeasurement>> m_ueMeas;
    std::map<uint32_t, uint32_t> m_ueMeasReports;
    std::string m_measTracePath;
    std::shared_ptr<std::ofstream> m_measTrace;
    /// Latest L1 serving-cell SS-RSRP/RSRQ of each UE (NrUePhy ReportUeMeasurements, every
    /// L1 measurement period), with its time; the ue_kpi dataset's RSRP source.
    struct L1Meas
    {
        Time at;
        uint16_t cell{0};
        double rsrpDbm{0.0};
        double rsrqDb{0.0};
    };
    std::map<uint32_t, L1Meas> m_ueL1Serving;
    bool m_l1MeasConnected{false};
    void ConnectL1Meas();
    struct HoRecord
    {
        Time t;
        uint32_t ue;
        uint16_t source;
        uint16_t target;
    };
    std::vector<HoRecord> m_hoRecords;
    std::map<uint64_t, uint16_t> m_lastCellOfImsi;
    Ptr<MobilityModel> m_feederGwTracked;
    bool m_kpmFromRan{false};
    std::map<uint32_t, UeRanCounters> m_ueRan;
    struct UeSinrWindow
    {
        double sumLin{0.0};
        uint64_t n{0};
        double lastDb{std::numeric_limits<double>::quiet_NaN()};
    };
    std::map<uint32_t, UeSinrWindow> m_ueSinrWin; // per UE index (TakeUeSinrWindowMeanDb)
    std::shared_ptr<std::ofstream> m_ueStatsTrace;  // EnableUeStatsTrace
    // EnableUeKpiDataset
    void SampleUeKpi();
    Time m_ueKpiPeriod{Seconds(0)};
    EventId m_ueKpiEvent;
    std::shared_ptr<std::ofstream> m_ueKpiCsv;
    std::shared_ptr<std::ofstream> m_cellKpiCsv;
    std::map<uint32_t, UeRanCounters> m_ueKpiPrev;       // counters at the previous sample
    std::map<uint32_t, uint64_t> m_ueKpiPrevRxBytes;
    std::map<uint32_t, uint64_t> m_ueKpiPrevRxPkts;
    std::map<uint32_t, uint64_t> m_ueKpiPrevLostPkts;
    std::map<uint32_t, double> m_ueKpiPrevRangeM;        // for the range rate (Doppler)
    std::map<uint32_t, uint16_t> m_ueKpiPrevCell;        // serving cell at the previous sample
    std::map<uint16_t, double> m_ueKpiPrevCellPrb;
    DataRate m_embbRate{DataRate("5Mb/s")};          // SetEmbbRate
    bool m_embbRateSet{false};
    Time m_ueStatsPeriod{Seconds(1)};
    EventId m_ueStatsEvent;
    void SampleUeStats();
    std::map<uint16_t, double> m_cellPrbSlots;
    std::set<const void*> m_pdcpConnected;
    double m_ipdvMeanAbsMs{std::numeric_limits<double>::quiet_NaN()};
    double m_ipdvP95AbsMs{std::numeric_limits<double>::quiet_NaN()};
    int32_t UeIndexOfImsi(uint64_t imsi) const;
    int32_t UeIndexOfCellRnti(uint16_t cellId, uint16_t rnti) const;
    /// ntn-dataset@1 / globe plan L4: a scene recorder started automatically at t=0 when the
    /// scenario did not start its own; writes <outputDir>/scene.czml and, when the environment
    /// sets NTN_LIVE_SCENE=1 (the control-center backend does), streams ##NTNSCENE## frames.
    void StartAutoScene();
    void StopAutoScene();
    uint32_t GnbNodeIdOfCell(uint16_t cellId) const;
    Ptr<ntnobs::NtnSceneRecorder> m_autoScene;
    std::map<uint32_t, uint32_t> m_autoServing; ///< UE node id -> serving satellite node id (scene)
    void NrUePhyMeas(uint32_t ueIndex,
                     uint16_t rnti,
                     uint16_t cellId,
                     double rsrp,
                     double rsrq,
                     bool isServing,
                     uint8_t ccId);
    void ConnectUePdcpTraces();
    void UePdcpRx(uint32_t ueIndex, uint16_t rnti, uint8_t lcid, uint32_t size, uint64_t delayNs);
    void NrUeRrcConnTrace(std::string ctx, uint64_t imsi, uint16_t cellId, uint16_t rnti);
    void RefreshFeederFromServing();
    void ApplyNs3Tr38811Channel(const BandwidthPartInfo* bwp,
                                Ptr<PropagationLossModel>& plOut,
                                Ptr<PhasedArraySpectrumPropagationLossModel>& spOut);
    void ApplyLosOnlySpatialModel();
    /// NT-04: periodic re-evaluation of the folded service-link delay.
    void RefreshBackhaulFold();
    Time m_backhaulRefresh{Seconds(1.0)};
    /// NT-08. Spatial-channel regeneration period (0 = frozen at t=0).
    ///
    /// This defaults to the SAME 100 ms that IdealBeamformingHelper uses for
    /// BeamformingPeriodicity, and the match is the point rather than a
    /// coincidence. The beamforming vector is recomputed from the satellite's
    /// real position on that cadence; if the channel matrix it multiplies is
    /// not regenerated on the same cadence, the beam points where the satellite
    /// is now while the frozen clusters still arrive from where it was at t=0.
    /// Over a LEO pass that mismatch grows without bound.
    ///
    /// It used to default to 0, which ThreeGppChannelModel reads as "never
    /// regenerate". Measured on ntn-real-stack-smoke over a 60 s pass with four
    /// UEs, that cost 17.5 dB of DL SINR (10.32 against 27.83 dB) and raised
    /// TBLER roughly a hundredfold (0.122 against 0.0012). It was not a
    /// performance trade either: the frozen run took 40 s of wall clock against
    /// 31 s, because the depressed SINR drove HARQ retransmissions.
    ///
    /// Anything non-zero from 10 ms to 2 s lands within 0.6 dB, so the value is
    /// not delicate. What matters is that regeneration happens at all.
    Time m_channelUpdatePeriod{MilliSeconds(100)};
    /// Empty means leave NrGnbPhy::Pattern at the ns-3 default.
    std::string m_tddPattern{};
    /// WF-07: verdict of the last health report.
    bool m_lastGateVerdict{true};
    /// OBS-07: TLE provenance declared by the scenario, for the manifest.
    std::string m_tleEpochUtc;
    std::vector<uint32_t> m_noradIds;
    /// OBS-09: latest reported SERVING-cell RSRP in dBm (NaN until reported).
    double m_servingRsrpDbm{std::numeric_limits<double>::quiet_NaN()};
    /// CHO-6: sink for the nr RRC RecvMeasurementReport trace.
    void NrMeasurementReport(std::string ctx,
                             uint64_t imsi,
                             uint16_t cellId,
                             uint16_t rnti,
                             NrRrcSap::MeasurementReport report);
    uint32_t m_measReportCount{0};
    /// S3: per-UE accumulators are keyed by (cellId,RNTI), NOT by bare RNTI.
    /// RNTIs are allocated per cell and restart at each gNB, so a bare-RNTI key
    /// silently blends UEs served by different satellites in EVERY multi-gNB run
    /// (2-sat handover scenarios, constellations) and corrupts exactly the
    /// accessors CHO / RIC / slice logic and the AI flow monitor consume.
    static inline uint32_t UeKey(uint16_t cellId, uint16_t rnti)
    {
        return (static_cast<uint32_t>(cellId) << 16) | static_cast<uint32_t>(rnti);
    }

    std::map<uint32_t, SinrAccum> m_dlPerRnti; // keyed by UeKey(cellId, rnti)
    std::map<uint8_t, SinrAccum> m_dlPerBwp;   // keyed by NR BWP id (per-slice)
    std::map<uint32_t, double> m_lastSinrDbPerRnti; // keyed by UeKey(cellId, rnti)
    std::map<uint32_t, double> m_lastTblerPerRnti;  // keyed by UeKey(cellId, rnti)
    bool m_sawNonZeroTbler{false}; // S9: proves the error model actually ran
    /// S2: true when a real propagation-delay model sits on the RADIO channel.
    /// False means the service-link slant is carried on the backhaul instead
    /// (vendored stacks without NTN Timing Advance cannot align multi-UE UL
    /// under a per-distance delay). Read by ComputePayloadExtraDelay to avoid
    /// double-counting the slant.
    /// Wave 7A: per external (caller-installed) DL flow, the packets received
    /// and, when the packets carry a SeqTsSizeHeader, the highest sequence seen.
    struct ExtFlowState
    {
        uint32_t ue{0};
        uint32_t sinkIndex{0};    //!< index in m_dlSinks
        uint64_t rxBytes{0};      //!< bytes from the sink's "Rx" trace
        uint64_t rxPkts{0};
        uint64_t seqRx{0};
        uint64_t highestSeq{0};
        bool anySeq{false};
        double sumDelayMs{0.0};   //!< in-band one-way delay sum
        uint64_t lastSeq{0};
        double lastDelayMs{0.0};
        uint64_t ipdvN{0};        //!< RFC 3393 pairs (consecutive sequence numbers)
        double ipdvSumAbsMs{0.0};
        // Same 0.1 ms OWD and 10 us |IPDV| histograms as NtnOranSink::FlowStats, so
        // these flows reach the reported percentiles too (without them p50/p95/p99
        // were empty and the IPDV p95 was NaN on examples that use only such flows).
        std::vector<uint32_t> owdHistFine;  //!< lazily sized to FlowStats::kFineBins
        uint64_t owdFineOverflow{0};
        double maxDelayMs{0.0};
        std::vector<uint32_t> ipdvHistAbs;  //!< lazily sized to FlowStats::kIpdvBins
        uint64_t ipdvOverflow{0};
        std::vector<uint32_t> lossSentBins; //!< RFC 7680: sends per kLossBinS
        std::vector<uint32_t> lossRxBins;   //!< RFC 7680: on-time arrivals per send bin
    };
    std::vector<ExtFlowState> m_extFlows;
    void ExtSinkRx(uint32_t flow, Ptr<const Packet> p, const Address& from);
    /// Bytes of an external flow whose sink is neither NtnOranSink nor
    /// PacketSink (e.g. an NrtvTcpClient), counted from its "Rx" trace.
    uint64_t ExtRxBytesOfSink(uint32_t sinkIndex) const;
    void ExtSinkRxSeq(uint32_t flow,
                      Ptr<const Packet> p,
                      const Address& from,
                      const Address& to,
                      const SeqTsSizeHeader& h);
    Time m_trafficStart{Seconds(0)}; //!< NT-12: emission window start
    Time m_trafficStop{Seconds(0)};  //!< NT-12: emission window stop
    bool m_airIfaceDelayActive{false};
    /// S2 / R1-R3: opt-in request for a REAL propagation delay on the radio
    /// channel. OFF by default: the vendored 5G-LENA v3.3 has no NTN K_offset
    /// or Timing Advance, so a real delay makes the UE transmit while still
    /// receiving ("Cannot TX while RX") and misaligns multi-UE UL control.
    /// Until P3.16 lands K_offset, the service-link slant rides the backhaul
    /// instead — the end-to-end delay is right, the air interface just does
    /// not feel it. Safe to enable only for single-UE downlink-only studies.
    bool m_airIfaceDelayRequested{false};
    /// R1/R3: opt-in consumption of the SIB19 K_offset in the nr UL scheduler
    /// timing (applied as extra NrGnbPhy::N2Delay slots). OFF by default.
    bool m_kOffsetConsumption{false};
    bool m_ntnRachWindow{false};
    NtnRachWindowVerdict m_rachVerdict{};
    /// K_offset (nr slots) applied to N2Delay in Build(); 0 when consumption off.
    uint32_t m_consumedKOffsetSlots{0};
    uint32_t m_broadcastKOffsetSlots{0}; ///< RRC-1: SIB19-sourced K_offset (0 = none)
    uint32_t m_baseN2Delay{0};           ///< RRC-1: stack default, for live reprogramming
    uint32_t m_hoCount{0};                      // A: completed NR handovers
    uint32_t m_hoRequested{0};                  // P1: handovers REQUESTED via TriggerHandover
    std::vector<Ptr<NrHandoverAlgorithm>> m_hoAlgos; // A: per-gNB A3 algos (kept alive)
    bool m_hoAutonomous{true};

    // Collected results
    double m_dlSinrDbMean{0.0};
    double m_dlTblerMean{0.0};
    uint64_t m_phyRxTb{0};
    uint64_t m_phyCorruptTb{0};
    double m_rxThroughputMbps{0.0};
    double m_meanDelayMs{0.0};
    double m_meanJitterMs{0.0};
    /// Aggregate one-way-delay distribution over every DL flow, from the
    /// sinks' 1 ms delay histograms (NaN when nothing was received).
    double m_owdP50Ms{std::numeric_limits<double>::quiet_NaN()};
    double m_owdP95Ms{std::numeric_limits<double>::quiet_NaN()};
    double m_owdP99Ms{std::numeric_limits<double>::quiet_NaN()};
    double m_owdMaxMs{std::numeric_limits<double>::quiet_NaN()};
    double m_appLossRatio{0.0};
    double m_appSeqGapLossRatio{0.0};
    /// RFC 7680 one-way loss: per-10 ms counts keyed by SEND time of packets
    /// sent and of packets received within Tmax (helper NtnOranApplication flows;
    /// external flows keep their own in ExtFlowState).
    static constexpr double kLossBinS = 0.01;
    Time m_lossTmax{Seconds(1.0)};
    std::vector<uint32_t> m_lossSentBins;
    std::vector<uint32_t> m_lossRxBins;
    uint64_t m_lossSent{0};
    uint64_t m_lossDelivered{0};
    uint64_t m_lossPending{0};
    bool m_lossCensored{false};
    bool m_lossRxJudged{false}; //!< an arrival was already judged against Tmax
    uint16_t m_nextDlPort{1234};
    uint16_t m_flowSeq{0}; ///< monotonic ORAN srcId allocator (never a recycled port)
    uint64_t m_appTxPackets{0};
    uint64_t m_appRxPackets{0};

    struct PeriodicEntry
    {
        Time period;
        std::function<void(Time)> cb;
    };
    std::vector<PeriodicEntry> m_periodics;
    Ptr<NtnOranAiFlowMonitor> m_oranMonitor;
    bool m_autoAttachMonitor{false};      ///< EnableAiFlowMonitor: attach later flows too
    std::string m_aiMonitorPrefix;        ///< KPM export path prefix
    bool m_aiExportScheduled{false};      ///< end-of-sim export registered once
    uint32_t m_monAttachedClients{0};     ///< m_clientApps already attached to monitor
    uint32_t m_monAttachedSinks{0};       ///< m_dlSinks already attached to monitor

    bool m_built{false};
    int64_t m_wallStartNs{0};
};

} // namespace ns3

#endif // NTN_REAL_STACK_HELPER_H
