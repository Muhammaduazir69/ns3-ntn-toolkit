// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_UE_MAC_H
#define NR_UE_MAC_H

#include "nr-ccm-mac-sap.h"
#include "nr-phy-mac-common.h"
#include "nr-ue-cmac-sap.h"
#include "nr-phy-sap.h"

#include "ns3/nr-export.h"
#include "ns3/nstime.h"
#include "ns3/traced-callback.h"

#include <limits>
#include <array>
#include <map>
#include <unordered_map>

namespace ns3
{

class NrUePhySapUser;
class NrPhySapProvider;
class NrControlMessage;
class UniformRandomVariable;
class PacketBurst;
class NrUlDciMessage;

/**
 * @ingroup ue-mac
 * @brief The MAC class for the UE
 *
 * @section ue_mac_general General information
 *
 * The UE MAC has not much freedom, as it is directed by the GNB at which it
 * is attached to. For the attachment phase, we follow (more or less) what is
 * happening in LENA. After the UE is attached, the things become different.
 *
 * @section ue_mac_sr Scheduling Request
 *
 * When a RLC (please remember, there are as many RLC as many bearer the UE has)
 * tells the UE that there is some data in its queue, the UE MAC activates the
 * SR state machine. So, the UE sends a control message (called Scheduling Request)
 * to the PHY, that in turn has to deliver it to the GNB. This message says that
 * the UE has some data to transmit (without indicating the precise quantity).
 *
 * The GNB then allocates some data (a quantity that is implementation-defined)
 * to the UE, in which it can transmit data and a SHORT_BSR.
 *
 * @section ue_mac_response_to_dci Response to a DCI
 *
 * When the UE receives an UL_DCI, it can use a part of it to send a Control Element.
 * The most used control element (and, by the way, the only we support right now)
 * is SHORT_BSR, in which the UE informs the GNB of its buffer status. The rest
 * of the bytes can be used to send data.
 *
 * In the standard, the UE is allowed to send a single PDU in response to a
 * single UL DCI. Such PDU can be formed by one or more subPDU, each one consisting
 * in a header and a data (the data is optional). However, due to limitations in
 * serialization/deserialization of packets in the ns-3 simulator, we are bending
 * a little the definition. The MAC is allowed to send as many PDU as it wants,
 * but these PDU (that are, in fact, packets) should be enqueued in the PHY at
 * the same frame/subframe/slot/symbol. The PHY will use the concept of `PacketBurst`
 * to consider all these PDUs as a single, big, PDU. Practically speaking, the
 * result is the same as grouping these subPDU in a single PDU, just that the
 * single PDU is in reality a PacketBurst. As the order in a PacketBurst cannot
 * be maintained, it is impossible to respect the standard at the ordering part
 * (DL and UL PDU are formed in an opposite way, with CE at the beginning or
 * at the end of the PDU).
 *
 * The action of sending a subPDU to the PHY is done by the method DoTransmitPdu().
 * However, the MAC has to evaluate the received TBS, in light of how many
 * Logical Channel ID are active, and what data they have to transmit. In doing
 * all this, the MAC has to keep in consideration that each subPDU will have
 * a header prefixed, which is an overhead, using bytes that were originally
 * supposed to be assigned to data.
 *
 * The core of this small "scheduling" is done in method SendNewData(), in which
 * the MAC will try to send as many status-subPDUs as possible, then will try
 * to send as many as retx-subPDUs as possible, and finally as many as tx-subPDUs
 * as possible. At the end of all the subPDUs, it will be sent a SHORT_BSR, to
 * indicate to the GNB the new status of the RLC queues. As the SHORT_BSR is
 * a CE and is treated in the same way as data, it may be lost. Please note that
 * the code subtract the amount of bytes devoted to the SHORT_BSR from the
 * available ones, so there will always be a space to send it. The only
 * exception (theoretically possible) is when the status PDUs use all the
 * available space; in this case, a rework of the code will be needed.
 *
 * The SHORT_BSR is not reflecting the standard, but it is the same data that
 * was sent in LENA, indicating the status of 4 LCG at once with an 8-bit value.
 * Making this part standard-compliant is a good novice exercise.
 *
 * @section ue_mac_configuration Configuration
 *
 * The user can configure the class using the method NrHelper::SetUeMacAttribute(),
 * or by directly calling `SetAttribute` on the MAC pointer. The list of
 * attributes is reported below, in the Attributes section.
 *
 * @section ue_mac_traces CTRL-trace Traces for CTRL messages
 *
 * The class has two attributes that signals to the eventual listener the
 * transmission or the reception of CTRL messages. One is UeMacRxedCtrlMsgsTrace,
 * and the other is UeMacTxedCtrlMsgsTrace. For what regards the PHY, you will
 * find more information in the NrUePhy class documentation.
 */
class NR_EXPORT NrUeMac : public Object
{
    friend class UeMemberNrUeCmacSapProvider;
    friend class UeMemberNrMacSapProvider;
    friend class MacUeMemberPhySapUser;
    friend class NrUeMacStaleBsrTestCase;

    // ntn-patch 16: TS 38.321 5.4.6 power headroom reporting (PHR-Config).
    /**
     * \brief Evaluate the PHR triggers for a new UL transmission and, when a
     * PHR is triggered, return the bytes to reserve for the Single Entry PHR
     * MAC CE and its subheader (0 when none is sent in this grant).
     * \return 3 or 0
     */
    uint32_t PreparePhr();
    /**
     * \brief Multiplex the Single Entry PHR MAC CE prepared by PreparePhr().
     * \param dataSfn slot of the PUSCH
     * \param symStart first symbol of the PUSCH
     */
    void SendPhr(const SfnSf& dataSfn, uint8_t symStart);
    Time m_phrPeriodicTimer{0};          ///< phr-PeriodicTimer (0 = PHR not configured)
    Time m_phrProhibitTimer{0};          ///< phr-ProhibitTimer
    double m_phrTxPowerFactorChange{1.0}; ///< phr-Tx-PowerFactorChange (dB)
    bool m_phrTriggered{true};           ///< a PHR is triggered (initially: configuration)
    Time m_phrPeriodicExpiry{0};         ///< phr-PeriodicTimer expiry (running if > 0)
    Time m_phrProhibitExpiry{0};         ///< phr-ProhibitTimer expiry
    double m_phrLastPathloss{std::numeric_limits<double>::quiet_NaN()}; ///< PL at the last PHR
    NrPhySapProvider::PuschPowerHeadroom m_phrPending; ///< PH obtained for this grant
    uint64_t m_phrSent{0};                             ///< PHR MAC CEs multiplexed
    uint32_t m_phrReservedBytes{0}; ///< bytes reserved in this grant for the PHR MAC CE
    TracedCallback<uint64_t, uint16_t, double, uint8_t, uint32_t, double> m_phrTrace;

  public:
    /// \return Single Entry PHR MAC CEs sent (TS 38.321 5.4.6, ntn-patch 16).
    uint64_t GetPhrSentCount() const
    {
        return m_phrSent;
    }
    /**
     * \param type a BsrType
     * \return SHORT_BSR MAC CEs sent as that type (ntn-patch 17)
     */
    uint64_t GetBsrSentCount(uint8_t type) const
    {
        return type < m_bsrSent.size() ? m_bsrSent[type] : 0;
    }

    /// \return UL grants for a new transmission received (ntn-patch 17).
    uint64_t GetUlNewTxGrantCount() const
    {
        return m_ulNewTxGrants;
    }

  private:
    // ntn-patch 17: TS 38.321 5.4.5 BSR triggering (BSR-Config).
    /**
     * \brief Bytes the MAC needs to empty its buffers, with nr's per-LC subPDU
     * header estimate (3 bytes per non-empty queue).
     * \return the pending UL bytes
     */
    uint32_t GetPendingUlBytesWithHeaders() const;
    bool m_bsrTriggering{false};      ///< BSR only when triggered (false: in every TB)
    Time m_periodicBsrTimer{0};       ///< periodicBSR-Timer (0 = infinity)
    bool m_regularBsrTriggered{false};  ///< a Regular BSR is triggered and not cancelled
    std::map<uint8_t, uint32_t> m_rlcReportedBytes; ///< last buffer RLC reported per LCID (ntn-patch 17)
    bool m_periodicBsrTriggered{false}; ///< a Periodic BSR is triggered and not cancelled
    Time m_periodicBsrExpiry{0};        ///< periodicBSR-Timer expiry (running if > 0)
    uint32_t m_bsrReservedBytes{5};     ///< bytes this grant keeps for the SHORT_BSR
    std::array<uint64_t, 4> m_bsrSent{}; ///< SHORT_BSR CEs sent, per BsrType
    uint64_t m_ulNewTxGrants{0};         ///< UL grants with NDI toggled (new data)
    TracedCallback<uint64_t, uint16_t, uint8_t, uint32_t> m_bsrTrace; ///< BsrSent trace

  public:
    /**
     * @brief Get the Type id
     * @return the type id
     */
    static TypeId GetTypeId();

    /**
     * @brief NrUeMac constructor
     */
    NrUeMac();
    /**
     * @brief Deconstructor
     */
    ~NrUeMac() override;

    /**
     * @brief States for the SR/BSR mechanism.
     *
     * The SR/BSR mechanism is based on a variable in which
     * it is saved the state (INACTIVE/ACTIVE).
     *
     * The machine is starting from the INACTIVE state. When the RLC notifies
     * to MAC that there are new bytes in its queue (DoTransmitBufferStatusReport()),
     * if the machine is in INACTIVE state, it enters the ACTIVE state.
     * Entering the ACTIVE state means to send a SR, which is enqueued in the PHY layer.
     * It will suffer slots of CTRL latency. If the state is already ACTIVE, then
     * the BSR can be sent in the same slot as data. It means that the MAC prepares
     * together the data and the BSR.
     *
     * If the BSR is not sent (we don't have any data in the queue) and we don't
     * have any more reserved space to send BSR, then the state goes back to the
     * INACTIVE state.
     */
    enum SrBsrMachine : uint8_t
    {
        INACTIVE, //!< no SR nor BSR.. initial state
        TO_SEND,  //!< We have to send the BSR when possible
        ACTIVE //!< SR or BSR sent; now the source of information is the vector m_bsrReservedSpace
    };

    /**
     * @brief Set the C MAC SAP user (AKA the RRC representation for the MAC)
     * @param s the SAP pointer
     */
    void SetUeCmacSapUser(NrUeCmacSapUser* s);

    /**
     * @brief Get the C MAC SAP provider (AKA the MAC representation for the RRC)
     * @return  C MAC SAP provider (AKA the MAC representation for the RRC)
     */
    NrUeCmacSapProvider* GetUeCmacSapProvider();

    /**
     * @brief Get the RACH configuration currently applied to this MAC
     * @return the RACH configuration
     */
    NrUeCmacSapProvider::RachConfig GetRachConfig() const;

    /**
     * @brief Get the Mac SAP provider (AKA the MAC representation for the RLC)
     * @return the Mac SAP provider (AKA the MAC representation for the RLC)
     */
    NrMacSapProvider* GetUeMacSapProvider();

    /**
     * @brief Get the PHY SAP User (AKA the MAC representation for the PHY)
     * @return the PHY SAP User (AKA the MAC representation for the PHY)
     */
    NrUePhySapUser* GetPhySapUser();

    /**
     * TracedCallback signature for per-UE MAC events identified by IMSI.
     * \param [in] imsi the IMSI
     */
    typedef void (*ImsiTracedCallback)(const uint64_t imsi);

    /**
     * TracedCallback signature for a transmitted PHR MAC CE (ntn-patch 16).
     * @param [in] imsi the IMSI
     * @param [in] rnti the C-RNTI
     * @param [in] phDb the type 1 power headroom in dB (before quantization)
     * @param [in] phIndex the reported TS 38.133 PH index
     * @param [in] numRb M_RB of the PUSCH carrying the PHR
     * @param [in] pathlossDb the path-loss estimate used
     */
    typedef void (*PhrTracedCallback)(const uint64_t imsi,
                                      const uint16_t rnti,
                                      const double phDb,
                                      const uint8_t phIndex,
                                      const uint32_t numRb,
                                      const double pathlossDb);

    /**
     * The kind of BSR a SHORT_BSR MAC CE was sent as (ntn-patch 17).
     */
    enum BsrType : uint8_t
    {
        BSR_REGULAR = 0,       ///< TS 38.321 5.4.5 Regular BSR (new data; no retxBSR-Timer here)
        BSR_PERIODIC = 1,      ///< TS 38.321 5.4.5 Periodic BSR (periodicBSR-Timer)
        BSR_PADDING = 2,       ///< TS 38.321 5.4.5 Padding BSR (padding holds the CE)
        BSR_UNCONDITIONAL = 3, ///< nr default: a BSR in every UL TB, triggered or not
    };

    /**
     * TracedCallback signature for a transmitted SHORT_BSR MAC CE (ntn-patch 17).
     * @param [in] imsi the IMSI
     * @param [in] rnti the C-RNTI
     * @param [in] type the BsrType
     * @param [in] bufferBytes the buffer the CE reports, summed over the LCGs
     */
    typedef void (*BsrTracedCallback)(const uint64_t imsi,
                                      const uint16_t rnti,
                                      const uint8_t type,
                                      const uint32_t bufferBytes);

    /**
     * @brief Set PHY SAP provider (AKA the PHY representation for the MAC)
     * @param ptr the PHY SAP provider (AKA the PHY representation for the MAC)
     */
    void SetPhySapProvider(NrPhySapProvider* ptr);

    /**
     *  TracedCallback signature for Ue Mac Received Control Messages.
     * @param [in] sfnSf Frame number, subframe number, slot number, VarTti
     * @param [in] nodeId the node ID
     * @param [in] rnti the RNTI
     * @param [in] bwpId the BWP ID
     * @param [in] ctrlMessage the pointer to msg to get the msg type
     */
    typedef void (*RxedUeMacCtrlMsgsTracedCallback)(const SfnSf sfnSf,
                                                    const uint16_t nodeId,
                                                    const uint16_t rnti,
                                                    const uint8_t bwpId,
                                                    Ptr<NrControlMessage> ctrlMessage);
    /**
     *  TracedCallback signature for Ue Mac Transmitted Control Messages.
     * @param [in] sfnSf the frame number, subframe number, slot number, VarTti
     * @param [in] nodeId the node ID
     * @param [in] rnti the RNTI
     * @param [in] bwpId the BWP ID
     * @param [in] ctrlMessage the pointer to msg to get the msg type
     */
    typedef void (*TxedUeMacCtrlMsgsTracedCallback)(const SfnSf sfnSf,
                                                    const uint16_t nodeId,
                                                    const uint16_t rnti,
                                                    const uint8_t bwpId,
                                                    Ptr<NrControlMessage> ctrlMessage);

    /**
     *  TracedCallback for Ue Mac State Machine.
     * @param [in] sfnSf the frame number, subframe number, slot number, VarTti
     * @param [in] nodeId the node ID
     * @param [in] rnti the RNTI
     * @param [in] bwpId the BWP ID
     * @param [in] srState the UE state within the state machine
     * @param [in] ulBsrReceived the amount of data stored in the buffer
     * @param [in] retx 1 if it is new data, 0 if a retransmission is needed
     * @param [in] nameFunc the name of the function where the trace is called
     */
    typedef void (*UeMacStateMachineTracedCallback)(
        const SfnSf sfnSf,
        const uint16_t nodeId,
        const uint16_t rnti,
        const uint8_t bwpId,
        const enum SrBsrMachine srState,
        std::unordered_map<uint8_t, NrMacSapProvider::BufferStatusReportParameters> ulBsrReceived,
        int retx,
        std::string nameFunc);

    /**
     * @brief Sets the number of HARQ processes.
     * Called by the helper at the moment of UE attachment
     * @param numHarqProcesses the maximum number of harq processes
     */
    void SetNumHarqProcess(uint8_t numHarqProcesses);

    /**
     * @brief Please remember that this number is obtained by the GNB, the UE
     * cannot configure it.
     *
     * @return number of HARQ processes
     */
    uint8_t GetNumHarqProcess() const;

    /**
     * @brief Get the bwp id of this MAC
     * @return the bwp id
     */
    uint16_t GetBwpId() const;

    /**
     * @brief Get the cell id of this MAC
     * @return the cell id
     */
    uint16_t GetCellId() const;

    /**
     * @brief Get the RNTI
     * @return the RNTI
     */
    uint16_t GetRnti() const;

    /**
     * @brief Get the IMSI
     * @return the IMSI
     */
    uint64_t GetImsi() const;

    /**
     * @brief Assign a fixed random variable stream number to the random variables
     * used by this model. Returns the number of streams (possibly zero) that
     * have been assigned.
     *
     * @param stream first stream index to use
     * @return the number of stream indices assigned by this model
     */
    int64_t AssignStreams(int64_t stream);

  protected:
    /**
     * @brief DoDispose method inherited from Object
     */
    void DoDispose() override;

    /**
     * @brief Set the frame/subframe/slot counter
     * @param sfn the SfnSf
     */
    void SetCurrentSlot(const SfnSf& sfn);

    /**
     * Assign a fixed random variable stream number to the random variables used by this model.
     *
     * Subclasses that override this method are expected to chain up to
     * their parent's implementation and then set their own streams
     *
     * @param stream first stream index to use
     * @return the number of stream indices assigned by this model
     */
    virtual int64_t DoAssignStreams(int64_t stream);

  private:
    /**
     * @brief Received a RA response
     * @param raResponse the response
     */
    void RecvRaResponse(NrBuildRarListElement_s raResponse);
    /**
     * @brief Set the RNTI
     */
    void SetRnti(uint16_t);
    /**
     * @brief Do some work, we begin a new slot
     * @param sfn the new slot
     */
    virtual void DoSlotIndication(const SfnSf& sfn);

    /**
     * @brief Get the total size of the RLC buffers.
     * @return The number of bytes that are in the RLC buffers
     */
    uint32_t GetTotalBufSize() const __attribute__((warn_unused_result));

    /**
     * @brief Send to the PHY a SR
     */
    void SendSR() const;
    /**
     * @brief Called by RLC to transmit a RLC PDU
     * @param params the RLC params
     *
     * Please note that this call is triggered by communicating to the RLC
     * that there is a new transmission opportunity with NotifyTxOpportunity().
     *
     * The method is called DoTransmitPdu, however, it may happen that multiple
     * PDUs need to be send in the same frame/subframe/slot/symbol, in this case,
     * they will be grouped (to imitate subPdus) by PHY into a PacketBurst that
     * represents a PDU.
     */
    void DoTransmitPdu(NrMacSapProvider::TransmitPduParameters params);

    /**
     * @brief Called by CCM
     * @param params the BSR params
     *
     * The CCM is calling this function for all the MAC of the UE. This method
     * will send SR only for CC ID = 0 (BwpManagerGnb will take care of
     * routing the SR to the appropriate MAC).
     *
     * @see DoSlotIndication
     */
    void DoTransmitBufferStatusReport(NrMacSapProvider::BufferStatusReportParameters params);

    // forwarded from PHY SAP
    void DoReceivePhyPdu(Ptr<Packet> p);
    void DoReceiveControlMessage(Ptr<NrControlMessage> msg);
    // void DoNotifyHarqDeliveryFailure (uint8_t harqId);
    void RaResponseTimeout(bool contention);

    // forwarded from UE CMAC SAP
    void DoConfigureRach(NrUeCmacSapProvider::RachConfig rc);
    void DoStartContentionBasedRandomAccessProcedure();
    void DoStartNonContentionBasedRandomAccessProcedure(uint16_t rnti,
                                                        uint8_t rapId,
                                                        uint8_t prachMask);
    void AddLc(uint8_t lcId, NrUeCmacSapProvider::LogicalChannelConfig lcConfig, NrMacSapUser* msu);
    void DoRemoveLc(uint8_t lcId);
    void DoReset();
    void DoNotifyConnectionSuccessful();
    void DoSetImsi(uint64_t imsi);

    void RandomlySelectAndSendRaPreamble();
    void SendRaPreamble(bool contention);

    /**
     * @brief Send a Buffer Status Report
     * @param dataSfn data slot
     * @param symStart symStart
     *
     * @param type the BsrType (ntn-patch 17)
     *
     * Please note that with the nr default (BSR_UNCONDITIONAL) the BSR is not
     * saved in the HARQ buffer, so it will not get retransmitted. A BSR sent
     * because it was triggered (BsrTriggering, ntn-patch 17) is part of the
     * MAC PDU and HARQ retransmits it.
     */
    void SendBufferStatusReport(const SfnSf& dataSfn,
                                uint8_t symStart,
                                uint8_t type = BSR_UNCONDITIONAL);
    void RefreshHarqProcessesPacketBuffer();

    /**
     * @brief Process the received UL DCI
     * @param dciMsg the UL DCI received
     *
     * The method will call SendNewData() or TransmitRetx() (depending on the UL
     * DCI type), that will take care of sending data out taking into account the
     * header overhead. After sending new data, the method is allowed to enqueue
     * a BSR if there are still bytes in the queue.
     *
     */
    void ProcessUlDci(const Ptr<NrUlDciMessage>& dciMsg);

    /**
     * @brief Transmit a retransmission (good joke, eh?)
     *
     * The method uses the DCI stored in m_ulDci to take the HARQ process id,
     * preparing the subPDUs that are waiting in such HARQ process,
     * and sending them again.
     */
    void TransmitRetx();

    /**
     * @brief Send data after an UL DCI
     *
     * The method takes care of checking how many subPDUs we have to send,
     * and with a very rough estimation, tries to allocate data to all the active
     * LCID.
     *
     * @see SendNewStatusData()
     * @see SendRetxData()
     * @see SendTxData()
     */
    void SendNewData();

    /**
     * @brief Send STATUS PDUs
     *
     * This method will try to use the allocated resources by the UL_DCI to send
     * StatusPDU, if they are present, for all the LCID.
     */
    void SendNewStatusData();

    /**
     * @brief Send RETX data
     *
     * @param tbLimit Bytes of the TB that sub-PDUs may fill, up to the reserved SHORT_BSR
     * @param activeRetx number of active LCID with some data in the retxQueue
     *
     * The method will try to use the allocated resources by the UL_DCI to send
     * data in the retxQueue of the various active LCID.
     *
     * @todo the code is similar to SendTxData, maybe they can be unified.
     */
    void SendRetxData(uint32_t tbLimit, uint32_t activeRetx);

    /**
     * @brief Send TX data
     *
     * @param tbLimit Bytes of the TB that sub-PDUs may fill, up to the reserved SHORT_BSR
     * @param activeTx number of active LCID with some data in the txQueue
     *
     * The method will try to use the allocated resources by the UL_DCI to send
     * data in the txQueue of the various active LCID.
     *
     * @todo the code is similar to SendReTxData, maybe they can be unified.
     */
    void SendTxData(uint32_t tbLimit, uint32_t activeTx);

  private:
    NrUeCmacSapUser* m_cmacSapUser{nullptr};
    NrUeCmacSapProvider* m_cmacSapProvider{nullptr};
    NrPhySapProvider* m_phySapProvider{nullptr};
    NrUePhySapUser* m_phySapUser{nullptr};
    NrMacSapProvider* m_macSapProvider{nullptr};

    SfnSf m_currentSlot;          //!< The current slot
    uint8_t m_numHarqProcess{20}; //!< number of HARQ processes

    std::shared_ptr<DciInfoElementTdma>
        m_ulDci;                  //!< Received a DCI. While we process it, store it here.
    SfnSf m_ulDciSfnsf;           //!< Received a DCI for transmitting data in this slot.
    uint32_t m_ulDciTotalUsed{0}; //!< Received a DCI, put the total count of bytes we sent.

    std::unordered_map<uint8_t, NrMacSapProvider::BufferStatusReportParameters>
        m_ulBsrReceived; //!< BSR received from RLC (the last one)
    /// NTN ra-ResponseWindow start offset, T_TA + k_mac (TS 38.321 5.1.4, Rel-17).
    Time m_raWindowStartOffset{0};
    /// RAR for this UE ignored because ra-ResponseWindow was not yet running.
    TracedCallback<uint64_t> m_rarOutsideWindowTrace;

    SrBsrMachine m_srState{INACTIVE}; //!< Current state for the SR/BSR machine.

    Time m_srProhibitTimer{MilliSeconds(10)}; //!< sr-ProhibitTimer (TS 38.331), 0 disables it
    Time m_lastSrSent{Time::Min()};           //!< When the last scheduling request was transmitted
    uint32_t m_srTransMax{64}; //!< sr-TransMax (TS 38.331): transmissions before giving up
    uint32_t m_srCounter{0};   //!< SR_COUNTER: transmissions of the currently pending request

    Ptr<UniformRandomVariable> m_raPreambleUniformVariable;
    uint8_t m_raPreambleId{255}; //!< The RA Preamble ID (255 = none sent; valid IDs 0..63)
    uint8_t m_raRnti{0};         //!< The RA Rnti
    uint64_t m_imsi{0};          ///< IMSI

    // The HARQ part has to be reviewed
    struct NR_EXPORT UlHarqProcessInfo
    {
        Ptr<PacketBurst> m_pktBurst;
        // maintain list of LCs contained in this TB
        // used to signal HARQ failure to RLC handlers
        std::vector<uint8_t> m_lcidList;
    };

    // uint8_t m_harqProcessId;
    std::vector<UlHarqProcessInfo>
        m_miUlHarqProcessesPacket; //!< Packets under transmission of the UL HARQ processes
    std::vector<uint8_t> m_miUlHarqProcessesPacketTimer; //!< timer for packet life in the buffer

    struct NR_EXPORT LcInfo
    {
        NrUeCmacSapProvider::LogicalChannelConfig lcConfig;
        NrMacSapUser* macSapUser;
    };

    std::unordered_map<uint8_t, LcInfo> m_lcInfoMap;       //!< Map of logical channel ID to LcInfo
    uint16_t m_rnti{std::numeric_limits<uint16_t>::max()}; //!< RNTI assigned by the RRC

    bool m_waitingForRaResponse{true}; //!< Indicates if we are waiting for a RA response
    static uint8_t g_raPreambleId;     //!< Preamble ID, fixed, the UEs will not have any collision

    /**
     * Trace information regarding Ue MAC Received Control Messages
     * imsi, Frame number, Subframe number, slot, VarTtti, cellId, rnti, bwpId,
     * pointer to message in order to get the msg type
     */
    TracedCallback<uint64_t, SfnSf, uint16_t, uint16_t, uint8_t, Ptr<const NrControlMessage>>
        m_macRxedCtrlMsgsTrace;

    /**
     * Trace information regarding Ue MAC Transmitted Control Messages
     * Frame number, Subframe number, slot, VarTtti, nodeId, rnti, bwpId,
     * pointer to message in order to get the msg type
     */
    TracedCallback<uint64_t, SfnSf, uint16_t, uint16_t, uint8_t, Ptr<const NrControlMessage>>
        m_macTxedCtrlMsgsTrace;

    /**
     * @brief The `RaResponseTimeout` trace source. Fired RA response timeout.
     * Exporting IMSI, contention flag, preamble transmission counter
     * and the max limit of preamble transmission.
     */
    TracedCallback<uint64_t, bool, uint8_t, uint8_t> m_raResponseTimeoutTrace;

    /**
     * Trace information regarding Ue MAC Received Control Messages
     * IMSI, Frame number, Subframe number, slot, VarTtti, cellId, rnti, bwpId, UE current state,
     * BSR data, retransmission, name of the function
     */
    TracedCallback<uint64_t,
                   SfnSf,
                   uint16_t,
                   uint16_t,
                   uint8_t,
                   SrBsrMachine,
                   std::unordered_map<uint8_t, NrMacSapProvider::BufferStatusReportParameters>,
                   int,
                   std::string>
        m_macUeStateMachine;

    void StartWaitingForRaResponse();
    bool m_rachConfigured = false;                  ///< is RACH configured?
    NrUeCmacSapProvider::RachConfig m_rachConfig{}; ///< RACH configuration
    uint8_t m_preambleTransmissionCounter{0};       ///< preamble transmission counter
    EventId m_noRaResponseReceivedEvent;            ///< no RA response received event ID
};

} // namespace ns3

#endif /* NR_UE_MAC_H */
