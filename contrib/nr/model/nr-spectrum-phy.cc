// Copyright (c) 2020 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "nr-spectrum-phy.h"

#include "nr-chunk-processor.h"
#include "nr-gnb-net-device.h"
#include "nr-gnb-phy.h"
#include "nr-lte-mi-error-model.h"
#include "nr-mac-phr-ce.h"
#include "nr-radio-bearer-tag.h"
#include "nr-ue-net-device.h"
#include "nr-ue-phy.h"

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/matrix-based-channel-model.h"
#include "ns3/node.h"
#include "ns3/trace-source-accessor.h"

#include <numeric>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrSpectrumPhy");
NS_OBJECT_ENSURE_REGISTERED(NrSpectrumPhy);

std::ostream&
operator<<(std::ostream& os, const enum NrSpectrumPhy::State state)
{
    switch (state)
    {
    case NrSpectrumPhy::TX:
        os << "TX";
        break;
    case NrSpectrumPhy::RX_DL_CTRL:
        os << "RX_DL_CTRL";
        break;
    case NrSpectrumPhy::RX_UL_CTRL:
        os << "RX_UL_CTRL";
        break;
    case NrSpectrumPhy::CCA_BUSY:
        os << "CCA_BUSY";
        break;
    case NrSpectrumPhy::RX_DATA:
        os << "RX_DATA";
        break;
    case NrSpectrumPhy::IDLE:
        os << "IDLE";
        break;
    case NrSpectrumPhy::RX_UL_SRS:
        os << "RX_UL_SRS";
        break;
    default:
        NS_ABORT_MSG("Unknown state.");
    }
    return os;
}

NrSpectrumPhy::NrSpectrumPhy()
    : SpectrumPhy()
{
    NS_LOG_FUNCTION(this);
    m_interferenceData = CreateObject<NrInterference>();
    m_interferenceCtrl = CreateObject<NrInterference>();
    m_random = CreateObject<UniformRandomVariable>();
    m_random->SetAttribute("Min", DoubleValue(0.0));
    m_random->SetAttribute("Max", DoubleValue(1.0));
}

NrSpectrumPhy::~NrSpectrumPhy()
{
}

void
NrSpectrumPhy::DoDispose()
{
    NS_LOG_FUNCTION(this);
    if (m_channel)
    {
        m_channel->Dispose();
    }

    m_channel = nullptr;
    m_servingCellTxMobility = nullptr;

    if (m_interferenceData)
    {
        m_interferenceData->Dispose();
    }

    if (m_interferenceCtrl)
    {
        m_interferenceCtrl->Dispose();
    }

    if (m_interferenceSrs)
    {
        m_interferenceSrs->Dispose();
        m_interferenceSrs = nullptr;
    }

    if (m_interferenceCsiRs)
    {
        m_interferenceCsiRs->Dispose();
        m_interferenceCsiRs = nullptr;
    }

    if (m_interferenceCsiIm)
    {
        m_interferenceCsiIm->Dispose();
        m_interferenceCsiIm = nullptr;
    }

    m_interferenceData = nullptr;
    m_interferenceCtrl = nullptr;
    m_mobility = nullptr;
    m_phy = nullptr;
    m_rxSpectrumModel = nullptr;
    m_txPsd = nullptr;

    m_phyRxDataEndOkCallback = MakeNullCallback<void, const Ptr<Packet>&>();
    m_phyDlHarqFeedbackCallback = MakeNullCallback<void, const DlHarqInfo&>();
    m_phyUlHarqFeedbackCallback = MakeNullCallback<void, const UlHarqInfo&>();
    m_phyRxPssCallback = MakeNullCallback<void, uint16_t, const Ptr<SpectrumValue>&>();
    // The device and this callback both refer back to the NetDevice owning this spectrum PHY.
    // Release them to break the reference cycle.
    m_phyRxCtrlEndOkCallback = nullptr;
    m_device = nullptr;

    SpectrumPhy::DoDispose();
}

TypeId
NrSpectrumPhy::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrSpectrumPhy")
            .SetParent<SpectrumPhy>()
            .AddConstructor<NrSpectrumPhy>()
            .AddAttribute("DataErrorModelEnabled",
                          "Activate/Deactivate the error model of data (TBs of PDSCH and PUSCH) "
                          "[by default is active].",
                          BooleanValue(true),
                          MakeBooleanAccessor(&NrSpectrumPhy::SetDataErrorModelEnabled),
                          MakeBooleanChecker())
            .AddAttribute("ErrorModelType",
                          "Default type of the Error Model to apply to TBs of PDSCH and PUSCH",
                          TypeIdValue(NrLteMiErrorModel::GetTypeId()),
                          MakeTypeIdAccessor(&NrSpectrumPhy::SetErrorModelType),
                          MakeTypeIdChecker())
            .AddAttribute(
                "UnlicensedMode",
                "Activate/Deactivate unlicensed mode in which energy detection is performed"
                " and PHY state machine has an additional state CCA_BUSY.",
                BooleanValue(false),
                MakeBooleanAccessor(&NrSpectrumPhy::SetUnlicensedMode),
                MakeBooleanChecker())
            .AddAttribute("CcaMode1Threshold",
                          "The energy of a received signal should be higher than "
                          "this threshold (dbm) to allow the PHY layer to declare CCA BUSY state.",
                          DoubleValue(-62.0),
                          MakeDoubleAccessor(&NrSpectrumPhy::SetCcaMode1Threshold,
                                             &NrSpectrumPhy::GetCcaMode1Threshold),
                          MakeDoubleChecker<double>())
            .AddAttribute(
                "NumAntennaPanel",
                "number of panels to install on UE/ gNB device",
                UintegerValue(1),
                MakeUintegerAccessor(&NrSpectrumPhy::SetNumPanels, &NrSpectrumPhy::GetNumPanels),
                MakeUintegerChecker<uint8_t>())
            .AddTraceSource("RxPacketTraceGnb",
                            "The no. of packets received and transmitted by the Base Station",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_rxPacketTraceGnb),
                            "ns3::RxPacketTraceParams::TracedCallback")
            .AddTraceSource("TxPacketTraceGnb",
                            "Traces when the packet is being transmitted by the Base Station",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_txPacketTraceGnb),
                            "ns3::GnbPhyPacketCountParameter::TracedCallback")
            .AddTraceSource("RxPacketTraceUe",
                            "The no. of packets received and transmitted by the User Device",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_rxPacketTraceUe),
                            "ns3::RxPacketTraceParams::TracedCallback")
            .AddTraceSource(
                "ChannelOccupied",
                "This traced callback is triggered every time that the channel is occupied",
                MakeTraceSourceAccessor(&NrSpectrumPhy::m_channelOccupied),
                "ns3::Time::TracedCallback")
            .AddTraceSource("TxDataTrace",
                            "Indicates when the channel is being occupied by a data transmission",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_txDataTrace),
                            "ns3::Time::TracedCallback")
            .AddTraceSource("TxCtrlTrace",
                            "Indicates when the channel is being occupied by a ctrl transmission",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_txCtrlTrace),
                            "ns3::Time::TracedCallback")
            .AddTraceSource("RxDataTrace",
                            "Indicates the reception of data from this cell (reporting the rxPsd "
                            "without interferences)",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_rxDataTrace),
                            "ns3::RxDataTracedCallback::TracedCallback")
            .AddTraceSource("DlDataSnrTrace",
                            "Report the SNR computed for each TB in DL",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_dlDataSnrTrace),
                            "ns3::NrSpectrumPhy::DataSnrTracedCallback")
            .AddTraceSource("DlCtrlPathloss",
                            "Pathloss calculated for CTRL",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_dlCtrlPathlossTrace),
                            "ns3::NrSpectrumPhy::DlPathlossTrace")
            .AddTraceSource("DlDataPathloss",
                            "Pathloss calculated for CTRL",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_dlDataPathlossTrace),
                            "ns3::NrSpectrumPhy::DlPathlossTrace");
    return tid;
}

NrSpectrumPhy::State
NrSpectrumPhy::GetState() const
{
    return m_state;
}

Ptr<UniformRandomVariable>
NrSpectrumPhy::GetErrorModelRv() const
{
    return m_random;
}

Ptr<NrPhy>
NrSpectrumPhy::GetNrPhy() const
{
    return m_phy;
}

Time
NrSpectrumPhy::GetFirstRxStart() const
{
    return m_firstRxStart;
}

void
NrSpectrumPhy::SetFirstRxStart(Time startTime)
{
    m_firstRxStart = startTime;
}

Time
NrSpectrumPhy::GetFirstRxDuration() const
{
    return m_firstRxDuration;
}

void
NrSpectrumPhy::SetFirstRxDuration(Time duration)
{
    m_firstRxDuration = duration;
}

void
NrSpectrumPhy::IncrementActiveTransmissions()
{
    m_activeTransmissions++;
}

void
NrSpectrumPhy::NotifyRxDataTrace(const SfnSf& sfn,
                                 Ptr<const SpectrumValue> spectrumValue,
                                 const Time& duration,
                                 uint16_t bwpId,
                                 uint16_t cellId) const
{
    m_rxDataTrace(sfn, spectrumValue, duration, bwpId, cellId);
}

void
NrSpectrumPhy::NotifyTxCtrlTrace(Time duration) const
{
    m_txCtrlTrace(duration);
}

void
NrSpectrumPhy::NotifyTxDataTrace(Time duration) const
{
    m_txDataTrace(duration);
}

// set callbacks

void
NrSpectrumPhy::SetPhyRxDataEndOkCallback(const NrPhyRxDataEndOkCallback& c)
{
    NS_LOG_FUNCTION(this);
    m_phyRxDataEndOkCallback = c;
}

void
NrSpectrumPhy::SetPhyRxCtrlEndOkCallback(const NrPhyRxCtrlEndOkCallback& c)
{
    NS_LOG_FUNCTION(this);
    m_phyRxCtrlEndOkCallback = c;
}

void
NrSpectrumPhy::SetPhyRxPssCallback(const NrPhyRxPssCallback& c)
{
    NS_LOG_FUNCTION(this);
    m_phyRxPssCallback = c;
}

void
NrSpectrumPhy::SetPhyDlHarqFeedbackCallback(const NrPhyDlHarqFeedbackCallback& c)
{
    NS_LOG_FUNCTION(this);
    m_phyDlHarqFeedbackCallback = c;
}

void
NrSpectrumPhy::SetPhyUlHarqFeedbackCallback(const NrPhyUlHarqFeedbackCallback& c)
{
    NS_LOG_FUNCTION(this);
    m_phyUlHarqFeedbackCallback = c;
}

// inherited from SpectrumPhy
void
NrSpectrumPhy::SetDevice(Ptr<NetDevice> d)
{
    NS_LOG_FUNCTION(this << d);
    m_device = d;
    // It would be appropriate that the creation of interference for SRS is in the constructor.
    // But, in the constructor since the device is yet not configured we don't know if we
    // need or not to create the interference object for SRS. It should be only created at gNBs, and
    // not at UEs. That is why we postpone the creation to the moment of setting the device.
    // The other option would be to pass the device as a parameter to the constructor of the
    // NrSpectrumPhy. But since NrSpectrumPhy inherits this SetDevice function from SpectrumPhy
    // class, so passing also device as a parameter to constructor would create a more complicate
    // interface.

    if (m_isGnb)
    {
        m_interferenceSrs = CreateObject<NrInterference>();
        m_interferenceSrs->TraceConnectWithoutContext(
            "SnrPerProcessedChunk",
            MakeCallback(&NrSpectrumPhy::UpdateSrsSnrPerceived, this));
    }
    else
    {
        m_interferenceCsiRs = CreateObject<NrInterference>();
        m_interferenceCsiIm = CreateObject<NrInterference>();
        m_interferenceData->TraceConnectWithoutContext(
            "SnrPerProcessedChunk",
            MakeCallback(&NrSpectrumPhy::ReportWbDlDataSnrPerceived, this));
    }
}

Ptr<NetDevice>
NrSpectrumPhy::GetDevice() const
{
    return m_device;
}

void
NrSpectrumPhy::SetMobility(Ptr<MobilityModel> m)
{
    NS_LOG_FUNCTION(this << m);
    m_mobility = m;
}

Ptr<MobilityModel>
NrSpectrumPhy::GetMobility() const
{
    return m_mobility;
}

void
NrSpectrumPhy::SetChannel(Ptr<SpectrumChannel> c)
{
    NS_LOG_FUNCTION(this << c);
    m_channel = c;
}

Ptr<SpectrumChannel>
NrSpectrumPhy::GetChannel() const
{
    return m_channel;
}

Ptr<const SpectrumModel>
NrSpectrumPhy::GetRxSpectrumModel() const
{
    return m_rxSpectrumModel;
}

Ptr<Object>
NrSpectrumPhy::GetAntenna() const
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT_MSG(m_numPanels == m_antennaPanels.size(), "mismatch of number of Panels");

    return m_antennaPanels.at(m_activePanelIndex);
}

Ptr<Object>
NrSpectrumPhy::GetPanelByIndex(const uint8_t index) const
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT_MSG(m_numPanels == m_antennaPanels.size(), "mismatch of number of Panels");
    return m_antennaPanels.at(index);
}

void
NrSpectrumPhy::SetNumPanels(const uint8_t numPanel)
{
    m_numPanels = numPanel;
}

uint8_t
NrSpectrumPhy::GetNumPanels() const
{
    return m_numPanels;
}

// set/get attributes

void
NrSpectrumPhy::SetBeamManager(Ptr<BeamManager> b)
{
    NS_LOG_FUNCTION(this << b);
    m_beamManagers.resize(1);
    m_beamManagers[0] = b;
}

void
NrSpectrumPhy::AddBeamManager(Ptr<BeamManager> b)
{
    NS_LOG_FUNCTION(this << b);
    m_beamManagers.emplace_back(b);
}

Ptr<BeamManager>
NrSpectrumPhy::GetBeamManager()
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT_MSG(m_numPanels == m_antennaPanels.size(), "mismatch of number of Panels");
    if (!m_beamManagers.empty())
    {
        return m_beamManagers.at(m_activePanelIndex);
    }
    return nullptr;
}

void
NrSpectrumPhy::ConfigPanelsBearingAngles()
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT_MSG(m_numPanels == m_antennaPanels.size(), "mismatch of number of Panels");

    auto firstPanelBearingAngleRad =
        (DynamicCast<UniformPlanarArray>(m_antennaPanels[0]))->GetAlpha();

    for (auto i = 0; i < m_numPanels; i++)
    {
        m_antennaPanels[i]->GetObject<UniformPlanarArray>()->SetAlpha(
            CircularBearingAnglesForPanels(firstPanelBearingAngleRad, i));
    }
}

void
NrSpectrumPhy::ConfigPanelsBearingAngles(double firstPanelBearingAngleRad)
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT_MSG(m_numPanels == m_antennaPanels.size(), "mismatch of number of Panels");

    for (auto i = 0; i < m_numPanels; i++)
    {
        m_antennaPanels[i]->GetObject<UniformPlanarArray>()->SetAlpha(
            CircularBearingAnglesForPanels(firstPanelBearingAngleRad, i));
    }
}

double
NrSpectrumPhy::CircularBearingAnglesForPanels(double firstPanelBearingAngleRad,
                                              uint8_t panelIndex) const
{
    // to cover 360 based on number of ue antenna panels
    return firstPanelBearingAngleRad + 2 * M_PI * (panelIndex) / m_numPanels;
}

void
NrSpectrumPhy::SetErrorModel(Ptr<NrErrorModel> em)
{
    NS_LOG_FUNCTION(this << em);
    m_errorModel = em;
}

Ptr<NrErrorModel>
NrSpectrumPhy::GetErrorModel() const
{
    return m_errorModel;
}

void
NrSpectrumPhy::EnableDlDataPathlossTrace()
{
    NS_LOG_FUNCTION(this);
    m_enableDlDataPathlossTrace = true;
}

void
NrSpectrumPhy::EnableDlCtrlPathlossTrace()
{
    NS_LOG_FUNCTION(this);
    m_enableDlCtrlPathlossTrace = true;
}

void
NrSpectrumPhy::SetRnti(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    m_rnti = rnti;
    m_hasRnti = true;
}

uint16_t
NrSpectrumPhy::GetRnti() const
{
    return m_rnti;
}

void
NrSpectrumPhy::SetCcaMode1Threshold(double thresholdDBm)
{
    NS_LOG_FUNCTION(this << thresholdDBm);
    // convert dBm to Watt
    m_ccaMode1ThresholdW = (std::pow(10.0, thresholdDBm / 10.0)) / 1000.0;
}

double
NrSpectrumPhy::GetCcaMode1Threshold() const
{
    // convert Watt to dBm
    return 10.0 * std::log10(m_ccaMode1ThresholdW * 1000.0);
}

void
NrSpectrumPhy::SetUnlicensedMode(bool unlicensedMode)
{
    NS_LOG_FUNCTION(this << unlicensedMode);
    m_unlicensedMode = unlicensedMode;
}

void
NrSpectrumPhy::SetDataErrorModelEnabled(bool dataErrorModelEnabled)
{
    NS_LOG_FUNCTION(this << dataErrorModelEnabled);
    m_dataErrorModelEnabled = dataErrorModelEnabled;
}

bool
NrSpectrumPhy::IsDataErrorModelEnabled() const
{
    // NTN patch, see the header. The attribute is setter-only, so this is the
    // only way to distinguish "error model off" from "clean link".
    return m_dataErrorModelEnabled;
}

void
NrSpectrumPhy::SetErrorModelType(TypeId errorModelType)
{
    NS_LOG_FUNCTION(this << errorModelType.GetName());
    m_errorModelType = errorModelType;
}

// other

void
NrSpectrumPhy::SetNoisePowerSpectralDensity(const Ptr<const SpectrumValue>& noisePsd)
{
    NS_LOG_FUNCTION(this << noisePsd);
    NS_ASSERT(noisePsd);
    m_rxSpectrumModel = noisePsd->GetSpectrumModel();
    m_interferenceData->SetNoisePowerSpectralDensity(noisePsd);
    m_interferenceCtrl->SetNoisePowerSpectralDensity(noisePsd);
    if (m_interferenceSrs)
    {
        m_interferenceSrs->SetNoisePowerSpectralDensity(noisePsd);
    }
    if (m_interferenceCsiRs)
    {
        m_interferenceCsiRs->SetNoisePowerSpectralDensity(noisePsd);
        m_interferenceCsiIm->SetNoisePowerSpectralDensity(noisePsd);
    }
}

void
NrSpectrumPhy::SetTxPowerSpectralDensity(const Ptr<SpectrumValue>& TxPsd)
{
    NS_LOG_FUNCTION(this << TxPsd);
    m_txPsd = TxPsd;
}

Ptr<const SpectrumValue>
NrSpectrumPhy::GetTxPowerSpectralDensity()
{
    return m_txPsd;
}

Ptr<MatrixBasedChannelModel::Complex3DVector>
NrSpectrumPhy::CreateSpectrumChannelMatrix(const Ptr<SpectrumSignalParameters> params) const
{
    auto txAntenna = DynamicCast<PhasedArrayModel>(params->txPhy->GetAntenna());
    auto rxAntenna = DynamicCast<PhasedArrayModel>(GetAntenna());
    NS_ABORT_MSG_UNLESS(txAntenna && rxAntenna, "Only phased antenna array models are supported.");

    auto txAntennaPorts = txAntenna->GetNumPorts();
    auto rxAntennaPorts = rxAntenna->GetNumPorts();
    NS_ASSERT_MSG(txAntennaPorts == 1 && rxAntennaPorts == 1,
                  "The conversion only fits to a single antenna port in Tx and Rx");

    Ptr<const SpectrumValue> rxPsd = params->psd;
    uint32_t nRb = rxPsd->GetValuesN();
    Ptr<MatrixBasedChannelModel::Complex3DVector> channelSpct =
        Create<MatrixBasedChannelModel::Complex3DVector>(rxAntennaPorts, txAntennaPorts, nRb);
    auto rxRb = rxPsd->ConstValuesBegin();
    size_t iRb = 0;
    while (rxRb != rxPsd->ConstValuesEnd())
    {
        if (*rxRb != 0.0)
        {
            auto sqrtvit = sqrt(*rxRb);
            for (size_t u = 0; u < rxAntennaPorts; u++)
            {
                for (size_t s = 0; s < txAntennaPorts; s++)
                {
                    channelSpct->Elem(u, s, iRb) = sqrtvit;
                }
            }
        }
        rxRb++;
        iRb++;
    }
    return channelSpct;
}

void
NrSpectrumPhy::StartRx(Ptr<SpectrumSignalParameters> params)
{
    NS_LOG_FUNCTION(this);
    Ptr<const SpectrumValue> rxPsd = params->psd;
    Time duration = params->duration;
    NS_LOG_INFO("Start receiving signal: " << params->psd << " duration= " << duration);

    // all-zero psd is out-of-range
    if (std::count(rxPsd->ConstValuesBegin(), rxPsd->ConstValuesEnd(), 0.0) == rxPsd->GetValuesN())
    {
        NS_LOG_INFO("Received all-zero psd, ignoring signal.");
        return;
    }

    // phased-array mimo expects a channel
    if (!params->spectrumChannelMatrix &&
        GetSpectrumChannel()->GetPhasedArraySpectrumPropagationLossModel())
    {
        params->spectrumChannelMatrix = CreateSpectrumChannelMatrix(params);
    }

    // pass it to interference calculations regardless of the type (nr or non-nr)
    m_interferenceData->AddSignalMimo(params, duration);

    // pass the signal to the interference calculator regardless of the type (nr or non-nr)
    if (m_interferenceSrs)
    {
        m_interferenceSrs->AddSignalMimo(params, duration);
    }

    Ptr<NrSpectrumSignalParametersDataFrame> nrDataRxParams =
        DynamicCast<NrSpectrumSignalParametersDataFrame>(params);

    Ptr<NrSpectrumSignalParametersDlCtrlFrame> dlCtrlRxParams =
        DynamicCast<NrSpectrumSignalParametersDlCtrlFrame>(params);

    Ptr<NrSpectrumSignalParametersUlCtrlFrame> ulCtrlRxParams =
        DynamicCast<NrSpectrumSignalParametersUlCtrlFrame>(params);

    Ptr<NrSpectrumSignalParametersCsiRs> csiRsRxParams =
        DynamicCast<NrSpectrumSignalParametersCsiRs>(params);

    if (nrDataRxParams)
    {
        if (m_interferenceCsiIm && m_interferenceCsiIm->IsChunkProcessorSet() &&
            nrDataRxParams->cellId != m_phy->GetCellId())
        {
            m_interferenceCsiIm->AddSignalMimo(params, duration);
        }

        if (nrDataRxParams->cellId == GetCellId())
        {
            // Receive only signals intended for this receiver. Receive only
            //  - if the receiver is a UE and the signal's RNTI matches the UE's RNTI,
            //  - or if the receiver device is either a gNB or not configured (has no RNTI)
            auto isIntendedRx = (nrDataRxParams->rnti == m_rnti) || !m_hasRnti;

            if (isIntendedRx)
            {
                StartRxData(nrDataRxParams);
            }
            if (!m_isGnb and m_enableDlDataPathlossTrace)
            {
                Ptr<const SpectrumValue> txPsd =
                    DynamicCast<NrSpectrumPhy>(nrDataRxParams->txPhy)->GetTxPowerSpectralDensity();
                Ptr<const SpectrumValue> rxPsd = nrDataRxParams->psd;
                // this value will be used in EndRxData when ProcessReceivedPacketBurst is called
                m_dlDataPathloss = 10 * log10(Integral(*txPsd)) - 10 * log10(Integral(*rxPsd));
            }
        }
        else
        {
            NS_LOG_INFO(" Received DATA not in sync with this signal (cellId="
                        << nrDataRxParams->cellId << ", m_cellId=" << GetCellId() << ")");
        }
    }
    else if (dlCtrlRxParams != nullptr)
    {
        m_interferenceCtrl->AddSignalMimo(params, duration);

        if (!m_isGnb)
        {
            if (dlCtrlRxParams->pss)
            {
                if (dlCtrlRxParams->cellId == GetCellId())
                {
                    NS_LOG_DEBUG(
                        "Receiving PSS from Serving Cell with Id: " << dlCtrlRxParams->cellId);
                }
                else
                {
                    NS_LOG_DEBUG(
                        "Receiving PSS from Neighbor Cell with Id: " << dlCtrlRxParams->cellId);
                }

                if (!m_phyRxPssCallback.IsNull())
                {
                    m_lastRxSsbIndex = dlCtrlRxParams->ssbIndex; // ntn-patch 19
                    m_phyRxPssCallback(dlCtrlRxParams->cellId, dlCtrlRxParams->psd);
                }
            }

            if (dlCtrlRxParams->cellId == GetCellId())
            {
                // ntn-patch 27: remember who transmits the serving cell's downlink, so the UE
                // can compute its uplink timing advance from the geometry (TS 38.213 4.2).
                if (dlCtrlRxParams->txPhy)
                {
                    m_servingCellTxMobility = dlCtrlRxParams->txPhy->GetMobility();
                }
                m_interferenceCtrl->StartRxMimo(params);
                StartRxDlCtrl(dlCtrlRxParams);

                if (m_enableDlCtrlPathlossTrace)
                {
                    Ptr<const SpectrumValue> txPsd =
                        DynamicCast<NrSpectrumPhy>(dlCtrlRxParams->txPhy)
                            ->GetTxPowerSpectralDensity();
                    Ptr<const SpectrumValue> rxPsd = dlCtrlRxParams->psd;
                    double pathloss = 10 * log10(Integral(*txPsd)) - 10 * log10(Integral(*rxPsd));
                    m_dlCtrlPathlossTrace(GetCellId(),
                                          GetBwpId(),
                                          GetMobility()->GetObject<Node>()->GetId(),
                                          pathloss);
                }
            }
            else
            {
                NS_LOG_INFO("Received DL CTRL, but not in sync with this signal (cellId="
                            << dlCtrlRxParams->cellId << ", m_cellId=" << GetCellId() << ")");
            }
        }
        else
        {
            NS_LOG_DEBUG("DL CTRL ignored at gNB");
        }
    }
    else if (ulCtrlRxParams != nullptr)
    {
        if (m_isGnb) // only gNBs should enter into reception of UL CTRL signals
        {
            if (ulCtrlRxParams->cellId == GetCellId())
            {
                if (IsOnlySrs(ulCtrlRxParams->ctrlMsgList))
                {
                    StartRxSrs(ulCtrlRxParams);
                }
                else
                {
                    StartRxUlCtrl(ulCtrlRxParams);
                }
            }
            else
            {
                NS_LOG_INFO("Received UL CTRL, but not in sync with this signal (cellId="
                            << ulCtrlRxParams->cellId << ", m_cellId=" << GetCellId() << ")");
            }
        }
        else
        {
            NS_LOG_DEBUG("UL CTRL ignored at UE device");
        }
    }
    else if (csiRsRxParams != nullptr)
    {
        if (m_hasRnti && csiRsRxParams->cellId == GetCellId())
        {
            StartRxCsiRs(csiRsRxParams);
        }
    }
    else
    {
        NS_LOG_INFO("Received non-nr signal of duration:" << duration);
    }

    // If in RX or TX state, do not change to CCA_BUSY until is finished
    // RX or TX state. If in IDLE state, then ok, move to CCA_BUSY if the
    // channel is found busy.
    if (m_unlicensedMode && m_state == IDLE)
    {
        MaybeCcaBusy();
    }
}

void
NrSpectrumPhy::StartTxDataFrames(const Ptr<PacketBurst>& pb,
                                 const std::list<Ptr<NrControlMessage>>& ctrlMsgList,
                                 const std::shared_ptr<DciInfoElementTdma> dci,
                                 const Time& duration)
{
    NS_LOG_FUNCTION(this);
    switch (m_state)
    {
    case RX_DATA:
        /* no break */
        [[fallthrough]];
    case RX_DL_CTRL:
        /* no break */
        [[fallthrough]];
    case RX_UL_CTRL:
        /* no break*/
        [[fallthrough]];
    case RX_UL_SRS:
        // NTN patch, same rule as StartTxUlControlFrames. A TDD node cannot
        // transmit and receive on one carrier at the same instant, and the
        // modelled outcome is that the transmission does not happen, not that
        // the simulation stops. Aborting models the absence of the scheduler
        // rule, not a physical impossibility.
        //
        // Dropping DATA is more consequential than dropping control, because it
        // removes user traffic and depresses throughput. It is therefore counted
        // separately and reported: a run with a large GetDataDropCount() has an
        // over-subscribed half-duplex node, and its throughput figure means
        // something different from a run with zero. Silent loss here would be
        // worse than the crash it replaces.
        ++m_dataDroppedHalfDuplex;
        NS_LOG_WARN("Dropping DATA: half-duplex node is receiving (state " << m_state << ")");
        break;
    case TX:
        // No break, gNB may transmit multiple times to multiple UEs
        [[fallthrough]];
    case CCA_BUSY:
        NS_LOG_WARN("Start transmitting DATA while in CCA_BUSY state.");
        /* no break */
        [[fallthrough]];
    case IDLE: {
        NS_ASSERT(m_txPsd);

        ChangeState(TX, duration);

        Ptr<NrSpectrumSignalParametersDataFrame> txParams =
            Create<NrSpectrumSignalParametersDataFrame>();
        txParams->duration = duration;
        txParams->txPhy = this->GetObject<SpectrumPhy>();
        txParams->psd = m_txPsd;
        txParams->packetBurst = pb;
        txParams->cellId = GetCellId();
        txParams->ctrlMsgList = ctrlMsgList;
        txParams->rnti = dci->m_rnti;
        txParams->precodingMatrix = dci->m_precMats;

        /* This section is used for trace */
        if (m_isGnb)
        {
            GnbPhyPacketCountParameter traceParam;
            traceParam.m_noBytes = (txParams->packetBurst) ? txParams->packetBurst->GetSize() : 0;
            traceParam.m_cellId = txParams->cellId;
            traceParam.m_isTx = true;
            traceParam.m_subframeno = 0; // TODO extend this

            m_txPacketTraceGnb(traceParam);
        }

        m_txDataTrace(duration);

        if (m_channel)
        {
            m_channel->StartTx(txParams);
        }
        else
        {
            NS_LOG_WARN("Working without channel (i.e., under test)");
        }

        Simulator::Schedule(duration, &NrSpectrumPhy::EndTx, this);
        m_activeTransmissions++;
    }
    break;
    default:
        NS_LOG_FUNCTION(this << "Programming Error. Code should not reach this point");
    }
}

bool
NrSpectrumPhy::IsTransmitting()
{
    return m_state == TX;
}

void
NrSpectrumPhy::StartTxDlControlFrames(const std::list<Ptr<NrControlMessage>>& ctrlMsgList,
                                      const Time& duration)
{
    NS_LOG_FUNCTION(this << duration.As(Time::S));
    NS_LOG_LOGIC(this << " state: " << m_state);

    switch (m_state)
    {
    case RX_DATA:
        /* no break */
    case RX_DL_CTRL:
        /* no break */
    case RX_UL_CTRL:
        /* no break*/
    case RX_UL_SRS:
        // NTN patch, same rule as the other transmit paths. A TDD gNB cannot
        // send downlink control while it is receiving on the same carrier; the
        // modelled outcome is that it does not send, not that the simulation
        // stops.
        //
        // This is the site that blocked boundary A6: enabling a real
        // ConstantSpeedPropagationDelayModel on the air interface, so the
        // service-link slant is borne by the radio rather than folded into the
        // backhaul, made the downlink control of one slot overlap the uplink
        // reception of another once the slant exceeded a few hundred kilometres.
        //
        // Counted separately from uplink control, because a lost downlink
        // control message costs the UE a grant or an acknowledgement and that is
        // a different kind of damage from a lost SRS.
        ++m_dlCtrlDroppedHalfDuplex;
        NS_LOG_WARN("Dropping DL CTRL: half-duplex node is receiving (state " << m_state << ")");
        break;
    case TX:
        NS_FATAL_ERROR("Cannot TX while already TX.");
        break;
    case CCA_BUSY:
        NS_LOG_WARN("Start transmitting DL CTRL while in CCA_BUSY state.");
        /* no break */
    case IDLE: {
        NS_ASSERT(m_txPsd);
        ChangeState(TX, duration);
        Ptr<NrSpectrumSignalParametersDlCtrlFrame> txParams =
            Create<NrSpectrumSignalParametersDlCtrlFrame>();
        txParams->duration = duration;
        txParams->txPhy = GetObject<SpectrumPhy>();
        txParams->psd = m_txPsd;
        txParams->cellId = GetCellId();
        txParams->pss = true;
        txParams->ssbIndex = m_txSsbIndex; // ntn-patch 19
        txParams->ctrlMsgList = ctrlMsgList;

        m_txCtrlTrace(duration);
        if (m_channel)
        {
            m_channel->StartTx(txParams);
        }
        else
        {
            NS_LOG_WARN("Working without channel (i.e., under test)");
        }

        Simulator::Schedule(duration, &NrSpectrumPhy::EndTx, this);
        m_activeTransmissions++;
    }
    }
}

void
NrSpectrumPhy::StartTxCsiRs(uint16_t rnti, uint16_t beamId)
{
    NS_LOG_LOGIC(this << " state: " << m_state);
    // we simulate 1ns signals for CSi-RS during DL CTRL duration,
    // the real overhead is correctly calculated in the TB size
    Time duration = NanoSeconds(1);

    switch (m_state)
    {
    case RX_DATA:
        /* no break */
    case RX_DL_CTRL:
        /* no break */
    case RX_UL_CTRL:
        /* no break*/
    case RX_UL_SRS:
        NS_FATAL_ERROR("Cannot TX while RX.");
        break;
    case TX:
        NS_FATAL_ERROR("Cannot TX while already TX.");
        break;
    case CCA_BUSY:
        NS_LOG_WARN("Start transmitting CSI-RS while in CCA_BUSY state.");
        /* no break */
    case IDLE: {
        NS_ASSERT(m_txPsd);
        Ptr<NrSpectrumSignalParametersCsiRs> csiRs = Create<NrSpectrumSignalParametersCsiRs>();
        csiRs->duration = duration;
        csiRs->txPhy = GetObject<SpectrumPhy>();
        csiRs->psd = m_txPsd;
        csiRs->cellId = GetCellId();
        csiRs->rnti = rnti;
        csiRs->beamId = beamId;

        if (m_channel)
        {
            NS_LOG_DEBUG("gNB with cellId " << GetCellId()
                                            << " transmitting CSI-RS for RNTI:" << csiRs->rnti);
            m_channel->StartTx(csiRs);
        }
        else
        {
            NS_LOG_WARN("Working without channel (i.e., under test)");
        }
    }
    }
}

void
NrSpectrumPhy::StartTxUlControlFrames(const std::list<Ptr<NrControlMessage>>& ctrlMsgList,
                                      const Time& duration)
{
    NS_LOG_FUNCTION(this << duration.As(Time::S));
    NS_LOG_LOGIC(this << " state: " << m_state);

    switch (m_state)
    {
    case RX_DATA:
        /* no break */
    case RX_DL_CTRL:
        /* no break */
    case RX_UL_CTRL:
        /* no break */
    case RX_UL_SRS:
        // NTN patch. A half-duplex UE asked to transmit uplink control while it
        // is receiving does not crash; it does not transmit. TS 38.213 defines
        // the prioritisation, and dropping the lower-priority uplink is the
        // modelled outcome. Aborting here models the ABSENCE of that rule, not a
        // physical impossibility.
        //
        // This matters over NTN specifically. The cell-specific K_offset widens
        // the gap between an uplink grant and the transmission it authorises
        // from about 2 slots to about 13 at 780 km and 30 kHz SCS, and the
        // scheduler does not reserve the target slot when it issues the grant,
        // so across a window that wide it can later allocate a downlink to the
        // same UE in the slot the grant claimed. Terrestrial spacing hides this.
        //
        // The drop is COUNTED, not silent: GetUlCtrlDropCount() reports it, so a
        // run that quietly stopped sending uplink control is visible rather than
        // merely not fatal. A scenario seeing a large count is over-subscribing
        // its uplink, and should say so.
        ++m_ulCtrlDroppedHalfDuplex;
        NS_LOG_WARN("Dropping UL CTRL: half-duplex UE is receiving (state " << m_state << ")");
        break;
    case TX:
        NS_FATAL_ERROR("Cannot TX while already TX.");
        break;
    case CCA_BUSY:
        NS_LOG_WARN("Start transmitting UL CTRL while in CCA_BUSY state");
        /* no break */
    case IDLE: {
        NS_ASSERT(m_txPsd);
        ChangeState(TX, duration);
        Ptr<NrSpectrumSignalParametersUlCtrlFrame> txParams =
            Create<NrSpectrumSignalParametersUlCtrlFrame>();
        txParams->duration = duration;
        txParams->txPhy = GetObject<SpectrumPhy>();
        txParams->psd = m_txPsd;
        txParams->cellId = GetCellId();
        txParams->ctrlMsgList = ctrlMsgList;

        m_txCtrlTrace(duration);
        if (m_channel)
        {
            m_channel->StartTx(txParams);
        }
        else
        {
            NS_LOG_WARN("Working without channel (i.e., under test)");
        }
        Simulator::Schedule(duration, &NrSpectrumPhy::EndTx, this);
        m_activeTransmissions++;
    }
    }
}

void
NrSpectrumPhy::AddDataPowerChunkProcessor(const Ptr<NrChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this << p);
    m_interferenceData->AddRsPowerChunkProcessor(p);
}

void
NrSpectrumPhy::AddDataSinrChunkProcessor(const Ptr<NrChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this);
    m_interferenceData->AddSinrChunkProcessor(p);
}

void
NrSpectrumPhy::AddSrsSinrChunkProcessor(const Ptr<NrChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT_MSG(m_isGnb && m_interferenceSrs,
                  "SRS interference object does not exist or this device is not gNb so the "
                  "function should not be called.");
    m_interferenceSrs->AddSinrChunkProcessor(p);
}

void
NrSpectrumPhy::ReportDlCtrlSinr(const SpectrumValue& sinr)
{
    NS_LOG_FUNCTION(this);
    Ptr<NrUePhy> phy = (DynamicCast<NrUePhy>(m_phy));
    NS_ABORT_MSG_UNLESS(
        phy,
        "This function should only be called for NrSpectrumPhy belonging to NrUEPhy");
    phy->ReportDlCtrlSinr(sinr);
}

void
NrSpectrumPhy::UpdateSrsSinrPerceived(const SpectrumValue& srsSinr)
{
    NS_LOG_FUNCTION(this << srsSinr);
    NS_LOG_INFO("Update SRS SINR perceived with this value: " << srsSinr);

    for (auto& srsCallback : m_srsSinrReportCallback)
    {
        srsCallback(GetCellId(),
                    m_currentSrsRnti,
                    Sum(srsSinr) / (srsSinr.GetSpectrumModel()->GetNumBands()));
    }
}

void
NrSpectrumPhy::UpdateSrsSnrPerceived(const double srsSnr)
{
    NS_LOG_FUNCTION(this << srsSnr);
    NS_LOG_INFO("Update SRS SNR perceived with this value: " << srsSnr);

    for (auto& srsSnrCallback : m_srsSnrReportCallback)
    {
        srsSnrCallback(GetCellId(), m_currentSrsRnti, srsSnr);
    }
}

void
NrSpectrumPhy::AddRsPowerChunkProcessor(const Ptr<NrChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this);
    m_interferenceCtrl->AddRsPowerChunkProcessor(p);
}

void
NrSpectrumPhy::AddDlCtrlSinrChunkProcessor(const Ptr<NrChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this);
    m_interferenceCtrl->AddSinrChunkProcessor(p);
}

void
NrSpectrumPhy::UpdateSinrPerceived(const SpectrumValue& sinr)
{
    NS_LOG_FUNCTION(this << sinr);
    NS_LOG_INFO("Update SINR perceived with this value: " << sinr);
    m_sinrPerceived = sinr;
}

void
NrSpectrumPhy::InstallPhy(const Ptr<NrPhy>& phyModel)
{
    m_phy = phyModel;
}

Ptr<NrPhy>
NrSpectrumPhy::GetPhy() const
{
    return m_phy;
}

void
NrSpectrumPhy::SetAntenna(const Ptr<Object> antenna)
{
    m_antennaPanels.resize(1);
    m_antennaPanels[0] = antenna;
}

void
NrSpectrumPhy::AddPanel(const Ptr<Object> antenna)
{
    m_antennaPanels.emplace_back(antenna);
}

void
NrSpectrumPhy::SetActivePanel(const uint8_t panelIndex)
{
    m_activePanelIndex = panelIndex;
}

Ptr<SpectrumChannel>
NrSpectrumPhy::GetSpectrumChannel() const
{
    return m_channel;
}

Ptr<NrInterference>
NrSpectrumPhy::GetNrInterference() const
{
    NS_LOG_FUNCTION(this);
    return m_interferenceData;
}

void
NrSpectrumPhy::AddExpectedTb(ExpectedTb expectedTb)
{
    NS_LOG_FUNCTION(this);

    if (!IsGnb())
    {
        NS_ASSERT_MSG(m_hasRnti, "Cannot send TB to a UE whose RNTI has not been set");
        NS_ASSERT_MSG(m_rnti == expectedTb.m_rnti,
                      "RNTI of the receiving UE must match the RNTI of the TB");
    }

    auto it = m_transportBlocks.find(expectedTb.m_rnti);
    if (it != m_transportBlocks.end())
    {
        // might be a TB of an unreceived packet (due to high propagation losses)
        m_transportBlocks.erase(it);
    }

    m_transportBlocks.emplace(expectedTb.m_rnti, expectedTb);
    NS_LOG_INFO("Add expected TB for rnti "
                << expectedTb.m_rnti << " size=" << expectedTb.m_tbSize
                << " mcs=" << static_cast<uint32_t>(expectedTb.m_mcs)
                << " symstart=" << static_cast<uint32_t>(expectedTb.m_symStart)
                << " numSym=" << static_cast<uint32_t>(expectedTb.m_numSym));
}

void
NrSpectrumPhy::AddExpectedSrsRnti(uint16_t rnti)
{
    m_currentSrsRnti = rnti;
}

void
NrSpectrumPhy::AddSrsSinrReportCallback(SrsSinrReportCallback callback)
{
    m_srsSinrReportCallback.push_back(callback);
}

void
NrSpectrumPhy::AddSrsSnrReportCallback(SrsSnrReportCallback callback)
{
    m_srsSnrReportCallback.push_back(callback);
}

// private

void
NrSpectrumPhy::StartRxData(const Ptr<NrSpectrumSignalParametersDataFrame>& params)
{
    NS_LOG_FUNCTION(this);

    m_rxDataTrace(m_phy->GetCurrentSfnSf(),
                  params->psd,
                  params->duration,
                  m_phy->GetBwpId(),
                  m_phy->GetCellId());

    switch (m_state)
    {
    case TX:
        if (m_isGnb) // I am gNB. We are here because some of my rebellious UEs is transmitting
                     // at the same time as me. -> invalid state.
        {
            NS_FATAL_ERROR("gNB transmission overlaps in time with UE transmission. CellId:"
                           << params->cellId);
        }
        else // I am UE, and while I am transmitting, someone else also transmits. If we are
             // transmitting on orthogonal TX PSDs then this is most probably valid situation
             // (UEs transmitting to gNB).
        {
            // Sanity check, that we do not transmit on the same RBs; this sanity check will not
            // be the same for sidelink/V2X
            if (Sum((*m_txPsd) * (*params->psd)) != 0)
            {
                // Stale transmission overlap during handover: log and ignore
                // rather than crashing. This can occur when old MAC scheduling
                // state persists during CONNECTED_HANDOVER.
                NS_LOG_WARN("Stale overlapping transmission detected during handover. "
                            "Ignoring overlapping RX. cellId:"
                            << params->cellId);
                return;
            }
        }
        break;
    case RX_DL_CTRL:
        /* no break */
    case RX_UL_CTRL:
        /* no break */
    case RX_UL_SRS:
        NS_FATAL_ERROR("Cannot receive DATA while receiving CTRL.");
        break;
    case CCA_BUSY:
        NS_LOG_INFO("Start receiving DATA while in CCA_BUSY state.");
        /* no break */
    case RX_DATA: // RX_DATA while RX_DATA is possible with OFDMA, i.e. gNB receives from
                  // multiple UEs at the same time
        /* no break */
    case IDLE: {
        // During handover, the UE should only receive signals from its current
        // serving cell. Ignore signals from other cells to prevent the interference
        // model from crashing due to overlapping non-orthogonal signals from
        // source and target gNBs.
        if (!m_isGnb && params->cellId != GetCellId())
        {
            NS_LOG_WARN("NrSpectrumPhy::StartRxData: ignoring signal from cellId:"
                        << params->cellId << " (UE serving cellId:" << GetCellId() << ")");
            return;
        }
        // Only the first reception schedules EndRxData, and the SINR of every simultaneously
        // decoded signal is integrated over that single window, so all of them must be
        // time-aligned. A misaligned signal can arrive when the cell/RNTI identity changes in
        // the middle of an ongoing reception (handover or RLF re-synchronisation): the
        // in-flight reception is not aborted, so the next allocation from the new cell, which
        // generally starts on a different symbol and spans a different number of symbols,
        // reaches this point while a reception is still open. Decline to decode it rather than
        // corrupting the interference window; its power is still accounted for, because
        // AddSignalMimo() has already registered it as interference in StartRx().
        if (!m_rxPacketBurstList.empty() &&
            ((m_firstRxStart != Simulator::Now()) || (m_firstRxDuration != params->duration)))
        {
            NS_LOG_WARN("NrSpectrumPhy::StartRxData: discarding misaligned signal from cellId:"
                        << params->cellId << " rnti:" << params->rnti << " (firstRxStart:"
                        << m_firstRxStart.As(Time::US) << " now:" << Simulator::Now().As(Time::US)
                        << " firstRxDuration:" << m_firstRxDuration.As(Time::US)
                        << " duration:" << params->duration.As(Time::US) << ")");
            // NTN patch: counted, so the drop is visible when logging is compiled out.
            ++m_dataRxDroppedMisaligned;
            return;
        }

        m_interferenceData->StartRxMimo(params);

        if (m_rxPacketBurstList.empty())
        {
            NS_ASSERT(m_state == IDLE || m_state == CCA_BUSY);
            // first transmission, i.e., we're IDLE and we start RX
            m_firstRxStart = Simulator::Now();
            m_firstRxDuration = params->duration;
            NS_LOG_LOGIC(this << " scheduling EndRx with delay " << params->duration.GetSeconds()
                              << "s");

            Simulator::Schedule(params->duration, &NrSpectrumPhy::EndRxData, this);
        }
        else
        {
            NS_ASSERT(m_state == RX_DATA);
            // sanity check: if there are multiple RX events, they
            // should occur at the same time and have the same
            // duration, otherwise the interference calculation
            // won't be correct
            NS_ASSERT((m_firstRxStart == Simulator::Now()) &&
                      (m_firstRxDuration == params->duration));
        }

        ChangeState(RX_DATA, params->duration);

        if (params->packetBurst && !params->packetBurst->GetPackets().empty())
        {
            m_rxPacketBurstList.push_back(params->packetBurst);
        }
        // NS_LOG_DEBUG (this << " insert msgs " << params->ctrlMsgList.size ());
        m_rxControlMessageList.insert(m_rxControlMessageList.end(),
                                      params->ctrlMsgList.begin(),
                                      params->ctrlMsgList.end());

        NS_LOG_LOGIC(this << " numSimultaneousRxEvents = " << m_rxPacketBurstList.size());
    }
    break;
    default:
        NS_FATAL_ERROR("Programming Error: Unknown State");
    }
}

void
NrSpectrumPhy::StartRxDlCtrl(const Ptr<NrSpectrumSignalParametersDlCtrlFrame>& params)
{
    // The current code of this function assumes:
    // that this function is called only when cellId = m_cellId, which means
    // that UE can start to receive DL CTRL only from its own cellId,
    // and CTRL from other cellIds will be ignored
    NS_LOG_FUNCTION(this);
    NS_ASSERT(params->cellId == GetCellId() && !m_isGnb);
    // RDF: method currently supports Downlink control only!
    switch (m_state)
    {
    case TX:
        // NTN patch (07 family): a half-duplex UE that is transmitting does not receive this
        // downlink control. Over NTN the UE's timing-advanced uplink (ntn-patch 27) leaves
        // 2 x slant / c ahead of its downlink frame, so on a TDD carrier it can be on air when
        // a later downlink control arrives. Counted, see GetDlCtrlRxDropCount(); a lost DL CTRL
        // costs the UE a DCI.
        ++m_dlCtrlRxDroppedHalfDuplex;
        NS_LOG_WARN("Dropping received DL CTRL: half-duplex UE is transmitting");
        return;
    case RX_DATA:
        NS_FATAL_ERROR("Cannot RX CTRL while receiving DATA.");
        break;
    case RX_DL_CTRL:
        NS_FATAL_ERROR("Cannot RX DL CTRL while already receiving DL CTRL.");
        break;
    case RX_UL_CTRL:
        /* no break */
    case RX_UL_SRS:
        NS_FATAL_ERROR("UE should never be in RX_UL_CTRL or RX_UL_SRS state.");
        break;
    case CCA_BUSY:
        NS_LOG_INFO("Start receiving CTRL while channel in CCA_BUSY state.");
        /* no break */
    case IDLE: {
        NS_ASSERT(m_rxControlMessageList.empty());
        NS_LOG_LOGIC(this << "receiving DL CTRL from cellId:" << params->cellId
                          << "and scheduling EndRx with delay " << params->duration);
        // store the DCIs
        m_rxControlMessageList = params->ctrlMsgList;
        m_endRxDlCtrlEvent = Simulator::Schedule(params->duration, &NrSpectrumPhy::EndRxCtrl, this);
        ChangeState(RX_DL_CTRL, params->duration);
        break;
    }
    default: {
        NS_FATAL_ERROR("Unknown state.");
        break;
    }
    }
}

bool
NrSpectrumPhy::AbortDlCtrlRxForUplink()
{
    NS_LOG_FUNCTION(this);
    if (m_isGnb || m_state != RX_DL_CTRL || !m_endRxDlCtrlEvent.IsPending())
    {
        return false;
    }
    // ntn-patch 27: a half-duplex UE whose timing-advanced uplink starts while a downlink
    // control is still arriving transmits and gives up that PDCCH occasion (TS 38.213 11.1:
    // a UE scheduled to transmit in flexible symbols does not receive in them). Counted with
    // the other DL CTRL receptions lost to the UE's own transmission.
    m_endRxDlCtrlEvent.Cancel();
    m_interferenceCtrl->EndRx();
    m_rxControlMessageList.clear();
    ++m_dlCtrlRxDroppedHalfDuplex;
    NS_LOG_WARN("Dropping the DL CTRL being received: half-duplex UE starts its uplink");
    ChangeState(IDLE, Seconds(0));
    return true;
}

void
NrSpectrumPhy::StartRxUlCtrl(const Ptr<NrSpectrumSignalParametersUlCtrlFrame>& params)
{
    // The current code of this function assumes:
    // 1) that this function is called only when cellId = m_cellId
    // 2) this function should be only called for gNB, only gNB should enter into reception of
    // UL CTRL signals 3) gNB can receive simultaneously signals from various UEs
    NS_LOG_FUNCTION(this);
    NS_ASSERT(params->cellId == GetCellId() && m_isGnb);
    // RDF: method currently supports Uplink control only!
    switch (m_state)
    {
    case TX: {
        // NTN patch (07 family): a TDD gNB transmitting on this carrier cannot receive the uplink
        // control that arrives now; the modelled outcome is that it is lost, not that the
        // simulation stops. Over NTN without per-UE Timing Advance the UE's uplink control lands
        // one round trip (2 x slant / c, e.g. 4.0 ms = 8 slots at LEO-600, mu=1) after the UE's
        // slot, so it can fall into a downlink slot of the gNB's TDD pattern. COUNTED, see
        // GetUlCtrlRxDropCount(): a run with a large count is missing uplink control (SR, HARQ
        // feedback, CSI) and its KPIs mean something different from a run with zero.
        ++m_ulCtrlRxDroppedHalfDuplex;
        NS_LOG_WARN("Dropping received UL CTRL (" << params->ctrlMsgList.size()
                                                  << " msgs): half-duplex gNB is transmitting");
        return;
    }
    case RX_DATA:
        NS_FATAL_ERROR("Cannot RX UL CTRL while receiving DATA.");
        break;
    case RX_UL_SRS:
        NS_FATAL_ERROR("Cannot start RX UL CTRL while already receiving SRS.");
        break;
    case RX_DL_CTRL:
        NS_FATAL_ERROR("gNB should not be in RX_DL_CTRL state.");
        break;
    case CCA_BUSY:
        NS_LOG_INFO("Start receiving UL CTRL while channel in CCA_BUSY state.");
        /* no break */
    case RX_UL_CTRL:
        /* no break */
    case IDLE: {
        // at the gNB we can receive more UL CTRL signals simultaneously
        if (m_state == IDLE || m_state == CCA_BUSY)
        {
            // first transmission, i.e., we're IDLE and we start RX
            NS_ASSERT(m_rxControlMessageList.empty());
            m_firstRxStart = Simulator::Now();
            m_firstRxDuration = params->duration;
            NS_LOG_LOGIC(this << " scheduling EndRx with delay " << params->duration);
            // store the DCIs
            m_rxControlMessageList = params->ctrlMsgList;
            Simulator::Schedule(params->duration, &NrSpectrumPhy::EndRxCtrl, this);
            ChangeState(RX_UL_CTRL, params->duration);
        }
        else // already in RX_UL_CTRL state, just add new CTRL messages from other UE
        {
            NS_ASSERT((m_firstRxStart == Simulator::Now()) &&
                      (m_firstRxDuration == params->duration));
            m_rxControlMessageList.insert(m_rxControlMessageList.end(),
                                          params->ctrlMsgList.begin(),
                                          params->ctrlMsgList.end());
        }
        break;
    }
    default: {
        NS_FATAL_ERROR("unknown state");
        break;
    }
    }
}

void
NrSpectrumPhy::StartRxSrs(const Ptr<NrSpectrumSignalParametersUlCtrlFrame>& params)
{
    NS_LOG_FUNCTION(this);
    // The current code of this function assumes:
    // 1) that this function is called only when cellId = m_cellId
    // 2) this function should be only called for gNB, only gNB should enter into reception of
    // UL SRS signals 3) SRS should be received only one at a time, otherwise this function
    // should assert 4) CTRL message list contains only one message and that one is SRS CTRL
    // message
    NS_ASSERT(params->cellId == GetCellId() && m_isGnb && m_state != RX_UL_SRS &&
              params->ctrlMsgList.size() == 1 &&
              (*params->ctrlMsgList.begin())->GetMessageType() == NrControlMessage::SRS);

    switch (m_state)
    {
    case TX:
        // NTN patch 07 (ported onto v5.1, whose switch has an explicit TX case ahead of the
        // default branch that carried the counted drop in v3.3): a transmitting TDD gNB does not
        // receive this SRS; counted, see GetSrsDropCount().
        ++m_srsDroppedHalfDuplex;
        NS_LOG_WARN("Dropping SRS reception: half-duplex gNB is transmitting");
        return;
    case RX_DATA:
        NS_FATAL_ERROR("Cannot RX SRS while receiving DATA.");
        break;
    case RX_DL_CTRL:
        NS_FATAL_ERROR("gNB should not be in RX_DL_CTRL state.");
        break;
    case RX_UL_CTRL:
        NS_FATAL_ERROR(
            "gNB should not receive simultaneously non SRS and SRS uplink control signals");
        break;
    case CCA_BUSY:
        NS_LOG_INFO("Start receiving UL SRS while channel in CCA_BUSY state.");
        /* no break */
    case IDLE: {
        // at the gNB we can receive only one SRS at a time, and the only allowed states before
        // starting it are IDLE or BUSY
        m_interferenceSrs->StartRxMimo(params);
        // first transmission, i.e., we're IDLE and we start RX, CTRL message list should be
        // empty
        NS_ASSERT(m_rxControlMessageList.empty());
        m_firstRxStart = Simulator::Now();
        m_firstRxDuration = params->duration;
        NS_LOG_LOGIC(this << " scheduling EndRx for SRS signal reception with delay "
                          << params->duration);
        // store the SRS message in the CTRL message list
        m_rxControlMessageList = params->ctrlMsgList;
        Simulator::Schedule(params->duration, &NrSpectrumPhy::EndRxSrs, this);
        ChangeState(RX_UL_SRS, params->duration);
    }
    break;
    default: {
        // NTN patch, same rule as the transmit paths above. A TDD gNB that is
        // transmitting cannot simultaneously receive an SRS on the same
        // carrier; the modelled outcome is that it does not receive it, not
        // that the simulation stops.
        //
        // Reached over NTN because the cell-specific K_offset widens the
        // grant-to-transmission gap enough that a UE's SRS can arrive while the
        // gNB has begun a downlink it scheduled later. Counted, because an SRS
        // the gNB never heard degrades its channel estimate and that should be
        // visible rather than assumed away. Measured on
        // ntn-cho-full-constellation at 8 UEs over 20 s: single-digit drops
        // against ~144,000 received transport blocks.
        ++m_srsDroppedHalfDuplex;
        NS_LOG_WARN("Dropping SRS reception: node is not IDLE/BUSY (state " << m_state << ")");
        break;
    }
    }
}

uint16_t
NrSpectrumPhy::GetCellId() const
{
    return m_phy->GetCellId();
}

uint16_t
NrSpectrumPhy::GetBwpId() const
{
    return m_phy->GetBwpId();
}

bool
NrSpectrumPhy::IsGnb() const
{
    return m_isGnb;
}

void
NrSpectrumPhy::SetIsGnb(bool isGnb)
{
    m_isGnb = isGnb;
}

void
NrSpectrumPhy::ChangeState(State newState, Time duration)
{
    NS_LOG_LOGIC(this << " change state: " << m_state << " -> " << newState);
    m_state = newState;

    if (newState == RX_DATA || newState == RX_DL_CTRL || newState == RX_UL_CTRL || newState == TX ||
        newState == CCA_BUSY)
    {
        m_channelOccupied(duration);
    }
}

void
NrSpectrumPhy::EndTx()
{
    NS_LOG_FUNCTION(this);

    // In case of OFDMA DL, this function will be called multiple times, after each transmission
    // to a different UE. In the first call to this function, m_state is changed to IDLE.
    NS_ASSERT_MSG(m_state == TX, "In EndTx() but state is not TX; state: " << m_state);
    NS_LOG_DEBUG("Number of active transmissions (before decrement): " << m_activeTransmissions);
    NS_ASSERT_MSG(m_activeTransmissions, "Ending Tx but no active transmissions");
    m_activeTransmissions--;

    // change to BUSY or IDLE mode when this is the end of the last transmission
    if (m_activeTransmissions == 0)
    {
        // if in unlicensed mode check after transmission if we are in IDLE or CCA_BUSY mode
        if (m_unlicensedMode)
        {
            MaybeCcaBusy();
        }
        else
        {
            ChangeState(IDLE, Seconds(0));
        }
    }
}

std::vector<MimoSinrChunk>
NrSpectrumPhy::GetMimoSinrForRnti(uint16_t rnti, uint8_t rank)
{
    // Filter chunks by the RNTI of the expected TB and by the cell they were received from.
    // For DL, this step selects only the RX signals that were sent towards this UE. For UL, it
    // selects only signals that were sent from the UE that is currently being decoded.
    //
    // The cell must be part of the match: RNTIs are allocated per cell and reused, so after a
    // handover a chunk measured against the previous cell can carry the same RNTI as a
    // transport block now expected from the new one. Averaging those together mixes unrelated
    // signals, and because the two cells may have granted different ranks it also produces a
    // SINR matrix whose row count disagrees with the expected rank.
    std::vector<MimoSinrChunk> res;
    for (const auto& chunk : m_mimoSinrPerceived)
    {
        if (chunk.rnti == rnti && chunk.cellId == GetCellId())
        {
            res.emplace_back(chunk);
        }
    }
    if (res.empty())
    {
        // No received signal found, create all-zero SINR matrix with minimum duration
        NS_LOG_WARN("Did not find any SINR matrix matching the current UE's RNTI "
                    << rnti << " and cellId " << GetCellId());
        auto sinrMat = NrSinrMatrix{rank, m_rxSpectrumModel->GetNumBands()};
        auto dur = NanoSeconds(1);
        res.emplace_back(MimoSinrChunk{sinrMat, rnti, GetCellId(), dur});
    }
    return res;
}

void
TransportBlockInfo::UpdatePerceivedSinr(const SpectrumValue& perceivedSinr,
                                        const std::vector<int>& rbMap)
{
    m_sinrAvg = 0.0;
    m_sinrMin = 99999999999;
    for (const auto& rbIndex : rbMap)
    {
        m_sinrAvg += perceivedSinr.ValuesAt(rbIndex);
        if (perceivedSinr.ValuesAt(rbIndex) < m_sinrMin)
        {
            m_sinrMin = perceivedSinr.ValuesAt(rbIndex);
        }
    }

    m_sinrAvg = m_sinrAvg / rbMap.size();

    NS_LOG_INFO("Finishing RX, sinrAvg=" << m_sinrAvg << " sinrMin=" << m_sinrMin
                                         << " SinrAvg (dB) " << 10 * log(m_sinrAvg) / log(10));
}

void
NrSpectrumPhy::CheckTransportBlockCorruptionStatus()
{
    for (auto& tbIt : m_transportBlocks)
    {
        auto rnti = tbIt.first;
        auto& tbInfo = tbIt.second;

        tbInfo.UpdatePerceivedSinr(m_sinrPerceived, tbInfo.m_expected.m_rbBitmap);

        if ((!m_dataErrorModelEnabled) || (m_rxPacketBurstList.empty()))
        {
            continue;
        }

        // A new transmission (NDI set) must not soft-combine with history left
        // on this HARQ process by an earlier corrupted transport block. Such
        // history can survive process reuse when the retransmission chain ends
        // without a successful reception (e.g. the chain reaches MaxHarqReTx
        // and is released, or HARQ retransmissions are disabled), so clearing
        // it here on NDI = 1 is what guarantees a fresh transport block starts
        // from an empty soft buffer.
        if (tbInfo.m_expected.m_ndi == 1)
        {
            if (tbInfo.m_expected.m_isDownlink)
            {
                m_harqPhyModule.ResetDlHarqProcessStatus(rnti, tbInfo.m_expected.m_harqProcessId);
            }
            else
            {
                m_harqPhyModule.ResetUlHarqProcessStatus(rnti, tbInfo.m_expected.m_harqProcessId);
            }
        }

        const NrErrorModel::NrErrorModelHistory& harqInfoList =
            m_harqPhyModule.GetHarqProcessInfoDlUl(tbInfo.m_expected.m_isDownlink,
                                                   rnti,
                                                   tbInfo.m_expected.m_harqProcessId);

        NS_ABORT_MSG_IF(!m_errorModelType.IsChildOf(NrErrorModel::GetTypeId()),
                        "The error model must be a child of NrErrorModel");

        if (!m_errorModel)
        {
            ObjectFactory emFactory;
            emFactory.SetTypeId(m_errorModelType);
            m_errorModel = DynamicCast<NrErrorModel>(emFactory.Create());
            NS_ABORT_IF(m_errorModel == nullptr);
        }

        // Output is the output of the error model. From the TBLER we decide
        // if the entire TB is corrupted or not

        if (!m_mimoSinrPerceived.empty())
        {
            // The received signal information supports MIMO
            const auto& expectedTb = tbInfo.m_expected;
            auto sinrChunks = GetMimoSinrForRnti(expectedTb.m_rnti, expectedTb.m_rank);
            NS_ASSERT(!sinrChunks.empty());

            // Report the SINR the error model decodes with, i.e. the per-layer post-equalization
            // SINR, instead of the SISO SINR computed from the received PSD
            tbInfo.UpdatePerceivedSinr(
                m_errorModel->ComputeAvgSinrMimo(sinrChunks).GetVectorizedSpecVal(),
                m_errorModel->CreateVectorizedRbMap(expectedTb.m_rbBitmap, expectedTb.m_rank));

            tbInfo.m_outputOfEM = m_errorModel->GetTbDecodificationStatsMimo(sinrChunks,
                                                                             expectedTb.m_rbBitmap,
                                                                             expectedTb.m_tbSize,
                                                                             expectedTb.m_mcs,
                                                                             expectedTb.m_rank,
                                                                             harqInfoList);
        }
        else
        {
            // SISO code, required only when there is no NrMimoChunkProcessor
            // TODO: change nr-uplink-power-control-test to create a 3gpp channel, and remove this
            // code
            tbInfo.m_outputOfEM =
                m_errorModel->GetTbDecodificationStats(m_sinrPerceived,
                                                       tbInfo.m_expected.m_rbBitmap,
                                                       tbInfo.m_expected.m_tbSize,
                                                       tbInfo.m_expected.m_mcs,
                                                       harqInfoList);
        }

        tbInfo.m_isCorrupted = m_random->GetValue() <= tbInfo.m_outputOfEM->m_tbler;

        if (tbInfo.m_isCorrupted)
        {
            NS_LOG_INFO(
                "RNTI " << rnti << " processId " << +tbInfo.m_expected.m_harqProcessId << " size "
                        << tbInfo.m_expected.m_tbSize << " mcs "
                        << (uint32_t)tbInfo.m_expected.m_mcs << "rank" << +tbInfo.m_expected.m_rank
                        << " bitmap " << tbInfo.m_expected.m_rbBitmap.size()
                        << " rv from MAC: " << +tbInfo.m_expected.m_rv
                        << " elements in the history: " << harqInfoList.size() << " TBLER "
                        << tbInfo.m_outputOfEM->m_tbler << " corrupted " << tbInfo.m_isCorrupted);
        }
    }
}

void
NrSpectrumPhy::SendUlHarqFeedback(uint16_t rnti, TransportBlockInfo& tbInfo)
{
    // Generate the feedback
    UlHarqInfo harqUlInfo;
    harqUlInfo.m_rnti = rnti;
    harqUlInfo.m_tpc = 0;
    harqUlInfo.m_harqProcessId = tbInfo.m_expected.m_harqProcessId;
    harqUlInfo.m_numRetx = tbInfo.m_expected.m_rv;
    if (tbInfo.m_isCorrupted)
    {
        harqUlInfo.m_receptionStatus = UlHarqInfo::NotOk;
    }
    else
    {
        harqUlInfo.m_receptionStatus = UlHarqInfo::Ok;
    }

    // Send the feedback
    m_phyUlHarqFeedbackCallback(harqUlInfo);

    // Arrange the history
    if (!tbInfo.m_isCorrupted)
    {
        m_harqPhyModule.ResetUlHarqProcessStatus(rnti, tbInfo.m_expected.m_harqProcessId);
    }
    else
    {
        m_harqPhyModule.UpdateUlHarqProcessStatus(rnti,
                                                  tbInfo.m_expected.m_harqProcessId,
                                                  tbInfo.m_outputOfEM);
    }
}

DlHarqInfo
NrSpectrumPhy::SendDlHarqFeedback(uint16_t rnti, TransportBlockInfo& tbInfo)
{
    // Generate the feedback
    DlHarqInfo harqDlInfo;
    harqDlInfo.m_rnti = rnti;
    harqDlInfo.m_harqProcessId = tbInfo.m_expected.m_harqProcessId;
    harqDlInfo.m_numRetx = tbInfo.m_expected.m_rv;
    harqDlInfo.m_bwpIndex = GetBwpId();
    if (tbInfo.m_isCorrupted)
    {
        harqDlInfo.m_harqStatus = DlHarqInfo::NACK;
    }
    else
    {
        harqDlInfo.m_harqStatus = DlHarqInfo::ACK;
    }

    // Send the feedback
    m_phyDlHarqFeedbackCallback(harqDlInfo);

    // Arrange the history
    if (!tbInfo.m_isCorrupted)
    {
        NS_LOG_DEBUG("Reset Dl process: " << +tbInfo.m_expected.m_harqProcessId << " for RNTI "
                                          << rnti);
        m_harqPhyModule.ResetDlHarqProcessStatus(rnti, tbInfo.m_expected.m_harqProcessId);
    }
    else
    {
        NS_LOG_DEBUG("Update Dl process: " << +tbInfo.m_expected.m_harqProcessId << " for RNTI "
                                           << rnti);
        m_harqPhyModule.UpdateDlHarqProcessStatus(rnti,
                                                  tbInfo.m_expected.m_harqProcessId,
                                                  tbInfo.m_outputOfEM);
    }
    return harqDlInfo;
}

void
NrSpectrumPhy::ProcessReceivedPacketBurst()
{
    NS_LOG_FUNCTION(this);
    Ptr<NrGnbNetDevice> gnbRx = DynamicCast<NrGnbNetDevice>(GetDevice());
    Ptr<NrUeNetDevice> ueRx = DynamicCast<NrUeNetDevice>(GetDevice());
    std::map<uint16_t, DlHarqInfo> harqDlInfoMap;
    for (auto packetBurst : m_rxPacketBurstList)
    {
        for (auto packet : packetBurst->GetPackets())
        {
            if (packet->GetSize() == 0)
            {
                continue;
            }

            NrRadioBearerTag bearerTag;
            if (!packet->PeekPacketTag(bearerTag))
            {
                NS_FATAL_ERROR("No radio bearer tag found");
            }
            uint16_t rnti = bearerTag.GetRnti();

            auto itTb = m_transportBlocks.find(rnti);
            if (itTb == m_transportBlocks.end())
            {
                // Packet for other device...
                // NTN patch: a gNB has no "other device" on the uplink of its own cell, so a
                // PUSCH without an expected TB is a lost transmission (it arrived outside the
                // slot it was granted for). Count it.
                if (gnbRx)
                {
                    ++m_ulDataRxNoExpectedTb;
                }
                continue;
            }
            auto& tbInfo = itTb->second;

            if (!tbInfo.m_isCorrupted)
            {
                // ntn-patch 16: the gNB scheduled this PUSCH, so it knows the
                // M_RB a PHR MAC CE on it refers to (TS 38.213 7.7.1).
                if (gnbRx && bearerTag.GetLcid() == NrMacHeaderFsUl::SINGLE_ENTRY_PHR)
                {
                    NrPuschAllocationTag allocTag(
                        static_cast<uint16_t>(tbInfo.m_expected.m_rbBitmap.size()));
                    packet->AddPacketTag(allocTag);
                }
                m_phyRxDataEndOkCallback(packet);
            }
            else
            {
                NS_LOG_INFO("TB failed");
            }

            if (gnbRx)
            {
                RxPacketTraceParams traceParams(tbInfo,
                                                m_dataErrorModelEnabled,
                                                rnti,
                                                gnbRx->GetCellId(),
                                                GetBwpId(),
                                                255);
                m_rxPacketTraceGnb(traceParams);
            }
            else if (ueRx)
            {
                Ptr<NrUePhy> phy = (DynamicCast<NrUePhy>(m_phy));
                uint8_t cqi = phy->ComputeCqi(m_sinrPerceived);
                RxPacketTraceParams traceParams(tbInfo,
                                                m_dataErrorModelEnabled,
                                                rnti,
                                                ueRx->GetCellId(),
                                                GetBwpId(),
                                                cqi);
                m_rxPacketTraceUe(traceParams);

                if (m_enableDlDataPathlossTrace)
                {
                    m_dlDataPathlossTrace(GetCellId(),
                                          GetBwpId(),
                                          GetMobility()->GetObject<Node>()->GetId(),
                                          m_dlDataPathloss,
                                          cqi);
                }
            }

            // send HARQ feedback (if not already done for this TB)
            if (!tbInfo.m_harqFeedbackSent)
            {
                tbInfo.m_harqFeedbackSent = true;
                if (tbInfo.m_expected.m_isDownlink) // DL TB
                {
                    NS_ASSERT(harqDlInfoMap.find(rnti) == harqDlInfoMap.end());
                    auto harqDlInfo = SendDlHarqFeedback(rnti, tbInfo);
                    harqDlInfoMap.insert(std::make_pair(rnti, harqDlInfo));
                }
                else
                {
                    SendUlHarqFeedback(rnti, tbInfo);
                }
            }
        }
    }
}

void
NrSpectrumPhy::EndRxData()
{
    NS_LOG_FUNCTION(this);
    m_interferenceData->EndRx();

    NS_ASSERT(m_state == RX_DATA);

    // check if transport blocks are corrupted
    CheckTransportBlockCorruptionStatus();

    // trace packet bursts, then receive non-corrupted and send harq feedback
    ProcessReceivedPacketBurst();

    // forward control messages of this frame to NrPhy
    if (!m_rxControlMessageList.empty() && m_phyRxCtrlEndOkCallback)
    {
        m_phyRxCtrlEndOkCallback(m_rxControlMessageList, GetBwpId());
    }

    // if in unlicensed mode check after reception if the state should be
    // changed to IDLE or CCA_BUSY
    if (m_unlicensedMode)
    {
        MaybeCcaBusy();
    }
    else
    {
        ChangeState(IDLE, Seconds(0));
    }

    m_rxPacketBurstList.clear();
    m_transportBlocks.clear();
    m_rxControlMessageList.clear();
}

void
NrSpectrumPhy::EndRxCtrl()
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT(m_state == RX_DL_CTRL || m_state == RX_UL_CTRL);

    m_interferenceCtrl->EndRx();

    // control error model not supported
    // forward control messages of this frame to NrPhy
    if (!m_rxControlMessageList.empty())
    {
        if (m_phyRxCtrlEndOkCallback)
        {
            m_phyRxCtrlEndOkCallback(m_rxControlMessageList, GetNrPhy()->DoGetArfcn());
        }
    }

    // if in unlicensed mode check after reception if we are in IDLE or CCA_BUSY mode
    if (m_unlicensedMode)
    {
        MaybeCcaBusy();
    }
    else
    {
        ChangeState(IDLE, Seconds(0));
    }

    m_rxControlMessageList.clear();
}

void
NrSpectrumPhy::EndRxSrs()
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT(m_state == RX_UL_SRS && m_rxControlMessageList.size() == 1);

    // notify interference calculator that the reception of SRS is finished,
    // so that chunk processors can be notified to calculate SINR, and if other
    // processor is registered
    m_interferenceSrs->EndRx();

    if (m_phyRxCtrlEndOkCallback)
    {
        m_phyRxCtrlEndOkCallback(m_rxControlMessageList, GetBwpId());
    }

    // if in unlicensed mode check after reception if we are in IDLE or CCA_BUSY mode
    if (m_unlicensedMode)
    {
        MaybeCcaBusy();
    }
    else
    {
        ChangeState(IDLE, Seconds(0));
    }

    m_rxControlMessageList.clear();
}

void
NrSpectrumPhy::MaybeCcaBusy()
{
    NS_LOG_FUNCTION(this);
    Time delayUntilCcaEnd = m_interferenceData->GetEnergyDuration(m_ccaMode1ThresholdW);
    if (!delayUntilCcaEnd.IsZero())
    {
        NS_LOG_DEBUG("Channel detected BUSY for:" << delayUntilCcaEnd << " ns.");

        ChangeState(CCA_BUSY, delayUntilCcaEnd);

        // check if with the new energy the channel will be for longer time in CCA_BUSY
        if (m_busyTimeEnds < Simulator::Now() + delayUntilCcaEnd)
        {
            m_busyTimeEnds = Simulator::Now() + delayUntilCcaEnd;

            if (m_checkIfIsIdleEvent.IsPending())
            {
                m_checkIfIsIdleEvent.Cancel();
            }

            NS_LOG_DEBUG("Check if still BUSY in:" << delayUntilCcaEnd
                                                   << " us, and that is at "
                                                      " time:"
                                                   << Simulator::Now() + delayUntilCcaEnd
                                                   << " and current time is:" << Simulator::Now());

            m_checkIfIsIdleEvent =
                Simulator::Schedule(delayUntilCcaEnd, &NrSpectrumPhy::CheckIfStillBusy, this);
        }
    }
    else
    {
        NS_ABORT_MSG_IF(m_checkIfIsIdleEvent.IsPending(),
                        "Unexpected state: returning to IDLE while there is an event "
                        "running that should switch from CCA_BUSY to IDLE ?!");
        NS_LOG_DEBUG("Channel detected IDLE after being in: " << m_state << " state.");
        ChangeState(IDLE, Seconds(0));
    }
}

void
NrSpectrumPhy::CheckIfStillBusy()
{
    NS_LOG_FUNCTION(this);
    NS_ABORT_MSG_IF(m_state == IDLE, "This function should not be called when in IDLE state.");
    // If in state of RX/TX do not switch to CCA_BUSY until RX/TX is finished.
    // When RX/TX finishes, check if the channel is still busy.
    if (m_state == CCA_BUSY)
    {
        MaybeCcaBusy();
    }
    else // RX_DL_CTRL, RX_UL_CTRL, RX_DATA, TX
    {
        Time delayUntilCcaEnd = m_interferenceData->GetEnergyDuration(m_ccaMode1ThresholdW);

        if (delayUntilCcaEnd.IsZero())
        {
            NS_LOG_INFO(" Channel found IDLE as expected.");
        }
        else
        {
            NS_LOG_INFO(" Wait while channel BUSY for: " << delayUntilCcaEnd << " ns.");
        }
    }
}

bool
NrSpectrumPhy::IsOnlySrs(const std::list<Ptr<NrControlMessage>>& ctrlMsgList)
{
    NS_ASSERT_MSG(!ctrlMsgList.empty(), "Passed an empty uplink control list");

    return ctrlMsgList.size() == 1 &&
           (*ctrlMsgList.begin())->GetMessageType() == NrControlMessage::SRS;
}

void
NrSpectrumPhy::ReportWbDlDataSnrPerceived(const double dlDataSnr)
{
    NS_LOG_FUNCTION(this << dlDataSnr);

    Ptr<NrUeNetDevice> ueNetDevice = DynamicCast<NrUeNetDevice>(GetDevice());

    m_dlDataSnrTrace(m_phy->GetCurrentSfnSf(),
                     m_phy->GetCellId(),
                     m_phy->GetBwpId(),
                     ueNetDevice->GetImsi(),
                     dlDataSnr);
}

int64_t
NrSpectrumPhy::AssignStreams(int64_t stream)
{
    NS_LOG_FUNCTION(this << stream);
    m_random->SetStream(stream);
    return 1;
}

void
NrSpectrumPhy::UpdateMimoSinrPerceived(const std::vector<MimoSinrChunk>& mimoChunks)
{
    m_mimoSinrPerceived = mimoChunks;
}

void
NrSpectrumPhy::AddDataMimoChunkProcessor(const Ptr<NrMimoChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this);
    m_interferenceData->AddMimoChunkProcessor(p);
}

void
NrSpectrumPhy::AddCsiRsMimoChunkProcessor(const Ptr<NrMimoChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this);
    m_interferenceCsiRs->AddMimoChunkProcessor(p);
}

void
NrSpectrumPhy::AddCsiImMimoChunkProcessor(const Ptr<NrMimoChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this);
    m_interferenceCsiIm->AddMimoChunkProcessor(p);
}

void
NrSpectrumPhy::StartRxCsiRs(const Ptr<NrSpectrumSignalParametersCsiRs>& csiRsParams)
{
    // TODO extend in future to support a predefined set of beams
    // A UE without an RNTI (not connected yet) is not the target of any CSI-RS
    if (m_rnti != 0 && csiRsParams->rnti == m_rnti)
    {
        // add this signal to all the signals
        m_interferenceCsiRs->AddSignalMimo(csiRsParams, csiRsParams->duration);
        // declare the start of the reception of the CSI-RS signal
        m_interferenceCsiRs->StartRxMimo(csiRsParams);
        // declare the end of the reception of the CSI-RS signal
        Simulator::Schedule(csiRsParams->duration, &NrInterference::EndRx, m_interferenceCsiRs);

        // Check after the DL control, which tells whether the UE is scheduled in
        // this slot; with a propagation delay, the CSI-RS sent at the end of the
        // DL control arrives after the control ended on the UE timeline
        Simulator::Schedule(std::max(m_ctrlEndTime - Simulator::Now(), Time(0)) + NanoSeconds(2),
                            &NrSpectrumPhy::CheckIfCsiImNeeded,
                            this,
                            csiRsParams);
    }
}

void
NrSpectrumPhy::CheckIfCsiImNeeded(const Ptr<NrSpectrumSignalParametersCsiRs>& csiRsParams)
{
    NS_LOG_FUNCTION(this);

    // The UE may have changed its bandwidth, and so its spectrum model, since it received
    // the CSI-RS, for example when it connects to a cell; that CSI-RS is then stale
    if (csiRsParams->psd->GetSpectrumModel() != m_rxSpectrumModel)
    {
        NS_LOG_DEBUG("Ignoring a CSI-RS received before a bandwidth change");
        return;
    }

    Ptr<NrUePhy> nrUePhy = DynamicCast<NrUePhy>(m_phy);
    bool pdschCsiEnabled = nrUePhy->GetCsiFeedbackType() & CsiFeedbackFlag::CQI_PDSCH_MIMO;

    // CSI-IM enabled
    if (m_interferenceCsiIm->IsChunkProcessorSet())
    {
        // Schedule only CSI-IM if either PDSCH is disabled, or it is enabled but the UE is not
        // scheduled in this slot
        if ((!pdschCsiEnabled) || (pdschCsiEnabled && !IsUeScheduled()))
        {
            ScheduleCsiIm(csiRsParams);
        }
    }
    else // CSI-IM not enabled
    {
        // if CSI-IM and PDSCH are both disable, generate CSI based on CSI-RS
        if (!pdschCsiEnabled)
        {
            nrUePhy->GenerateCsiRsCqi();
        }
        // else CSI will be generated once PDSCH is being received
    }
}

void
NrSpectrumPhy::ScheduleCsiIm(Ptr<SpectrumSignalParameters> csiRsParams) const
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT(m_interferenceCsiIm);
    // add fake signal to trigger NrInterference calculation for the duration of the fake CSI-IM
    // signal, simulating device wake-up triggered by CSI-RS for interference measurement of channel
    Ptr<SpectrumSignalParameters> fakeCsiImSignal = Create<SpectrumSignalParameters>();
    fakeCsiImSignal->duration =
        m_phy->GetSymbolPeriod() * (DynamicCast<NrUePhy>(m_phy))->GetCsiImDuration();
    fakeCsiImSignal->psd = csiRsParams->psd;
    fakeCsiImSignal->spectrumChannelMatrix = csiRsParams->spectrumChannelMatrix;
    m_interferenceCsiIm->AddSignalMimo(fakeCsiImSignal, fakeCsiImSignal->duration);
    m_interferenceCsiIm->StartRxMimo(fakeCsiImSignal);
    // schedule NrInterference event when CSI-IM ends to calculate pass the CSI-IM interference
    // to the corresponding callback function
    Simulator::Schedule(fakeCsiImSignal->duration, &NrInterference::EndRx, m_interferenceCsiIm);
}

bool
NrSpectrumPhy::IsUeScheduled() const
{
    return m_transportBlocks.contains(m_rnti);
}

void
NrSpectrumPhy::AddExpectedDlCtrlEnd(Time ctrlEndTime)
{
    m_ctrlEndTime = ctrlEndTime;
}

} // namespace ns3
