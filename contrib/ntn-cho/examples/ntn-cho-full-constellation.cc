/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-only
 * Author: Muhammad Uzair
 *
 * Full Constellation NTN-CHO Simulation (v3 — REAL plane)
 *
 * v3 replaces the v2 self-contained formula simulator (circular-orbit
 * propagation + closed-form RSRP/SINR link budget + coin-flip HO failure +
 * synthetic TTE) with the REAL NTN mobility architecture, sourcing EVERY
 * headline KPI from the measured plane and the real CHO state machine:
 *
 *   - Satellites: Kepler+J2-secular propagated Walker-Delta orbits
 *     (ntn-constellation Sgp4MobilityModel; full Vallado SGP4 available via
 *     SetUseVallado) — serving + candidate shell, real pass dynamics.
 *   - UEs: 3GPP TR 38.811 §6.1.1.1 class mobility (NtnTr38811MobilityModel,
 *     ECEF) as REAL ns-3 nodes on the serving cell.
 *   - Radio: real NR NTN cells (NtnRealStackHelper; 5G-LENA nr FR1 by
 *     default, mmwave FR2 with --radio=mmwave: SpectrumPhy + MAC + HARQ +
 *     RLC/PDCP + RRC + core). Serving SINR / throughput / delay are MEASURED
 *     off the PHY; the candidate SINR is the candidate cell's own measured
 *     value when there is one, else the reported RSRP difference, else the
 *     measured serving SINR corrected by the live Friis slant ratio
 *     20*log10(servSlant/candSlant).
 *   - Scope: ONE serving satellite plus --numCandidates in-plane neighbours
 *     on the approaching side (default 2), not a whole constellation, and only
 *     UE 0 runs a CHO, decided on a 5 s tick. The other UEs are served and
 *     measured but make no CHO decision.
 *   - Decision: the real NtnChoAlgorithm (TTE-aware / D1 / D2 / T1 / A3 /
 *     elevation / TA) decides every handover via EvaluateConditions() +
 *     SelectBestCandidate() / ExecuteHandover(); interruption/RACH come from
 *     GetMechanismStats(). Here "time"/T1 runs the serving time-to-exit
 *     fallback (no absolute t1-Threshold is configured) and "location"/D1
 *     measures against the moving beam center (no fixed reference locations). Baselines SelectBaselineA3 /
 *     SelectBaselineLocationOnly are exercised via --algorithm.
 *   - Auxiliary ephemeris/TTE oracle: NtnChoHelper::SetupConstellation builds
 *     NtnOrbitPredictor + NtnTteEstimator + NtnMeasurementModel over real
 *     SatSGP4 sats + geo-33E antenna patterns; ComputeBatchTte feeds the
 *     tte_computations.csv column and the algorithm candidate ranking. This
 *     pipeline is auxiliary ONLY (its SINR is closed-form thermal-noise) — the
 *     headline SINR is always the measured PHY value.
 *
 * Output CSVs: handover_events / measurements / tte_computations /
 * kpi_timeseries / kpi_summary + GeoJSON; every value comes from the real
 * plane / real algorithm, and a value that was not measured is an empty field
 * (null in GeoJSON). In measurements.csv each row is UE i against its own
 * serving cell and satellite: sinr_dB is the measured PHY value, rsrp_dBm the
 * TS 38.215 per-RE SS-RSRP (UE report, else derived from the measured SINR
 * and noise floor), path_loss_dB the free-space loss FSPL(slant, fc), eirp_dBm
 * the configured satellite EIRP (this column was mislabelled antenna_gain_dB),
 * doppler_Hz the radial velocity of the UE's own serving satellite. In
 * tte_computations.csv a time-to-exit saturated at the look-ahead horizon is
 * empty and flagged in tte_saturated.
 *
 *   ./ns3 run "ntn-cho-full-constellation --simTime=120 --numUes=6 \
 *       --algorithm=tte-aware --outputDir=/tmp/ntn-cho"
 */

#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/ntn-cho-algorithm.h"
#include "ns3/ntn-cho-helper.h"
#include "ns3/ntn-measurement-model.h"
#include "ns3/ntn-ho-kpi-recorder.h"
#include "ntn-cho-measured-inputs.h"
#include "ns3/ntn-real-stack-helper.h"
#include "ns3/ntn-scene-recorder.h"
#include "ns3/ntn-tr38811-mobility-model.h"
#include "ns3/sgp4-mobility-model.h"
#include "ns3/walker-constellation.h"

// libsatellite: SGP4 sats + antenna-pattern recipe for the auxiliary predictor.
#include "ns3/geo-coordinate.h"
#include "ns3/satellite-antenna-gain-pattern-container.h"
#include "ns3/satellite-constant-position-mobility-model.h"
#include "ns3/satellite-env-variables.h"
#include "ns3/singleton.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

using namespace ns3;
using ns3::ntncon::Sgp4MobilityModel;
using ns3::ntncon::WalkerConfig;
using ns3::ntncon::WalkerConstellation;

NS_LOG_COMPONENT_DEFINE("NtnChoFullConstellationV3");

namespace
{
// ---- Globals for the per-second CHO/measurement tick on the real queue ----
NtnRealStackHelper* g_rs = nullptr;
// Wave 2 M1 options (defaults keep the earlier decision inputs).
bool g_measRrc = false;               // --measSource=rrc: per-UE reports, CHO sole owner
Ptr<NtnHoKpiRecorder> g_hoRec;        // --measuredHoKpi=1
// CHO-3: handover outcomes as reported by the RRC, not asserted by the model.
// GetHandoverCount() counts NrGnbRrc HandoverEndOk completions.
uint32_t g_hoCompletionsSeen = 0;
// A20: a handover's verdict cannot be read on the statement that requests it.
// TriggerHandover issues an RRC reconfiguration-with-sync and GetHandoverCount
// counts HandoverEndOk, which cannot have arrived yet, so the old synchronous
// check made success false by construction (and the version before it hardcoded
// true, making it 100 percent by construction). The verdict is now resolved on
// the following decision tick, by which time a completion has had a full tick to
// arrive and can be attributed to the request that caused it.
bool g_hoPending = false;
bool g_hoPendingRequested = false;
std::string g_hoPendingPrefix;  // event row up to the success column
std::string g_hoPendingSuffix;  // event row after the ping-pong column
bool g_hoPendingIsPP = false;
// A20b: the verdict comes from the RRC's own HandoverEndOk for the TARGET cell,
// which is the pattern ntn-cho-real-stack already used. A cumulative counter
// only says "some handover finished"; the trace says which one.
uint16_t g_hoPendingTarget = 0;
bool g_hoPendingCompleted = false;
bool g_lastActuationAccepted = false;
std::string g_hoPendingGeoPre;   // geojson feature up to the success value
std::string g_hoPendingGeoPost;  // geojson feature after it
Ptr<NtnChoAlgorithm> g_cho;
Ptr<NtnChoHelper> g_choHelper;
Ptr<NtnOrbitPredictor> g_orbit;
Ptr<NtnTteEstimator> g_tte;

std::vector<Ptr<NtnTr38811MobilityModel>> g_ueModels;
std::vector<Ptr<Sgp4MobilityModel>> g_candSats; // candidate-cell satellites
Ptr<Sgp4MobilityModel> g_servSat;

std::string g_algorithm = "tte-aware";
double g_qualityTh = -3.0;
double g_leoAltM = 780000.0; // CHO-2b: shell altitude, for the elevation-derived gain threshold
double g_tteMinimum = 20.0;
double g_simTime = 120.0;
double g_dt = 1.0;
double g_d1Threshold = 50000.0;

// Every real cell of the scenario: [0] is the cell UE 0 starts on, [k + 1] is
// candidate k. ChoTick picks the entry the radio currently serves UE 0 from.
struct CellRef
{
    uint16_t cellId;            // real gNB cell id
    Ptr<Sgp4MobilityModel> sat; // its satellite
    uint32_t predId;            // satellite id in the orbit predictor
    uint32_t labelSatId;        // satellite id written to the CSVs
    uint32_t beamId;            // beam id registered with the CHO algorithm
};
std::vector<CellRef> g_cells;
bool g_d1Gated = false; // the selected trigger gates on the D1 condition

uint16_t g_servingCellId = 0;
std::vector<uint16_t> g_candCellIds;
uint16_t g_serving = 0;
uint32_t g_servSatId = 0;                 // logical sat id of serving cell
std::vector<uint32_t> g_candSatIds;       // logical sat ids of candidate cells
std::vector<uint32_t> g_candBeamIds;      // aux geo-33E beam id per candidate (TTE oracle)
// Fixed reference position inside the geo-33E antenna-pattern footprint for the
// AUXILIARY TTE/ephemeris oracle (same as the test fixture). The oracle's
// geometry is GEO-pattern-bound and offline; headline geometry/SINR come from
// the live Kepler+J2 sats + measured PHY, not from this reference.
const GeoCoordinate kAuxRefPos(49.75, 3.75, 0.0);

uint32_t g_totalHos = 0;
uint32_t g_admitTicks = 0; // decision ticks where the algorithm admitted a candidate
double g_minServElevDeg = 1e9; // lowest serving elevation seen, for the D1 sizing hint
uint32_t g_successHos = 0;
uint32_t g_failedHos = 0;
uint32_t g_ppCount = 0;
double g_lastHoTime = -1000.0;
uint16_t g_lastSourceCell = 0;
double g_sumServSinr = 0.0;
uint32_t g_sinrSamples = 0;

// Output streams (same schemas as v2).
std::ofstream g_hoFile;
std::ofstream g_measFile;
std::ofstream g_tteFile;
std::ofstream g_kpiFile;
std::ofstream g_satTrackFile;
std::ofstream g_ueTrackFile;
std::ofstream g_satGeo, g_ueGeo, g_beamGeo, g_hoGeo;
bool g_fSat = true, g_fUe = true, g_fHo = true, g_fBeam = true;

/// A CSV field: \p v at \p prec decimals, or empty when not measured (NaN).
std::string
CsvOpt(double v, int prec)
{
    if (!std::isfinite(v))
    {
        return std::string();
    }
    std::ostringstream o;
    o << std::fixed << std::setprecision(prec) << v;
    return o.str();
}

/// The same for a GeoJSON property: null when not measured.
std::string
JsonOpt(double v, int prec)
{
    const std::string f = CsvOpt(v, prec);
    return f.empty() ? std::string("null") : f;
}

/// A time-to-exit in seconds, or NaN when it is saturated at the estimator's
/// look-ahead horizon (a floor on the exit time, not an estimate of it).
double
TteOrNan(const NtnTteEstimator::TteResult& r)
{
    if (g_tte && r.tte >= g_tte->GetMaxPredictionWindow())
    {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return r.tte.GetSeconds();
}

/// The cell (and satellite) the radio currently serves UE \p ue from; nullptr
/// while the UE is not attached.
const CellRef*
UeServingCell(uint32_t ue)
{
    const uint16_t cell = g_rs->GetUeServingCellId(ue);
    for (const auto& c : g_cells)
    {
        if (cell != 0 && c.cellId == cell)
        {
            return &c;
        }
    }
    return nullptr;
}

// Map a CHO algorithm/baseline string to a real trigger type.
NtnChoAlgorithm::TriggerType
TriggerFor(const std::string& a)
{
    if (a == "a3" || a == "a3-baseline")
    {
        return NtnChoAlgorithm::TRIGGER_EVENT_A3;
    }
    if (a == "location" || a == "location-baseline" || a == "d1")
    {
        return NtnChoAlgorithm::TRIGGER_LOCATION_D1;
    }
    if (a == "d2")
    {
        return NtnChoAlgorithm::TRIGGER_DISTANCE_D2;
    }
    if (a == "time" || a == "t1")
    {
        return NtnChoAlgorithm::TRIGGER_TIME_T1;
    }
    if (a == "elevation")
    {
        return NtnChoAlgorithm::TRIGGER_ELEVATION;
    }
    // default
    return NtnChoAlgorithm::TRIGGER_TTE_AWARE;
}

// Per-second measured-CHO tick on the real event queue (mirrors real-stack
// ChoTick, scaled to serving + N candidate cells + multi-UE).
void
ChoTick()
{
    const double t = Simulator::Now().GetSeconds();
    if (t >= g_simTime)
    {
        return;
    }

    // UE 0 drives the CHO decision (the served cell's representative UE). All
    // UEs are measured on the same real serving cell.
    const Vector u = g_ueModels[0]->GetPosition(); // TR 38.811 UE, ECEF
    // CHO-25: the measurement belongs to the cell the radio ACTUALLY serves
    // UE 0 from (TS 38.331 5.5.3: Mp is the current PCell). It was always filed
    // under the original serving cell and the geometry always taken from the
    // original serving satellite, so after the first handover the serving and
    // candidate inputs were swapped for the rest of the run.
    const uint16_t radioCell = g_rs->GetUeServingCellId(0);
    size_t att = 0;
    for (size_t i = 0; i < g_cells.size(); ++i)
    {
        if (g_cells[i].cellId == radioCell)
        {
            att = i;
            break;
        }
    }
    const CellRef& serv = g_cells[att];
    const uint16_t attCell = serv.cellId;
    if (radioCell != 0 && radioCell != g_cho->GetServingCellId() &&
        g_cho->GetState() != NtnChoAlgorithm::CHO_EXECUTING)
    {
        // The radio changed cell without a CHO decision (vendored A3): follow it.
        g_cho->SetServingCell(radioCell);
    }
    const Vector sPos = serv.sat->GetPosition();   // Kepler+J2 serving sat, ECEF
    const double servElev = ntngeo::ElevationDeg(u, sPos);
    g_minServElevDeg = std::min(g_minServElevDeg, servElev);
    const double servSlant = ntngeo::SlantRangeM(u, sPos);

    // Serving SINR is MEASURED from the real PHY (UE 0). Under --measSource=rrc
    // on the nr backend it is the linear mean of UE 0's TBs since the previous
    // tick (NtnRealStackHelper::TakeUeSinrWindowMeanDb, continuous across
    // handovers).
    const double servSinr =
        g_measRrc && g_rs->GetRadioBackend() == NtnRealStackHelper::RadioBackend::Nr
            ? g_rs->TakeUeSinrWindowMeanDb(0)
            : g_rs->GetUeRecentSinrDb(0);
    if (std::isnan(servSinr))
    {
        Simulator::Schedule(Seconds(g_dt), &ChoTick);
        return;
    }
    g_sumServSinr += servSinr;
    ++g_sinrSamples;

    g_cho->UpdateServingMeasurement(servSinr);
    // Beam-gain input: the orbit predictor's analytic TR 38.811 6.4.1 beam
    // (TR 38.821 Set-1 peak gain and 3 dB width, steered at the terminal),
    // evaluated at UE 0's position. It replaces an invented elevation map,
    // max(-20, (elev - 45) / 5). NaN without the predictor or under
    // --measSource=rrc. The algorithm stores the value; no trigger reads it.
    const GeoCoordinate ueGeoForGain(u);
    auto beamGainDb = [&ueGeoForGain](const CellRef& c) {
        return (g_orbit && g_orbit->UsingGeometricBeam())
                   ? g_orbit->ComputeBeamGain(c.predId, c.beamId, ueGeoForGain)
                   : std::numeric_limits<double>::quiet_NaN();
    };
    const double servGain =
        g_measRrc ? std::numeric_limits<double>::quiet_NaN() : beamGainDb(serv);
    g_cho->UpdateMeasurement(attCell, servSinr, servGain);
    g_cho->UpdateCandidateSlantRange(attCell, servSlant);

    double ueLat, ueLon, ueAlt;
    g_ueModels[0]->GetGeodetic(ueLat, ueLon, ueAlt);

    // Per-candidate measured-baseline SINR via the live Friis slant ratio off
    // the MEASURED serving SINR (3GPP NTN CHO ephemeris-predicted candidate).
    struct CandSnap
    {
        uint16_t cellId;
        uint32_t satId;
        double sinr;
        double gain;
        double elev;
        double slant;
        uint32_t predId;
        uint32_t beamId;
    };
    std::vector<CandSnap> cands;
    for (size_t k = 0; k < g_cells.size(); ++k)
    {
        if (k == att)
        {
            continue; // the cell UE 0 is on is not its own neighbour
        }
        const CellRef& c = g_cells[k];
        const Vector cPos = c.sat->GetPosition();
        const double candElev = ntngeo::ElevationDeg(u, cPos);
        const double candSlant = ntngeo::SlantRangeM(u, cPos);
        // CHO-6 FIX (2026-08-24): use the candidate cell's OWN measured SINR
        // when the radio has one.
        //
        // This used to be a Friis extrapolation from the serving cell,
        // servSinr + 20*log10(servSlant/candSlant), which was the only option
        // while the candidates had no radio at all. It carries the serving
        // cell's fortunes into every candidate: when the serving link degrades
        // late in a pass, every candidate is scaled down with it and none can
        // ever look better, so the handover the scenario exists to study cannot
        // trigger. The candidates are real gNBs now, so ask the measured plane
        // and keep the extrapolation only as the fallback for a cell the UE has
        // not yet measured.
        // Order of preference: the candidate's own measured SINR if the UE has
        // ever been served by it, then the neighbour RSRP the UE actually
        // reported for it (TS 38.331 measResults, which is what a real network
        // ranks candidates on), then the Friis extrapolation as a last resort.
        // The cell's run-mean SINR is used only while UE 0 is still on the
        // cell it started on. After a handover the mean of the cell just left
        // is dominated by samples from before the UE left it, which is
        // history, not a measurement of now (as in ntn-cho-real-stack).
        const double measuredCandSinr = (att == 0)
                                            ? g_rs->GetCellMeanSinrDb(c.cellId)
                                            : std::numeric_limits<double>::quiet_NaN();
        const double reportedRsrp = g_rs->GetNeighbourRsrpDbm(c.cellId);
        double candSinr;
        if (g_measRrc)
        {
            // P0-2 (--measSource=rrc): UE 0's own TS 38.331 5.5.5 report for
            // this cell, serving SINR plus the reported (Mn - Mp). No report,
            // no update: never a geometric stand-in.
            const ntnchoex::ReportedCandidate rep =
                ntnchoex::ReadReportedCandidate(*g_rs, 0, c.cellId, servSinr);
            if (rep.fresh)
            {
                g_cho->UpdateMeasurement(c.cellId, rep.candSinrDb,
                                         std::numeric_limits<double>::quiet_NaN());
            }
            g_cho->UpdateCandidateSlantRange(c.cellId, candSlant);
            // NaN = not reported (the CandidateInfo default -100 is no SINR).
            cands.push_back({c.cellId, c.labelSatId,
                             rep.fresh ? rep.candSinrDb : std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::quiet_NaN(), candElev, candSlant,
                             c.predId, c.beamId});
            continue;
        }
        if (!std::isnan(measuredCandSinr))
        {
            candSinr = measuredCandSinr;
        }
        else if (!std::isnan(reportedRsrp))
        {
            // Reported RSRP is an absolute power, not an SINR. Referencing it
            // to the serving cell's own reported RSRP gives the RELATIVE
            // advantage of the candidate, which is exactly what an A3-style
            // comparison needs, and applying that offset to the measured
            // serving SINR keeps the result on the SINR scale the triggers use.
            const double servRsrp = g_rs->GetNeighbourRsrpDbm(attCell);
            candSinr = std::isnan(servRsrp) ? servSinr : servSinr + (reportedRsrp - servRsrp);
        }
        else
        {
            candSinr = servSinr + 20.0 * std::log10(servSlant / std::max(1.0, candSlant));
        }
        const double candGain = beamGainDb(c);
        g_cho->UpdateMeasurement(c.cellId, candSinr, candGain);
        g_cho->UpdateCandidateSlantRange(c.cellId, candSlant);
        cands.push_back({c.cellId, c.labelSatId, candSinr, candGain, candElev, candSlant,
                         c.predId, c.beamId});
    }

    // ---- Auxiliary ephemeris/TTE oracle (NtnTteEstimator over real SGP4) ----
    // Feeds tte_computations.csv and supplements candidate ranking. NOT a
    // headline SINR source (its measurement model SINR is closed-form).
    std::vector<NtnTteEstimator::CandidateBeamInfo> beamInfos;
    for (size_t k = 0; k < cands.size(); ++k)
    {
        NtnTteEstimator::CandidateBeamInfo bi;
        bi.cellId = cands[k].cellId;
        // Predictor satId is the index into the auxiliary sat container
        // (original serving = 0, candidate k = k+1).
        bi.satId = cands[k].predId;
        bi.beamId = cands[k].beamId; // valid geo-33E beam resolved at setup
        bi.sinr_dB = cands[k].sinr;
        beamInfos.push_back(bi);
    }
    // The auxiliary GEO TTE oracle and the predictor-backed EvaluateConditions
    // are evaluated on a coarse 5 s cadence (CHO decision granularity for LEO);
    // the per-second tick only feeds the light measured-SINR updates. This
    // keeps the GEO antenna-pattern search off the critical per-second path.
    const bool decisionTick = (std::fmod(t, 5.0) < g_dt);

    // Evaluate the CHO conditions BEFORE the TTE oracle writes its file, so the
    // cho_admitted column records this tick's verdict rather than the previous
    // tick's leftover state.
    //
    // CHO-21: the algorithm was also deciding for a different terminal than the
    // one this scenario simulates. StartMonitoring seeded m_uePosition once with
    // the fixed kAuxRefPos and nothing updated it, while the oracle below runs
    // on g_ueModels[0]'s live position, so D1 measured a stationary point
    // against moving references.
    if (decisionTick)
    {
        // GeoCoordinate defaults to a SPHERICAL Earth, while GetGeodetic returns
        // WGS84 latitude and height, so building one from the other moved the
        // terminal by about 19 km at 30 degrees latitude. Build it from the
        // ECEF vector instead, which round-trips exactly.
        g_cho->UpdateUeKinematics(GeoCoordinate(g_ueModels[0]->GetPosition()),
                                  g_ueModels[0]->GetVelocity());
        g_cho->EvaluateConditions();
        for (const auto& cs : cands)
        {
            if (g_cho->IsCandidateAdmitted(cs.cellId))
            {
                ++g_admitTicks;
                break;
            }
        }
    }


    std::map<uint16_t, double> tteByCell;
    if (decisionTick && g_tte && !beamInfos.empty())
    {
        // CHO-2 FIX (2026-08-24): compute the time-to-exit for the REAL
        // terminal, not for a fixed reference point.
        //
        // This used to run at kAuxRefPos, a stationary coordinate chosen so the
        // GEO-authored antenna patterns would be well posed. With those
        // patterns replaced by the analytic beam above, that point is simply
        // somewhere the serving satellite does not illuminate, so every
        // time-to-exit was zero: the oracle reported the exit time of a
        // terminal that was never in the beam. Use the UE's own position and
        // velocity, which is what a time-to-exit is defined against.
        // Spherical GeoCoordinate from the ECEF vector, not from WGS84 geodetic.
        const GeoCoordinate ueGeoNow(g_ueModels[0]->GetPosition());
        // CHO-2b: the threshold must be on the quantity the search examines,
        // which is antenna gain. g_qualityTh is a SINR threshold (default
        // -3 dB); against a 26 to 29 dB steered-beam gain it can never be
        // crossed, so every time-to-exit saturated at the prediction horizon.
        // Derive it from the TR 38.821 10-degree cell edge instead.
        const double tteGainTh =
            g_orbit->GainThresholdForMinElevationDb(/*minElevDeg=*/10.0, g_leoAltM);
        auto tteResults = g_tte->ComputeBatchTte(ueGeoNow, g_ueModels[0]->GetVelocity(),
                                                 beamInfos, tteGainTh);
        for (const auto& r : tteResults)
        {
            // A TTE saturated at the look-ahead horizon is a floor, not an
            // estimate: its field is empty and tte_saturated says why.
            const bool saturated = r.tte >= g_tte->GetMaxPredictionWindow();
            const Time choTte = g_cho->GetCandidateTte(r.cellId);
            tteByCell[r.cellId] = TteOrNan(r);
            g_tteFile << std::fixed << std::setprecision(3) << t << ",0," << r.satId
                      << ",0," << r.cellId << "," << CsvOpt(TteOrNan(r), 2) << ","
                      << std::setprecision(2) << r.currentGain_dB << "," << r.peakGain_dB
                      << "," << (g_cho->IsCandidateAdmitted(r.cellId) ? 1 : 0) << ","
                      << CsvOpt(choTte >= g_tte->GetMaxPredictionWindow()
                                    ? std::numeric_limits<double>::quiet_NaN()
                                    : choTte.GetSeconds(),
                                2)
                      << ","
                      << ((r.currentSinr_dB >= g_qualityTh &&
                           r.tte.GetSeconds() >= g_tteMinimum)
                              ? 1
                              : 0)
                      << "," << g_algorithm << "," << (saturated ? 1 : 0) << "\n";
        }
    }

    // ---- Per-UE measurement rows (every 5 s), measured serving SINR ----
    // Each row is UE i against ITS OWN serving cell and satellite. It used to
    // take UE 0's cell and satellite for every UE (and the original serving
    // satellite's velocity for the Doppler), so after any handover, or for any
    // UE on another cell, the geometry columns described a different link.
    if (std::fmod(t, 5.0) < g_dt)
    {
        for (size_t i = 0; i < g_ueModels.size(); ++i)
        {
            const double sinr = g_rs->GetUeRecentSinrDb(static_cast<uint32_t>(i));
            const CellRef* ueServ = UeServingCell(static_cast<uint32_t>(i));
            if (std::isnan(sinr) || !ueServ)
            {
                continue;
            }
            const Vector ueSatPos = ueServ->sat->GetPosition();
            double lat, lon, alt;
            g_ueModels[i]->GetGeodetic(lat, lon, alt);
            const Vector ui = g_ueModels[i]->GetPosition();
            const double elev = ntngeo::GeodeticElevationDeg(ui, ueSatPos);
            const double slant = ntngeo::SlantRangeM(ui, ueSatPos);
            const double delayMs = slant / 299792458.0 * 1000.0;
            // sinr: measured PHY value. rsrp: SS-RSRP per resource element
            // (TS 38.215 5.1.1), from the UE's measurement report when one is
            // fresh, else from its measured SINR and the noise floor
            // (NtnRealStackHelper::GetUeRsrpDbmOrDerived); empty when neither
            // exists. It used to be EIRP minus free-space loss, a total power
            // ~28 dB above a per-RE RSRP on 20 MHz. path_loss: free-space
            // loss over the live slant range (TR 38.811 6.6.2, FSPL term).
            // eirp: the configured satellite EIRP. doppler: TR 38.811 radial
            // velocity of this UE's own serving satellite.
            const double fcHz = g_rs->GetCarrierFrequencyHz();
            const double eirpDbm = g_rs->GetSatEirpDbm();
            const double dPl = (slant > 1.0 ? slant : 1.0);
            const double fsplDb = 20.0 * std::log10(dPl) +
                                  20.0 * std::log10(fcHz) - 147.55221;
            const double rsrpDbm = g_rs->GetUeRsrpDbmOrDerived(static_cast<uint32_t>(i));
            const double dopplerHz = ntngeo::DopplerHz(ui,
                                                       g_ueModels[i]->GetVelocity(),
                                                       ueSatPos,
                                                       ueServ->sat->GetVelocity(),
                                                       fcHz);
            g_measFile << std::fixed << std::setprecision(3) << t << "," << i << ","
                       << ueServ->labelSatId << ",0," << ueServ->cellId << ","
                       << CsvOpt(rsrpDbm, 2) << "," << std::setprecision(2) << sinr << ","
                       << fsplDb << "," << eirpDbm << ","
                       << std::setprecision(1) << elev << ","
                       << std::setprecision(2) << (slant / 1000.0) << ","
                       << std::setprecision(1) << dopplerHz << ","
                       << std::setprecision(3) << delayMs << ","
                       << std::setprecision(6) << lat << "," << lon << "\n";
        }
    }

    // A20: resolve the previous tick's handover before deciding a new one.
    if (decisionTick && g_hoPending)
    {
        // Attribute on the RRC trace for the target cell, not on a counter.
        const bool ok = g_hoPendingRequested && g_hoPendingCompleted;
        g_hoCompletionsSeen = g_rs->GetHandoverCount();
        if (ok)
        {
            ++g_successHos;
        }
        else
        {
            ++g_failedHos;
        }
        g_hoFile << g_hoPendingPrefix << (ok ? 1 : 0) << "," << (g_hoPendingIsPP ? 1 : 0)
                 << g_hoPendingSuffix
                 << (ok ? "" : (g_hoPendingRequested ? "no-rrc-completion-observed"
                                                     : "radio-refused-request"))
                 << "\n";
        if (!g_fHo)
        {
            g_hoGeo << ",\n";
        }
        g_hoGeo << g_hoPendingGeoPre << (ok ? "true" : "false") << g_hoPendingGeoPost;
        g_fHo = false;
        g_hoPending = false;
    }

    // ---- Real CHO decision (algorithm state machine + baselines) ----
    uint16_t chosen = 0;
    if (decisionTick)
    {
        // Conditions were evaluated above, before the TTE file write.
        if (g_algorithm == "a3-baseline")
        {
            chosen = g_cho->SelectBaselineA3(servSinr);
        }
        else if (g_algorithm == "location-baseline")
        {
            chosen = g_cho->SelectBaselineLocationOnly();
        }
        else
        {
            chosen = g_cho->SelectBestCandidate();
        }
    }

    // CHO-25: a decision is a cell change relative to the radio's serving cell,
    // and none is issued while a reconfiguration is in flight (T304 running,
    // TS 38.331 5.3.5.8.3). The old guard also refused the original serving
    // cell, so a return to it could never be executed.
    const uint16_t curCell = (radioCell != 0) ? radioCell : g_cho->GetServingCellId();
    if (chosen != 0 && chosen != curCell &&
        g_cho->GetState() != NtnChoAlgorithm::CHO_EXECUTING)
    {
        ++g_totalHos;
        const auto st = g_cho->GetMechanismStats();
        // CHO-3 FIX (2026-08-24): ask the radio whether the handover happened.
        //
        // This used to read `const bool success = true; // real state machine
        // executed the HO`, so g_failedHos could never increment and the
        // reported success rate was 100 percent by construction, whatever the
        // link did. The candidates are real gNBs now, the CHO decision drives a
        // genuine reconfiguration-with-sync through TriggerHandover, and the
        // outcome is the radio's word: the RRC confirms completion through
        // HandoverEndOk, which is what g_rrcConfirmed counts.
        // A21: actuate THROUGH the algorithm so ExecuteHandover stops taking its
        // "no radio wired" branch, where it logs that nothing was actuated and
        // self-completes every handover as a success.
        g_lastActuationAccepted = false;
        g_cho->ExecuteHandover(chosen);
        if (g_hoRec)
        {
            g_hoRec->AnnotateNext(0, g_cho->GetMechanismStats().lastInterruptionMs, "cho");
        }
        const bool requested = g_lastActuationAccepted;
        // Do NOT grade it here; the verdict resolves one decision tick later.
        // Time of stay is known from the second handover on; before it, the
        // dwell on the first cell began before the run and is not measured.
        const double tos = (g_lastHoTime >= 0.0) ? (t - g_lastHoTime)
                                                 : std::numeric_limits<double>::quiet_NaN();
        const bool isPP =
            (g_lastHoTime >= 0.0 && chosen == g_lastSourceCell && tos < 10.0);
        g_serving = curCell; // source cell of this handover, for the rows below
        if (isPP)
        {
            ++g_ppCount;
        }

        // Target snapshot. NaN = not available (no candidate row, no TTE
        // computed this tick, or a saturated TTE), written as an empty field.
        double tgtSinr = std::numeric_limits<double>::quiet_NaN();
        double tgtElev = std::numeric_limits<double>::quiet_NaN();
        double ttePred = std::numeric_limits<double>::quiet_NaN();
        uint32_t tgtSatId = 0;
        for (auto& c : cands)
        {
            if (c.cellId == chosen)
            {
                tgtSinr = c.sinr;
                tgtElev = c.elev;
                tgtSatId = c.satId;
                break;
            }
        }
        auto itTte = tteByCell.find(chosen);
        if (itTte != tteByCell.end())
        {
            ttePred = itTte->second;
        }

        // A20: buffer the row and emit it when the verdict resolves next tick.
        {
            std::ostringstream pre, suf;
            suf << std::fixed;
            pre << std::fixed << std::setprecision(3) << t << ",0,"
                << g_serving << "," << chosen << "," << serv.labelSatId << ","
                << tgtSatId << ",0,0," << g_algorithm << ","
                << std::setprecision(2) << servSinr << "," << CsvOpt(tgtSinr, 2) << ","
                << CsvOpt(ttePred, 2) << "," << CsvOpt(tos, 2) << ",";
            // A19: the serving cell's own time-to-exit, computed with the same
            // estimator and threshold the candidates were ranked by, so the two
            // are directly comparable.
            // Empty when not computed, invalid or saturated at the horizon.
            double servTte = std::numeric_limits<double>::quiet_NaN();
            if (g_tte)
            {
                const auto r = g_tte->ComputeTte(GeoCoordinate(g_ueModels[0]->GetPosition()),
                                                 g_ueModels[0]->GetVelocity(),
                                                 serv.predId,
                                                 0,
                                                 g_orbit ? g_orbit->GainThresholdForMinElevationDb(
                                                               10.0, g_leoAltM)
                                                         : 0.0);
                servTte = TteOrNan(r);
            }
            // ue_speed_mps: UE 0's measured ground speed (it was a constant 0).
            const Vector ueVel = g_ueModels[0]->GetVelocity();
            suf << "," << std::setprecision(6) << ueLat << "," << ueLon << ","
                << std::setprecision(2) << ueVel.GetLength() << ","
                << g_ueModels[0]->GetClassName() << "," << std::setprecision(1) << servElev
                << "," << CsvOpt(tgtElev, 1) << "," << CsvOpt(servTte, 2) << ",";
            g_hoPendingPrefix = pre.str();
            g_hoPendingSuffix = suf.str();
            g_hoPendingIsPP = isPP;
            g_hoPendingRequested = requested;
            g_hoPendingTarget = chosen;
            g_hoPendingCompleted = false;
            g_hoPending = true;
        }

        // A20: the geojson carries the same verdict, so it is buffered too.
        {
            std::ostringstream gpre, gpost;
            gpre << "{\"type\":\"Feature\",\"properties\":{\"ueId\":0,\"time\":"
                 << std::setprecision(1) << t << ",\"sourceCell\":" << g_serving
                 << ",\"targetCell\":" << chosen << ",\"success\":";
            gpost << ",\"pingPong\":" << (isPP ? "true" : "false") << ",\"algorithm\":\""
                  << g_algorithm << "\",\"tte\":" << JsonOpt(ttePred, 2)
                  << ",\"sinrBefore\":" << servSinr << ",\"sinrAfter\":" << JsonOpt(tgtSinr, 2)
                  << "},\"geometry\":{\"type\":\"Point\",\"coordinates\":["
                  << std::setprecision(6) << ueLon << "," << ueLat << "]}}";
            g_hoPendingGeoPre = gpre.str();
            g_hoPendingGeoPost = gpost.str();
        }

        std::printf("  %6.1fs  HANDOVER cell %u -> %u  (servSINR meas=%.1f dB, candSINR "
                    "pred=%.1f dB, TTE=%.1fs, interruption=%.1f ms%s)\n",
                    t, g_serving, chosen, servSinr, tgtSinr, ttePred,
                    st.lastInterruptionMs,
                    st.rachLessExecutions > 0 ? ", RACH-less" : "");
        g_lastSourceCell = g_serving;
        g_lastHoTime = t;
        g_serving = chosen;
    }

    // ---- Track files (every 2 s) ----
    if (std::fmod(t, 2.0) < g_dt)
    {
        double slat, slon, salt;
        g_servSat->GetGeodetic(slat, slon, salt);
        const Vector sv = g_servSat->GetVelocity();
        const double sspeed = std::sqrt(sv.x * sv.x + sv.y * sv.y + sv.z * sv.z);
        g_satTrackFile << std::fixed << std::setprecision(3) << t << "," << g_servSatId
                       << "," << std::setprecision(6) << slat << "," << slon << ","
                       << std::setprecision(1) << (salt / 1000.0) << ","
                       << std::setprecision(0) << sspeed << "\n";
        for (size_t k = 0; k < g_candSats.size(); ++k)
        {
            double clat, clon, calt;
            g_candSats[k]->GetGeodetic(clat, clon, calt);
            const Vector cv = g_candSats[k]->GetVelocity();
            const double cspeed = std::sqrt(cv.x * cv.x + cv.y * cv.y + cv.z * cv.z);
            g_satTrackFile << std::fixed << std::setprecision(3) << t << ","
                           << g_candSatIds[k] << "," << std::setprecision(6) << clat
                           << "," << clon << "," << std::setprecision(1)
                           << (calt / 1000.0) << "," << std::setprecision(0) << cspeed
                           << "\n";
        }
        // Serving-satellite position: one Feature PER timestep (the full track),
        // comma-separated. (Was write-once, which left only the first point.)
        // It follows the satellite UE 0 is currently served by.
        serv.sat->GetGeodetic(slat, slon, salt);
        if (!g_fSat)
        {
            g_satGeo << ",\n";
        }
        g_satGeo << "{\"type\":\"Feature\",\"properties\":{\"satId\":" << serv.labelSatId
                 << ",\"time\":" << std::setprecision(1) << t
                 << "},\"geometry\":{\"type\":\"Point\",\"coordinates\":[" << std::setprecision(6)
                 << slon << "," << slat << "," << (salt) << "]}}";
        g_fSat = false;

        // Serving-beam footprint of the beam model the CHO oracle uses: the
        // analytic TR 38.811 6.4.1 beam, steered at UE 0, so its boresight
        // ground point is UE 0 and its 3 dB radius across the slant direction
        // is slant * tan(theta_3dB / 2) for the configured beamwidth. It used
        // to be drawn at the sub-satellite point with alt * tan(3 deg), a
        // fixed angle that matched no configured beam. Without the analytic
        // beam the radius is null.
        if (!g_fBeam)
        {
            g_beamGeo << ",\n";
        }
        const double beamRadiusKm =
            (g_orbit && g_orbit->UsingGeometricBeam())
                ? servSlant / 1000.0 *
                      std::tan(0.5 * g_orbit->GetBeam3dbWidthDeg() * M_PI / 180.0)
                : std::numeric_limits<double>::quiet_NaN();
        g_beamGeo << "{\"type\":\"Feature\",\"properties\":{\"satId\":" << serv.labelSatId
                  << ",\"time\":" << std::setprecision(1) << t
                  << ",\"beam_radius_km\":" << JsonOpt(beamRadiusKm, 1)
                  << "},\"geometry\":{\"type\":\"Point\",\"coordinates\":[" << std::setprecision(6)
                  << ueLon << "," << ueLat << "]}}";
        g_fBeam = false;

        for (size_t i = 0; i < g_ueModels.size(); ++i)
        {
            double lat, lon, alt;
            g_ueModels[i]->GetGeodetic(lat, lon, alt);
            const double sinr = g_rs->GetUeRecentSinrDb(static_cast<uint32_t>(i));
            // UE i's own serving cell, satellite and elevation. The row used to
            // carry UE 0's cell, satellite and serving elevation for every UE.
            const CellRef* ueServ = UeServingCell(static_cast<uint32_t>(i));
            const bool served = !std::isnan(sinr) && ueServ != nullptr;
            const double ueElev =
                ueServ ? ntngeo::GeodeticElevationDeg(g_ueModels[i]->GetPosition(),
                                                      ueServ->sat->GetPosition())
                       : std::numeric_limits<double>::quiet_NaN();
            g_ueTrackFile << std::fixed << std::setprecision(3) << t << "," << i << ","
                          << std::setprecision(6) << lat << "," << lon << ",";
            if (served)
            {
                g_ueTrackFile << ueServ->cellId << "," << ueServ->labelSatId << ","
                              << std::setprecision(2) << sinr << ",";
            }
            else
            {
                g_ueTrackFile << ",,,";
            }
            g_ueTrackFile << g_ueModels[i]->GetClassName() << ","
                          << (served ? "connected" : "searching") << ","
                          << CsvOpt(ueElev, 1) << "\n";

            if (!g_fUe)
            {
                g_ueGeo << ",\n";
            }
            g_ueGeo << "{\"type\":\"Feature\",\"properties\":{\"ueId\":" << i
                    << ",\"time\":" << std::setprecision(1) << t << ",\"servingCell\":"
                    << (ueServ ? std::to_string(ueServ->cellId) : std::string("null"))
                    << ",\"sinr_dB\":"
                    << JsonOpt(served ? sinr : std::numeric_limits<double>::quiet_NaN(), 2)
                    << ",\"hoState\":\"" << (served ? "connected" : "searching")
                    << "\"},\"geometry\":{\"type\":\"Point\",\"coordinates\":["
                    << std::setprecision(6) << lon << "," << lat << "]}}";
            g_fUe = false;
        }
    }

    // ---- KPI timeseries (every 5 s) ----
    if (std::fmod(t, 5.0) < g_dt)
    {
        // No handover attempted yet: the success rate is undefined (0/0), not
        // 100 %, and an average over no SINR sample is not 0 dB. Both are written
        // empty, the CSV convention for "no measurement".
        auto fmt = [](bool have, double v, int prec) {
            if (!have)
            {
                return std::string();
            }
            std::ostringstream o;
            o << std::fixed << std::setprecision(prec) << v;
            return o.str();
        };
        // Over COMPLETED attempts: a handover still in execution is neither a success nor a
        // failure yet (it read 0 % at t = 5 s with one HO in flight).
        const uint32_t completedHos = g_successHos + g_failedHos;
        const std::string rate =
            fmt(completedHos > 0, completedHos ? 100.0 * g_successHos / completedHos : 0.0, 1);
        const std::string avgSinr =
            fmt(g_sinrSamples > 0, g_sinrSamples ? g_sumServSinr / g_sinrSamples : 0.0, 2);
        // g_totalHos counts the CHO handovers of UE 0, the one terminal the
        // algorithm decides for, so the per-UE rate is over that one UE. It was
        // divided by every UE in the run, which scaled it down by --numUes.
        const std::string hoPerUeMin =
            fmt(t > 0, t > 0 ? g_totalHos / (t / 60.0) : 0.0, 4);
        g_kpiFile << std::fixed << std::setprecision(3) << t << "," << g_totalHos << ","
                  << g_successHos << "," << g_failedHos << "," << g_ppCount << ","
                  << rate << "," << avgSinr << "," << hoPerUeMin << "\n";
    }

    if (std::fmod(t, 30.0) < g_dt)
    {
        std::cout << "  t=" << (int)t << "s: " << g_totalHos << " HOs ("
                  << g_successHos << " ok), measSINR="
                  << std::fixed << std::setprecision(1) << servSinr << " dB\n";
    }

    Simulator::Schedule(Seconds(g_dt), &ChoTick);
}
} // namespace

int
main(int argc, char* argv[])
{
    double simTime = 60.0;
    uint32_t numUes = 3;
    std::string scenario = "suburban";
    std::string algorithm = "tte-aware";
    double d1Threshold = 50000;
    double qualityTh = -3.0;
    double tteMinimum = 20.0;
    double carrierFreqGhz = 2.185; // TS 38.101-5 n256 downlink block (2170-2200 MHz). Was 2.0,
                              // which is n256 UPLINK and never conformant as a DL carrier.
    double satTxPower = -1.0; // sentinel: backend-appropriate default chosen below
    double altitudeKm = 780.0;
    std::string radio = "nr"; // radio backend: "nr" (5G-LENA FR1, 30 kHz SCS) | "mmwave" (FR2)
    uint32_t numCandidates = 2;
    uint32_t satsPerPlane = 80;
    // Shell geometry. An earlier campaign used a 6 x 11 = 66-satellite Walker
    // shell at 86.4 deg, so both degrees of freedom are options. They set the
    // orbits only: this example still builds one serving satellite plus
    // --numCandidates neighbours and decides for UE 0, so the flags do not
    // rebuild a 66-cell, 30-UE campaign.
    uint32_t numPlanes = 1;
    double inclinationDeg = 53.0;
    double tteMinSec = 3.0;
    std::string outputDir = "ntn-cho-output";
    uint32_t rngRun = 1;
    std::string netSimOut;
    std::string czmlOut;
    // Wave 2 M1 options. Their defaults keep the earlier decision inputs; the
    // candidate side, the D1 gate of the tte-aware trigger and the prediction
    // horizon changed since (see --tteRequireD1 and the candidate selection
    // below), so a default run no longer reproduces earlier campaign output.
    std::string measSource = "friis";
    bool measuredHoKpi = false;
    bool rachLessCompletion = false;
    std::string zeroAttemptRate = "legacy";
    bool tteRequireD1 = false;

    CommandLine cmd(__FILE__);
    cmd.AddValue("simTime", "Simulation time (s)", simTime);
    cmd.AddValue("numUes", "Number of TR 38.811 UEs on the serving cell", numUes);
    cmd.AddValue("scenario", "NTN scenario label (annotative)", scenario);
    cmd.AddValue("algorithm",
                 "tte-aware | a3 | location | d2 | time | elevation | "
                 "a3-baseline | location-baseline",
                 algorithm);
    cmd.AddValue("d1Threshold", "D1 distance threshold (m)", d1Threshold);
    cmd.AddValue("qualityTh", "SINR quality threshold (dB)", qualityTh);
    cmd.AddValue("tteMinimum",
                 "Minimum TTE (s) of the oracle_admitted column in tte_computations.csv only; "
                 "the CHO algorithm uses --tteMin",
                 tteMinimum);
    cmd.AddValue("tteMin", "Minimum TTE the CHO algorithm admits a candidate with (s)", tteMinSec);
    cmd.AddValue("tteRequireD1",
                 "gate the tte-aware trigger on the D1 condition (--d1Threshold against the "
                 "candidate's moving sub-satellite point); off by default because an "
                 "Earth-moving cell has no fixed reference location",
                 tteRequireD1);
    cmd.AddValue("carrierFreqGhz", "Carrier frequency (GHz)", carrierFreqGhz);
    cmd.AddValue("satTxPower", "Satellite conducted Tx power at the array input (dBm); -1 = backend default "
                 "(nr 70, mmwave 55; legacy, not TR 38.821 Set-1 calibrated)", satTxPower);
    cmd.AddValue("altitude", "Constellation altitude (km)", altitudeKm);
    cmd.AddValue("radio", "Radio backend: nr (5G-LENA FR1, 30 kHz SCS) | mmwave (FR2)", radio);
    cmd.AddValue("numCandidates",
                 "Candidate satellite cells: the in-plane neighbours on the approaching side",
                 numCandidates);
    cmd.AddValue("satsPerPlane",
                 "Satellites in the whole Walker shell (T in T/P/F), despite the name; must be a "
                 "multiple of numPlanes (with the default single plane it is the in-plane count)",
                 satsPerPlane);
    cmd.AddValue("numPlanes", "Walker orbital planes", numPlanes);
    cmd.AddValue("inclinationDeg", "Walker inclination (deg)", inclinationDeg);
    cmd.AddValue("outputDir", "Output directory", outputDir);
    cmd.AddValue("rngRun", "RNG run", rngRun);
    cmd.AddValue("netSim", "NetSimulyzer 3D JSON trace output path (empty = off)", netSimOut);
    cmd.AddValue("czml", "Cesium CZML 3D trace output path (empty = off)", czmlOut);
    cmd.AddValue("measSource",
                 "candidate input: friis (default: cell-mean SINR, cell-keyed RSRP, then "
                 "Friis) | rrc (UE 0's own TS 38.331 reports; vendored A3 off so the CHO is the "
                 "only decision maker)",
                 measSource);
    cmd.AddValue("measuredHoKpi",
                 "write handover KPIs measured from the UE RRC traces and packet arrivals "
                 "(handover_events_measured.csv, ho_kpm_measured.csv)",
                 measuredHoKpi);
    cmd.AddValue("rachLessCompletion",
                 "count the RRCReconfigurationComplete leg (slant/c) in the modeled RACH-less "
                 "interruption (TS 38.300 9.2.3.2); paper default off",
                 rachLessCompletion);
    cmd.AddValue("zeroAttemptRate",
                 "success rate printed at 0 attempts: legacy (paper default, prints 100) | na",
                 zeroAttemptRate);
    cmd.Parse(argc, argv);
    NS_ABORT_MSG_IF(measSource != "friis" && measSource != "rrc", "--measSource=friis|rrc");
    NS_ABORT_MSG_IF(zeroAttemptRate != "legacy" && zeroAttemptRate != "na",
                    "--zeroAttemptRate=legacy|na");
    g_measRrc = (measSource == "rrc");

    const bool useNr = (radio != "mmwave");
    // Legacy conducted-power default: nr 70 dBm, mmwave 55 dBm. The nr value is
    // roughly 11 dB above the TR 38.821 Set-1 S-band density once the array
    // gain is added; it is kept because the paper campaign used it.
    if (satTxPower < 0.0)
    {
        satTxPower = useNr ? 70.0 : 55.0;
    }

    if (numCandidates < 1)
    {
        numCandidates = 1;
    }
    if (satsPerPlane >= 3 && numCandidates > satsPerPlane - 2)
    {
        numCandidates = satsPerPlane - 2;
    }

    g_algorithm = algorithm;
    g_qualityTh = qualityTh;
    g_leoAltM = altitudeKm * 1000.0;
    g_tteMinimum = tteMinimum;
    g_simTime = simTime;
    g_d1Threshold = d1Threshold;
    g_d1Gated = (algorithm == "location" || algorithm == "location-baseline" || algorithm == "d1" ||
                 (TriggerFor(algorithm) == NtnChoAlgorithm::TRIGGER_TTE_AWARE && tteRequireD1));

    std::string mkdirCmd = "mkdir -p " + outputDir;
    if (system(mkdirCmd.c_str()) != 0)
    {
        std::cerr << "warning: could not create " << outputDir << "\n";
    }

    std::cout << "============================================\n"
              << "  NTN-CHO Full Constellation (v3 REAL plane)\n"
              << "============================================\n"
              << "  Serving + " << numCandidates << " candidate Kepler+J2 cells (real pass)\n"
              << "  Altitude:      " << altitudeKm << " km\n"
              << "  UEs:           " << numUes << " (TR 38.811, real ns-3 nodes)\n"
              << "  Algorithm:     " << algorithm << "\n"
              << "  SimTime:       " << simTime << " s\n"
              << "  Radio:         " << (useNr ? "5G-LENA nr FR1 (30 kHz SCS)" : "mmwave FR2")
              << " NTN cell (measured SINR), EIRP " << satTxPower << " dBm\n"
              << "============================================\n";

    // ---- Real Walker-Delta orbits (Kepler+J2-secular; Vallado SGP4 via
    //      SetUseVallado): serving + candidate shell ----
    WalkerConfig wcfg;
    wcfg.num_planes = numPlanes;
    wcfg.total_sats = satsPerPlane;
    wcfg.altitude_km = altitudeKm;
    wcfg.inclination_deg = inclinationDeg;
    wcfg.epoch_unix_s = 1735689600.0; // 2025-01-01
    const auto elements = WalkerConstellation::BuildDelta(wcfg);
    // BuildDelta returns an EMPTY vector when the shell is not expressible (the
    // total is not divisible by the plane count, or either is zero). Indexing it
    // below then segfaults, which is what happens if --satsPerPlane is read as a
    // per-plane count rather than the shell total. Fail with a usable message.
    NS_ABORT_MSG_IF(elements.empty(),
                    "Walker shell not expressible: total_sats="
                        << wcfg.total_sats << " is not divisible by num_planes="
                        << wcfg.num_planes
                        << ". Note that --satsPerPlane sets the SHELL TOTAL (T in T/P/F).");

    g_servSat = CreateObject<Sgp4MobilityModel>();
    g_servSat->SetElements(elements[0]);
    g_servSatId = 0;

    NodeContainer servSatNode;
    servSatNode.Create(1);
    servSatNode.Get(0)->AggregateObject(g_servSat);

    // ---- UE site: the serving sat's t=0 sub-point ----
    double subLat, subLon, subAlt;
    g_servSat->GetGeodetic(subLat, subLon, subAlt);

    // Candidate cells = in-plane neighbours on the APPROACHING side.
    //
    // The candidates used to be elements[1], elements[2], ..., which the
    // Walker build places AHEAD of the serving satellite (larger mean
    // anomaly): they have already passed the UE site and recede from it. No
    // time-to-exit rule can prefer a satellite that leaves before the serving
    // one, so the tte-aware trigger correctly never handed over. Take the side
    // that closes on the site, as ntn-cho-real-stack does.
    const uint32_t satsInPlane = satsPerPlane / numPlanes;
    NS_ABORT_MSG_IF(satsInPlane < 2, "need at least two satellites in the serving plane");
    numCandidates = std::min(numCandidates, satsInPlane - 1);
    bool neighbourBehindApproaches = false;
    {
        Ptr<Sgp4MobilityModel> probe = CreateObject<Sgp4MobilityModel>();
        probe->SetElements(elements[1 % satsInPlane]);
        const Vector site = ntngeo::GeodeticToEcef(subLat, subLon, 0.0);
        const Vector p = probe->GetPosition();
        const Vector v = probe->GetVelocity();
        const double closing =
            v.x * (site.x - p.x) + v.y * (site.y - p.y) + v.z * (site.z - p.z);
        neighbourBehindApproaches = (closing <= 0.0);
    }
    //
    // CHO-3 FIX (2026-08-24): the candidates are REAL gNBs now. They used to be
    // bare mobility models with no Node, no NetDevice and no PHY, so a handover
    // to one of them could not actuate anything. That is why the outcome below
    // was written as `const bool success = true`: there was no radio to ask.
    NodeContainer candSatNodes;
    for (uint32_t k = 0; k < numCandidates; ++k)
    {
        // k-th in-plane neighbour on the approaching side of the serving sat.
        const uint32_t idx = neighbourBehindApproaches ? (satsInPlane - 1 - k) : (1 + k);
        Ptr<Sgp4MobilityModel> c = CreateObject<Sgp4MobilityModel>();
        c->SetElements(elements[idx]);
        g_candSats.push_back(c);
        g_candSatIds.push_back(idx);

        Ptr<Node> cn = CreateObject<Node>();
        cn->AggregateObject(c);
        candSatNodes.Add(cn);
    }

    // ---- TR 38.811 UEs under the serving sat's t=0 sub-point ----
    NodeContainer ueNodes;
    ueNodes.Create(numUes);
    NtnTr38811MobilityHelper ueMobility(static_cast<uint64_t>(rngRun));
    auto profile = NtnMobilityScenarios::MixedContinental();
    g_ueModels = ueMobility.Install(ueNodes, profile, subLat - 0.03, subLat + 0.03,
                                    subLon - 0.03, subLon + 0.03);

    // ---- Real NR NTN serving cell + measured traffic (mmwave FR2 or nr FR1) ----
    NtnRealStackHelper rs;
    rs.SetRadioBackend(useNr ? NtnRealStackHelper::RadioBackend::Nr
                             : NtnRealStackHelper::RadioBackend::Mmwave);
    if (useNr)
    {
        rs.SetNumerology(1); // FR1 30 kHz SCS
    }
    rs.SetSimTime(Seconds(simTime));
    rs.SetOutputDir(outputDir);
    rs.SetRunTag("ntn-cho-full-constellation_" + algorithm);
    rs.SetCarrierFrequencyHz(carrierFreqGhz * 1e9);
    // NT-02: declared as CONDUCTED power at the array input, so the EIRP
    // health gate reports "not asserted". The nr default is the legacy
    // 70 dBm, about 88 dBm EIRP with the ~18 dB array gain and roughly 11 dB
    // above the TR 38.821 Table 6.1.1.1-1 Set-1 S-band density (34 dBW/MHz).
    // It is NOT TR 38.821 calibrated; it is kept unchanged because the
    // paper's CHO KPI campaign was produced with it.
    rs.SetSatConductedPowerDbm(satTxPower);
    // CHO-3: hand every satellite to the radio helper so the candidates are
    // genuine neighbour cells and a CHO decision can drive a real X2
    // reconfiguration-with-sync whose success the RRC reports.
    NodeContainer gnbSats;
    gnbSats.Add(servSatNode.Get(0));
    for (uint32_t k = 0; k < candSatNodes.GetN(); ++k)
    {
        gnbSats.Add(candSatNodes.Get(k));
    }
    rs.SetHandover(true, /*hysteresisDb=*/6.0, MilliSeconds(1024));
    // With several real cells the vendored nr v3.3 scheduler will otherwise hit
    // "Cannot TX while RX": its uplink grant falls due before the downlink has
    // finished propagating over the slant. Consuming the SIB19 K_offset pushes
    // the grant past the round trip, which is exactly what TS 38.213 4.2
    // defines it for.
    rs.SetKOffsetConsumption(true);
    if (g_measRrc)
    {
        // The CHO is the only decision maker; with A3 off the helper installs
        // the periodical 480 ms report (TS 38.331 5.5.4.1) instead.
        rs.SetAutonomousHandover(false);
    }
    rs.Build(gnbSats, ueNodes);
    // A20b: take the verdict from the radio's own completion event, for the cell
    // the handover was aimed at. ntn-cho-real-stack already binds this trace;
    // this scenario inferred the outcome from a cumulative counter instead,
    // which cannot tell which handover finished when more than one is in flight.
    Config::Connect("/NodeList/*/DeviceList/*/NrGnbRrc/HandoverEndOk",
                    MakeCallback(+[](std::string /*ctx*/, uint64_t /*imsi*/, uint16_t cellId,
                                     uint16_t rnti) {
                        // CHO-26: only UE 0's completions close UE 0's CHO. The
                        // trace fires for every UE, and in the default
                        // --measSource=friis mode the vendored A3 stays on, so
                        // another terminal's A3 handover used to stop this UE's
                        // T304 and move the algorithm's serving cell. At
                        // HandoverEndOk UE 0 already holds its target-cell RNTI.
                        if (!g_rs || cellId != g_rs->GetUeServingCellId(0) ||
                            rnti != g_rs->GetUeRnti(0))
                        {
                            return;
                        }
                        if (g_hoPending && cellId == g_hoPendingTarget)
                        {
                            g_hoPendingCompleted = true;
                        }
                        // A21: hand the outcome to the algorithm OFF THE STACK.
                        // Calling NotifyHandoverComplete inline from this trace
                        // re-enters the algorithm while ExecuteHandover is still
                        // unwinding and mutates the candidate map underneath it,
                        // which segfaulted every seed. ScheduleNow runs it in the
                        // same simulated instant with the stack unwound.
                        if (g_cho)
                        {
                            Simulator::ScheduleNow([cellId]() {
                                if (g_cho)
                                {
                                    g_cho->NotifyHandoverComplete(cellId, true);
                                }
                            });
                        }
                    }));
    rs.InstallTraffic(NtnRealStackHelper::TrafficProfile::EmbbStreaming, Seconds(1.0),
                      Seconds(simTime - 0.5));
    rs.EnableAiFlowMonitor(outputDir + "/ntn-cho-full-constellation");
    g_rs = &rs;
    if (measuredHoKpi)
    {
        g_hoRec = CreateObject<NtnHoKpiRecorder>();
        for (uint32_t i = 0; i < ueNodes.GetN(); ++i)
        {
            g_hoRec->AttachUe(i, ueNodes.Get(i));
        }
    }

    // ---- Real CHO algorithm with the selected trigger ----
    g_choHelper = CreateObject<NtnChoHelper>();
    g_choHelper->SetCarrierFrequency(carrierFreqGhz * 1e9);
    g_choHelper->SetSatelliteTxPower(satTxPower);
    g_choHelper->SetTteMinimum(Seconds(tteMinSec));
    g_choHelper->SetD1Threshold(d1Threshold);
    g_choHelper->SetQualityThreshold(qualityTh);
    g_cho = g_choHelper->CreateChoAlgorithm();

    // A21: the algorithm actuates the radio, as ntn-cho-real-stack does.
    g_cho->SetHandoverExecutionCallback(
        MakeCallback(+[](uint16_t /*from*/, uint16_t to) {
            g_lastActuationAccepted = g_rs->TriggerHandover(0, to);
            if (!g_lastActuationAccepted)
            {
                Simulator::ScheduleNow([to]() {
                    if (g_cho)
                    {
                        g_cho->NotifyHandoverComplete(to, false);
                    }
                });
            }
        }));

    NtnChoAlgorithm::ChoConfig cfg = g_cho->GetConfig();
    cfg.triggerType = TriggerFor(algorithm);
    cfg.d1Threshold_m = d1Threshold;
    cfg.qualityThreshold_dB = qualityTh;
    cfg.tteMinimum = Seconds(tteMinSec);
    cfg.tteRequireD1 = tteRequireD1;
    cfg.rachLess = true;
    // P0-8: the earlier campaign priced RACH-less without the Complete leg.
    cfg.countRachLessCompletion = rachLessCompletion;
    // ChoTick drives EvaluateConditions on the real event queue; keep the
    // algorithm's internal monitor period large so it does not also auto-fire.
    cfg.conditionMonitorPeriod = Seconds(g_simTime + 10.0);
    g_cho->Configure(cfg);

    // Radio-agnostic serving cell id (mmwave or nr gNB under the hood).
    g_servingCellId = rs.GetServingCellId();
    g_serving = g_servingCellId;

    // ---- Auxiliary ephemeris/TTE oracle pipeline (DEAD CLASSES WIRED) ----
    // NtnChoHelper::SetupConstellation builds NtnOrbitPredictor +
    // NtnTteEstimator + NtnMeasurementModel over real SatSGP4 sats + the
    // geo-33E antenna patterns (same recipe as the test fixture). Used ONLY as
    // an auxiliary TTE/ephemeris oracle feeding tte_computations.csv and the
    // candidate ranking; NEVER the headline SINR source. We resolve valid
    // geo-33E beam ids HERE (the AGP container rejects beam id 0) so the CHO
    // candidate cells registered below carry beams the predictor accepts.
    uint32_t servBeamId = 12; // valid geo-33E fallback
    bool auxReady = false;
    try
    {
        Singleton<SatEnvVariables>::Get()->DoInitialize();
        Singleton<SatEnvVariables>::Get()->SetOutputVariables(
            "ntn-cho-full-constellation", "", true);
        const std::string patternsFolder =
            Singleton<SatEnvVariables>::Get()->LocateDataDirectory() +
            "/scenarios/geo-33E/antennapatterns";
        Ptr<SatAntennaGainPatternContainer> agp =
            CreateObject<SatAntennaGainPatternContainer>(
                1 + static_cast<uint32_t>(g_candSats.size()), patternsFolder);

        NodeContainer auxSats;
        auxSats.Create(1 + static_cast<uint32_t>(g_candSats.size()));
        // geo-33E patterns are authored for a GEO satellite; place the aux
        // beam-mobility models at GEO altitude (as the test fixture does) so
        // the antenna-pattern geometry is well-posed. This is the auxiliary
        // ephemeris/TTE oracle ONLY; the headline geometry/SINR come from the
        // live Kepler+J2 sats + measured PHY, not from here.
        constexpr double kGeoAltM = 35786000.0;
        // Serving aux GEO sat at the patterns' default sub-point (lon 33E, as
        // the test fixture); each candidate is shifted in longitude so its beam
        // centers (moving references) differ.
        Ptr<SatConstantPositionMobilityModel> sm0 =
            CreateObject<SatConstantPositionMobilityModel>();
        sm0->SetGeoPosition(GeoCoordinate(0.0, 33.0, kGeoAltM));
        agp->ConfigureBeamsMobility(0, sm0);
        auxSats.Get(0)->AggregateObject(sm0);
        for (size_t k = 0; k < g_candSats.size(); ++k)
        {
            Ptr<SatConstantPositionMobilityModel> smk =
                CreateObject<SatConstantPositionMobilityModel>();
            smk->SetGeoPosition(GeoCoordinate(0.0, 33.0 - 5.0 * (k + 1), kGeoAltM));
            agp->ConfigureBeamsMobility(static_cast<uint32_t>(k + 1), smk);
            auxSats.Get(k + 1)->AggregateObject(smk);
        }

        g_choHelper->SetupConstellation(auxSats, agp);
        g_orbit = g_choHelper->GetOrbitPredictor();
        g_tte = g_choHelper->GetTteEstimator();
        // Compare exit times over the whole pass. With the 120 s default
        // horizon the serving cell and every candidate saturate at 120 s early
        // in the pass, and a tie at the horizon carries no information (see
        // the MaxPredictionWindow attribute of NtnTteEstimator).
        g_tte->SetAttribute("MaxPredictionWindow", TimeValue(Seconds(600.0)));

        // CHO-2 FIX (2026-08-24): the aux satellites above are STATIONARY GEO
        // stand-ins, needed only because the geo-33E antenna patterns are
        // authored for a GEO sub-point and the pattern container demands an
        // SNS3 SatMobilityModel, which the toolkit's own SGP4 model is not.
        // They report zero velocity, so every forward propagation returned the
        // present position: the time-to-exit was a constant for every candidate
        // at every tick, and the "TTE oracle" predicted nothing at all while
        // the scenario reported its output as a prediction.
        //
        // Register the REAL, moving satellites as the kinematics source. Beam
        // geometry still comes from the GEO-referenced patterns; only position
        // and velocity now come from the orbits the scenario actually flies.
        if (g_orbit)
        {
            g_orbit->SetKinematicsSource(0, g_servSat);
            for (size_t k = 0; k < g_candSats.size(); ++k)
            {
                g_orbit->SetKinematicsSource(static_cast<uint32_t>(k + 1), g_candSats[k]);
            }
            // The geo-33E pattern grid is authored for a GEO sub-point, so
            // evaluating it at a LEO position returns NaN and floors every gain.
            // Use the analytic TR 38.811 6.4.1 beam instead, which is coherent
            // at this altitude. Peak gain and beamwidth are the TR 38.821 Set-1
            // S-band figures the rest of the toolkit calibrates against.
            g_orbit->SetGeometricBeam(/*peakGainDbi=*/30.0, /*beamwidth3dbDeg=*/4.4127);
            // The service beam tracks the terminal, as everywhere else in the
            // toolkit, so exit is driven by scan loss toward the horizon.
            g_orbit->SetSteeredBeam(true);

            const uint32_t frozen = g_orbit->CountFrozenSatellites();
            NS_ABORT_MSG_IF(frozen > 0,
                            "TTE oracle still has " << frozen
                                                    << " satellite(s) with zero velocity; every "
                                                       "time-to-exit they produce is a constant");
        }
        g_cho->SetOrbitPredictor(g_orbit);
        g_cho->SetTteEstimator(g_tte);
        auxReady = (g_orbit != nullptr && g_tte != nullptr);

        // Resolve VALID geo-33E beam ids at the fixed aux reference position
        // (the AGP container rejects beam id 0). Fall back to beam 12 (the test
        // suite's serving beam) if a sat is not visible from the reference.
        {
            auto vis = g_orbit->GetVisibleSatellites(kAuxRefPos, /*minElev=*/0.0);
            for (const auto& v : vis)
            {
                if (v.satId == 0)
                {
                    servBeamId = v.bestBeamId;
                    break;
                }
            }
            for (size_t k = 0; k < g_candSats.size(); ++k)
            {
                const uint32_t auxSatId = static_cast<uint32_t>(k + 1);
                uint32_t beam = 12; // valid geo-33E fallback
                for (const auto& v : vis)
                {
                    if (v.satId == auxSatId)
                    {
                        beam = v.bestBeamId;
                        break;
                    }
                }
                g_candBeamIds.push_back(beam);
            }
        }
        std::cout << "  [aux] ephemeris/TTE oracle ready (orbit predictor + TTE "
                     "estimator + measurement model)\n";
    }
    catch (const std::exception& e)
    {
        std::cerr << "  [aux] ephemeris/TTE oracle unavailable: " << e.what()
                  << " (tte_computations.csv will be empty; headline KPIs unaffected)\n";
    }
    (void)auxReady;

    // Ensure every candidate has a beam id even if the aux oracle was skipped.
    while (g_candBeamIds.size() < g_candSats.size())
    {
        g_candBeamIds.push_back(12);
    }

    // ---- Register the CHO serving + candidate cells (valid beam ids) ----
    g_cho->SetServingCell(g_servingCellId);
    g_cho->AddCandidateCell(g_servingCellId, /*satId=*/0, servBeamId);
    g_cells.push_back({g_servingCellId, g_servSat, 0, g_servSatId, servBeamId});
    for (size_t k = 0; k < g_candSats.size(); ++k)
    {
        // CHO-3 FIX (2026-08-24): the REAL cell id of the candidate gNB, not
        // `servingCellId + 100 + k`. That synthetic id named no cell in the
        // simulation, so a handover to it could never be actuated and the
        // outcome had to be asserted rather than observed. The candidates are
        // real gNBs now, so ask the radio helper what they are called.
        const uint16_t cid = g_rs->GetGnbCellId(static_cast<uint32_t>(k + 1));
        NS_ABORT_MSG_IF(cid == 0 || cid == g_servingCellId,
                        "candidate " << k << " has no distinct real cell id");
        g_candCellIds.push_back(cid);
        // CHO candidate satId = aux predictor satId (k+1) so the algorithm's
        // D1/D2/elevation predictor lookups resolve to a valid aux beam.
        g_cho->AddCandidateCell(cid, static_cast<uint32_t>(k + 1), g_candBeamIds[k]);
        g_cells.push_back({cid, g_candSats[k], static_cast<uint32_t>(k + 1), g_candSatIds[k],
                           g_candBeamIds[k]});
    }

    // Start CHO monitoring at the fixed aux reference (keeps the predictor-
    // backed D1/D2/T1/elevation/TTE geometry well-posed against the GEO
    // antenna patterns). This is the algorithm's internal predictor frame
    // only; measured serving/candidate SINR and the headline geometry come
    // from the live Kepler+J2 sats + real PHY in ChoTick.
    g_cho->StartMonitoring(kAuxRefPos, Vector(0, 0, 0));

    // ---- Open output files (same schemas as v2) ----
    g_hoFile.open(outputDir + "/handover_events.csv");
    g_hoFile << "time_s,ue_id,source_cell,target_cell,source_sat,target_sat,"
             << "source_beam,target_beam,algorithm,sinr_before_dB,sinr_after_dB,"
             << "tte_predicted_s,time_of_stay_s,success,ping_pong,ue_lat,ue_lon,"
             << "ue_speed_mps,mobility_type,elevation_before,elevation_after,"
             // A19: what the terminal gave up. The selection rule never computes
             // the serving cell's own time-to-exit, so a reader could not tell
             // whether staying would have lasted longer than switching. The
             // decision is unchanged; the number it would need is now recorded.
             << "serving_tte_s,failure_reason\n";
    g_measFile.open(outputDir + "/measurements.csv");
    g_measFile << "time_s,ue_id,sat_id,beam_id,cell_id,rsrp_dBm,sinr_dB,"
               << "path_loss_dB,eirp_dBm,elevation_deg,range_km,"
               << "doppler_Hz,propagation_delay_ms,ue_lat,ue_lon\n";
    g_tteFile.open(outputDir + "/tte_computations.csv");
    g_tteFile << "time_s,ue_id,sat_id,beam_id,cell_id,tte_predicted_s,"
              << "current_gain_dB,peak_gain_dB,cho_admitted,cho_tte_s,oracle_admitted,"
              << "trigger_type,tte_saturated\n";
    g_satTrackFile.open(outputDir + "/satellite_tracks.csv");
    g_satTrackFile << "time_s,sat_id,lat,lon,altitude_km,velocity_mps\n";
    g_ueTrackFile.open(outputDir + "/ue_tracks.csv");
    g_ueTrackFile << "time_s,ue_id,lat,lon,serving_cell,serving_sat,sinr_dB,"
                  << "mobility_type,ho_state,elevation_deg\n";
    g_kpiFile.open(outputDir + "/kpi_timeseries.csv");
    g_kpiFile << "time_s,total_hos,successful_hos,failed_hos,ping_pongs,"
              << "ho_success_rate,avg_sinr_dB,ho_rate_per_ue_per_min\n";
    g_satGeo.open(outputDir + "/satellite_positions.geojson");
    g_ueGeo.open(outputDir + "/ue_positions.geojson");
    g_beamGeo.open(outputDir + "/beam_footprints.geojson");
    g_hoGeo.open(outputDir + "/handover_events.geojson");
    g_satGeo << "{\"type\":\"FeatureCollection\",\"features\":[\n";
    g_ueGeo << "{\"type\":\"FeatureCollection\",\"features\":[\n";
    g_beamGeo << "{\"type\":\"FeatureCollection\",\"features\":[\n";
    g_hoGeo << "{\"type\":\"FeatureCollection\",\"features\":[\n";

    // ---- Optional 3D scene trace (Kepler+J2 sats + TR 38.811 UEs) ----
    Ptr<ntnobs::NtnSceneRecorder> scene;
    if (!netSimOut.empty() || !czmlOut.empty())
    {
        scene = CreateObject<ntnobs::NtnSceneRecorder>();
        scene->SetFrame(ntnobs::NtnSceneRecorder::EcefGlobal);
        scene->TrackNode(servSatNode.Get(0), ntnobs::NtnSceneRecorder::Sat, "serving-sat");
        for (uint32_t i = 0; i < ueNodes.GetN(); ++i)
        {
            scene->TrackNode(ueNodes.Get(i), ntnobs::NtnSceneRecorder::Ue,
                             "ue-" + std::to_string(i));
        }
        scene->SetSampleInterval(Seconds(g_dt));
        if (!netSimOut.empty())
        {
            scene->EnableNetSimulyzer(netSimOut);
        }
        if (!czmlOut.empty())
        {
            scene->EnableCzml(czmlOut);
        }
        scene->Start();
    }

    Simulator::Schedule(Seconds(1.0), &ChoTick);
    Simulator::Stop(Seconds(simTime));
    Simulator::Run();
    if (scene)
    {
        scene->Stop();
        std::cout << "  [scene] 3D trace events: " << scene->GetEventCount() << "\n";
    }
    rs.Collect();
    rs.WriteHealthReport();
    if (g_hoRec)
    {
        g_hoRec->WriteCsv(outputDir + "/handover_events_measured.csv");
        g_hoRec->WriteKpm(outputDir + "/ho_kpm_measured.csv");
        std::cout << "  [measured HO KPIs] RRC handovers " << g_hoRec->GetHandoverCount(true)
                  << " ok / " << g_hoRec->GetHandoverFailureCount() << " failed, C-plane mean "
                  << g_hoRec->GetMeanCplaneMs() << " ms, U-plane gap mean "
                  << g_hoRec->GetMeanUplaneGapMs() << " ms, ping-pong(1 s) "
                  << g_hoRec->GetPingPongCount(Seconds(1)) << ", RLF " << g_hoRec->GetTotalRlfCount()
                  << "\n";
    }

    // Close GeoJSON + CSV.
    g_satGeo << "\n]}";
    g_ueGeo << "\n]}";
    g_beamGeo << "\n]}";
    g_hoGeo << "\n]}";
    g_satGeo.close();
    g_ueGeo.close();
    g_beamGeo.close();
    g_hoGeo.close();
    g_hoFile.close();
    g_measFile.close();
    g_tteFile.close();
    g_satTrackFile.close();
    g_ueTrackFile.close();
    g_kpiFile.close();

    // KPI summary (HO counts from the real algorithm, avg SINR measured).
    const double measSinrMean = rs.GetMeanDlSinrDb();
    // A trigger that admitted nothing for an entire run must say so. Without
    // this the run writes a full set of plausible CSVs, reports a 100 percent
    // success rate over zero handovers, and looks like a mobility result.
    if (g_admitTicks == 0)
    {
        std::cout << "\n  WARNING: the CHO algorithm admitted no candidate on any decision tick.\n"
                  << "           No handover in this run came from the " << g_algorithm
                  << " trigger.\n";
        if (g_d1Gated)
        {
            std::cout << "           The usual cause is d1Threshold (" << (g_d1Threshold / 1000.0)
                      << " km) being sized like a beam footprint while the D1 reference\n"
                      << "           is the sub-satellite point, which at this altitude is "
                      << "hundreds of km from the terminal\n"
                      << "           for most of a pass.\n";
        }
        // Say what would have covered THIS pass, rather than leaving the reader
        // to derive it. Ground range from terminal to sub-satellite point at
        // elevation e on a shell of altitude h:
        //     psi = acos(Re cos e / (Re + h)) - e,  d = Re psi.
        if (g_d1Gated && g_minServElevDeg < 1e8)
        {
            const double kRe = 6371e3;
            const double e = g_minServElevDeg * M_PI / 180.0;
            const double psi = std::acos(kRe * std::cos(e) / (kRe + g_leoAltM)) - e;
            const double needM = kRe * psi;
            std::cout << "           This run's serving elevation reached "
                      << std::fixed << std::setprecision(1) << g_minServElevDeg
                      << " deg, where the terminal is "
                      << std::setprecision(0) << (needM / 1000.0)
                      << " km from the sub-satellite point.\n"
                      << "           --d1Threshold=" << std::setprecision(0) << needM
                      << " would have covered the whole pass.\n";
        }
        if (g_d1Gated)
        {
            std::cout << "           Alternatively select a trigger that does not gate on D1.\n";
        }
        else
        {
            std::cout << "           See tte_computations.csv and handover_events.csv for the "
                         "per-tick inputs.\n";
        }
    }
    std::ofstream kpiSummary(outputDir + "/kpi_summary.txt");
    kpiSummary << "=== NTN-CHO KPI Summary (REAL plane) ===\n"
               << "Trigger Type: " << algorithm << "\n"
               << "D1 Threshold: " << d1Threshold << " m\n"
               << "Quality Threshold: " << qualityTh << " dB\n"
               << "TTE Minimum: " << tteMinSec << " s (algorithm, --tteMin); oracle column "
               << tteMinimum << " s (--tteMinimum)\n\n"
               << "Total Handovers:     " << g_totalHos << "\n"
               << "Successful HOs:      " << g_successHos << "\n"
               << "Failed HOs:          " << g_failedHos << "\n"
               << "Ping-Pong Events:    " << g_ppCount << "\n"
               << std::fixed << std::setprecision(2)
               << "HO Success Rate:     ";
    if (g_totalHos == 0 && zeroAttemptRate == "na")
    {
        kpiSummary << "n/a (0 attempts)\n";
    }
    else
    {
        kpiSummary << (g_totalHos > 0 ? 100.0 * g_successHos / g_totalHos : 100.0) << " %\n";
    }
    kpiSummary
               << "Measured serving SINR (mean): " << measSinrMean << " dB\n"
               << "Measured DL throughput:       " << rs.GetRxThroughputMbps()
               << " Mbps\n"
               << "Measured DL delay (mean):     " << rs.GetMeanDelayMs() << " ms\n";
    kpiSummary.close();

    const auto st = g_cho->GetMechanismStats();
    std::cout << "\n============================================\n"
              << "  SIMULATION COMPLETE (REAL plane)\n"
              << "  Algorithm:      " << algorithm << "\n"
              << "  Total HOs:      " << g_totalHos << "\n"
              << "  Success Rate:   " << std::fixed << std::setprecision(1);
    if (g_totalHos == 0 && zeroAttemptRate == "na")
    {
        std::cout << "n/a (0 attempts)\n";
    }
    else
    {
        std::cout << (g_totalHos > 0 ? 100.0 * g_successHos / g_totalHos : 100.0) << " %\n";
    }
    std::cout
              << "  measured SINR:  " << std::setprecision(2) << measSinrMean << " dB\n"
              << "  measured thr:   " << rs.GetRxThroughputMbps() << " Mbps\n"
              << "  RACH-less exec: " << st.rachLessExecutions << "\n"
              << "  last interrupt: " << st.lastInterruptionMs << " ms\n"
              << "  Output:         " << outputDir << "/\n"
              << "============================================\n";

    Simulator::Destroy();
    return 0;
}
