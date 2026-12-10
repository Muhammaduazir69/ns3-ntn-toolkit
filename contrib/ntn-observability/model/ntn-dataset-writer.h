/*
 * ntn-dataset@1 writer for examples that are not built on NtnRealStackHelper (sweeps,
 * calibration tools, custom forwarding planes). It writes the same repro-manifest.json and a
 * long-format sim_health.csv (metric,value,floor,pass,provenance) that helper-built examples
 * write, so every example's run directory carries the dataset standard. The provenance class
 * says how the headline numbers were obtained: "measured" (packets through a simulated data
 * plane) or "analytic" (closed form, no packets). Plan: plan/MASTER_PLAN_GLOBE_DATASET_E2E_2026-11.md.
 */
#ifndef NTN_DATASET_WRITER_H
#define NTN_DATASET_WRITER_H

#include "ntn-repro-manifest.h"
#include "ntn-scene-recorder.h"

#include "ns3/double.h"
#include "ns3/mobility-model.h"
#include "ns3/node-list.h"
#include "ns3/node-container.h"
#include "ns3/node.h"

#include "ns3/rng-seed-manager.h"
#include "ns3/simulator.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <set>
#include <chrono>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace ns3
{
namespace ntnobs
{

struct DatasetMetric
{
    std::string metric;
    std::string value;
    std::string provenance; ///< measured | config | geometry | standard-constant | analytic
};

/// One CSV field, quoted as in RFC 4180 when it holds a comma, a quote or a line break, so a
/// metric value such as "a,b" does not split its row. Other values are written unchanged.
inline std::string
CsvField(const std::string& v)
{
    if (v.find_first_of(",\"\r\n") == std::string::npos)
    {
        return v;
    }
    std::string out = "\"";
    for (char c : v)
    {
        if (c == '"')
        {
            out += '"';
        }
        out += c;
    }
    out += '"';
    return out;
}

/// A measured value as a CSV cell: empty when it was not measured (`measured` false, for example
/// a mean over zero packets) or is not finite. ntn-dataset@1 writes "not measured" as an empty
/// cell, never as 0, -1 or "nan".
inline std::string
MeasuredOrEmpty(double v, bool measured = true)
{
    if (!measured || !std::isfinite(v))
    {
        return std::string();
    }
    std::ostringstream f;
    f << std::setprecision(10) << v;
    return f.str();
}

namespace detail
{
/// File-clock time at process start (static initialization), to tell a
/// sim_health.csv this process wrote from one an earlier run left behind.
inline std::filesystem::file_time_type
ProcessStartFileTime()
{
    static const std::filesystem::file_time_type t0 =
        std::filesystem::file_time_type::clock::now() - std::chrono::seconds(1);
    return t0;
}
inline const auto kProcessStartInit = ProcessStartFileTime(); // force early init
} // namespace detail

/// Writes `<outDir>/repro-manifest.json` and `<outDir>/sim_health.csv`.
/// `provenanceClass` is "measured" or "analytic". Returns false if a file could not be written.
inline bool
WriteDatasetRecord(const std::string& outDir,
                   const std::string& scenario,
                   const std::string& provenanceClass,
                   int argc,
                   char** argv,
                   const std::vector<DatasetMetric>& metrics = {},
                   const std::map<std::string, std::string>& extras = {})
{
    std::error_code ec;
    const std::string dir = outDir.empty() ? std::string(".") : outDir;
    std::filesystem::create_directories(dir, ec);
    NtnReproManifest m;
    m.SetScenarioName(scenario)
        .SetScenarioDuration(Simulator::Now().GetSeconds())
        .SetRng(RngSeedManager::GetSeed(), RngSeedManager::GetRun())
        .SetCliArgv(argc, argv)
        .AddExtra("dataset_schema", "ntn-dataset@1")
        .AddExtra("provenance_class", provenanceClass)
        .AddExtra("built_on", "custom data plane or analytic tool (no NtnRealStackHelper)");
    for (const auto& [k, v] : extras)
    {
        m.AddExtra(k, v);
    }
    bool ok = m.WriteJson(dir + "/repro-manifest.json");
    // Merge, never truncate. An example that wrote its measured rows (OWD,
    // jitter, loss, BLER, gates) to sim_health.csv BEFORE calling this used to
    // lose them all: the file was reopened for writing and only the 3 config
    // rows survived (ntn-constellation-isl-routed-traffic, -real-routed).
    // Rows this process already wrote are kept unless this call writes the same
    // metric; a file left by an EARLIER process (a rerun into the same
    // directory) is older than this process and is replaced.
    const std::string path = dir + "/sim_health.csv";
    std::vector<std::string> kept;
    {
        std::error_code e2;
        const auto mt = std::filesystem::last_write_time(path, e2);
        if (!e2 && mt >= detail::ProcessStartFileTime())
        {
            std::set<std::string> ours = {"sim_time_s", "provenance_class", "rng_run"};
            for (const auto& x : metrics)
            {
                ours.insert(x.metric);
            }
            std::ifstream in(path);
            std::string line;
            bool header = true;
            while (std::getline(in, line))
            {
                if (header)
                {
                    header = false;
                    continue;
                }
                const std::string key = line.substr(0, line.find(','));
                if (!line.empty() && !ours.count(key))
                {
                    kept.push_back(line);
                }
            }
        }
    }
    std::ofstream h(path);
    if (!h)
    {
        return false;
    }
    h << "metric,value,floor,pass,provenance\n";
    h << "sim_time_s," << Simulator::Now().GetSeconds() << ",-,-,config\n";
    h << "provenance_class," << CsvField(provenanceClass) << ",-,-,config\n";
    h << "rng_run," << RngSeedManager::GetRun() << ",-,-,config\n";
    for (const auto& x : metrics)
    {
        h << CsvField(x.metric) << "," << CsvField(x.value) << ",-,-," << CsvField(x.provenance)
          << "\n";
    }
    for (const auto& line : kept)
    {
        h << line << "\n";
    }
    return ok && h.good();
}

/**
 * Give every satellite mobility model that is not attached to a node its own device-less node, so
 * a recorded scene can draw it (the auto scene of NtnRealStackHelper draws orbiting nodes the radio
 * stack does not own as context satellites, "ctx-sat-<id>"). For constellation members that only
 * feed a contact-graph scheduler, an O-RAN candidate list or a TTE predictor. The nodes carry no
 * devices, so the network and its measurements are unchanged; call it after the scenario created
 * its own nodes so their ids do not shift. Models already aggregated to a node are skipped.
 * Returns the new nodes.
 */
template <typename MobPtr>
inline NodeContainer
AddContextSatelliteNodes(const std::vector<MobPtr>& mobs)
{
    NodeContainer out;
    for (const auto& m : mobs)
    {
        if (!m || m->template GetObject<Node>())
        {
            continue;
        }
        Ptr<Node> n = CreateObject<Node>();
        n->AggregateObject(m);
        out.Add(n);
    }
    return out;
}

/**
 * Frame of a scene: a scenario that projects SGP4 into a local east-north-up frame
 * (NtnEnuProjectionMobilityModel, read through its read-only Reference* attributes) records an
 * ENU scene about that model's origin; otherwise node positions are taken as Earth-fixed (ECEF).
 * Returns true and the origin when the scene is ENU.
 */
inline bool
ConfigureSceneFrame(Ptr<NtnSceneRecorder> rec, double& lat0, double& lon0, double& alt0)
{
    for (uint32_t i = 0; i < NodeList::GetNNodes(); ++i)
    {
        Ptr<MobilityModel> mm = NodeList::GetNode(i)->GetObject<MobilityModel>();
        DoubleValue la, lo, al;
        if (mm && mm->GetAttributeFailSafe("ReferenceLatitude", la) &&
            mm->GetAttributeFailSafe("ReferenceLongitude", lo) &&
            mm->GetAttributeFailSafe("ReferenceAltitude", al))
        {
            lat0 = la.Get();
            lon0 = lo.Get();
            alt0 = al.Get();
            rec->SetFrame(NtnSceneRecorder::LocalEnu);
            rec->SetEnuReference(lat0, lon0, alt0);
            return true;
        }
    }
    rec->SetFrame(NtnSceneRecorder::EcefGlobal);
    return false;
}

/**
 * Globe scene for examples not built on NtnRealStackHelper: at t = 0, track every node whose
 * mobility model reports an Earth-fixed (ECEF) position, classify it (satellite above 160 km,
 * HAPS above 15 km, aircraft above 1 km when it is also more than 1 km above the scene's ground
 * or faster than 70 m/s, ground terminal otherwise), write
 * `<outDir>/scene.czml` when the simulator is destroyed and, when NTN_LIVE_SCENE=1, stream
 * ##NTNSCENE## frames. Nodes in a local Cartesian frame (|p| below 6,200 km) are skipped, so
 * a scenario without real geography records nothing. Call once, before Simulator::Run().
 */
inline void
StartSceneFromNodeList(const std::string& outDirIn)
{
    const std::string outDir = outDirIn.empty() ? std::string(".") : outDirIn;
    Simulator::ScheduleNow([outDir]() {
        if (std::getenv("NTN_SCENE_DEBUG"))
        {
            std::cerr << "[scene] t=0 nodes=" << NodeList::GetNNodes()
                      << " active=" << NtnSceneRecorder::ActiveCount() << "\n";
        }
        if (std::getenv("NTN_SCENE_OFF") || NtnSceneRecorder::ActiveCount() > 0)
        {
            return;
        }
        Ptr<NtnSceneRecorder> rec = CreateObject<NtnSceneRecorder>();
        rec->SetSampleInterval(Seconds(1.0));
        rec->SetFrameBudget(150);
        double lat0 = 0, lon0 = 0, alt0 = 0;
        const bool enu = ConfigureSceneFrame(rec, lat0, lon0, alt0);
        uint32_t tracked = 0;
        // Height alone cannot tell an aircraft from a terminal on high ground (a site at 2228 m
        // labeled every Wi-Fi station "air-<id>"). The ground of the scene is the ENU origin, or
        // in an Earth-fixed scene the lowest tracked node.
        struct Seen
        {
            Ptr<Node> node;
            double h;
            double speed;
        };
        std::vector<Seen> seen;
        double hGround = enu ? alt0 : 1e12;
        for (uint32_t i = 0; i < NodeList::GetNNodes(); ++i)
        {
            Ptr<Node> n = NodeList::GetNode(i);
            Ptr<MobilityModel> mm = n->GetObject<MobilityModel>();
            if (!mm)
            {
                continue;
            }
            const Vector p = mm->GetPosition();
            const double r = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (std::getenv("NTN_SCENE_DEBUG"))
            {
                std::cerr << "[scene] node " << n->GetId() << " " << mm->GetInstanceTypeId().GetName()
                          << " |p|=" << r << " m" << (enu ? " (enu)" : "") << "\n";
            }
            double h = 0;
            if (enu)
            {
                if (r > 5.0e7)
                {
                    continue;
                }
                h = alt0 + p.z; // up component; curvature is small at LEO slant ranges here
            }
            else
            {
                if (r < 6.2e6 || r > 5.0e7)
                {
                    continue; // local frame or not on/near the Earth
                }
                // WGS84 geodetic height (Bowring single iteration, < 1 m at these altitudes)
                const double a = 6378137.0, e2 = 6.69437999014e-3, b = a * std::sqrt(1 - e2);
                const double pxy = std::sqrt(p.x * p.x + p.y * p.y);
                const double th = std::atan2(p.z * a, pxy * b);
                const double lat = std::atan2(p.z + (e2 * a * a / (b * b) - e2) * b * std::pow(std::sin(th), 3),
                                              pxy - e2 * a * std::pow(std::cos(th), 3));
                const double nrad = a / std::sqrt(1 - e2 * std::sin(lat) * std::sin(lat));
                h = (std::abs(std::cos(lat)) > 1e-9) ? pxy / std::cos(lat) - nrad : std::abs(p.z) - b;
            }
            const Vector vel = mm->GetVelocity();
            seen.push_back({n, h, std::sqrt(vel.x * vel.x + vel.y * vel.y + vel.z * vel.z)});
            if (!enu)
            {
                hGround = std::min(hGround, h);
            }
        }
        for (const auto& [n, h, speed] : seen)
        {
            const bool airborne = h > 1e3 && (h - hGround > 1e3 || speed > 70.0);
            NtnSceneRecorder::NodeKind k = h > 160e3   ? NtnSceneRecorder::Sat
                                           : h > 15e3  ? NtnSceneRecorder::Haps
                                           : airborne  ? NtnSceneRecorder::Aircraft
                                                       : NtnSceneRecorder::Ue;
            const char* tag = k == NtnSceneRecorder::Sat        ? "sat-"
                              : k == NtnSceneRecorder::Haps     ? "haps-"
                              : k == NtnSceneRecorder::Aircraft ? "air-"
                                                                : "ground-";
            rec->TrackNode(n, k, tag + std::to_string(n->GetId()));
            ++tracked;
        }
        if (tracked == 0)
        {
            return;
        }
        std::error_code ec;
        std::filesystem::create_directories(outDir, ec);
        rec->EnableCzml(outDir + "/scene.czml");
        const char* live = std::getenv("NTN_LIVE_SCENE");
        if (live && std::string(live) == "1")
        {
            rec->EnableLiveStdout(true);
        }
        rec->Start();
        Simulator::ScheduleDestroy([rec]() { rec->Stop(); });
    });
}

} // namespace ntnobs
} // namespace ns3

#endif // NTN_DATASET_WRITER_H
