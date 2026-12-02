/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Muhammad Uzair (ns3-ntn-toolkit, Workstream W6)
 */
#include "slice-isolation-monitor.h"

#include "ns3/log.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>

namespace ns3
{
namespace ntnslice
{

NS_LOG_COMPONENT_DEFINE("SliceIsolationMonitor");
NS_OBJECT_ENSURE_REGISTERED(SliceIsolationMonitor);

TypeId
SliceIsolationMonitor::GetTypeId()
{
    static TypeId tid = TypeId("ns3::ntnslice::SliceIsolationMonitor")
                           .SetParent<Object>()
                           .SetGroupName("NtnSlice")
                           .AddConstructor<SliceIsolationMonitor>()
                           .AddTraceSource("Breach",
                                           "Slice SLA breach event",
                                           MakeTraceSourceAccessor(&SliceIsolationMonitor::m_traceBreach),
                                           "ns3::ntnslice::SliceIsolationMonitor::BreachTrace");
    return tid;
}

SliceIsolationMonitor::SliceIsolationMonitor() = default;

void
SliceIsolationMonitor::RegisterSlice(const SliceProfile& profile)
{
    PerSlice ps;
    ps.profile = profile;
    m_slices[profile.snssai] = std::move(ps);
}

void
SliceIsolationMonitor::SetWindow(uint32_t window)
{
    // 0 selects cumulative percentiles; a sliding window has at least 10.
    m_window = (window == 0) ? 0 : std::max<uint32_t>(window, 10);
}

void
SliceIsolationMonitor::RecordPacket(const Snssai& s, double latencyMs, bool delivered)
{
    auto it = m_slices.find(s);
    if (it == m_slices.end())
    {
        return;
    }
    PerSlice& ps = it->second;
    // A lost packet has no delivery latency. The examples record each lost
    // packet with the flow's MEAN delay and record losses last, so on any
    // flow with a few hundred losses the latency window held nothing but that
    // mean and the reported "p99" was the mean. Only deliveries (with a finite
    // latency) are latency samples; losses count toward reliability only.
    if (delivered && std::isfinite(latencyMs))
    {
        ps.latencyMsWindow.push_back(latencyMs);
    }
    ps.deliveredWindow.push_back(delivered);
    // SLICE-2: count every sample, not just the last m_window of them.
    if (delivered)
    {
        ++ps.totalDelivered;
    }
    else
    {
        ++ps.totalLost;
    }
    // m_window == 0: cumulative percentiles over every delivery.
    while (m_window > 0 && ps.latencyMsWindow.size() > m_window)
    {
        ps.latencyMsWindow.pop_front();
    }
    while (ps.deliveredWindow.size() > std::max<uint32_t>(m_window, 200))
    {
        ps.deliveredWindow.pop_front();
    }
}

BreachEvent
SliceIsolationMonitor::EvaluateSlice(const PerSlice& ps) const
{
    BreachEvent ev{};
    ev.snssai = ps.profile.snssai;
    ev.latencyBudgetMs = ps.profile.latencyBudgetMs;
    ev.reliabilityTarget = ps.profile.reliability;
    ev.windowSamples = ps.latencyMsWindow.size();

    // p99 latency
    if (!ps.latencyMsWindow.empty())
    {
        std::vector<double> lat(ps.latencyMsWindow.begin(), ps.latencyMsWindow.end());
        std::sort(lat.begin(), lat.end());
        std::size_t idx = static_cast<std::size_t>(0.99 * (lat.size() - 1));
        ev.observedLatencyP99Ms = lat[idx];
    }
    // loss rate
    // SLICE-2: the loss rate is now cumulative. See the comment on
    // totalDelivered: the windowed version reported insertion order, not loss.
    const uint64_t seen = ps.totalDelivered + ps.totalLost;
    if (seen > 0)
    {
        ev.observedLossRate = static_cast<double>(ps.totalLost) / static_cast<double>(seen);
    }
    else if (!ps.deliveredWindow.empty())
    {
        std::size_t lost = 0;
        for (bool d : ps.deliveredWindow)
        {
            if (!d)
                lost += 1;
        }
        ev.observedLossRate = static_cast<double>(lost) / ps.deliveredWindow.size();
    }
    // A p99 needs enough samples for a 99th percentile to exist. The window
    // holds 200 and the index is floor(0.99 * (n-1)), so with n = 5 the "p99"
    // is the 4th of 5 and one outlier declares an SLA breach for the slice.
    // Nothing downstream filtered on windowSamples, which the event has always
    // carried, so a thin-window verdict would have been counted like any other.
    //
    // Below kMinPercentileSamples the latency verdict is withheld rather than
    // guessed. This changes no shipped result: the isolation example's slices
    // carry 630, 4047 and 18078 packets, so their windows are full.
    static constexpr std::size_t kMinPercentileSamples = 100;
    ev.latencyVerdictWithheld = (ev.windowSamples < kMinPercentileSamples);
    ev.latencyBreach = !ev.latencyVerdictWithheld &&
                       ev.observedLatencyP99Ms > ev.latencyBudgetMs;
    // The reliability verdict needs samples too. It used to be given on any count: a slice
    // with 50 deliveries "met" 0.99999 and a slice with no packet at all never breached.
    ev.reliabilityVerdictWithheld =
        seen < kMinPercentileSamples ||
        (ps.totalLost == 0 && static_cast<double>(seen) * (1.0 - ev.reliabilityTarget) < 1.0);
    ev.reliabilityBreach = !ev.reliabilityVerdictWithheld &&
                           (1.0 - ev.observedLossRate) < ev.reliabilityTarget;
    return ev;
}

std::vector<BreachEvent>
SliceIsolationMonitor::EvaluateAll() const
{
    std::vector<BreachEvent> out;
    out.reserve(m_slices.size());
    for (const auto& [k, ps] : m_slices)
    {
        BreachEvent ev = EvaluateSlice(ps);
        if (ev.latencyBreach || ev.reliabilityBreach)
        {
            const_cast<BreachTrace&>(m_traceBreach)(ev);
        }
        out.push_back(ev);
    }
    return out;
}

std::size_t
SliceIsolationMonitor::BreachCount() const
{
    std::size_t n = 0;
    for (const auto& [k, ps] : m_slices)
    {
        BreachEvent ev = EvaluateSlice(ps);
        if (ev.latencyBreach || ev.reliabilityBreach)
            n += 1;
    }
    return n;
}

} // namespace ntnslice
} // namespace ns3
