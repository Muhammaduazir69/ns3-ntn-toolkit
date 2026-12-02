/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
// Copyright (c) 2026 Muhammad Uzair
// SPDX-License-Identifier: GPL-2.0-only

#include "sionna-udp-transport.h"

#include "ns3/log.h"
#include "ns3/string.h"
#include "ns3/uinteger.h"

#include <arpa/inet.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <netinet/in.h>
#include <sstream>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("SionnaUdpTransport");

TypeId
SionnaUdpTransport::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::SionnaUdpTransport")
            .SetParent<SionnaTransport>()
            .SetGroupName("NtnSionna")
            .AddConstructor<SionnaUdpTransport>()
            .AddAttribute("ServerHost",
                          "Host of the sionna-server.py UDP endpoint",
                          StringValue("127.0.0.1"),
                          MakeStringAccessor(&SionnaUdpTransport::m_host),
                          MakeStringChecker())
            .AddAttribute("ServerPort",
                          "UDP port the sionna-server.py listens on",
                          UintegerValue(8765),
                          MakeUintegerAccessor(&SionnaUdpTransport::m_port),
                          MakeUintegerChecker<uint16_t>())
            .AddAttribute("TimeoutMs",
                          "Per-query UDP wait before failing",
                          UintegerValue(50),
                          MakeUintegerAccessor(&SionnaUdpTransport::m_timeoutMs),
                          MakeUintegerChecker<uint32_t>(1, 60'000));
    return tid;
}

SionnaUdpTransport::SionnaUdpTransport()
    : m_host("127.0.0.1"),
      m_port(8765),
      m_timeoutMs(50),
      m_sock(-1)
{
}

SionnaUdpTransport::~SionnaUdpTransport()
{
    if (m_sock >= 0)
    {
        close(m_sock);
        m_sock = -1;
    }
}

void
SionnaUdpTransport::SetServer(const std::string& host, uint16_t port)
{
    m_host = host;
    m_port = port;
    if (m_sock >= 0)
    {
        close(m_sock);
        m_sock = -1;
    }
}

void
SionnaUdpTransport::SetTimeoutMs(uint32_t timeoutMs)
{
    m_timeoutMs = timeoutMs;
    if (m_sock >= 0)
    {
        close(m_sock);
        m_sock = -1;
    }
}

bool
SionnaUdpTransport::EnsureSocket() const
{
    if (m_sock >= 0)
    {
        return true;
    }
    int s = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0)
    {
        NS_LOG_WARN("socket() failed: " << std::strerror(errno));
        return false;
    }
    struct timeval tv;
    tv.tv_sec = m_timeoutMs / 1000;
    tv.tv_usec = (m_timeoutMs % 1000) * 1000;
    if (::setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) < 0)
    {
        NS_LOG_WARN("SO_RCVTIMEO failed: " << std::strerror(errno));
        close(s);
        return false;
    }
    m_sock = s;
    return true;
}

std::string
SionnaUdpTransport::BuildRequestJson(const Request& req, uint64_t wireId)
{
    std::ostringstream req_os;
    // 12 significant digits. With 6, an ECEF coordinate (6.4e6 m) was rounded
    // to 10 m and a frequency such as 28.05e9 Hz to 28.1e9.
    req_os.precision(12);
    req_os << "{\"tx\":[" << req.tx_x << "," << req.tx_y << "," << req.tx_z
           << "],\"rx\":[" << req.rx_x << "," << req.rx_y << "," << req.rx_z
           << "],\"freq_hz\":" << req.freq_hz
           << ",\"id\":" << wireId
           // SIONNA-01: emit los_only explicitly. Omitting it let the server's
           // own default (true) silently disable every propagation mechanism.
           << ",\"los_only\":" << (req.los_only ? "true" : "false");
    auto emitArray = [](std::ostringstream& os,
                        const char* key,
                        const MimoArrayConfig& a) {
        os << ",\"" << key << "\":{\"rows\":" << static_cast<unsigned>(a.rows)
           << ",\"cols\":" << static_cast<unsigned>(a.cols)
           << ",\"spacing_lambda\":" << a.spacing_lambda
           << ",\"pattern\":\"" << a.pattern << "\""
           << ",\"polarization\":\"" << a.polarization << "\"}";
    };
    if (req.tx_array.has_value())
    {
        emitArray(req_os, "tx_array", *req.tx_array);
    }
    if (req.rx_array.has_value())
    {
        emitArray(req_os, "rx_array", *req.rx_array);
    }
    if (req.ris.has_value())
    {
        const RisConfig& r = *req.ris;
        req_os << ",\"ris\":{"
               << "\"pos\":[" << r.pos_x << "," << r.pos_y << "," << r.pos_z << "],"
               << "\"normal\":[" << r.normal_x << "," << r.normal_y << "," << r.normal_z << "],"
               << "\"rows\":" << static_cast<unsigned>(r.rows)
               << ",\"cols\":" << static_cast<unsigned>(r.cols)
               << ",\"spacing_lambda\":" << r.spacing_lambda
               << ",\"phase_profile\":\"" << r.phase_profile << "\""
               << ",\"focal\":[" << r.focal_x << "," << r.focal_y << "," << r.focal_z << "]"
               << "}";
    }
    req_os << "}";
    return req_os.str();
}

namespace
{

/// True when the JSON text carries "key": true (key includes its quotes).
bool
JsonFlagIsTrue(const char* json, const char* key)
{
    const char* k = std::strstr(json, key);
    if (!k)
    {
        return false;
    }
    const char* c = std::strchr(k, ':');
    if (!c)
    {
        return false;
    }
    ++c;
    while (*c == ' ' || *c == '\t')
    {
        ++c;
    }
    return std::strncmp(c, "true", 4) == 0;
}

} // namespace

SionnaTransport::Response
SionnaUdpTransport::Query(const Request& req) const
{
    Response rsp{std::numeric_limits<double>::infinity(), 0, 0.0, false};
    if (!EnsureSocket())
    {
        ++m_failures;
        return rsp;
    }

    struct sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(m_port);
    if (::inet_pton(AF_INET, m_host.c_str(), &dst.sin_addr) != 1)
    {
        NS_LOG_WARN("inet_pton failed for host=" << m_host);
        ++m_failures;
        return rsp;
    }

    const uint64_t wireId = ++m_wireSeq;
    const std::string reqStr = BuildRequestJson(req, wireId);
    if (reqStr.size() >= 2048)
    {
        NS_LOG_WARN("request too large (" << reqStr.size() << " B)");
        ++m_failures;
        return rsp;
    }
    const char* buf = reqStr.c_str();
    const int n = static_cast<int>(reqStr.size());

    auto t0 = std::chrono::steady_clock::now();
    ssize_t sent = ::sendto(m_sock, buf, n, 0,
                            reinterpret_cast<struct sockaddr*>(&dst), sizeof(dst));
    if (sent != n)
    {
        NS_LOG_WARN("sendto failed: " << std::strerror(errno));
        ++m_failures;
        return rsp;
    }
    ++m_queriesSent;

    // Wait for the reply to THIS request. A reply to an earlier query that
    // timed out (the first query on a cold server takes seconds) is still in
    // the socket buffer; taking the first datagram returned it for the wrong
    // tx/rx pair, and every later query was then answered one step late.
    char rspBuf[2048];
    ssize_t got = 0;
    const auto deadline = t0 + std::chrono::milliseconds(m_timeoutMs);
    while (true)
    {
        got = ::recv(m_sock, rspBuf, sizeof(rspBuf) - 1, 0);
        if (got <= 0)
        {
            break;
        }
        rspBuf[got] = '\0';
        const char* idKey = std::strstr(rspBuf, "\"id\"");
        const char* idColon = idKey ? std::strchr(idKey, ':') : nullptr;
        if (!idColon)
        {
            break; // a server that does not echo ids: nothing to match on
        }
        const long long rid = std::atoll(idColon + 1);
        if (rid == static_cast<long long>(wireId) ||
            (rid < 0 && std::strstr(rspBuf, "\"error\"")))
        {
            break; // ours, or an error for a request the server could not parse
        }
        ++m_staleReplies;
        if (std::chrono::steady_clock::now() >= deadline)
        {
            got = 0;
            break;
        }
    }
    auto t1 = std::chrono::steady_clock::now();
    m_lastRttMs.store(std::chrono::duration<double, std::milli>(t1 - t0).count());

    if (got <= 0)
    {
        ++m_timeouts;
        return rsp;
    }

    rsp.ris_applied = JsonFlagIsTrue(rspBuf, "\"ris_applied\"");
    if (std::strstr(rspBuf, "\"error\""))
    {
        NS_LOG_WARN("server refused the query: " << rspBuf);
        ++m_failures;
        return rsp;
    }

    // Cheap targeted JSON scan — server response is tightly schema'd.
    const char* k = std::strstr(rspBuf, "\"path_loss_db\"");
    if (!k)
    {
        ++m_failures;
        return rsp;
    }
    const char* colon = std::strchr(k, ':');
    if (!colon)
    {
        ++m_failures;
        return rsp;
    }
    rsp.path_loss_db = std::atof(colon + 1);
    rsp.ok = std::isfinite(rsp.path_loss_db);
    // The server found no path and substituted closed-form free space. That is
    // not a ray-traced answer (for a blocked line of sight it is the opposite
    // of the truth), so it is a failed query for the caller.
    rsp.fspl_fallback = JsonFlagIsTrue(rspBuf, "\"fspl_fallback\"");
    // A RIS the server did not confirm was not in the traced scene.
    const bool risMissing = req.ris.has_value() && !rsp.ris_applied;
    if (rsp.fspl_fallback || risMissing)
    {
        NS_LOG_WARN((rsp.fspl_fallback ? "server answered free space (no traced path)"
                                       : "server did not apply the requested RIS"));
        rsp.path_loss_db = std::numeric_limits<double>::infinity();
        rsp.ok = false;
        ++m_failures;
        return rsp;
    }

    // Optional n_paths / compute_ms / tx_ports / rx_ports fields.
    // Best-effort parse; missing fields are OK.
    if (const char* p = std::strstr(rspBuf, "\"n_paths\""))
    {
        if (const char* c = std::strchr(p, ':'))
        {
            rsp.n_paths = static_cast<uint32_t>(std::atoi(c + 1));
        }
    }
    if (const char* p = std::strstr(rspBuf, "\"compute_ms\""))
    {
        if (const char* c = std::strchr(p, ':'))
        {
            rsp.compute_ms = std::atof(c + 1);
        }
    }
    if (const char* p = std::strstr(rspBuf, "\"tx_ports\""))
    {
        if (const char* c = std::strchr(p, ':'))
        {
            rsp.tx_ports = static_cast<uint16_t>(std::atoi(c + 1));
        }
    }
    if (const char* p = std::strstr(rspBuf, "\"rx_ports\""))
    {
        if (const char* c = std::strchr(p, ':'))
        {
            rsp.rx_ports = static_cast<uint16_t>(std::atoi(c + 1));
        }
    }
    return rsp;
}

} // namespace ns3
