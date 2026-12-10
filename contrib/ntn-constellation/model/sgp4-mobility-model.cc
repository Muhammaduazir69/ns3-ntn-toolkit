/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
// Copyright (c) 2026 Muhammad Uzair
// SPDX-License-Identifier: GPL-2.0-only

#include "sgp4-mobility-model.h"

#include "ns3/geographic-positions.h"

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/global-value.h"
#include "ns3/uinteger.h"
#include "ns3/abort.h"
#include "ns3/log.h"
#include "ns3/satellite-sgp4io.h"   // twoline2rv
#include "ns3/satellite-sgp4unit.h" // elsetrec, sgp4, gravconsttype
#include "ns3/simulator.h"

#include <cmath>
#include <cstring>

namespace ns3
{
namespace ntncon
{

/// Full Vallado SGP4 record, reusing the satellite module's reference port.
struct ValladoState
{
    std::string line1;
    std::string line2;
    elsetrec rec{};
    bool ready{false};
};

NS_LOG_COMPONENT_DEFINE("Sgp4MobilityModel");
NS_OBJECT_ENSURE_REGISTERED(Sgp4MobilityModel);

namespace
{

/// TLEs loaded with a failing line checksum, all models of the process.
uint64_t g_tleChecksumMismatches = 0;

constexpr double kPi = M_PI;
constexpr double kTwoPi = 2.0 * M_PI;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

/// Solve Kepler's equation M = E - e*sin(E) for E by Newton iteration.
double
SolveKepler(double M, double e)
{
    // Wrap M into (-pi, pi].
    while (M > kPi)
        M -= kTwoPi;
    while (M <= -kPi)
        M += kTwoPi;
    double E = (e < 0.8) ? M : kPi;
    for (int it = 0; it < 20; ++it)
    {
        const double f = E - e * std::sin(E) - M;
        const double fp = 1.0 - e * std::cos(E);
        const double dE = f / fp;
        E -= dE;
        if (std::abs(dE) < 1e-12)
            break;
    }
    return E;
}

/// Unix seconds from Julian Date.
double
JulianToUnix(double jd)
{
    return (jd - 2440587.5) * 86400.0;
}

/// WGS-72 is the gravity model SGP4 was fit against (Vallado recommendation,
/// matching the satellite module's SatSGP4MobilityModel).
constexpr gravconsttype kWGeoSys = wgs72;

/// Greenwich Mean Sidereal Time (radians) from Julian Date. Accurate to
/// ~arcsec for the v2.1 baseline; we don't need ITRF precision yet.
double
GmstRad(double unix_s)
{
    // Days since J2000.0 (2000-01-01 12:00 UTC = Unix 946728000), formed from the Unix time
    // directly. Going through a full Julian date (about 2.46e6) first leaves only ~40 us of time
    // resolution in a double, which made the Earth-fixed frame jitter by centimeters.
    const double sec = unix_s - 946728000.0;
    const double d = sec / 86400.0;
    const double T = d / 36525.0;
    // IAU 1982 formula (degrees) -> rad. 360.98564736629 d is about 3.5e6 deg
    // today, where a double resolves only 5e-10 deg (8e-12 rad): the ECEF
    // position jittered by about 6e-5 m between nearby instants, enough for a
    // 1 ms finite difference to read 3.6 cm/s off the reported velocity. Split
    // the whole turns off exactly: 360 d = (sec mod 86400) / 240 deg for whole
    // seconds, and keep only the small remainder terms in floating point.
    const double sInt = std::floor(sec);
    const double sFrac = sec - sInt;
    double gmst_deg = 280.46061837 + std::fmod(sInt, 86400.0) / 240.0 +
                      (0.98564736629 / 86400.0) * sInt + (360.98564736629 / 86400.0) * sFrac +
                      T * T * (0.000387933 - T / 38710000.0);
    gmst_deg = std::fmod(gmst_deg, 360.0);
    double gmst_rad = gmst_deg * kDegToRad;
    if (gmst_rad < 0.0)
        gmst_rad += kTwoPi;
    return gmst_rad;
}

} // namespace

TypeId
Sgp4MobilityModel::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::ntncon::Sgp4MobilityModel")
            .SetParent<GeocentricConstantPositionMobilityModel>()
            .SetGroupName("NtnConstellation")
            .AddConstructor<Sgp4MobilityModel>()
            .AddAttribute("ElementEpochUnix",
                          "Epoch of the element set (UTC seconds since 1970), read only",
                          TypeId::ATTR_GET,
                          DoubleValue(0.0),
                          MakeDoubleAccessor(&Sgp4MobilityModel::GetElementEpochUnix),
                          MakeDoubleChecker<double>())
            .AddAttribute("NoradId",
                          "Catalog number of the element set (0 for a generated shell), read only",
                          TypeId::ATTR_GET,
                          UintegerValue(0),
                          MakeUintegerAccessor(&Sgp4MobilityModel::GetNoradId),
                          MakeUintegerChecker<uint32_t>())
            .AddAttribute("FromRealTle",
                          "True when the elements came from a real TLE, read only",
                          TypeId::ATTR_GET,
                          BooleanValue(false),
                          MakeBooleanAccessor(&Sgp4MobilityModel::GetFromRealTle),
                          MakeBooleanChecker());
    return tid;
}

Sgp4MobilityModel::Sgp4MobilityModel()
{
    DoubleValue dut1;
    GlobalValue::GetValueByName("NtnUt1MinusUtc", dut1);
    if (dut1.Get() != 0.0)
    {
        SetUt1MinusUtc(dut1.Get());
    }
}

void
Sgp4MobilityModel::SetElements(const KeplerianElements& elements)
{
    m_elements = elements;
    m_fromRealTle = false; // SetTle sets it again after this call
    m_cacheValid = false;
    // Drop any TLE loaded earlier. Propagate() takes the Vallado branch
    // whenever a ready record exists, so keeping it meant GetElements() showed
    // the new orbit while GetPosition() went on flying the old TLE. SetTle()
    // installs a fresh record right after this call.
    m_vallado.reset();
}

Ptr<MobilityModel>
Sgp4MobilityModel::Copy() const
{
    Ptr<Sgp4MobilityModel> copy = CreateObject<Sgp4MobilityModel>(*this);
    if (m_vallado)
    {
        // The copy constructor shares the record; give the copy its own so a
        // SetUseVallado() on one object cannot touch the other.
        copy->m_vallado = std::make_shared<ValladoState>(*m_vallado);
    }
    return copy;
}

bool
Sgp4MobilityModel::SetElementsSgp4(const KeplerianElements& elements)
{
    TleRecord tle;
    if (!MakeTleFromElements(elements, tle))
    {
        SetElements(elements);
        return false;
    }
    if (!SetTle(tle))
    {
        SetElements(elements);
        return false;
    }
    SetUseVallado(true);
    m_fromRealTle = false; // the TLE was generated from Walker/Kepler elements
    // The TLE carries only five catalog digits (norad_id mod 100000); keep the
    // caller's identifier so shells above 1000 satellites (99000 + index) do
    // not wrap onto 0, 1, 2, ...
    m_elements.norad_id = elements.norad_id;
    if (!IsUsingSgp4())
    {
        // SGP4 rejected the synthesized set: fall back to Kepler + J2 on the
        // caller's elements, as documented.
        SetElements(elements);
        return false;
    }
    return true;
}

bool
Sgp4MobilityModel::SetTle(const TleRecord& tle)
{
    KeplerianElements el{};
    if (!tle.ToKeplerian(el))
    {
        NS_LOG_WARN("Sgp4MobilityModel::SetTle: parse failed");
        return false;
    }
    if (!tle.ChecksumOk())
    {
        // Counted, not rejected: hand-made and synthetic lines often carry no
        // valid modulo-10 digit. NS_LOG_WARN is compiled out of the optimized
        // build, so the counters are what a run can assert on.
        ++m_tleChecksumMismatches;
        ++g_tleChecksumMismatches;
        NS_LOG_WARN("Sgp4MobilityModel::SetTle: line checksum mismatch for catalog number "
                    << el.norad_id << "; the element set is loaded as given");
    }
    SetElements(el);
    // Retain the raw lines so the Vallado backend can (re)initialise; both lines
    // must be present and TLE-sized. Always a fresh record: one inherited
    // through the copy constructor may still be shared with the original.
    m_vallado = std::make_shared<ValladoState>();
    m_fromRealTle = true;
    m_vallado->line1 = tle.line1;
    m_vallado->line2 = tle.line2;
    m_vallado->ready = false;
    if (m_useVallado)
    {
        InitVallado();
    }
    return true;
}

void
Sgp4MobilityModel::SetUseVallado(bool on)
{
    m_useVallado = on;
    m_cacheValid = false;
    if (on && m_vallado && !m_vallado->line1.empty() && !m_vallado->ready)
    {
        InitVallado();
    }
}

bool
Sgp4MobilityModel::IsValladoReady() const
{
    return m_vallado && m_vallado->ready;
}

bool
Sgp4MobilityModel::IsUsingSgp4() const
{
    return m_useVallado && m_vallado && m_vallado->ready;
}

void
Sgp4MobilityModel::InitVallado()
{
    if (!m_vallado || m_vallado->line1.size() < 60 || m_vallado->line2.size() < 60)
    {
        return;
    }
    char l1[130];
    char l2[130];
    std::memset(l1, 0, sizeof(l1));
    std::memset(l2, 0, sizeof(l2));
    std::memcpy(l1, m_vallado->line1.c_str(),
                std::min(m_vallado->line1.size(), sizeof(l1) - 1));
    std::memcpy(l2, m_vallado->line2.c_str(),
                std::min(m_vallado->line2.size(), sizeof(l2) - 1));
    double startmfe = 0.0;
    double stopmfe = 0.0;
    double deltamin = 0.0;
    // 'c' catalog run, 'e' epoch-relative time, 'i' improved operation — the
    // same invocation the satellite module uses.
    twoline2rv(l1, l2, 'c', 'e', 'i', kWGeoSys, startmfe, stopmfe, deltamin, m_vallado->rec);
    double r[3];
    double v[3];
    const bool ok = sgp4(kWGeoSys, m_vallado->rec, 0.0, r, v);
    m_vallado->ready = ok && (m_vallado->rec.error == 0);
    if (m_vallado->ready)
    {
        // Anchor the model's epoch to the TLE epoch so tsince == Now exactly.
        m_elements.epoch_unix_s = JulianToUnix(m_vallado->rec.jdsatepoch);
        m_cacheValid = false;
    }
    else
    {
        NS_LOG_WARN("Sgp4MobilityModel::InitVallado: sgp4 init failed (error "
                    << m_vallado->rec.error << ")");
    }
}

void
Sgp4MobilityModel::Propagate(double baseUnix, double relS, Vector& pos_eci, Vector& vel_eci)
    const
{
    // ---- Full Vallado SGP4 path (drag/B* included) ----
    if (m_useVallado && m_vallado && m_vallado->ready)
    {
        ++m_sgp4Calls;
        // Minutes since the element-set epoch, from Unix times. The former
        // (UnixToJulian(unix_s) - jdsatepoch) * 1440 lost the time to ~40 us in the Julian date
        // (about 2.46e6 days in a double), so positions stepped by up to 0.3 m along track and any
        // velocity taken from them by differences was off by decimeters per second.
        const double epochUnix = (m_vallado->rec.jdsatepoch - 2440587.5) * 86400.0;
        const double tsince_min = ((baseUnix - epochUnix) + relS) / 60.0;
        double r[3];
        double v[3];
        if (sgp4(kWGeoSys, m_vallado->rec, tsince_min, r, v) && m_vallado->rec.error == 0)
        {
            // sgp4 returns TEME km / km-s; the GMST-rotation EciToEcef below
            // (the same the satellite module uses) takes TEME -> ECEF.
            pos_eci = Vector(r[0] * 1000.0, r[1] * 1000.0, r[2] * 1000.0);
            vel_eci = Vector(v[0] * 1000.0, v[1] * 1000.0, v[2] * 1000.0);
            return;
        }
        // CVC-12: count it. NS_LOG_WARN is compiled out of the optimized
        // build, so this was a silent degradation: a run could stop being SGP4
        // partway through a pass and still describe itself as SGP4.
        ++m_sgp4Fallbacks;
        NS_LOG_WARN("sgp4 propagation failed (error " << m_vallado->rec.error
                                                      << "); falling back to Kepler+J2");
    }

    const double dt = (baseUnix - m_elements.epoch_unix_s) + relS;
    const double a = m_elements.semi_major_axis_m;
    const double e = m_elements.eccentricity;
    const double i = m_elements.inclination_rad;
    const double n0 = m_elements.MeanMotionRadS();

    // J2 secular rates per Vallado §9 (small-eccentricity approximation).
    const double p = a * (1.0 - e * e);
    const double aRe2 = (kEarthRadiusM / p) * (kEarthRadiusM / p);
    const double cosI = std::cos(i);
    const double sinI = std::sin(i);
    const double raanDot = -1.5 * kEarthJ2 * aRe2 * n0 * cosI;
    const double argpDot =
        0.75 * kEarthJ2 * aRe2 * n0 * (4.0 - 5.0 * sinI * sinI);

    const double raan = m_elements.raan_rad + raanDot * dt;
    const double argp = m_elements.arg_perigee_rad + argpDot * dt;
    const double M = m_elements.mean_anomaly_rad + n0 * dt;
    const double E = SolveKepler(M, e);

    // Position in perifocal frame.
    const double cosE = std::cos(E);
    const double sinE = std::sin(E);
    const double xp = a * (cosE - e);
    const double yp = a * std::sqrt(1.0 - e * e) * sinE;
    // True anomaly (for velocity).
    const double nu = std::atan2(std::sqrt(1.0 - e * e) * sinE, cosE - e);
    const double r = a * (1.0 - e * cosE);
    const double h = std::sqrt(kEarthMuM3S2 * p);
    const double vxp = -h / p * std::sin(nu);
    const double vyp = h / p * (e + std::cos(nu));

    // Rotate perifocal -> ECI: R_z(-raan) * R_x(-i) * R_z(-argp).
    const double cw = std::cos(argp);
    const double sw = std::sin(argp);
    const double co = std::cos(raan);
    const double so = std::sin(raan);
    const double ci = cosI;
    const double si = sinI;

    auto rotate = [&](double xp_, double yp_) -> Vector {
        const double x1 = cw * xp_ - sw * yp_;
        const double y1 = sw * xp_ + cw * yp_;
        // Now rotate by inclination about x.
        const double x2 = x1;
        const double y2 = ci * y1; // z' part
        const double z2 = si * y1;
        // Rotate by RAAN about z.
        return Vector(co * x2 - so * y2, so * x2 + co * y2, z2);
    };

    pos_eci = rotate(xp, yp);
    // The velocity is the time derivative of the position above. The plane
    // and the apsides turn at the J2 secular rates, so besides the in-orbit
    // term it carries raanDot z x r (the node regressing about the polar axis)
    // and argpDot h x r (the perigee advancing about the orbit normal h). They
    // were left out, and the reported velocity differed from d(pos)/dt by
    // about 5 m/s on a 550 km, 53 deg shell (up to about 33 Hz of Doppler at
    // 2 GHz).
    const Vector inOrbit = rotate(vxp, vyp);
    const Vector hHat(so * si, -co * si, ci); // orbit normal R_z(raan) R_x(i) z
    const Vector& rv = pos_eci;
    const Vector hxr(hHat.y * rv.z - hHat.z * rv.y,
                     hHat.z * rv.x - hHat.x * rv.z,
                     hHat.x * rv.y - hHat.y * rv.x);
    vel_eci = Vector(inOrbit.x + argpDot * hxr.x - raanDot * rv.y,
                     inOrbit.y + argpDot * hxr.y + raanDot * rv.x,
                     inOrbit.z + argpDot * hxr.z);
    (void)r;
}

namespace
{
double g_ut1MinusUtc = 0.0; //!< UT1 - UTC (s), see Sgp4MobilityModel::SetUt1MinusUtc

/// Command-line access: --NtnUt1MinusUtc=0.085 (read when each model is created).
GlobalValue g_ut1MinusUtcGlobal("NtnUt1MinusUtc",
                                "UT1 - UTC (s, IERS Bulletin A DUT1) for the Earth rotation of every "
                                "Sgp4MobilityModel; 0 (default) rotates with UTC",
                                DoubleValue(0.0),
                                MakeDoubleChecker<double>(-0.9, 0.9));
} // namespace

void
Sgp4MobilityModel::SetUt1MinusUtc(double seconds)
{
    NS_ABORT_MSG_IF(!(std::abs(seconds) < 0.9), "UT1 - UTC must lie within +-0.9 s (IERS DUT1)");
    g_ut1MinusUtc = seconds;
}

double
Sgp4MobilityModel::GetUt1MinusUtc()
{
    return g_ut1MinusUtc;
}

uint64_t
Sgp4MobilityModel::GetTotalTleChecksumMismatchCount()
{
    return g_tleChecksumMismatches;
}

void
Sgp4MobilityModel::AdvanceCachedEci(Vector& posEci, Vector& velEci) const
{
    posEci = m_cachedEci;
    velEci = m_cachedEciVel;
    const double dt = (Simulator::Now() - m_cacheTime).GetSeconds();
    const double h = m_cacheSpanS;
    if (dt <= 0.0 || h <= 0.0)
    {
        return;
    }
    // Cubic Hermite interpolation between the propagated states at the start
    // and the end of the grain. Serving the start state unchanged froze the
    // satellite in inertial space for a whole grain and then moved it by
    // v x grain (760 m at LEO for 100 ms) in one step, while the velocity
    // accessor kept reporting 7.6 km/s. The Hermite error is of order
    // |d4r/dt4| h^4 / 384, about 1e-6 m for a 100 ms grain at LEO; the
    // millimetre-level jitter that remained came from the time resolution of
    // a Unix time in a double, removed in Propagate().
    const double s = std::min(1.0, dt / h);
    const double s2 = s * s;
    const double s3 = s2 * s;
    const double h00 = 2.0 * s3 - 3.0 * s2 + 1.0;
    const double h10 = s3 - 2.0 * s2 + s;
    const double h01 = -2.0 * s3 + 3.0 * s2;
    const double h11 = s3 - s2;
    // Time derivatives of the basis (d/dt = (1/h) d/ds).
    const double d00 = (6.0 * s2 - 6.0 * s) / h;
    const double d10 = 3.0 * s2 - 4.0 * s + 1.0;
    const double d01 = (-6.0 * s2 + 6.0 * s) / h;
    const double d11 = 3.0 * s2 - 2.0 * s;
    const Vector& p0 = m_cachedEci;
    const Vector& v0 = m_cachedEciVel;
    const Vector& p1 = m_cachedEciEnd;
    const Vector& v1 = m_cachedEciVelEnd;
    posEci = Vector(h00 * p0.x + h10 * h * v0.x + h01 * p1.x + h11 * h * v1.x,
                    h00 * p0.y + h10 * h * v0.y + h01 * p1.y + h11 * h * v1.y,
                    h00 * p0.z + h10 * h * v0.z + h01 * p1.z + h11 * h * v1.z);
    velEci = Vector(d00 * p0.x + d10 * v0.x + d01 * p1.x + d11 * v1.x,
                    d00 * p0.y + d10 * v0.y + d01 * p1.y + d11 * v1.y,
                    d00 * p0.z + d10 * v0.z + d01 * p1.z + d11 * v1.z);
}

Vector
Sgp4MobilityModel::EciToEcef(const Vector& eci, double unix_s)
{
    // GMST is a function of UT1; the model clock is UTC.
    const double theta = GmstRad(unix_s + g_ut1MinusUtc);
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    return Vector(c * eci.x + s * eci.y, -s * eci.x + c * eci.y, eci.z);
}

void
Sgp4MobilityModel::EnsureCache() const
{
    const Time now = Simulator::Now();
    // The cache is used only from the instant it was propagated for up to one
    // granule after it, and only for the epoch anchor it was computed with.
    // Simulator::Destroy() resets the clock to 0 while this model may live on
    // into the next run: a cache stamped at t = 60 s of the previous run then
    // had a NEGATIVE age at t = 0 s of the next one and passed the old
    // "age < grain" test, so the second run reported the first run's last
    // position until its clock caught up.
    const double base = SimBaseUnix();
    if (m_cacheValid && now >= m_cacheTime && base == m_cacheBaseUnixS &&
        (now - m_cacheTime).GetMilliSeconds() < m_cacheGrain.GetMilliSeconds())
    {
        return;
    }
    Vector pos_eci;
    Vector vel_eci;
    Propagate(base, now.GetSeconds(), pos_eci, vel_eci);
    m_cachedEci = pos_eci;
    m_cachedEciVel = vel_eci;
    // Second Hermite node at the end of the grain.
    m_cacheSpanS = m_cacheGrain.GetSeconds();
    if (m_cacheSpanS > 0.0)
    {
        Propagate(base, now.GetSeconds() + m_cacheSpanS, m_cachedEciEnd, m_cachedEciVelEnd);
    }
    m_cacheTime = now;
    m_cacheBaseUnixS = base;
    m_cacheValid = true;
}

Vector
Sgp4MobilityModel::GetEciPosition() const
{
    EnsureCache();
    Vector posEci;
    Vector velEci;
    AdvanceCachedEci(posEci, velEci);
    return posEci;
}

Vector
Sgp4MobilityModel::GetEcefPosition() const
{
    EnsureCache();
    const double unix_s = SimBaseUnix() +
                            Simulator::Now().GetSeconds();
    Vector posEci;
    Vector velEci;
    AdvanceCachedEci(posEci, velEci);
    return EciToEcef(posEci, unix_s);
}

void
Sgp4MobilityModel::GetEcefStateAt(Time offset, Vector& posEcef, Vector& velEcef) const
{
    const double unix_s =
        SimBaseUnix() + Simulator::Now().GetSeconds() + offset.GetSeconds();
    Vector posEci;
    Vector velEci;
    Propagate(SimBaseUnix(), Simulator::Now().GetSeconds() + offset.GetSeconds(), posEci, velEci);
    posEcef = EciToEcef(posEci, unix_s);
    // v_ecef = R(v_eci) - omega x r_ecef, the same transport GetEcefVelocity uses.
    const Vector vRot = EciToEcef(velEci, unix_s);
    const double w = kEarthRotationRadS;
    velEcef = Vector(vRot.x + w * posEcef.y, vRot.y - w * posEcef.x, vRot.z);
}

Vector
Sgp4MobilityModel::GetEcefVelocity() const
{
    EnsureCache();
    const double unix_s = SimBaseUnix() +
                            Simulator::Now().GetSeconds();
    // ECEF velocity = R(ECI->ECEF) * vel_eci - omega x r_ecef
    Vector posEci;
    Vector velEci;
    AdvanceCachedEci(posEci, velEci);
    Vector v_eci_in_ecef = EciToEcef(velEci, unix_s);
    Vector r_ecef = EciToEcef(posEci, unix_s);
    const double w = kEarthRotationRadS;
    Vector omega_cross_r(-w * r_ecef.y, w * r_ecef.x, 0.0);
    return Vector(v_eci_in_ecef.x - omega_cross_r.x,
                  v_eci_in_ecef.y - omega_cross_r.y,
                  v_eci_in_ecef.z);
}

double
Sgp4MobilityModel::ElevationAtDeg(const Vector& g, Time offset) const
{
    Vector p;
    Vector v;
    GetEcefStateAt(offset, p, v);
    // Geodetic normal at the ground point (Bowring), not the geocentric radial.
    const double rho = std::sqrt(g.x * g.x + g.y * g.y);
    const double ep2 = kWgs84E2 / (1.0 - kWgs84E2);
    const double th = std::atan2(g.z * kEarthRadiusM, rho * kWgs84B);
    const double sTh = std::sin(th);
    const double cTh = std::cos(th);
    const double lat = std::atan2(g.z + ep2 * kWgs84B * sTh * sTh * sTh,
                                  rho - kWgs84E2 * kEarthRadiusM * cTh * cTh * cTh);
    const double lon = std::atan2(g.y, g.x);
    const Vector up(std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat));
    const Vector d(p.x - g.x, p.y - g.y, p.z - g.z);
    const double n = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    if (n <= 0.0)
    {
        return 90.0;
    }
    const double s = (d.x * up.x + d.y * up.y + d.z * up.z) / n;
    return std::asin(std::max(-1.0, std::min(1.0, s))) * kRadToDeg;
}

double
Sgp4MobilityModel::TimeToElevationExitS(const Vector& groundEcef,
                                        double minElevDeg,
                                        Time horizon,
                                        Time step,
                                        bool* saturated) const
{
    if (saturated)
    {
        *saturated = false;
    }
    if (ElevationAtDeg(groundEcef, Seconds(0)) < minElevDeg)
    {
        return 0.0;
    }
    const double h = horizon.GetSeconds();
    const double dt = std::max(0.01, step.GetSeconds());
    double lo = 0.0;
    for (double t = dt; t <= h + 1e-9; t += dt)
    {
        if (ElevationAtDeg(groundEcef, Seconds(t)) < minElevDeg)
        {
            double hi = t;
            while (hi - lo > 0.01)
            {
                const double mid = 0.5 * (lo + hi);
                (ElevationAtDeg(groundEcef, Seconds(mid)) < minElevDeg ? hi : lo) = mid;
            }
            return lo;
        }
        lo = t;
    }
    if (saturated)
    {
        *saturated = true;
    }
    return h;
}

void
Sgp4MobilityModel::GetGeodetic(double& lat_deg, double& lon_deg,
                                 double& alt_m) const
{
    Vector r = GetEcefPosition();
    const double x = r.x;
    const double y = r.y;
    const double z = r.z;
    const double rho = std::sqrt(x * x + y * y);
    // WGS-84 ellipsoidal geodetic (Bowring's method) — consistent with the
    // UE/SAGIN side and the GS placement below (gap B2: previously a sphere at
    // the equatorial radius, ~21 km off at the poles).
    lon_deg = std::atan2(y, x) * kRadToDeg;
    const double ep2 = kWgs84E2 / (1.0 - kWgs84E2);
    const double th = std::atan2(z * kEarthRadiusM, rho * kWgs84B);
    const double sTh = std::sin(th);
    const double cTh = std::cos(th);
    const double latRad =
        std::atan2(z + ep2 * kWgs84B * sTh * sTh * sTh,
                   rho - kWgs84E2 * kEarthRadiusM * cTh * cTh * cTh);
    const double sLat = std::sin(latRad);
    const double N = kEarthRadiusM / std::sqrt(1.0 - kWgs84E2 * sLat * sLat);
    lat_deg = latRad * kRadToDeg;
    alt_m = (std::abs(std::cos(latRad)) > 1e-9)
                ? (rho / std::cos(latRad) - N)
                : (std::abs(z) - kWgs84B);
}

double
Sgp4MobilityModel::GetElevationDeg(double gs_lat_deg, double gs_lon_deg) const
{
    Vector r_sat = GetEcefPosition();
    // GS position in ECEF (sea level) on the WGS-84 ellipsoid (gap B2: was a
    // sphere at the equatorial radius). N = a / sqrt(1 - e^2 sin^2(lat)).
    const double lat = gs_lat_deg * kDegToRad;
    const double lon = gs_lon_deg * kDegToRad;
    const double cosLat = std::cos(lat);
    const double sinLat = std::sin(lat);
    const double Ngs = kEarthRadiusM / std::sqrt(1.0 - kWgs84E2 * sinLat * sinLat);
    Vector r_gs(Ngs * cosLat * std::cos(lon),
                 Ngs * cosLat * std::sin(lon),
                 Ngs * (1.0 - kWgs84E2) * sinLat);
    // Vector GS -> Sat.
    Vector d(r_sat.x - r_gs.x, r_sat.y - r_gs.y, r_sat.z - r_gs.z);
    // Local up direction at GS.
    Vector up(cosLat * std::cos(lon), cosLat * std::sin(lon), std::sin(lat));
    const double dotUp = d.x * up.x + d.y * up.y + d.z * up.z;
    const double dNorm = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    if (dNorm <= 0.0)
        return 0.0;
    const double sinEl = dotUp / dNorm;
    return std::asin(std::max(-1.0, std::min(1.0, sinEl))) * kRadToDeg;
}

Vector
Sgp4MobilityModel::DoGetPosition() const
{
    return GetEcefPosition();
}

void
Sgp4MobilityModel::DoSetPosition(const Vector& /*position*/)
{
    NS_LOG_WARN("Sgp4MobilityModel::DoSetPosition ignored — orbital "
                "propagation drives position; install new elements via "
                "SetElements / SetTle instead");
}

Vector
Sgp4MobilityModel::DoGetVelocity() const
{
    return GetEcefVelocity();
}

// NT-03: the geographic view of the live orbit.
//
// The base class stores a constant (lat, lon, alt) and derives everything from
// it. A satellite's is anything but constant, so both accessors are recomputed
// from the propagated ECEF position on every call. ThreeGppChannelModel reads
// GetGeographicPosition().z to decide satellite versus HAPS (the threshold is
// 50 km) and GetGeocentricPosition() to form the elevation angle that keys the
// TR 38.811 cluster tables, so a stale value here would silently select the
// wrong table rather than fail.
Vector
Sgp4MobilityModel::DoGetGeographicPosition() const
{
    // WGS-84, matching the ellipsoid the scheduler and the TLE frame already
    // use elsewhere in this module; a sphere would misplace the altitude by up
    // to ~21 km at the poles, which straddles the 50 km satellite threshold for
    // a low-flying platform.
    return GeographicPositions::CartesianToGeographicCoordinates(
        DoGetPosition(),
        GeographicPositions::WGS84);
}

Vector
Sgp4MobilityModel::DoGetGeocentricPosition() const
{
    // DoGetPosition() already IS the geocentric (ECEF) position for this model.
    return DoGetPosition();
}

std::string
Sgp4MobilityModel::GetPropagatorName() const
{
    // Delegate rather than re-derive: IsUsingSgp4() already owns this decision,
    // and two copies of it would be free to drift apart.
    return IsUsingSgp4() ? "sgp4-vallado" : "kepler-j2";
}

} // namespace ntncon

} // namespace ns3
