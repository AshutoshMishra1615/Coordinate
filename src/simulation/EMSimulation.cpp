#include "simulation/EMSimulation.h"

#include <algorithm>
#include <cmath>

namespace coord {
namespace {

constexpr double kPi              = 3.14159265358979323846;
constexpr double kEpsilon0        = 8.8541878128e-12;
constexpr double kMu0             = 1.25663706212e-6;
constexpr double kCoulomb         = 1.0 / (4.0 * kPi * kEpsilon0);
constexpr double kBiotSavart      = kMu0 / (4.0 * kPi);
constexpr double kSpeedOfLight    = 2.99792458e8;     // m/s
constexpr double kMinDist         = 1e-6;
constexpr int    kLineSegments    = 80;   // integration steps for finite objects

// ── Coulomb / point charge ────────────────────────────────────────────────
Vec3 ePointCharge(double q, const Vec3& src, const Vec3& pt) {
    const Vec3   r   = pt - src;
    const double d   = std::max(r.length(), kMinDist);
    return r / d * (kCoulomb * q / (d * d));
}

// ── Biot-Savart for moving point charge ──────────────────────────────────
Vec3 bMovingCharge(double q, const Vec3& v, const Vec3& src, const Vec3& pt) {
    const Vec3   r  = pt - src;
    const double d  = std::max(r.length(), kMinDist);
    return cross(v, r) * (kBiotSavart * q / (d * d * d));
}

// ── Charged sphere (Gauss's law) ──────────────────────────────────────────
Vec3 eChargedSphere(const SimObject& o, const Vec3& pt) {
    const Vec3   r  = pt - o.position;
    const double d  = std::max(r.length(), kMinDist);
    const Vec3   rh = r / d;
    if (d >= o.radius) {
        return rh * (kCoulomb * o.charge / (d * d));
    }
    const double rho = o.charge / ((4.0/3.0) * kPi * o.radius * o.radius * o.radius);
    const double qenc = rho * ((4.0/3.0) * kPi * d * d * d);
    return rh * (kCoulomb * qenc / (d * d));
}

// ── Infinite plane sheet ─────────────────────────────────────────────────
Vec3 ePlane(const SimObject& o, const Vec3& pt) {
    const Vec3   n    = o.normal.normalized();
    const double sign = dot(pt - o.position, n) >= 0.0 ? 1.0 : -1.0;
    return n * (sign * o.surfaceChargeDensity / (2.0 * kEpsilon0));
}

// ── Infinite line charge ─────────────────────────────────────────────────
// E = λ/(2πε₀ρ) perpendicular to axis
Vec3 eInfiniteLine(const SimObject& o, const Vec3& pt) {
    const Vec3   axis = o.direction.normalized();
    const Vec3   d    = pt - o.position;
    const Vec3   perp = d - axis * dot(d, axis);   // component ⊥ to axis
    const double rho  = std::max(perp.length(), kMinDist);
    return perp.normalized() * (o.linearChargeDensity / (2.0 * kPi * kEpsilon0 * rho));
}

// ── Finite line charge (numerical Coulomb integral) ───────────────────────
Vec3 eFiniteLine(const SimObject& o, const Vec3& pt) {
    const Vec3 axis   = o.direction.normalized();
    const Vec3 start  = o.position;
    const Vec3 end    = o.position + axis * o.length;
    const double dL   = o.length / static_cast<double>(kLineSegments);
    const double dQ   = o.linearChargeDensity * dL;
    Vec3 result{};
    for (int i = 0; i < kLineSegments; ++i) {
        const Vec3 src = start + axis * (dL * (i + 0.5));
        result += ePointCharge(dQ, src, pt);
    }
    return result;
}

// ── Electric dipole (two point charges) ──────────────────────────────────
Vec3 eDipole(const SimObject& o, const Vec3& pt) {
    const Vec3 axis  = o.direction.normalized();
    const Vec3 posP  = o.position + axis * (o.separation * 0.5);
    const Vec3 posN  = o.position - axis * (o.separation * 0.5);
    return ePointCharge(+o.charge, posP, pt) + ePointCharge(-o.charge, posN, pt);
}

// ── Magnetic dipole (bar magnet) ─────────────────────────────────────────
// B = (μ₀/4π) * [3(m·r̂)r̂ − m] / r³
Vec3 bDipole(const SimObject& o, const Vec3& pt) {
    const Vec3   r  = pt - o.position;
    const double d  = std::max(r.length(), kMinDist);
    const Vec3   rh = r / d;
    const Vec3   m  = o.momentDir.normalized() * o.momentStrength;
    const double mr = dot(m, rh);
    return (rh * (3.0 * mr) - m) * (kBiotSavart / (d * d * d));
}

// ── Finite current wire (Biot–Savart numerical) ───────────────────────────
Vec3 bCurrentWire(const SimObject& o, const Vec3& pt, double I) {
    const Vec3 axis  = o.direction.normalized();
    const Vec3 start = o.position - axis * (o.length * 0.5);
    const double dL  = o.length / static_cast<double>(kLineSegments);
    Vec3 result{};
    for (int i = 0; i < kLineSegments; ++i) {
        const Vec3   src  = start + axis * (dL * (i + 0.5));
        const Vec3   r    = pt - src;
        const double d    = std::max(r.length(), kMinDist);
        // dB = (μ₀I/4π) * (dL × r̂) / r²
        result += cross(axis, r) * (kBiotSavart * I * dL / (d * d * d));
    }
    return result;
}

// ── Single circular current loop (Biot–Savart) ────────────────────────────
Vec3 bCircularLoop(const Vec3& center, const Vec3& axisDir,
                   double radius, double current, const Vec3& pt,
                   int segs = 8)
{
    const Vec3 axis = axisDir.normalized();
    const Vec3 helper = (std::abs(axis.y) > 0.9)
        ? Vec3{1.0,0.0,0.0} : Vec3{0.0,1.0,0.0};
    const Vec3 b1 = cross(axis, helper).normalized();
    const Vec3 b2 = cross(axis, b1).normalized();

    const double dphi = 2.0 * kPi / segs;
    Vec3 result{};
    for (int i = 0; i < segs; ++i) {
        const double phi = (i + 0.5) * dphi;
        const Vec3 p  = center + (b1 * std::cos(phi) + b2 * std::sin(phi)) * radius;
        const Vec3 dl = (b1 * (-std::sin(phi)) + b2 * std::cos(phi)) * (radius * dphi);
        const Vec3 r  = pt - p;
        const double d = std::max(r.length(), kMinDist);
        result += cross(dl, r) * (kBiotSavart * current / (d * d * d));
    }
    return result;
}

// ── Solenoid (N stacked circular loops) ─────────────────────────────────
// fast=true: far-field magnetic-dipole shortcut + fewer loop segments.
// The far-field threshold is r > 2.5 * max(radius, halfLength).
Vec3 bSolenoid(const SimObject& o, const Vec3& pt, double I, bool fast = false) {
    const Vec3   axis     = o.direction.normalized();
    const Vec3   r        = pt - o.position;
    const double dist     = r.length();
    const double halfLen  = o.length * 0.5;
    const double farThresh = 2.5 * std::max(o.radius, halfLen);

    // ── Far-field: analytic magnetic dipole ────────────────────────────
    // m = N * I * pi * R^2  (total magnetic moment along axis)
    if (dist > farThresh) {
        const double m   = static_cast<double>(o.turns) * I * kPi * o.radius * o.radius;
        const double d   = std::max(dist, kMinDist);
        const Vec3   rh  = r / d;
        const Vec3   mvec = axis * m;
        const double mr  = dot(mvec, rh);
        return (rh * (3.0 * mr) - mvec) * (kBiotSavart / (d * d * d));
    }

    // ── Near-field: Biot–Savart loop stack ────────────────────────────
    // fast mode: 8 segments/loop; accurate mode: 16 segments/loop
    const int segs = fast ? 8 : 16;
    const Vec3 start = o.position - axis * halfLen;
    Vec3 result{};
    for (int i = 0; i < o.turns; ++i) {
        const double t = (o.turns > 1)
            ? static_cast<double>(i) / (o.turns - 1) : 0.5;
        const Vec3 center = start + axis * (o.length * t);
        result += bCircularLoop(center, axis, o.radius, I, pt, segs);
    }
    return result;
}

} // namespace

// ── EMSimulation ─────────────────────────────────────────────────────────
void EMSimulation::addObject(const SimObject& obj) { objects.push_back(obj); }

void EMSimulation::removeObject(std::size_t index) {
    if (index < objects.size())
        objects.erase(objects.begin() + static_cast<long>(index));
}

void EMSimulation::clearAll() { objects.clear(); }

std::size_t EMSimulation::objectCount() const { return objects.size(); }

const std::vector<SimObject>& EMSimulation::getObjects()  const { return objects; }
SimObject& EMSimulation::getObject(std::size_t i)               { return objects[i]; }

void EMSimulation::stepTime(double dt) {
    for (SimObject& o : objects)
        o.position = o.position + o.velocity * dt;
}

void EMSimulation::stepTimeWithForces(double dt) {
    // Compute Lorentz force on each charged/massive object from all other objects.
    // F = q(E + v×B)   →   a = F/mass   →   update velocity, then position.
    // Adaptive sub-stepping: when the Coulomb force spikes near close approach,
    // we split dt into many small sub-steps and re-sample the field each time.
    // A velocity clamp is applied to keep the simulation visually stable
    // (real physics at these scales would require a proper symplectic integrator).
    constexpr double kMaxVelocity = 50.0;   // m/s — keeps objects on-screen
    const std::size_t n = objects.size();
    for (std::size_t i = 0; i < n; ++i) {
        SimObject& o = objects[i];
        if (!o.visible) continue;
        if (o.mass < 1e-30) continue;
        if (std::abs(o.charge) < 1e-30) continue;

        // Sample once to decide how many sub-steps we need
        o.visible = false;
        const FieldSample f0 = sampleAt(o.position);
        o.visible = true;

        const Vec3   force0    = (f0.electric + cross(o.velocity, f0.magnetic)) * o.charge;
        const Vec3   accel0    = force0 * (1.0 / o.mass);
        const double accelMag  = accel0.length();

        // More sub-steps when acceleration is large (close approach)
        const int substeps = static_cast<int>(
            std::clamp(accelMag * dt * dt / 1e-6, 1.0, 4000.0));
        const double subDt = dt / substeps;

        for (int s = 0; s < substeps; ++s) {
            // Re-sample field at current position each sub-step
            o.visible = false;
            const FieldSample f = sampleAt(o.position);
            o.visible = true;

            const Vec3 accel = (f.electric + cross(o.velocity, f.magnetic))
                               * o.charge * (1.0 / o.mass);
            o.velocity = o.velocity + accel  * subDt;

            // Clamp velocity to prevent objects from flying off-screen
            const double speed = o.velocity.length();
            if (speed > kMaxVelocity)
                o.velocity = o.velocity * (kMaxVelocity / speed);

            o.position = o.position + o.velocity * subDt;
        }
    }
    // Objects with negligible charge but nonzero velocity still move
    for (std::size_t i = 0; i < n; ++i) {
        SimObject& o = objects[i];
        if (!o.visible) continue;
        if (o.mass < 1e-30 || std::abs(o.charge) >= 1e-30) continue;
        o.position = o.position + o.velocity * dt;
    }
}

FieldSample EMSimulation::sampleAt(const Vec3& pt) const {
    FieldSample s{};
    for (const SimObject& o : objects) {
        if (!o.visible) continue;
        switch (o.type) {
            case ObjectType::PointCharge:
                s.electric += ePointCharge(o.charge, o.position, pt);
                s.magnetic += bMovingCharge(o.charge, o.velocity, o.position, pt);
                break;
            case ObjectType::ChargedSphere:
                s.electric += eChargedSphere(o, pt);
                s.magnetic += bMovingCharge(o.charge, o.velocity, o.position, pt);
                break;
            case ObjectType::InfinitePlane:
                s.electric += ePlane(o, pt);
                break;
            case ObjectType::LineCharge:
                s.electric += eInfiniteLine(o, pt);
                break;
            case ObjectType::FiniteLineCharge:
                s.electric += eFiniteLine(o, pt);
                break;
            case ObjectType::ElectricDipole:
                s.electric += eDipole(o, pt);
                break;
            case ObjectType::Magnet:
                s.magnetic += bDipole(o, pt);
                break;
            case ObjectType::CurrentWire: {
                const double I = o.acEnabled
                    ? o.acAmplitude * std::sin(2.0 * kPi * o.acFrequency * simTime)
                    : o.current;
                s.magnetic += bCurrentWire(o, pt, I);
                break;
            }
            case ObjectType::Solenoid: {
                const double I = o.acEnabled
                    ? o.acAmplitude * std::sin(2.0 * kPi * o.acFrequency * simTime)
                    : o.current;
                s.magnetic += bSolenoid(o, pt, I, fastSampling);
                break;
            }
        }
    }
    // Add user-defined background / custom fields
    s.electric += uniformE;
    s.magnetic += uniformB;

    // ── Plane wave contributions (time-varying, physically correct) ──────
    for (const PlaneWave& w : waves) {
        if (!w.visible) continue;

        // Normalise propagation direction
        const Vec3 kDir = w.direction.normalized();

        // Orthogonalise E-polarisation against propagation direction
        Vec3 ep = w.ePol - kDir * dot(w.ePol, kDir);
        if (ep.length() < 1e-9) {
            const Vec3 h = (std::abs(kDir.y) > 0.9)
                ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0};
            ep = cross(kDir, h);
        }
        ep = ep.normalized();
        // B-polarisation: B = (k̂ × E) / c  →  bPol = k̂ × ep
        const Vec3 bPol = cross(kDir, ep).normalized();

        const double k     = 2.0 * kPi / w.wavelength;
        const double omega = 2.0 * kPi * w.frequency;
        // Phase along propagation axis from wave origin
        const double dist  = dot(pt - w.origin, kDir);
        const double phase = k * dist - omega * simTime;
        const double eAmp  = std::sin(phase) * w.amplitude;
        const double bAmp  = eAmp / kSpeedOfLight;  // B = E / c

        s.electric += ep   * eAmp;
        s.magnetic += bPol * bAmp;
    }

    return s;
}

} // namespace coord
