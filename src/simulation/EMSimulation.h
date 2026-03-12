#pragma once

#include <string>
#include <vector>

#include "math/Vec3.h"

namespace coord {

enum class ObjectType {
    PointCharge,        // q at position, E = kq/r², B from velocity
    ChargedSphere,      // uniform sphere (Gauss's law)
    InfinitePlane,      // infinite sheet σ, E = σ/(2ε₀)
    LineCharge,         // infinite line λ along 'direction' through 'position'
    FiniteLineCharge,   // finite segment λ between 'position' and 'position + direction*length'
    ElectricDipole,     // +q/-q pair separated by 'separation' along 'direction'
    Magnet,             // magnetic dipole moment m, B = (μ₀/4π)[3(m·r̂)r̂ − m]/r³
    CurrentWire,        // finite straight wire current I, Biot–Savart
    Solenoid,           // helical coil: N turns, radius R, length L, current I
};

inline const char* objectTypeName(ObjectType t) {
    switch (t) {
        case ObjectType::PointCharge:      return "Point Charge";
        case ObjectType::ChargedSphere:    return "Charged Sphere";
        case ObjectType::InfinitePlane:    return "Plane Sheet";
        case ObjectType::LineCharge:       return "Line Charge (Inf.)";
        case ObjectType::FiniteLineCharge: return "Line Charge (Finite)";
        case ObjectType::ElectricDipole:   return "Electric Dipole";
        case ObjectType::Magnet:           return "Bar Magnet";
        case ObjectType::CurrentWire:      return "Current Wire";
        case ObjectType::Solenoid:          return "Solenoid";
    }
    return "Unknown";
}

struct SimObject {
    ObjectType  type    = ObjectType::PointCharge;
    std::string name    = "Object";
    bool        visible = true;

    // Spatial
    Vec3   position  {0.0, 0.0, 0.0};
    Vec3   velocity  {0.0, 0.0, 0.0};   // for moving point charge B-field
    Vec3   direction {0.0, 1.0, 0.0};   // axis (line, wire, dipole)
    Vec3   normal    {0.0, 1.0, 0.0};   // sheet normal

    // Charge
    double charge               = 1e-6;  // C  (PointCharge, ChargedSphere, ElectricDipole)
    double linearChargeDensity  = 1e-6;  // C/m (LineCharge, FiniteLineCharge)
    double surfaceChargeDensity = 1e-6;  // C/m² (InfinitePlane)

    // Geometry
    double radius     = 1.0;  // sphere radius
    double separation = 0.5;  // dipole half-separation
    double length     = 4.0;  // segment length (FiniteLineCharge, CurrentWire, Magnet display)

    // Magnet
    Vec3   momentDir     {0.0, 1.0, 0.0};
    double momentStrength = 1.0;          // A·m²

    // Current wire / solenoid
    double current = 1.0;                 // A  (DC peak)
    int    turns   = 20;                  // solenoid coil turns

    // AC modulation:  I_eff(t) = acAmplitude * sin(2π * acFrequency * simTime)
    bool   acEnabled   = false;
    double acFrequency = 1.0;             // Hz
    double acAmplitude = 1.0;             // A (peak)

    // Dynamics (Lorentz force simulation)
    double mass    = 1e-3;                // kg
};

struct FieldSample {
    Vec3 electric;
    Vec3 magnetic;
};

// Plane electromagnetic wave source (physically correct transverse wave).
// E(r,t) = amplitude * sin(k·(r-origin) - ω·t) * ePol
// B(r,t) = (k̂ × E) / c
struct PlaneWave {
    Vec3   origin    {0.0, 0.0, 0.0};
    Vec3   direction {1.0, 0.0, 0.0};   // propagation direction (will be normalised)
    Vec3   ePol      {0.0, 1.0, 0.0};   // E-field polarisation (will be orthogonalised & normalised)
    double frequency  = 0.5;            // Hz  (simulation time scale)
    double wavelength = 4.0;            // m   (simulation spatial scale)
    double amplitude  = 1.5;            // E-field peak amplitude (simulation units)
    bool   visible    = true;
};

class EMSimulation {
public:
    void        addObject(const SimObject& obj);
    void        removeObject(std::size_t index);
    void        clearAll();
    std::size_t objectCount() const;

    const std::vector<SimObject>& getObjects()  const;
    SimObject&                    getObject(std::size_t index);

    FieldSample sampleAt(const Vec3& point) const;

    // Simple time-step: move each object by velocity * dt (no forces)
    void stepTime(double dt);

    // Physics time-step: compute Lorentz forces between objects, update velocities, then move
    void stepTimeWithForces(double dt);

    // Background / custom uniform fields (added to every sampleAt result)
    Vec3 uniformE{0.0, 0.0, 0.0};
    Vec3 uniformB{0.0, 0.0, 0.0};

    // Plane wave sources wired into sampleAt (time-varying E & B)
    std::vector<PlaneWave> waves;
    double simTime = 0.0;    // updated each frame from main loop

    // When true, sampleAt uses faster (lower-accuracy) evaluation for
    // solenoids.  Set by the field-line renderer; leave false for probe/
    // heat-map where accuracy matters.
    bool fastSampling = false;

private:
    std::vector<SimObject> objects;
};

} // namespace coord
