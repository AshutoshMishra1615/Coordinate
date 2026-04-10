#pragma once

#include "math/Vec3.h"
#include "simulation/EMSimulation.h"
#include <vector>

namespace coord {

struct EMWave {
    char   name[32]   = "Wave";
    bool   visible    = true;
    coord::Vec3 origin    {0.0, 0.0, 0.0};
    coord::Vec3 direction {1.0, 0.0, 0.0};   // propagation direction
    coord::Vec3 ePol      {0.0, 1.0, 0.0};   // E-field polarisation (perp to dir)
    float  frequency  = 0.5f;   // Hz  (visual time scale)
    float  wavelength = 4.0f;   // m   (visual spatial scale)
    float  amplitude  = 1.5f;   // arrow scale
    float  displayLen = 16.0f;  // how long to draw the wave
};

struct SceneSnapshot {
    std::vector<coord::SimObject> objects;
    std::vector<EMWave>           waves;
};

struct TestParticle {
    char        name[32]   = "Particle";
    bool        visible    = true;
    bool        active     = false;
    coord::Vec3 position   {};
    coord::Vec3 velocity   {};
    double      mass       = 1e-12;   // kg
    double      charge     = 1e-9;    // C
    int         maxTrail   = 400;
    float       color[3]   = {1.0f, 0.5f, 0.1f};
    std::vector<coord::Vec3> trail;
};

struct HeatMap {
    bool        visible    = false;
    coord::Vec3 center     {};
    coord::Vec3 normal     {0.0, 1.0, 0.0};
    float       size       = 8.0f;
    int         resolution = 28;
    int         fieldKind  = 0;   // 0 = |E|,  1 = |B|
    float       minVal     = 0.0f;
    float       maxVal     = 1.0f;
    bool        autoRange  = true;
};

struct GaussSurface {
    bool        visible = false;
    coord::Vec3 center  {};
    float       radius  = 3.0f;
    int         samples = 64;          // Fibonacci-sphere sample count
    double      flux    = 0.0;         // ∮ E·dA  (V·m), updated each frame
    double      qEnc    = 0.0;         // ε₀·Φ    (Coulombs)
};

struct PoyntingViz {
    bool        visible    = false;
    coord::Vec3 center     {};
    coord::Vec3 normal     {0.0, 1.0, 0.0};
    float       size       = 8.0f;
    int         resolution = 12;
    float       scale      = 1.0f;
    bool        autoScale  = true;
};

} // namespace coord
