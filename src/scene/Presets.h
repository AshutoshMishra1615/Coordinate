#pragma once

#include "simulation/EMSimulation.h"
#include "simulation/FDTDSolver.h"
#include "simulation/PoissonSolver.h"
#include "simulation/TLSolver.h"
#include "viz/VizTypes.h"
#include <glad/glad.h>
#include <vector>

namespace presets {

// Return value for loadPreset — tells caller what simulation flags to set
struct PresetResult {
    bool startSimulating = false;
    bool enableLorentz   = false;
};

// ── EM Scene Presets (13 scenarios) ──────────────────────────────────────────
PresetResult loadPreset(int id, coord::EMSimulation& sim,
                        std::vector<coord::EMWave>& waves);

// ── FDTD Wave Presets (7 scenarios) ─────────────────────────────────────────
void loadFDTDPreset(int id, coord::FDTDSolver& fdtd,
                    GLuint fdtdTexture);

// ── Laplace / Poisson Presets (4 scenarios) ──────────────────────────────────
void loadPoissonPreset(int id, coord::PoissonSolver& poisson,
                       GLuint poissonTexture, int& poissonSelectedBC);

// ── Transmission Line Presets (4 scenarios) ──────────────────────────────────
void loadTLPreset(int id, coord::TLSolver& tline);

} // namespace presets
