#pragma once
#include <vector>
#include <cstdint>
#include <string>

namespace coord {

// A rectangular Dirichlet boundary condition region (fixed voltage)
struct PoissonBC {
    int    ix0 = 0, iy0 = 0;
    int    ix1 = 0, iy1 = 0;
    double voltage = 0.0;
    bool   active  = true;
    char   name[32] = "BC";
};

// 2D Poisson / Laplace solver on a uniform grid using SOR iteration.
//
//   ∇²φ = -ρ/ε₀   (Poisson)
//   ∇²φ = 0        (Laplace, when rho is zero everywhere)
//   E   = -∇φ      (derived, used for overlay arrows)
//
// Grid layout: phi[ i*Ny + j ]
//   i = 0..Nx-1  → world X direction
//   j = 0..Ny-1  → world Z direction
// Boundary of the grid is held at 0 V (Dirichlet = 0).
struct PoissonSolver {
    // ── Grid parameters ───────────────────────────────────────────────────
    int    Nx  = 120;
    int    Ny  = 120;
    double dx  = 0.1;   // cell size (m)

    // ── Solver parameters ─────────────────────────────────────────────────
    double omega        = 1.85;  // SOR over-relaxation factor (1..2)
    int    iterPerFrame = 100;   // iterations per frame when running

    // ── Fields ────────────────────────────────────────────────────────────
    std::vector<double>   phi;    // electric potential  (Nx*Ny)
    std::vector<double>   rho;    // charge density ρ   (Nx*Ny, C/m³)
    std::vector<bool>     fixed;  // true = Dirichlet BC (Nx*Ny)

    // ── Boundary conditions ───────────────────────────────────────────────
    std::vector<PoissonBC> bcs;

    // ── Visualization ─────────────────────────────────────────────────────
    std::vector<uint8_t> colorMap;  // RGBA Nx×Ny for GPU texture
    double      vizScale      = 1.0;   // maps phi range → color
    bool        autoRange     = true;
    double      manualMin     = -1.0;
    double      manualMax     =  1.0;
    bool        showEArrows   = true;   // overlay E = -∇φ arrows
    int         arrowSkip     = 8;      // sample every N cells for arrows
    float       arrowScale    = 0.5f;   // world-space arrow length scale

    // ── Runtime state ─────────────────────────────────────────────────────
    bool   running   = false;
    bool   showOverlay = true;
    int    iterCount = 0;
    double residual  = 0.0;

    // ── API ───────────────────────────────────────────────────────────────
    void reset();             // allocate arrays, apply BCs, zero phi/rho
    void rebuildBCs();        // re-stamp BC rectangles into fixed[]
    void iterate(int n = 1);  // run n SOR sweeps, update residual
    void updateColorMap();    // fill colorMap[] from phi[]

    // E field at cell (i,j) via central difference: E = -∇φ
    double Ex(int i, int j) const;
    double Ez(int i, int j) const;

    // World-space coordinate helpers
    double worldX(int i) const { return (i - Nx * 0.5) * dx; }
    double worldZ(int j) const { return (j - Ny * 0.5) * dx; }
    int    idx(int i, int j)   const { return i * Ny + j; }
};

} // namespace coord
