#pragma once

#include <vector>
#include <cstddef>

namespace coord {

// Axis-aligned rectangular obstacle patch on the FDTD grid
struct FDTDObstacle {
    int    ix0 = 80, iy0 = 80;   // grid-cell top-left corner (inclusive)
    int    ix1 = 90, iy1 = 90;   // grid-cell bottom-right corner (inclusive)
    double eps_r = 4.0;           // relative permittivity (>1 = dielectric)
    double sigma = 0.0;           // conductivity (very large = near-PEC)
    bool   active = true;
};

// Point source injected into Ez at grid cell (ix, iy)
struct FDTDSource {
    int    ix    = 0, iy = 0;    // grid position (clamped away from PML)
    double freq  = 0.5;           // frequency in FDTD time units
    double amp   = 1.0;           // amplitude
    bool   soft      = true;    // true = additive (soft), false = hard set
    bool   pulse      = false;   // Gaussian-modulated pulse instead of CW
    bool   planeWave  = false;   // inject srcVal across entire column (true plane wave)

    // Set automatically by reset():
    double pulseSpread = 0.0;
    double pulseT0     = 0.0;
};

// ─────────────────────────────────────────────────────────────────────────────
// 2-D TM_z Yee FDTD solver with Convolutional PML (CPML) absorbing boundaries.
//
// Field convention (TM_z mode):
//   Ez  at integer positions (i, j)       -- in-plane E field
//   Hx  at half-integer j : (i, j+½)      -- H-field x component
//   Hy  at half-integer i : (i+½, j)      -- H-field y component
//
// Normalized, dimensionless units: ε₀=1, μ₀=1, c=1.
//   * Set `dx` in world-space units (default 0.1).
//   * CFL: dt = 0.99 * dx / sqrt(2).
//   * Source frequency is in FDTD-time units; wavelength = 1/freq (at c=1).
//     E.g. freq=0.5, dx=0.1, grid 200×200 → λ=2 world-units = 20 cells.
// ─────────────────────────────────────────────────────────────────────────────
class FDTDSolver {
public:
    // ── Grid parameters ───────────────────────────────────────────────────
    int    Nx   = 200;     // cells in X
    int    Ny   = 200;     // cells in Y
    double dx   = 0.1;     // cell size in world units (dx = dy)
    int    npml = 10;      // CPML thickness in cells

    // ── State (set by reset()) ────────────────────────────────────────────
    double dt        = 0.0;
    double fdtdTime  = 0.0;   // accumulated FDTD time (independent of simTime)
    int    stepCount = 0;

    // ── Runtime controls ─────────────────────────────────────────────────
    bool   running       = false;
    int    stepsPerFrame = 20;
    bool   showOverlay   = true;  // render Ez texture in 3D viewport

    // ── Source ────────────────────────────────────────────────────────────
    FDTDSource source;

    // ── Obstacles ─────────────────────────────────────────────────────────
    std::vector<FDTDObstacle> obstacles;

    // ── Background material ───────────────────────────────────────────────
    double bg_eps_r = 1.0;
    double bg_sigma = 0.0;

    // ── Visualization ─────────────────────────────────────────────────────
    double  vizScale = 0.5;    // maps |Ez| = vizScale → full saturation
    // RGBA color map (Nx × Ny × 4), updated by updateColorMap()
    std::vector<unsigned char> colorMap;

    // ── Field arrays (flat, row-major: k = i*Ny + j) ──────────────────────
    std::vector<double> Ez, Hx, Hy;     // primary fields
    std::vector<double> psi_Hxy;        // CPML aux for Hx in y-direction
    std::vector<double> psi_Hyx;        // CPML aux for Hy in x-direction
    std::vector<double> psi_Ezx;        // CPML aux for Ez in x-direction
    std::vector<double> psi_Ezy;        // CPML aux for Ez in y-direction

    // E-field update coefficients (material + conductivity)
    std::vector<double> Ca, Cb;

    // Per-cell permittivity and conductivity (for obstacle rebuilding)
    std::vector<double> eps_r, sigma_c;

    // CPML coefficient arrays (one entry per axis index)
    struct AxisPML {
        std::vector<double> be, ce;  // E-field: be = b_e[i], ce = c_e[i]
        std::vector<double> bh, ch;  // H-field: bh = b_h[i], ch = c_h[i]
    };
    AxisPML pml_x, pml_y;

    // ── API ───────────────────────────────────────────────────────────────
    // (Re-)allocate, apply materials, compute CPML coefficients, zero fields.
    // Call whenever grid size, dx, npml, or obstacles change.
    void reset();

    // Advance one Yee time step (dt set by reset()).
    void step();

    // Recompute colorMap (Ez -> diverging blue-white-red RGBA).
    void updateColorMap();

    // Rebuild per-cell material (Ca/Cb) without resetting field data.
    // Call after modifying obstacles or bg_eps_r/bg_sigma to apply changes live.
    void rebuildMaterials();

    // World-space coordinates of grid corners / cells
    double worldX(int i) const { return (i - Nx * 0.5) * dx; }
    double worldZ(int j) const { return (j - Ny * 0.5) * dx; }

    // Flat index
    int idx(int i, int j) const { return i * Ny + j; }

private:
    void buildMaterials();
    void buildPML();
};

} // namespace coord
