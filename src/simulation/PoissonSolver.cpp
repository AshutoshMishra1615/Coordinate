#include "simulation/PoissonSolver.h"
#include <cmath>
#include <algorithm>
#include <cstring>

namespace coord {

static constexpr double kEps0 = 8.854187817e-12;

// ────────────────────────────────────────────────────────────────────────────
void PoissonSolver::reset() {
    const int N = Nx * Ny;
    phi  .assign(N, 0.0);
    rho  .assign(N, 0.0);
    fixed.assign(N, false);
    colorMap.assign(N * 4, 0);
    iterCount = 0;
    residual  = 0.0;
    rebuildBCs();
}

// ────────────────────────────────────────────────────────────────────────────
void PoissonSolver::rebuildBCs() {
    // Clear fixed flags (outer boundary stays fixed at 0 V)
    std::fill(fixed.begin(), fixed.end(), false);
    std::fill(phi  .begin(), phi  .end(), 0.0);

    // Outer Dirichlet boundary: entire perimeter = 0 V
    for (int i = 0; i < Nx; ++i) {
        fixed[idx(i, 0)]      = true;
        fixed[idx(i, Ny - 1)] = true;
    }
    for (int j = 0; j < Ny; ++j) {
        fixed[idx(0,      j)] = true;
        fixed[idx(Nx - 1, j)] = true;
    }

    // Stamp each BC rectangle
    for (const PoissonBC& bc : bcs) {
        if (!bc.active) continue;
        const int x0 = std::clamp(bc.ix0, 0, Nx - 1);
        const int x1 = std::clamp(bc.ix1, 0, Nx - 1);
        const int y0 = std::clamp(bc.iy0, 0, Ny - 1);
        const int y1 = std::clamp(bc.iy1, 0, Ny - 1);
        for (int i = x0; i <= x1; ++i)
            for (int j = y0; j <= y1; ++j) {
                fixed[idx(i, j)] = true;
                phi  [idx(i, j)] = bc.voltage;
            }
    }
    iterCount = 0;
    residual  = 0.0;
}

// ────────────────────────────────────────────────────────────────────────────
void PoissonSolver::iterate(int n) {
    const double dx2 = dx * dx;
    const double inv4 = 0.25;

    for (int iter = 0; iter < n; ++iter) {
        double res = 0.0;

        // Red-black SOR to allow in-place update with good convergence
        for (int pass = 0; pass < 2; ++pass) {
            for (int i = 1; i < Nx - 1; ++i) {
                for (int j = 1; j < Ny - 1; ++j) {
                    if ((i + j) % 2 != pass) continue;
                    const int k = idx(i, j);
                    if (fixed[k]) continue;

                    const double rhs = -rho[k] / kEps0 * dx2;
                    const double phi_gs =
                        (phi[idx(i+1,j)] + phi[idx(i-1,j)] +
                         phi[idx(i,j+1)] + phi[idx(i,j-1)] - rhs) * inv4;

                    const double old_phi = phi[k];
                    phi[k] = (1.0 - omega) * old_phi + omega * phi_gs;
                    const double d = phi[k] - old_phi;
                    res += d * d;
                }
            }
        }
        residual = std::sqrt(res);
        ++iterCount;
    }
}

// ────────────────────────────────────────────────────────────────────────────
void PoissonSolver::updateColorMap() {
    // Map phi → blue-white-red colormap (blue=negative, white=zero, red=positive)
    double lo, hi;
    if (autoRange) {
        lo =  1e30; hi = -1e30;
        for (double v : phi) { lo = std::min(lo, v); hi = std::max(hi, v); }
        if (hi - lo < 1e-12) { hi = 1.0; lo = -1.0; }
    } else {
        lo = manualMin;
        hi = manualMax;
    }

    const int N = Nx * Ny;
    for (int k = 0; k < N; ++k) {
        const double t = std::clamp((phi[k] - lo) / (hi - lo), 0.0, 1.0);
        uint8_t r, g, b;

        if (t < 0.5) {
            // blue → white
            const float f = static_cast<float>(t * 2.0);
            r = static_cast<uint8_t>(30   + f * (255 - 30));
            g = static_cast<uint8_t>(80   + f * (255 - 80));
            b = static_cast<uint8_t>(200  + f * (255 - 200));
        } else {
            // white → red
            const float f = static_cast<float>((t - 0.5) * 2.0);
            r = 255;
            g = static_cast<uint8_t>(255 - f * (255 - 40));
            b = static_cast<uint8_t>(255 - f * (255 - 40));
        }

        // Mark fixed (BC) cells slightly darker
        const uint8_t alpha = fixed[k] ? 220 : 200;
        colorMap[k * 4 + 0] = r;
        colorMap[k * 4 + 1] = g;
        colorMap[k * 4 + 2] = b;
        colorMap[k * 4 + 3] = alpha;
    }
}

// ────────────────────────────────────────────────────────────────────────────
double PoissonSolver::Ex(int i, int j) const {
    // Central difference; fall back to one-sided at boundary
    const int il = std::max(i - 1, 0);
    const int ir = std::min(i + 1, Nx - 1);
    return -(phi[idx(ir, j)] - phi[idx(il, j)]) / ((ir - il) * dx);
}

double PoissonSolver::Ez(int i, int j) const {
    const int jd = std::max(j - 1, 0);
    const int ju = std::min(j + 1, Ny - 1);
    return -(phi[idx(i, ju)] - phi[idx(i, jd)]) / ((ju - jd) * dx);
}

} // namespace coord
