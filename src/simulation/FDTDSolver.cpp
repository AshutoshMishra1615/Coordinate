// 2-D TM_z Yee FDTD solver with Convolutional PML (CPML) absorbing boundaries.
// Normalized units: eps0=mu0=c=1.  Lengths -> dx (world units), time -> dt.
//
// CPML key insight (kappa=1, alpha=0, sigma in [1/time]):
//   b = exp(-sigma * dt)     -- decay envelope; b=1 in non-PML zone
//   c = b - 1                -- CPML correction; c=0 in non-PML zone (negative in PML)
//
// Hx update (absorbs in y):
//   psi = b * psi_old + c * (Ez[j+1] - Ez[j])   raw diff, no /dx
//   Hx -= (dt/dx) * ((Ez[j+1]-Ez[j]) + psi)
//
// Hy update (absorbs in x):
//   psi = b * psi_old + c * (Ez[i+1] - Ez[i])
//   Hy += (dt/dx) * ((Ez[i+1]-Ez[i]) + psi)
//
// Ez update (absorbs in x and y):
//   psi_x = b_x * psi_x + c_x * (Hy[i] - Hy[i-1])
//   psi_y = b_y * psi_y + c_y * (Hx[j] - Hx[j-1])
//   Ez = Ca * Ez + Cb * ((dHy + psi_x) - (dHx + psi_y))  where Cb includes 1/dx

#include "simulation/FDTDSolver.h"
#include <algorithm>
#include <cmath>

namespace coord {
namespace {
constexpr double kPi = 3.14159265358979323846;
}

void FDTDSolver::reset() {
    const int N = Nx * Ny;
    dt = 0.99 * dx / std::sqrt(2.0);

    Ez     .assign(N, 0.0);
    Hx     .assign(N, 0.0);
    Hy     .assign(N, 0.0);
    psi_Hxy.assign(N, 0.0);
    psi_Hyx.assign(N, 0.0);
    psi_Ezx.assign(N, 0.0);
    psi_Ezy.assign(N, 0.0);

    eps_r  .assign(N, bg_eps_r);
    sigma_c.assign(N, bg_sigma);

    for (const FDTDObstacle& obs : obstacles) {
        if (!obs.active) continue;
        const int x0 = std::max(0,      obs.ix0);
        const int y0 = std::max(0,      obs.iy0);
        const int x1 = std::min(Nx - 1, obs.ix1);
        const int y1 = std::min(Ny - 1, obs.iy1);
        for (int i = x0; i <= x1; ++i)
            for (int j = y0; j <= y1; ++j) {
                eps_r  [idx(i, j)] = obs.eps_r;
                sigma_c[idx(i, j)] = obs.sigma;
            }
    }

    source.pulseSpread = 1.0 / (kPi * source.freq);
    source.pulseT0     = 4.0 * source.pulseSpread;
    if (source.ix == 0 && source.iy == 0) {
        source.ix = Nx / 2;
        source.iy = Ny / 2;
    }

    fdtdTime  = 0.0;
    stepCount = 0;
    buildMaterials();
    buildPML();
    colorMap.assign(N * 4, 128u);
}

void FDTDSolver::buildMaterials() {
    const int N = Nx * Ny;
    Ca.resize(N);
    Cb.resize(N);
    for (int i = 0; i < Nx; ++i) {
        for (int j = 0; j < Ny; ++j) {
            const int    k     = idx(i, j);
            const double eps   = eps_r[k];
            const double sig   = sigma_c[k];
            const double denom = eps / dt + sig * 0.5;
            Ca[k] = (eps / dt - sig * 0.5) / denom;
            Cb[k] = 1.0 / (dx * denom);        // includes 1/dx
        }
    }
}

void FDTDSolver::buildPML() {
    constexpr double m  = 3.0;
    constexpr double R0 = 1.0e-8;
    const double sigma_max = -(m + 1.0) * std::log(R0) / (2.0 * npml * dx);

    auto build = [&](int N, AxisPML& pml) {
        pml.be.assign(N, 1.0); pml.ce.assign(N, 0.0);
        pml.bh.assign(N, 1.0); pml.ch.assign(N, 0.0);
        for (int i = 0; i < N; ++i) {
            // E at integer i
            double rho_e = 0.0;
            if (i < npml)
                rho_e = static_cast<double>(npml - i) / npml;
            else if (i >= N - npml)
                rho_e = static_cast<double>(i - (N - npml) + 1) / npml;
            rho_e = std::clamp(rho_e, 0.0, 1.0);
            if (rho_e > 1e-9) {
                const double b = std::exp(-sigma_max * std::pow(rho_e, m) * dt);
                pml.be[i] = b;
                pml.ce[i] = b - 1.0;  // negative
            }
            // H at half-integer i+0.5
            double rho_h = 0.0;
            if (i < npml)
                rho_h = (static_cast<double>(npml - i) - 0.5) / npml;
            else if (i >= N - npml)
                rho_h = (static_cast<double>(i - (N - npml)) + 0.5) / npml;
            rho_h = std::clamp(rho_h, 0.0, 1.0);
            if (rho_h > 1e-9) {
                const double b = std::exp(-sigma_max * std::pow(rho_h, m) * dt);
                pml.bh[i] = b;
                pml.ch[i] = b - 1.0;  // negative
            }
        }
    };

    build(Nx, pml_x);
    build(Ny, pml_y);
}

void FDTDSolver::step() {
    const double dtdx = dt / dx;

    // Update Hx (absorbs in y via psi_Hxy)
    for (int i = 0; i < Nx; ++i) {
        for (int j = 0; j < Ny - 1; ++j) {
            const int    k   = idx(i, j);
            const double diff = Ez[idx(i, j + 1)] - Ez[k];
            psi_Hxy[k] = pml_y.bh[j] * psi_Hxy[k] + pml_y.ch[j] * diff;
            Hx[k] -= dtdx * (diff + psi_Hxy[k]);
        }
    }

    // Update Hy (absorbs in x via psi_Hyx)
    for (int i = 0; i < Nx - 1; ++i) {
        for (int j = 0; j < Ny; ++j) {
            const int    k   = idx(i, j);
            const double diff = Ez[idx(i + 1, j)] - Ez[k];
            psi_Hyx[k] = pml_x.bh[i] * psi_Hyx[k] + pml_x.ch[i] * diff;
            Hy[k] += dtdx * (diff + psi_Hyx[k]);
        }
    }

    // Update Ez (interior only; boundaries stay at 0 = Dirichlet)
    for (int i = 1; i < Nx - 1; ++i) {
        for (int j = 1; j < Ny - 1; ++j) {
            const int    k   = idx(i, j);
            const double dHy = Hy[k] - Hy[idx(i - 1, j)];
            const double dHx = Hx[k] - Hx[idx(i, j - 1)];
            psi_Ezx[k] = pml_x.be[i] * psi_Ezx[k] + pml_x.ce[i] * dHy;
            psi_Ezy[k] = pml_y.be[j] * psi_Ezy[k] + pml_y.ce[j] * dHx;
            Ez[k] = Ca[k] * Ez[k]
                  + Cb[k] * ((dHy + psi_Ezx[k]) - (dHx + psi_Ezy[k]));
        }
    }

    // Source injection
    const int sx = std::clamp(source.ix, npml + 1, Nx - npml - 2);
    const int sy = std::clamp(source.iy, npml + 1, Ny - npml - 2);

    double srcVal;
    if (source.pulse) {
        const double t = fdtdTime - source.pulseT0;
        srcVal = source.amp
               * std::exp(-0.5 * (t / source.pulseSpread) * (t / source.pulseSpread))
               * std::cos(2.0 * kPi * source.freq * fdtdTime);
    } else {
        srcVal = source.amp * std::sin(2.0 * kPi * source.freq * fdtdTime);
    }

    // Plane-wave mode: inject across the full j-column (uniform phase on x=const line)
    if (source.planeWave) {
        for (int py = npml + 1; py < Ny - npml - 1; ++py) {
            if (source.soft) Ez[idx(sx, py)] += srcVal;
            else             Ez[idx(sx, py)]  = srcVal;
        }
    } else {
        if (source.soft) Ez[idx(sx, sy)] += srcVal;
        else             Ez[idx(sx, sy)]  = srcVal;
    }

    fdtdTime += dt;
    ++stepCount;
}

void FDTDSolver::updateColorMap() {
    const int N = Nx * Ny;
    if (static_cast<int>(colorMap.size()) != N * 4)
        colorMap.assign(N * 4, 0u);

    const double inv = 1.0 / std::max(vizScale, 1e-30);
    for (int i = 0; i < Nx; ++i) {
        for (int j = 0; j < Ny; ++j) {
            const double e = Ez[idx(i, j)] * inv;
            const double t = std::clamp(e, -1.0, 1.0);
            unsigned char r, g, b, a;
            if (t >= 0.0) {            // white -> red
                r = 255u;
                g = static_cast<unsigned char>(255.0 * (1.0 - t));
                b = static_cast<unsigned char>(255.0 * (1.0 - t));
            } else {                    // blue -> white
                r = static_cast<unsigned char>(255.0 * (1.0 + t));
                g = static_cast<unsigned char>(255.0 * (1.0 + t));
                b = 255u;
            }
            a = static_cast<unsigned char>(50.0 + 200.0 * std::abs(t));
            const int p = idx(i, j) * 4;
            colorMap[p + 0] = r;
            colorMap[p + 1] = g;
            colorMap[p + 2] = b;
            colorMap[p + 3] = a;
        }
    }
}

}  // namespace coord

// rebuildMaterials: re-apply obstacles to material arrays and recompute
// Ca/Cb coefficients WITHOUT zeroing field data (use after live obstacle edits).
extern "C" {} // symbol anchor for linker
namespace coord {
void FDTDSolver::rebuildMaterials() {
    const int N = Nx * Ny;
    eps_r  .assign(N, bg_eps_r);
    sigma_c.assign(N, bg_sigma);
    for (const FDTDObstacle& obs : obstacles) {
        if (!obs.active) continue;
        const int x0 = std::max(0,      obs.ix0);
        const int y0 = std::max(0,      obs.iy0);
        const int x1 = std::min(Nx - 1, obs.ix1);
        const int y1 = std::min(Ny - 1, obs.iy1);
        for (int i = x0; i <= x1; ++i)
            for (int j = y0; j <= y1; ++j) {
                eps_r  [idx(i, j)] = obs.eps_r;
                sigma_c[idx(i, j)] = obs.sigma;
            }
    }
    buildMaterials();
}
} // namespace coord
