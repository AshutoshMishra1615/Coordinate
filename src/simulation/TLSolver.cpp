#include "simulation/TLSolver.h"
#include <cmath>
#include <algorithm>
#include <numeric>

namespace coord {

static constexpr double kTLPi = 3.14159265358979323846;

// ────────────────────────────────────────────────────────────────────────────
void TLSolver::reset() {
    Z0 = std::sqrt(Lp / Cp);
    vp = 1.0 / std::sqrt(Lp * Cp);
    dt = 0.99 * dz / vp;

    V.assign(N,     0.0);
    I.assign(N - 1, 0.0);
    vPlot.assign(N,     0.0f);
    iPlot.assign(N - 1, 0.0f);
    tlTime    = 0.0;
    stepCount = 0;
    vMax      = 1.0;
    abcV0prev = 0.0;
    abcV1prev = 0.0;
}

// ────────────────────────────────────────────────────────────────────────────
static double srcValue(const TLSolver& tl) {
    if (tl.srcType == TLSolver::PULSE) {
        const double T  = 1.0 / tl.srcFreq;
        const double t0 = tl.srcSigma * T;
        const double s  = tl.srcSigma * T / 2.5;
        const double d  = tl.tlTime - t0;
        return tl.srcAmp * std::exp(-d * d / (2.0 * s * s))
                         * std::sin(2.0 * kTLPi * tl.srcFreq * tl.tlTime);
    }
    // CW
    return tl.srcAmp * std::sin(2.0 * kTLPi * tl.srcFreq * tl.tlTime);
}

// ────────────────────────────────────────────────────────────────────────────
void TLSolver::step() {
    const double dtdz = dt / dz;
    const double invC = 1.0 / Cp;
    const double invL = 1.0 / Lp;

    // ── Source injection (half-step ahead, for V update) ─────────────────
    const double vsrc = srcValue(*this);

    // ── V update (at integer nodes 1..N-2; BCs handled separately) ───────
    for (int i = 1; i < N - 1; ++i)
        V[i] -= dtdz * invC * (I[i] - I[i - 1]);

    // ── Source at srcNode ─────────────────────────────────────────────────
    if (srcSoft)
        V[srcNode] += vsrc;
    else
        V[srcNode]  = vsrc;

    // ── Left boundary (node 0): absorbing (matched to Z0), 1st-order Mur ABC ────
    {
        const double k = (vp * dt - dz) / (vp * dt + dz);
        const double V0new = abcV1prev + k * (V[1] - abcV0prev);
        abcV0prev = V[0]; abcV1prev = V[1];
        V[0] = V0new;
        // Override for source at node 0
        if (srcNode == 0) {
            if (srcSoft) V[0] += vsrc;
            else         V[0]  = vsrc;
        }
    }

    // ── Right boundary load ───────────────────────────────────────────────
    switch (loadType) {
        case MATCHED: {
            // Absorbing: V[N-1] = V[N-2] - Z0 * I[N-2]  (1D traveling-wave condition)
            V[N-1] = V[N-2] - Z0 * I[N-2];
            break;
        }
        case OPEN: {
            // I = 0 at end → V update uses I[N-2] but no outgoing current: V[N-1] += 0
            // Effectively: V[N-1] reflects with Γ=+1
            V[N-1] = V[N-2] + (V[N-2] - V[N-3]); // extrapolate: open end doubles amplitude
            break;
        }
        case SHORT: {
            // V = 0 at end (Γ=-1)
            V[N-1] = 0.0;
            break;
        }
        case RESISTIVE: {
            // V[N-1] = loadR * Z0 * I[N-2]  (voltage divider: ZL = loadR*Z0)
            V[N-1] = loadR * Z0 * I[N-2];
            break;
        }
    }

    // ── I update (half-integer nodes 0..N-2) ─────────────────────────────
    for (int i = 0; i < N - 1; ++i)
        I[i] -= dtdz * invL * (V[i + 1] - V[i]);

    tlTime    += dt;
    stepCount += 1;
}

// ────────────────────────────────────────────────────────────────────────────
void TLSolver::updatePlot() {
    double mx = 1e-12;
    for (int i = 0; i < N;     ++i) { vPlot[i] = static_cast<float>(V[i]); mx = std::max(mx, std::abs(V[i])); }
    for (int i = 0; i < N - 1; ++i)   iPlot[i] = static_cast<float>(I[i]);
    vMax = mx;
}

// ────────────────────────────────────────────────────────────────────────────
double TLSolver::reflCoeff() const {
    if (V.empty()) return 0.0;
    // Measure from the standing wave: |Gamma| = (Vmax - Vmin) / (Vmax + Vmin)
    // Sample the right two-thirds of the line (far from source)
    const int start = N / 3;
    double vmax = 0.0, vmin = 1e30;
    for (int i = start; i < N; ++i) {
        const double av = std::abs(V[i]);
        vmax = std::max(vmax, av);
        vmin = std::min(vmin, av);
    }
    if (vmax + vmin < 1e-12) return 0.0;
    return (vmax - vmin) / (vmax + vmin);
}

double TLSolver::swr() const {
    const double g = reflCoeff();
    if (g >= 1.0 - 1e-6) return 1e6;
    return (1.0 + g) / (1.0 - g);
}

} // namespace coord
