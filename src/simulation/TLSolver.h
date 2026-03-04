#pragma once
#include <vector>
#include <cstdint>

namespace coord {

// 1-D FDTD transmission line simulator.
//
// Solves the telegrapher equations on a staggered (Yee) grid:
//
//   dV/dt = -(1/C') dI/dz
//   dI/dt = -(1/L') dV/dz
//
// Nodes layout (N voltage nodes, N-1 current half-nodes):
//   V[0]  I[0]  V[1]  I[1]  ...  V[N-2]  I[N-2]  V[N-1]
//
// Source injected at V[srcNode] (soft or hard).
// Left end (V[0]) uses the source; right end (V[N-1]) uses load BC.
struct TLSolver {
    // ── Grid / physical parameters ────────────────────────────────────────
    int    N   = 300;     // number of voltage nodes
    double dz  = 0.05;   // cell size (m)
    double Lp  = 1.0;    // inductance per unit length (H/m)
    double Cp  = 1.0;    // capacitance per unit length (F/m)

    // Derived (recomputed by reset())
    double Z0  = 1.0;    // characteristic impedance = sqrt(Lp/Cp)
    double vp  = 1.0;    // phase velocity = 1/sqrt(Lp*Cp)
    double dt  = 0.0;    // CFL: 0.99 * dz / vp

    // ── Source ────────────────────────────────────────────────────────────
    enum SourceType { CW = 0, PULSE = 1 } srcType = CW;
    double srcFreq  = 0.5;   // frequency (Hz in normalized units)
    double srcAmp   = 1.0;
    double srcSigma = 3.0;   // Gaussian pulse width in units of 1/freq
    int    srcNode  = 0;
    bool   srcSoft  = true;  // additive (soft) vs hard set

    // ── Load (right end, V[N-1]) ──────────────────────────────────────────
    enum LoadType { MATCHED = 0, OPEN = 1, SHORT = 2, RESISTIVE = 3 } loadType = MATCHED;
    double loadR = 1.0;   // used when loadType == RESISTIVE (in units of Z0)

    // ── Fields ────────────────────────────────────────────────────────────
    std::vector<double> V;   // voltage at integer nodes   (size N)
    std::vector<double> I;   // current at half-integer    (size N-1)

    // ── Runtime ───────────────────────────────────────────────────────────
    double tlTime      = 0.0;
    int    stepCount   = 0;
    bool   running     = false;
    int    stepsPerFrame = 10;

    // ── Absorbing left-end state (1st-order Mur ABC) ─────────────────────
    double abcV0prev = 0.0;  // V[0] at previous time step
    double abcV1prev = 0.0;  // V[1] at previous time step

    // ── Visualization ─────────────────────────────────────────────────────
    std::vector<float> vPlot;  // copy of V for ImGui PlotLines
    std::vector<float> iPlot;  // copy of |I| scaled for ImGui
    double vMax = 1.0;         // auto-range max

    // ── API ───────────────────────────────────────────────────────────────
    void reset();
    void step();
    void updatePlot();

    // Reflection coefficient and SWR (measured from standing-wave envelope)
    double reflCoeff() const;  // |Gamma|
    double swr() const;        // (1+|Gamma|) / (1-|Gamma|)

    double worldZ(int i) const { return i * dz; }
    double totalLength()  const { return (N - 1) * dz; }
};

} // namespace coord
