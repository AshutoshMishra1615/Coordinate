#include "scene/Presets.h"
#include <cstring>
#include <algorithm>

namespace presets {

using coord::EMWave;

// ── FDTD Wave Presets ────────────────────────────────────────────────────────
void loadFDTDPreset(int id, coord::FDTDSolver& fdtd, GLuint fdtdTexture) {
    fdtd.running = false;
    fdtd.obstacles.clear();
    fdtd.bg_eps_r = 1.0;
    fdtd.bg_sigma = 0.0;
    fdtd.source.ix = 0; fdtd.source.iy = 0;
    fdtd.source.soft  = true;
    fdtd.source.pulse = false;
    fdtd.vizScale = 0.5;
    fdtd.stepsPerFrame = 20;

        fdtd.obstacles.clear();
        fdtd.bg_eps_r = 1.0;
        fdtd.bg_sigma = 0.0;
        fdtd.source.ix = 0; fdtd.source.iy = 0;  // reset → will snap to center on reset()
        fdtd.source.soft  = true;
        fdtd.source.pulse = false;
        fdtd.vizScale = 0.5;
        fdtd.stepsPerFrame = 20;

        if (id == 0) {  // Point source in free space
            fdtd.Nx = 200; fdtd.Ny = 200; fdtd.dx = 0.1; fdtd.npml = 10;
            fdtd.source.freq = 0.5; fdtd.source.amp = 1.0;
            // source auto-placed at center by reset()
        } else if (id == 1) {  // Double slit (Young's experiment analogue)
            // Grid: 250x200, dx=0.1 → world X [-12.5, 12.5], Z [-10, 10]
            // λ = c/f = 1/0.5 = 2 m = 20 cells.  Good for visible fringes.
            // Plane-wave source at ix=15 illuminates barrier at ix=80 uniformly.
            // Two slits: width=8 cells (0.4λ), separation=50 cells (2.5λ).
            // Fringe spacing at D=10m: Δz = λ·D/d = 2·10/5 = 4m → 4-5 fringes visible.
            fdtd.Nx = 250; fdtd.Ny = 200; fdtd.dx = 0.1; fdtd.npml = 12;
            fdtd.source.freq = 0.5; fdtd.source.amp = 1.0;
            fdtd.source.ix   = 15;         // left side, 3 cells inside PML
            fdtd.source.iy   = 100;        // ignored when planeWave=true
            fdtd.source.planeWave = true;   // uniform column injection → true plane wave
            fdtd.vizScale = 0.15;           // transmitted field is ~1/5 of incident
            fdtd.stepsPerFrame = 30;
            // Barrier at ix=80-83 (x = -7.0 to -6.7 world units)
            // Slit 1 centered at j=75: j=71-78 (8 cells), Slit 2 at j=125: j=121-128
            coord::FDTDObstacle wall;
            wall.ix0 = 80; wall.ix1 = 83; wall.sigma = 1e10;
            // Top wall: j=0 to j=70
            wall.iy0 = 0;   wall.iy1 = 70;
            fdtd.obstacles.push_back(wall);
            // Middle wall: j=79 to j=120
            coord::FDTDObstacle wall2 = wall;
            wall2.iy0 = 79; wall2.iy1 = 120;
            fdtd.obstacles.push_back(wall2);
            // Bottom wall: j=129 to Ny-1
            coord::FDTDObstacle wall3 = wall;
            wall3.iy0 = 129; wall3.iy1 = fdtd.Ny - 1;
            fdtd.obstacles.push_back(wall3);
        } else if (id == 2) {  // Parallel-plate waveguide
            fdtd.Nx = 300; fdtd.Ny = 120; fdtd.dx = 0.1; fdtd.npml = 10;
            fdtd.source.freq = 0.6; fdtd.source.amp = 1.0;
            fdtd.source.ix = 15; fdtd.source.iy = 60;  // centre of guide
            // PEC top and bottom walls (full length, 3 cells thick)
            coord::FDTDObstacle top, bot;
            top.ix0 = 0; top.ix1 = fdtd.Nx-1; top.iy0 = 0;            top.iy1 = 3;  top.sigma = 1e10;
            bot.ix0 = 0; bot.ix1 = fdtd.Nx-1; bot.iy0 = fdtd.Ny-4;  bot.iy1 = fdtd.Ny-1; bot.sigma = 1e10;
            fdtd.obstacles.push_back(top);
            fdtd.obstacles.push_back(bot);
        } else if (id == 3) {  // Dielectric lens (plano-convex)
            fdtd.Nx = 250; fdtd.Ny = 200; fdtd.dx = 0.1; fdtd.npml = 10;
            fdtd.source.freq = 0.4; fdtd.source.amp = 1.0;
            fdtd.source.ix = 15; fdtd.source.iy = 100;  // left-side point source
            // Plano-convex lens: dielectric disk (eps_r=4) at x=120, shaped as a circle
            const int cx = 120, cy = 100, rx = 18, ry = 26;
            coord::FDTDObstacle lens;
            lens.ix0 = cx - rx; lens.ix1 = cx + rx;
            lens.iy0 = cy - ry; lens.iy1 = cy + ry;
            lens.eps_r = 4.0; lens.sigma = 0.0;
            fdtd.obstacles.push_back(lens);
        } else if (id == 4) {  // Cavity resonator (closed PEC box)
            fdtd.Nx = 160; fdtd.Ny = 120; fdtd.dx = 0.1; fdtd.npml = 10;
            fdtd.source.freq  = 0.3; fdtd.source.amp = 1.0;
            fdtd.source.pulse = true;   // pulse excites many modes
            fdtd.source.ix = 80; fdtd.source.iy = 60;  // centre
            fdtd.vizScale = 0.3;
            // 4-wall PEC box (4 cells thick)
            constexpr int w = 4;
            const int x0=15, y0=15, x1=144, y1=104;
            auto addWall = [&](int xa,int ya,int xb,int yb) {
                coord::FDTDObstacle o; o.ix0=xa; o.iy0=ya; o.ix1=xb; o.iy1=yb;
                o.sigma = 1e10; fdtd.obstacles.push_back(o);
            };
            addWall(x0,    y0,    x1,    y0+w-1);  // bottom
            addWall(x0,    y1-w+1,x1,    y1    );  // top
            addWall(x0,    y0,    x0+w-1,y1    );  // left
            addWall(x1-w+1,y0,    x1,    y1    );  // right
        } else if (id == 5) {  // Reflection & Refraction at dielectric interface
            // Normal-incidence plane wave hitting an eps_r=4 half-space (n=2).
            // Gamma = (n1-n2)/(n1+n2) = -1/3  =>  ~11% power reflected.
            // Wavelength compresses from 20 cells to 10 cells inside dielectric.
            fdtd.Nx = 250; fdtd.Ny = 180; fdtd.dx = 0.1; fdtd.npml = 12;
            fdtd.source.freq = 0.5; fdtd.source.amp = 1.0;
            fdtd.source.ix   = 16; fdtd.source.planeWave = true;
            fdtd.vizScale = 0.3; fdtd.stepsPerFrame = 20;
            // Dielectric half-space: right half of grid
            coord::FDTDObstacle diel;
            diel.ix0 = 125; diel.ix1 = fdtd.Nx - 1;
            diel.iy0 = 0;   diel.iy1 = fdtd.Ny - 1;
            diel.eps_r = 4.0; diel.sigma = 0.0;
            fdtd.obstacles.push_back(diel);
        } else if (id == 6) {  // Skin depth in lossy conductor
            // Plane wave entering a lossy half-space with sigma=5 S/m.
            // Analytical skin depth: delta = 1/sqrt(pi*f*mu0*sigma)
            // With f=0.5, mu0=1 (normalized), sigma=5:  delta = 1/sqrt(7.85) ~ 0.357m
            // Wave decays to e^-1 in ~0.36m = 7 cells.  Visible in ~3-4 delta.
            fdtd.Nx = 250; fdtd.Ny = 120; fdtd.dx = 0.05; fdtd.npml = 12;
            fdtd.source.freq = 0.5; fdtd.source.amp = 1.0;
            fdtd.source.ix   = 14; fdtd.source.planeWave = true;
            fdtd.vizScale = 0.3; fdtd.stepsPerFrame = 20;
            // Conductor half-space starts at ix=100
            coord::FDTDObstacle cond;
            cond.ix0 = 100; cond.ix1 = fdtd.Nx - 1;
            cond.iy0 = 0;   cond.iy1 = fdtd.Ny - 1;
            cond.eps_r = 1.0; cond.sigma = 5.0;
            fdtd.obstacles.push_back(cond);
        }


    fdtd.reset();
    // Upload cleared/reset color map to GPU
    glBindTexture(GL_TEXTURE_2D, fdtdTexture);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, fdtd.Ny, fdtd.Nx, 0,
                 GL_RGBA, GL_UNSIGNED_BYTE, fdtd.colorMap.data());
    glBindTexture(GL_TEXTURE_2D, 0);
}

// ── Laplace / Poisson Presets ────────────────────────────────────────────────
void loadPoissonPreset(int id, coord::PoissonSolver& poisson,
                       GLuint poissonTexture, int& poissonSelectedBC) {
    poisson.bcs.clear();
    poisson.running = false;
    poisson.Nx = 120; poisson.Ny = 120; poisson.dx = 0.1;
        poisson.running = false;
        poisson.Nx = 120; poisson.Ny = 120; poisson.dx = 0.1;
        if (id == 0) {  // Parallel-plate capacitor
            coord::PoissonBC pos, neg;
            std::strncpy(pos.name, "+Plate", 31);
            pos.ix0 = 20; pos.ix1 = 100; pos.iy0 = 84; pos.iy1 = 87; pos.voltage =  1.0;
            std::strncpy(neg.name, "-Plate", 31);
            neg.ix0 = 20; neg.ix1 = 100; neg.iy0 = 33; neg.iy1 = 36; neg.voltage = -1.0;
            poisson.bcs.push_back(pos); poisson.bcs.push_back(neg);
        } else if (id == 1) {  // Coaxial cable cross-section
            coord::PoissonBC inner;
            std::strncpy(inner.name, "Inner", 31);
            inner.ix0 = 50; inner.ix1 = 70; inner.iy0 = 50; inner.iy1 = 70; inner.voltage = 1.0;
            poisson.bcs.push_back(inner);
        } else if (id == 2) {  // Fringing fields
            poisson.Nx = 160; poisson.Ny = 120; poisson.dx = 0.08;
            coord::PoissonBC p1, p2;
            std::strncpy(p1.name, "+Plate", 31);
            p1.ix0 = 20; p1.ix1 = 75; p1.iy0 = 74; p1.iy1 = 77; p1.voltage =  1.0;
            std::strncpy(p2.name, "-Plate", 31);
            p2.ix0 = 60; p2.ix1 = 115; p2.iy0 = 43; p2.iy1 = 46; p2.voltage = -1.0;
            poisson.bcs.push_back(p1); poisson.bcs.push_back(p2);
        }
        // id==3: point charge — bcs stay empty, rho injected after reset
        poisson.reset();
        if (id == 3) {
            const int ci = poisson.Nx / 2, cj = poisson.Ny / 2;
            for (int di = -1; di <= 1; ++di)
                for (int dj = -1; dj <= 1; ++dj)
                    poisson.rho[poisson.idx(ci+di, cj+dj)] =
                        1e-9 / (9.0 * poisson.dx * poisson.dx);
        }
        poisson.updateColorMap();
        glBindTexture(GL_TEXTURE_2D, poissonTexture);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, poisson.Ny, poisson.Nx, 0,
                     GL_RGBA, GL_UNSIGNED_BYTE, poisson.colorMap.data());
        glBindTexture(GL_TEXTURE_2D, 0);
    poisson.reset();
    if (id == 3) {
        const int ci = poisson.Nx / 2, cj = poisson.Ny / 2;
        for (int di = -1; di <= 1; ++di)
            for (int dj = -1; dj <= 1; ++dj)
                poisson.rho[poisson.idx(ci+di, cj+dj)] =
                    1e-9 / (9.0 * poisson.dx * poisson.dx);
    }
    poisson.updateColorMap();
    glBindTexture(GL_TEXTURE_2D, poissonTexture);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, poisson.Ny, poisson.Nx, 0,
                 GL_RGBA, GL_UNSIGNED_BYTE, poisson.colorMap.data());
    glBindTexture(GL_TEXTURE_2D, 0);
    poissonSelectedBC = static_cast<int>(poisson.bcs.size()) - 1;
}

// ── Transmission Line Presets ────────────────────────────────────────────────
void loadTLPreset(int id, coord::TLSolver& tline) {
    tline = coord::TLSolver{};
        if (id == 0) {
            // Matched load — forward pulse only, no reflection
            tline.srcType = coord::TLSolver::PULSE;
            tline.loadType = coord::TLSolver::MATCHED;
            tline.srcFreq = 0.5; tline.srcAmp = 1.0; tline.srcSigma = 3.0; tline.srcNode = 0;
        } else if (id == 1) {
            // Open circuit — full reflection Γ=+1 → standing wave, SWR=∞
            tline.srcType = coord::TLSolver::CW;
            tline.loadType = coord::TLSolver::OPEN;
            tline.srcFreq = 0.4; tline.srcAmp = 1.0; tline.srcNode = 0;
        } else if (id == 2) {
            // Short circuit — reflection Γ=−1, voltage node at end
            tline.srcType = coord::TLSolver::CW;
            tline.loadType = coord::TLSolver::SHORT;
            tline.srcFreq = 0.4; tline.srcAmp = 1.0; tline.srcNode = 0;
        } else if (id == 3) {
            // Resistive mismatch ZL=2Z0, Γ=+1/3, SWR=2
            tline.srcType = coord::TLSolver::CW;
            tline.loadType = coord::TLSolver::RESISTIVE;
            tline.loadR = 2.0;
            tline.srcFreq = 0.3; tline.srcAmp = 1.0; tline.srcNode = 0;
        }
        tline.reset();
    tline.reset();
    tline.running = false;
}

// ── EM Scene Presets ─────────────────────────────────────────────────────────
PresetResult loadPreset(int id, coord::EMSimulation& sim,
                        std::vector<EMWave>& waves) {
    PresetResult result;
    sim.clearAll(); waves.clear();
        if (id == 0) {  // Two Point Charges
            coord::SimObject a, b;
            a.type = coord::ObjectType::PointCharge; a.name = "+ Charge";
            a.charge =  1e-6; a.position = {-2,0,0};
            b.type = coord::ObjectType::PointCharge; b.name = "- Charge";
            b.charge = -1e-6; b.position = { 2,0,0};
            sim.addObject(a); sim.addObject(b);
        } else if (id == 1) {  // Capacitor
            coord::SimObject pos, neg;
            pos.type = coord::ObjectType::InfinitePlane; pos.name = "+Plate";
            pos.surfaceChargeDensity = 1e-6; pos.position = {0,0,-1}; pos.normal = {0,0,1};
            neg.type = coord::ObjectType::InfinitePlane; neg.name = "-Plate";
            neg.surfaceChargeDensity = -1e-6; neg.position = {0,0, 1}; neg.normal = {0,0,1};
            sim.addObject(pos); sim.addObject(neg);
        } else if (id == 2) {  // Solenoid
            coord::SimObject s;
            s.type = coord::ObjectType::Solenoid; s.name = "Solenoid";
            s.current = 5.0; s.turns = 20; s.radius = 1.0; s.length = 5.0;
            s.direction = {0,1,0};
            sim.addObject(s);
        } else if (id == 3) {  // Electric Dipole
            coord::SimObject d;
            d.type = coord::ObjectType::ElectricDipole; d.name = "Dipole";
            d.charge = 1e-6; d.separation = 1.5; d.direction = {0,1,0};
            sim.addObject(d);
        } else if (id == 4) {  // Dipole Antenna + EM Wave
            coord::SimObject d;
            d.type = coord::ObjectType::ElectricDipole; d.name = "Antenna";
            d.charge = 1e-7; d.separation = 1.0; d.direction = {0,1,0};
            sim.addObject(d);
            EMWave w; std::strncpy(w.name, "EM Wave", 31);
            w.origin = {0,0,0}; w.direction = {1,0,0}; w.ePol = {0,1,0};
            w.frequency = 1.0f; w.wavelength = 6.0f; w.amplitude = 1.2f; w.displayLen = 20.0f;
            waves.push_back(w);
        } else if (id == 5) {  // Helmholtz Coil
            // Two coaxial solenoids separated by R — near-uniform B in the gap
            coord::SimObject s1, s2;
            s1.type = coord::ObjectType::Solenoid; s1.name = "Coil A";
            s1.current = 5.0; s1.turns = 10; s1.radius = 2.0; s1.length = 0.5;
            s1.direction = {0,1,0}; s1.position = {0, 1.0, 0};
            s2.type = coord::ObjectType::Solenoid; s2.name = "Coil B";
            s2.current = 5.0; s2.turns = 10; s2.radius = 2.0; s2.length = 0.5;
            s2.direction = {0,1,0}; s2.position = {0, -1.0, 0};
            sim.addObject(s1); sim.addObject(s2);
        } else if (id == 6) {  // Charged Particle in Uniform B
            // Uniform B along Y; a moving point charge orbits in XZ plane
            sim.uniformB = {0.0, 0.5, 0.0};
            coord::SimObject p;
            p.type = coord::ObjectType::PointCharge; p.name = "Orbiting Charge";
            p.charge = 1e-6; p.mass = 1e-8; p.position = {3, 0, 0};
            p.velocity = {0, 0, 5.0};
            sim.addObject(p);
            result.startSimulating = true; result.enableLorentz = true;
        } else if (id == 7) {  // Bar Magnet Pair (Attraction)
            // Two magnets aligned N-S — field reinforcement between them
            coord::SimObject m1, m2;
            m1.type = coord::ObjectType::Magnet; m1.name = "Magnet North";
            m1.momentDir = {0,1,0}; m1.momentStrength = 2.0; m1.length = 2.0;
            m1.position = {0, 2.5, 0};
            m2.type = coord::ObjectType::Magnet; m2.name = "Magnet South";
            m2.momentDir = {0,1,0}; m2.momentStrength = 2.0; m2.length = 2.0;
            m2.position = {0, -2.5, 0};
            sim.addObject(m1); sim.addObject(m2);
        } else if (id == 8) {  // Faraday's Law: AC Solenoid
            // Solenoid with AC-modulated current — time-varying B field
            coord::SimObject s;
            s.type = coord::ObjectType::Solenoid; s.name = "AC Solenoid";
            s.current = 0.0; s.turns = 15; s.radius = 1.0; s.length = 4.0;
            s.direction = {0,1,0};
            s.acEnabled = true; s.acFrequency = 0.5; s.acAmplitude = 5.0;
            sim.addObject(s);
            result.startSimulating = true;
        } else if (id == 9) {  // Biot-Savart: Two Parallel Wires
            // Same-direction currents attract; perpendicular B-field circles
            coord::SimObject w1, w2;
            w1.type = coord::ObjectType::CurrentWire; w1.name = "Wire 1 (+I)";
            w1.current = 10.0; w1.length = 8.0; w1.direction = {0,1,0};
            w1.position = {-1.5, 0, 0};
            w2.type = coord::ObjectType::CurrentWire; w2.name = "Wire 2 (+I)";
            w2.current = 10.0; w2.length = 8.0; w2.direction = {0,1,0};
            w2.position = { 1.5, 0, 0};
            sim.addObject(w1); sim.addObject(w2);
        } else if (id == 10) {  // Gauss's Law Demo
            // Charged sphere — enable Gaussian Surface to verify Q_enc = q
            coord::SimObject cs;
            cs.type = coord::ObjectType::ChargedSphere; cs.name = "Charged Sphere";
            cs.charge = 2e-6; cs.radius = 1.0; cs.position = {0, 0, 0};
            sim.addObject(cs);
            // Add a second charge outside to show Gauss surface selectivity
            coord::SimObject q2;
            q2.type = coord::ObjectType::PointCharge; q2.name = "External Charge";
            q2.charge = -1e-6; q2.position = {6, 0, 0};
            sim.addObject(q2);
        } else if (id == 11) {  // Superposition: Electric Quadrupole
            // 4 charges in +−+− arrangement — rapid 1/r^4 falloff
            coord::SimObject q1, q2, q3, q4;
            q1.type = coord::ObjectType::PointCharge; q1.name = "+Q (top-left)";
            q1.charge =  1e-6; q1.position = {-1.5, 0, -1.5};
            q2.type = coord::ObjectType::PointCharge; q2.name = "-Q (top-right)";
            q2.charge = -1e-6; q2.position = { 1.5, 0, -1.5};
            q3.type = coord::ObjectType::PointCharge; q3.name = "+Q (bot-right)";
            q3.charge =  1e-6; q3.position = { 1.5, 0,  1.5};
            q4.type = coord::ObjectType::PointCharge; q4.name = "-Q (bot-left)";
            q4.charge = -1e-6; q4.position = {-1.5, 0,  1.5};
            sim.addObject(q1); sim.addObject(q2);
            sim.addObject(q3); sim.addObject(q4);
        } else if (id == 12) {  // Wire + Magnet Interaction
            // Combined B-field from a current wire and a bar magnet
            coord::SimObject wire;
            wire.type = coord::ObjectType::CurrentWire; wire.name = "Current Wire";
            wire.current = 10.0; wire.length = 8.0; wire.direction = {0,1,0};
            wire.position = {-3, 0, 0};
            coord::SimObject mag;
            mag.type = coord::ObjectType::Magnet; mag.name = "Bar Magnet";
            mag.momentDir = {0,1,0}; mag.momentStrength = 2.0; mag.length = 2.5;
            mag.position = {3, 0, 0};
            sim.addObject(wire); sim.addObject(mag);
        }
    return result;
}

} // namespace presets
