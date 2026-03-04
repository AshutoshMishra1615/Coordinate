# Coordinate — EM Simulator: Complete Documentation

> **For a complete beginner.**  
> This file explains every part of the project: what it does, why it exists, and how the code works. No physics or graphics background assumed.

---

## Table of Contents

1. [What This Project Is](#1-what-this-project-is)
2. [Project Folder Structure](#2-project-folder-structure)
3. [How to Build and Run](#3-how-to-build-and-run)
4. [The Libraries Used (and why)](#4-the-libraries-used-and-why)
5. [Coordinate Systems — The Math Layer](#5-coordinate-systems--the-math-layer)
6. [The Physics Engine](#6-the-physics-engine)
7. [The 3D Renderer](#7-the-3d-renderer)
8. [main.cpp — The Brain of the Application](#8-maincpp--the-brain-of-the-application)
9. [The UI Panels](#9-the-ui-panels)
10. [Feature Deep-Dives](#10-feature-deep-dives)
11. [FDTD Solver](#11-fdtd-solver)
12. [Laplace / Poisson Solver](#12-laplace--poisson-solver)
13. [Transmission Line Simulator](#13-transmission-line-simulator)
14. [Keyboard Shortcuts](#14-keyboard-shortcuts)
15. [Ideas for New Features](#15-ideas-for-new-features)

---

## 1. What This Project Is

This is an **Electromagnetism (EM) Simulator** — a program that lets you:

- Place virtual electromagnetic objects in 3D space (charged spheres, wires, magnets, solenoids, etc.)
- See the electric field (**E**) lines and magnetic field (**B**) lines drawn in 3D
- Probe the exact field value at any point in space with live **sparkline history graphs**
- Give objects a velocity so they move over time (simulate)
- Watch the **Lorentz force** push charged objects around based on each other's fields
- Fire **test particles** through a field and watch them curve
- See a **2D field heat map** — a colour slice showing field strength across a plane
- Visualize animated EM wave propagation with **Poynting vector** arrows
- **Save and load scenes** via a native file picker dialog
- **Export a screenshot** (TGA format) via a native file picker dialog
- **Export field samples along a line** to CSV for further analysis
- Load a **preset scene** (dipole, capacitor, solenoid, antenna…) in one click
- Run a **2-D FDTD EM wave solver** with CPML absorbing boundaries, dielectric/conducting obstacles, and 7 built-in presets (point source, double slit, waveguide, dielectric lens, cavity resonator, wave reflection/refraction, skin depth in conductor)
- Solve **2-D Laplace/Poisson equations** with SOR over-relaxation, arbitrary conductor BCs, real-time φ potential colour map, and E-field arrow overlay — 4 presets (parallel-plate capacitor, coaxial cable, fringing fields, point charge)
- Simulate **1-D transmission line FDTD** (CW or Gaussian-pulse source, 4 load types: matched/open/short/resistive) with live V(z) and I(z) plots, standing-wave ratio readout, and reflection-coefficient measurement — 4 presets
- Verify **Gauss's Law** live: place a virtual closed sphere anywhere, integrate **E·dA** over a Fibonacci-sphere point distribution, multiply by ε₀ to get the enclosed charge Q_enc, and compare to the actual sum of charges inside
- **Undo / redo** any scene change (64-level stack, Ctrl+Z / Ctrl+Y)
- Use Cartesian, Spherical, or Cylindrical coordinate systems interchangeably

It is **interactive**: run it as a window you can orbit with the mouse.

---

## 2. Project Folder Structure

```
Coordinate/
│
├── CMakeLists.txt          ← Build instructions (GLOB_RECURSE auto-picks new .cpp files)
├── DOCUMENTATION.md        ← This file
│
├── build/                  ← Created by CMake
│   └── Coordinate          ← The runnable executable
│
├── external/
│   ├── glad/               ← OpenGL function loader
│   └── imgui/              ← Immediate Mode GUI library
│
└── src/
    ├── main.cpp            ← Entry point + all UI logic (~3600 lines)
    ├── FileDialogs.h       ← Native file picker API  (fd::saveFileDialog / fd::openFileDialog)
    ├── FileDialogs.cpp     ← Python/tkinter backend (writes temp script, captures stdout)
    ├── math/
    │   ├── Vec3.h
    │   ├── Mat4.h
    │   ├── CoordinateTransforms.h
    │   └── CoordinateTransforms.cpp
    ├── simulation/
    │   ├── EMSimulation.h
    │   ├── EMSimulation.cpp
    │   ├── FDTDSolver.h      ← 2-D TM_z Yee FDTD + CPML structs
    │   ├── FDTDSolver.cpp    ← step(), CPML update, colourmap, 7 presets
    │   ├── PoissonSolver.h   ← 2-D SOR Laplace/Poisson structs + PoissonBC
    │   ├── PoissonSolver.cpp ← red-black SOR, E-field, blue-white-red colourmap
    │   ├── TLSolver.h        ← 1-D FDTD transmission-line struct
    │   └── TLSolver.cpp      ← telegrapher step, Mur ABC, load BCs, reflCoeff/swr
    └── rendering/
        ├── SimpleRenderer.h
        └── SimpleRenderer.cpp
```

**Key CMake rule:**
```cmake
file(GLOB_RECURSE SRC_FILES src/*.cpp)
```
Every `.cpp` inside `src/` is picked up automatically — no need to edit `CMakeLists.txt` when adding files.

---

## 3. How to Build and Run

```bash
cd /home/pyro/Projects/Coordinate
cmake -B build           # configure (once)
cmake --build build -j$(nproc)  # compile
./build/Coordinate       # run
```

---

## 4. The Libraries Used

| Library | Role |
|---|---|
| **GLFW** | Window creation + mouse/keyboard events (OpenGL can't do this alone) |
| **GLAD** | Loads OpenGL function pointers at runtime |
| **Dear ImGui** | Immediate-mode GUI: call `ImGui::Button("X")` each frame and it draws |
| **OpenGL 3.3 Core** | GPU drawing API (`gl*` functions in `SimpleRenderer.cpp`) |

---

## 5. Coordinate Systems — The Math Layer

### Vec3
Three `double`s: `x`, `y`, `z`. Supports `+`, `-`, `*`, `/`, `.length()`, `.normalized()`, `dot()`, `cross()`.

> Physics uses `double` (64-bit precision). The GPU renderer uses `float` (32-bit, required by GPU).

### Mat4
4×4 matrix for camera transforms:

| Method | Purpose |
|---|---|
| `perspective(fov, aspect, near, far)` | Objects farther away look smaller |
| `lookAt(eye, center, up)` | Camera position and orientation |
| `inverse()` | Screen pixel → 3D world point (mouse drag ray-casting) |

**VP matrix:** `vp = projection * lookAt` — transforms any 3D point to screen coordinates in one step.

### CoordinateTransforms

| System | Coords | Best for |
|---|---|---|
| Cartesian | (x, y, z) | All calculations |
| Spherical | (r, θ, φ) | Radially symmetric (point charges) |
| Cylindrical | (ρ, φ, z) | Axially symmetric (wires, solenoids) |

---

## 6. The Physics Engine

### Object Types (EMSimulation.h)

| # | Type | Physics model |
|---|---|---|
| 0 | `PointCharge` | Coulomb E = kq/r²; Biot-Savart B if moving |
| 1 | `ChargedSphere` | Gauss: outside=point charge, inside=linear |
| 2 | `InfinitePlane` | E = σ/(2ε₀) uniform, both sides |
| 3 | `LineCharge` | E = λ/(2πε₀ρ) radially outward |
| 4 | `FiniteLineCharge` | Numerical Coulomb (80 segments) |
| 5 | `ElectricDipole` | Two point charges ±q |
| 6 | `Magnet` | Dipole B field |
| 7 | `CurrentWire` | Biot-Savart (80 segments) |
| 8 | `Solenoid` | Stacked circular Biot-Savart loops (N turns × 16 segs) |

### SimObject Struct

```cpp
struct SimObject {
    ObjectType  type    = PointCharge;
    std::string name    = "Object";
    bool        visible = true;

    Vec3   position  {0, 0, 0};
    Vec3   velocity  {0, 0, 0};   // B from motion; used by time sim
    Vec3   direction {0, 1, 0};   // axis (wire/dipole/solenoid)
    Vec3   normal    {0, 1, 0};   // plane normal

    double charge               = 1e-6;   // C
    double linearChargeDensity  = 1e-6;   // C/m
    double surfaceChargeDensity = 1e-6;   // C/m²
    double radius     = 1.0;   // sphere/coil radius (m)
    double separation = 0.5;   // dipole half-gap (m)
    double length     = 4.0;   // wire/rod/magnet/solenoid length (m)
    Vec3   momentDir  {0, 1, 0};
    double momentStrength = 1.0;  // A·m²
    double current = 1.0;         // A
    int    turns   = 20;          // solenoid turns
    double mass    = 1e-10;       // kg (Lorentz force sim)
};
```

### Physics Formulas (EMSimulation.cpp)

#### Constants
```
ε₀ = 8.854e-12 F/m     k  = 1/(4πε₀) = 8.99e9 N·m²/C²
μ₀ = 1.257e-6  H/m     kBS = μ₀/(4π) = 1e-7
```

#### Point charge — Coulomb's Law
```
E = k·q/r²   (r̂ pointing away from positive charge)
```

#### Moving charge — Biot-Savart
```
B = (μ₀/4π) · q(v × r̂) / r²
```

#### Finite current wire — Numerical Biot-Savart
80 tiny segments of length `dL`, each contributing:
```
dB = (μ₀I/4π) · (dl × r̂) / r²
```

#### Single circular loop — `bCircularLoop()`
**16 segments** around the circle (reduced from 48 for performance — 3× faster, still accurate visually):
```
dB = (μ₀I/4π) · (dl × r̂) / r²   (summed around 16 angles)
```
A local basis `b1, b2` perpendicular to the loop axis is built once, then each segment is placed at angle `φ`.

#### Solenoid — `bSolenoid()`
Calls `bCircularLoop()` for each of `o.turns` loops, spacing them evenly along `o.length`:
```
B_solenoid = Σ(i=0..N-1) bCircularLoop(start + axis*L*i/(N-1), ...)
```
This models the solenoid correctly: loops' B contributions add constructively along the axis (uniform strong field inside) and cancel radially.

> **Performance:** Each `sampleAt()` call costs `turns × 16` trig operations for the solenoid. Keep turns ≤ 20 while field lines are enabled; raise only for probe/heat-map measurements.

#### `stepTimeWithForces(dt)` — Lorentz Force Between Objects
For each charged object with `mass > 1e-30`:
1. Hide the object temporarily
2. `sampleAt(position)` — gets field from all *other* objects
3. `F = q(E + v × B)`
4. `velocity += (F/mass) × dt`,  `position += velocity × dt`
5. Restore visibility

#### `sampleAt(pt)` — Main Dispatch
Loops over all visible objects, calls the right formula, sums results.  
Then adds `uniformE` and `uniformB` (custom background field).

---

## 7. The 3D Renderer (SimpleRenderer)

Every frame:
1. `beginFrame()` — clear lists
2. `addLine(from, to, color)` / `addPoint(pt, color)` — queue geometry
3. `render(vp, pointSize)` — upload to GPU, draw with `GL_LINES` / `GL_POINTS`

**GLSL shaders** (compiled at startup):
```glsl
// Vertex:  3D world → screen
gl_Position = uViewProjection * vec4(position, 1.0);
// Fragment: pass colour through
fragColor = vec4(colour, 1.0);
```

---

## 8. main.cpp — The Brain

~2350 lines. Handles all UI, camera, scene management, field-line tracing, undo/redo, file dialogs, and all rendering passes.

### Helper Functions (anonymous namespace)

| Function/Struct | What it does |
|---|---|
| `fibonacciSphere(n)` | n evenly distributed directions on a sphere (golden angle) |
| `makeBasis(axis, b1, b2)` | Two vectors perpendicular to `axis` |
| `draw*Viz()` | Per-type visual draw (wire, dipole, magnet, etc.) |
| `drawSolenoidViz()` | Helix (up to 240 segments, capped), red/blue end caps |
| `drawObjectInScene()` | Dispatches to the correct draw function |
| `traceDirection()` | Euler-integrate field in one direction from a seed |
| `buildLine()` | Forward + backward trace joined into one curve |
| `renderFieldLines()` | Seeds + traces for all objects; both E and B |
| `heatColor(t)` | `t ∈ [0,1]` → blue→cyan→green→yellow→red |
| `struct TestParticle` | Position, velocity, mass, charge, trail buffer |
| `stepTestParticles()` | `F=q(E+v×B)`, Euler update, maintain trail |
| `renderTestParticles()` | Fading trail lines + current position point |
| `struct HeatMap` | Plane config: center, normal, size, resolution, field kind |
| `renderHeatMap()` | Grid sample → magnitude → `heatColor` → `addPoint` |
| `struct GaussSurface` | Gaussian surface: center, radius, samples, flux, qEnc |
| `renderGaussSurface()` | Three orthogonal great circles; colour by Q_enc sign (orange/cyan/grey) |
| `struct PoyntingViz` | Poynting slice: center, normal, size, resolution, scale, autoScale |
| `saveTGA()` | `glReadPixels` + 18-byte TGA header + BGR pixels |
| `saveScene()` | OBJECT/WAVE text blocks → file |
| `loadScene()` | Parse file → restore scene |
| `struct SceneSnapshot` | Full copy of objects + waves for undo/redo |
| `snapshotScene` lambda | Capture current state into a `SceneSnapshot` |
| `pushUndo` lambda | Snapshot → `undoStack`; clear `redoStack` |
| `restoreSnapshot` lambda | Write snapshot back into simulation + waves |
| `doUndo` / `doRedo` lambdas | Pop from undo/redo stacks, swap with current |
| `loadPreset(n)` lambda | Push undo, clear scene, build one of 5 preset configurations |

### Main Loop

```
Each frame:
1. glfwPollEvents()
2. Keyboard shortcuts (Del, Ctrl+Z/Y/D/N, Ctrl+S/O)
3. processMouseCamera()          ← orbit/pan/zoom
4. if isSimulating:
     stepTestParticles(...)
     stepTimeWithForces(dt)  or  stepTime(dt)
     probeHistE / probeHistB ring-buffer push  (sparklines)
5. if fdtd.running:    step FDTD,  upload Ez texture
   if poisson.running: SOR iterate, upload φ texture
   if tline.running:   step TLine, updatePlot()
   if gaussSurface.visible: Fibonacci-sphere flux → qEnc
6. ImGui panels (menu bar + all docked panels)
7. 3D render:
     drawAxes(), drawObjectInScene() × all
     renderFieldLines()  (E pass)
     renderFieldLines()  (B pass)
     renderEMWaves()
     renderHeatMap()          (if visible)
     renderPoynting()         (if visible)
     renderGaussSurface()     (if visible)
     renderTestParticles()    (if visible)
     renderer.render(vp)
8. ImGui overlay + FPS counter
9. if doScreenshot → saveTGA(ssPath)
10. glfwSwapBuffers()
```

### Camera (Spherical Orbit)

```
eye.x = target.x + dist·cos(pitch)·cos(yaw)
eye.y = target.y + dist·sin(pitch)
eye.z = target.z + dist·cos(pitch)·sin(yaw)
```

| Mouse | Action |
|---|---|
| Right-drag | Orbit (yaw + pitch) |
| Middle-drag | Pan target |
| Scroll | Zoom |

### Field Line Tracing

Euler integration from seed points; stops when `distance_from_origin > bounds` or `|field| < 1e-12`.

> **Why Wire lines can disappear near a Solenoid:**  
> Field lines trace the *total* B field (sum of all objects). The solenoid (20 turns × 1A) produces ~20× more field than a single wire. Seeds near the wire will follow the dominant solenoid field instead of making tight circles. **Fix:** separate the objects by several metres, reduce solenoid turns, or increase wire current to balance.

---

## 9. The UI Panels

### Layout

```
┌──────────────────────────────────────────────────────────────┐
│  File | Objects | View | Simulation | Help                   │
│  [+Point][+Sphere]...[+Solenoid]     [▶ Run]  t=0.00 s      │
├─────────────┬────────────────────────┬────────────────────── ┤
│  Scene      │                        │  Inspector            │
│  Hierarchy  │    3D Viewport         │  ┌ Properties         │
│  (left)     │    (GPU-rendered)      │  ├ Visualization       │
│             │                        │  ├ Particles           │
│             │                        │  ├ Waves              │
│             │                        │  └ Camera             │
├─────────────┴────────────────────────┴───────────────────────┤
│  Field Probe  [Cartesian ▼]  x[ ] y[ ] z[ ]   [Compute]     │
└──────────────────────────────────────────────────────────────┘
```

### Menu Bar

**File**
| Item | Effect |
|---|---|
| Save Scene `Ctrl+S` | Opens native file picker → writes `.em` text file |
| Open Scene `Ctrl+O` | Opens native file picker → loads `.em` (clears current scene, pushes undo) |
| Load Preset ▶ | Sub-menu with 5 presets; hover an item for a physics description tooltip |
| Export CSV… | Sub-menu: set From/To/Steps, pick path, samples E+B along a line segment |
| Export Screenshot… | Opens native file picker → captures current frame as 24-bit TGA |
| New Scene `Ctrl+N` | Clear everything (pushes undo) |
| Exit | Close window |

**Preset scenes** (loaded via **File → Load Preset**):

| Preset | Description |
|---|---|
| Two Point Charges | +1 μC and −1 μC charges 4 m apart — classic electric dipole E-field |
| Parallel Plate Capacitor | Two infinite planes ±σ — uniform E between the plates, fringe fields visible at edges |
| Solenoid | 20-turn coil, I=5 A, R=1 m — strong uniform B inside, weak dipole field outside |
| Electric Dipole | Opposite charge pair 1.5 m apart — 1/r³ near-field lobes |
| Dipole Antenna + EM Wave | Small dipole + co-propagating plane wave; enable Poynting vectors to see S = E×B/μ₀ |

**FDTD presets** (Inspector → FDTD tab → also under **File → Load Preset**):

| Preset | Description |
|---|---|
| Point Source | Soft point source in free space; CPML boundaries absorb all outgoing waves |
| Double Slit | PEC barrier + two apertures — Young's double-slit EM interference fringes |
| Parallel-Plate Waveguide | Two PEC walls top and bottom; source launches a guided TM mode |
| Dielectric Lens | Rectangular eps_r=4 block refracts wavefronts (Snell's law of EM) |
| Cavity Resonator | Closed PEC box excited by a Gaussian pulse; rings at standing-wave resonant TM modes |
| Reflection/Refraction | Plane wave hitting a dielectric half-space (eps_r=4, n=2); reflected + refracted wave visible |
| Skin Depth | Plane wave entering a conductor (σ=5 S/m); exponential Ez decay shows skin/penetration depth |

**Laplace / Poisson presets** (Inspector → Laplace tab → also under **File → Load Preset**):

| Preset | Description |
|---|---|
| Parallel-Plate Capacitor | Two conductor strips at ±1 V — uniform φ between plates + fringe fields at edges |
| Coaxial Cable | Inner conductor at +1 V, outer ground — 1/r potential matches analytical coax solution |
| Fringing Fields | Two offset plates; shows strong fringing fields illustrating real vs ideal capacitor |
| Point Charge (Poisson) | Non-zero ρ at centre; solves full Poisson equation — 1/r potential verifies Coulomb's Law |

**Transmission Line presets** (Inspector → TLine tab → also under **File → Load Preset**):

| Preset | Description |
|---|---|
| Matched Load | Gaussian-modulated pulse (Γ=0); pulse travels forward with zero reflection |
| Open Circuit | CW source into open end (Γ=+1); full reflection → standing wave, SWR=∞ |
| Short Circuit | CW source into shorted end (Γ=−1); voltage node at load, SWR=∞ |
| Resistive Mismatch | CW into ZL=2Z₀ (Γ=+1/3, SWR=2); partial reflection shows amplitude modulation |

**Objects** — one item per type, including Add Solenoid.

**Objects menu** also contains:
| Item | Effect |
|---|---|
| Remove Selected | Delete selected object (pushes undo) |
| Duplicate | Copy selected object offset +1.5 m on X (pushes undo) |
| Clear All | Remove every object (pushes undo) |
| Undo `Ctrl+Z` | Restore previous state |
| Redo `Ctrl+Y` | Re-apply undone state |

**Simulation**
| Item | Effect |
|---|---|
| Run / Pause | Toggle time advance |
| Reset Time | `simTime = 0` |
| Lorentz Forces (Objects) | Objects push each other via F=q(E+v×B) |

---

### Inspector Tabs

#### Properties
Editable fields for the selected object. Adapts by type:

| Field | Shown for |
|---|---|
| Position (in chosen coord system) | All |
| Name, Visible | All |
| Direction (axis) | LineCharge, FiniteLineCharge, Wire, Dipole, Solenoid |
| Normal | Plane |
| Charge q | PointCharge, ChargedSphere, Dipole |
| Velocity | PointCharge, ChargedSphere |
| Radius | Sphere, Solenoid (coil radius) |
| σ (surface density) | Plane |
| λ (linear density) | LineCharge, FiniteLineCharge |
| Length | FiniteLineCharge, Wire, Magnet, Solenoid |
| Separation | Dipole |
| Moment direction + strength | Magnet |
| Current I | Wire, **Solenoid** |
| Turns N | **Solenoid** |
| Mass (kg) | PointCharge, ChargedSphere (for Lorentz sim) |

**Duplicate** `Ctrl+D` (offset +1.5 m on X, pushes undo) and **Delete** (red, pushes undo) buttons.

#### Visualization

All sections are **collapsible panels** (click the header arrow to expand/collapse). **Display** and **Camera** are open by default; all others start collapsed.

| Section | Controls |
|---|---|
| **Display** | Objects, E Lines, B Lines, Axes, Grid checkboxes |
| **Field Lines** | Seeds, Step, Max Steps, Bounds (m), Arrow Spacing |
| **Object Display** | Sphere Scale, Plane Half-Size |
| **Field Heat Map** | Enabled toggle, Field combo (\|E\|/\|B\|), Center, Normal, Size, Resolution, Auto-range |
| **Poynting Vector S=(E×B)/μ₀** | Show Slice, Center, Normal, Size, Resolution, Auto-scale / manual Scale |
| **Background Field** | Uniform E (V/m), Uniform B (T), Clear button |
| **Gauss's Law Q=ε₀∮E·dA** | Show Surface, Center, Radius, Samples; live Φ / Q_enc / theory comparison |
| **Camera** | Yaw/Pitch/Dist readout, Reset, Top View, Front View, Side View |

#### Particles
- **Show Particles** + **Add Particle**
- List: checkbox visible / selectable / X delete
- Selected particle: name, position, velocity, mass, charge, colour, max trail, active toggle, clear trail

#### Waves
List of EM wave objects + per-wave properties.

#### Camera
Readout (eye position, target) + Top / Front / Side preset buttons.

#### Laplace
Controls the 2-D Laplace/Poisson SOR solver:

| Control | Description |
|---|---|
| Run / Pause | Toggle continuous SOR iteration |
| Step | Run exactly `iterPerFrame` SOR sweeps, then stop |
| Reset | Clear φ and restart from zero (keeps BC definitions) |
| Grid controls | Nx, Ny cell count; dx cell size; ω over-relaxation factor; iters/frame |
| BC list | Scrollable list of named conductor rectangles (ix0..ix1, iy0..iy1, voltage) |
| BC editor | Edit selected BC: position sliders, voltage, active toggle, rename, delete |
| Apply BCs | Re-stamp all BCs into the fixed-node map and restart from zero |
| Apply Grid | Resize the grid (clears φ) |
| Visualization | Auto-range toggle, manual min/max, E-arrow overlay, arrow skip/length sliders |
| Overlay | Show/hide the φ colour quad on the 3D viewport |

The φ field is a **blue–white–red** texture on the Y=0 plane (blue = min V, red = max V).
E-arrows are derived by central-differencing: Ex = −∂φ/∂x, Ez = −∂φ/∂z.

#### TLine
Controls the 1-D transmission-line FDTD solver:

| Control | Description |
|---|---|
| Run / Pause | Toggle continuous time stepping |
| Step | Advance by `stepsPerFrame` steps, then pause |
| Reset | Zero V and I, restart time counter |
| Cells N | Number of voltage nodes (50–600) |
| dz (m) | Spatial step size |
| L' (H/m) | Distributed inductance per unit length |
| C' (F/m) | Distributed capacitance per unit length |
| Steps/frame | Update speed |
| Source | CW (continuous) or Pulse (Gaussian-modulated); frequency and amplitude |
| Load | Matched / Open / Short / Resistive (ZL/Z₀ slider appears when Resistive) |
| Parameters readout | Z₀, vp, λ, total line length |
| Γ / SWR readout | Measured from standing-wave envelope after 200+ steps |
| V(z) plot | Blue PlotLines of voltage along the line |
| I(z) plot | Orange PlotLines of current along the line |

---

### Toolbar (below menu bar)

Contains quick-add buttons for each object type, ▶/⏸ Run/Pause, simulation time readout, and **Undo / Redo** buttons (greyed out when the stack is empty).

### Field Probe (bottom strip)

1. Choose coordinate mode (Cartesian / Spherical / Cylindrical)
2. Enter three values
3. **Compute**
4. Output: all three representations + E vector + B vector + magnitudes
5. **Sparkline graphs** — 300-sample rolling history of |E| (orange) and |B| (cyan) shown automatically while the simulation is running; useful for watching fields evolve over time or checking oscillation frequency of a wave source.

---

## 10. Feature Deep-Dives

### Solenoid

A coil of wire wound in a helix. Key physics: B inside is **uniform and axial**.

**Drawn as:** `drawSolenoidViz()` — parametric helix  
```
P(t) = start + axis·L·t + (b1·cos(2π·N·t) + b2·sin(2π·N·t))·R
```
Helix is capped to 240 line segments total (8–24 per turn) to stay smooth without overwhelming the renderer. Red end-cap = N-pole, blue = S-pole.

**Simulated as:** `bSolenoid()` stacks N calls to `bCircularLoop()`, each doing 16-point Biot-Savart integration around one ring. Works for any `turns`, `radius`, `length`, `current`.

**Typical setup:** current=10A, radius=0.5m, length=2m, turns=10. Enable B-field lines: parallel lines inside, spreading loops outside — the classic solenoid diagram.

**Performance:** N turns × 16 seg = 160 evaluations per `sampleAt`. With field lines active (16 seeds × 100 steps = 1600 sampleAt calls), total is 256k evaluations/frame. Keep turns ≤ 20 for smooth real-time rendering; higher is fine with field lines off.

---

### Test Particles

Massless-by-comparison probe particles that fly through the E+B fields. They don't affect the fields.

**Physics:**
```
F = q(E + v×B)
v += (F/m) × dt
position += v × dt
```

**Trail:** Rolling buffer of past positions. Older = lower alpha (fading).

**How to use:**
1. Inspector → **Particles tab** → **Add Particle**
2. Set position, velocity, mass, charge
3. Tick **Active**, press **▶ Run**

**Interesting setups:**
- `uniformB` (Visualization tab) + perpendicular velocity → **circular orbit**
- Point charge + incoming particle → **hyperbolic deflection**  
- Solenoid interior + axial entry → **helical spiral**

---

### Field Heat Map

Samples the magnitude (`|E|` or `|B|`) on a 2D grid slice through the scene and colours each point:

```
blue (weak) → cyan → green → yellow → red (strong)
```

Colour is computed by `heatColor(t)` where `t = (value - min) / (max - min)`.

**What it's good for:**
- Seeing the uniform B region **inside** a solenoid (slice the plane through the coil along its axis)
- Comparing how quickly the field of a point charge falls off vs a line charge
- Finding field-free zones (e.g. between two opposing point charges)
- Checking fringe fields at the solenoid ends

**How to use:**
1. Inspector → **Visualization tab → FIELD HEAT MAP**
2. Tick **Show Heat Map**
3. Set **Normal** to choose the slice orientation:
   - `(0, 1, 0)` = horizontal XZ slice (top-down view) — good for solenoid B
   - `(0, 0, 1)` = front XY slice — good for two point charges side by side
   - `(1, 0, 0)` = side YZ slice
4. Set **Center** to the region of interest (default is origin)
5. Adjust **Size** (physical extent in metres) and **Resolution** (4–64 grid points per axis)
6. Choose **Field** → `|E|` or `|B|`
7. Leave **Auto-range** on; untick to set a fixed min/max scale

> **Performance:** `resolution²` field samples computed every frame. Keep resolution ≤ 30 for smooth interaction; raise to 60+ for a still scene.

---

### Poynting Vector Slice

Visualises the energy-flux density **S = (E × B) / μ₀** (W/m²) on a flat plane slice through the scene. A uniform grid of sample points is placed on the plane; at each point S is computed and an arrow is drawn proportional to its magnitude and direction.

**Requirements:** both E and B must be nonzero. A stationary point charge has E but B=0, so S=0 everywhere. Combine:
- Charge + EM wave → radiation reaction field
- Two moving charges → non-zero cross product
- Solenoid + oscillating dipole nearby

**Auto-scale** normalises all arrows so the longest equals one grid step. Disable it and set **Scale** manually when comparing frames or scenes.

**UI:** Visualization → **Poynting Vector** panel → Show Slice, Center, Normal, Size, Resolution, Auto-scale.

---

### Gaussian Surface Flux Integrator (Gauss's Law)

Places a virtual closed spherical surface anywhere in the scene, integrates **E·dA** over it using a Fibonacci-sphere point distribution, and reports the **enclosed charge Q_enc = ε₀·Φ** — a live numerical verification of Gauss's Law.

**Algorithm:**

```
N uniformly-distributed points on a sphere (golden-angle Fibonacci distribution):
  zₙ = 1 − (2n+1)/N
  φₙ = π(1+√5)·n
  n̂ₙ = (√(1−z²)·cosφ,  z,  √(1−z²)·sinφ)

For each sample point pt = center + n̂·radius:
  E = simulation.sampleAt(pt).electric
  contribution = (E · n̂) · dA      dA = 4πr²/N

Φ = Σ contributions
Q_enc = ε₀ · Φ     (ε₀ = 8.854 × 10⁻¹² F/m)
```

**Structs:**
```cpp
struct GaussSurface {
    bool        visible = false;
    coord::Vec3 center  {};      // sphere centre (m)
    float       radius  = 3.0f;  // sphere radius (m)
    int         samples = 64;    // quadrature points
    double      flux    = 0.0;   // ∮ E·dA  (V·m)
    double      qEnc    = 0.0;   // ε₀·Φ   (C)
};
```

**Visual:** three orthogonal great circles (XZ, XY, YZ planes) drawn each frame.
- **Orange** = Q_enc > 0 (net positive enclosed charge)
- **Cyan**   = Q_enc < 0 (net negative enclosed charge)
- **Grey**   = Q_enc ≈ 0 (no enclosed charge or cancel-out)

**Accuracy:**

| Samples | Typical error |
|---|---|
| 8   | ~15% |
| 32  | ~3%  |
| 64  | ~1%  |
| 256 | ~0.1% |

Error is deterministic (not random) — the Fibonacci distribution converges as 1/N.

**How to use:**
1. Visualization tab → **Gauss's Law** panel → tick **Show Surface**
2. Set **Center** to enclose the charges you want
3. Adjust **Radius** so all intended charges are inside
4. Live readout: Φ in V·m, Q_enc in C (auto-scaled to μC / nC / pC)
5. If point charges are inside the sphere, **Theory Q** and **error %** appear automatically

**Good experiments:**
- Enclose only the + charge of a dipole → Q_enc ≈ +q
- Enclose both dipole charges → Q_enc ≈ 0 (net charge is zero)
- Compare Q_enc for a ChargedSphere vs PointCharge at the same position — identical outside
- Move the sphere so a charge sits on the boundary → Q_enc ≈ q/2

---

### Lorentz Force Between Objects

Toggle: **Simulation menu → Lorentz Forces (Objects)**.

When on, `stepTimeWithForces(dt)` is used instead of `stepTime(dt)`:
- Each charged object's field is computed from all *other* objects
- `F = q(E + v×B)` accelerates the object
- Velocity + position are Euler-updated

**Set mass in Properties tab** (appears for PointCharge / ChargedSphere). Default 1e-10 kg. Smaller mass → more extreme acceleration. Safe range: 1e-15 to 1e-3 kg.

**Example:** Two opposite point charges with random initial velocities → they orbit each other.

---

### Save & Load Scene

**Save:** File → **Save Scene** → a native file picker opens (Python/tkinter backend, no snap dependency). Choose a path; `.em` extension is appended automatically if omitted.

Text format:
```
OBJECT
type=0
name=My Charge
posX=1.0   posY=0.0   posZ=0.0
charge=1e-09
visible=1
END
WAVE
name=Wave 1
dirX=1.0  dirY=0.0  dirZ=0.0
frequency=0.5
END
```

**Load:** File → **Open Scene** → native picker → loads file (pushes undo, clears scene first).  
Field order within blocks doesn't matter; unknown lines are silently skipped.

> Test particles are **not** saved — they are session-only.

### Undo / Redo

Every destructive operation pushes the current scene onto a 64-level undo stack before the change is made:

| Trigger | Operation |
|---|---|
| `Ctrl+Z` / Undo button / Objects → Undo | Undo last change |
| `Ctrl+Y` / Redo button / Objects → Redo | Redo forward |
| `Del` key | Delete selected object (undoable) |
| `Ctrl+D` | Duplicate selected object (undoable) |
| `Ctrl+N` | New scene (undoable) |
| Drag start | Each drag is one undo step |
| Shift+drag | Snap to dominant axis; still one undo step |
| X button on object | Remove object (undoable) |
| Open/New/Clear/Remove/Duplicate from menus | All push undo |

The redo stack is cleared whenever a new action is taken (standard linear undo behaviour).

### CSV Export

**File → Export CSV…** opens a sub-menu:

1. Set **From (m)** — start point of the sampling line (3D coordinates)
2. Set **To (m)** — end point
3. Set **Steps** — number of evenly-spaced sample points (minimum 2)
4. Click **Choose file & export…** → native file picker → `.csv` extension auto-appended

Output columns: `x, y, z, Ex, Ey, Ez, |E|, Bx, By, Bz, |B|`

**Example use:** sample the B-field along the axis of a solenoid to verify the flat-top uniform-field region.

### Native File Dialogs

`src/FileDialogs.h` / `FileDialogs.cpp` provide:

```cpp
namespace fd {
    std::string saveFileDialog(title, defaultPath, filterPattern, filterDesc);
    std::string openFileDialog(title, defaultPath, filterPattern, filterDesc);
}
```

Both return the chosen path (empty string if the user cancelled).

**Backend:** A small Python script is written to a temp file (`/tmp/coord_dlg_XXXXXX.py`) and executed with `python3`. The script uses `tkinter.filedialog` (always available on desktop Linux) and prints the chosen path to stdout. This approach avoids snap-package breakage (the system `zenity` snap has a `libpthread` ABI bug) and avoids any shell-quoting edge cases.

---

### Screenshot Export

File → **Export Screenshot…** → native file picker → choose path → captured at **end of that frame**.

**Format:** 24-bit TGA. 18-byte header + raw BGR pixels. No extra library needed.
```bash
# Convert to PNG (ImageMagick):
convert screenshot.tga screenshot.png
```

---

### EM Wave Visualiser

Purely visual — doesn't affect field probe or field lines. Shows a plane wave at time `t`.

```
amplitude(s, t) = A · sin(k·s − ω·t)
k = 2π/wavelength,  ω = 2π·frequency
```

E arrow along polarisation; B arrow = E × propagation direction. Animates when **Run** is active.

---

## 11. FDTD Solver

The **Finite-Difference Time-Domain (FDTD)** solver is a self-contained 2-D EM wave simulator living inside the Inspector's **FDTD tab**. It solves the real Maxwell curl equations on a discrete Yee grid and displays the Ez field as an animated colour overlay on the 3D viewport's Y=0 plane.

### What it solves

TM_z mode Maxwell equations (in normalised units where ε₀=μ₀=c=1):

```
∂Hx/∂t = −∂Ez/∂y
∂Hy/∂t = +∂Ez/∂x
∂Ez/∂t =  ∂Hy/∂x − ∂Hx/∂y − σ·Ez
```

Field layout — the **Yee stagger**:
```
Ez  at integer  (i,   j  )   — in-plane E
Hx  at stagger  (i,   j+½)   — H in y-direction
Hy  at stagger  (i+½, j  )   — H in x-direction
```
This stagger is the key to Yee's stability: E and H leapfrog in both space and time, giving second-order accuracy with no numerical dissipation.

### Time step (CFL condition)

Stability requires the CFL criterion:

```
dt = 0.99 · dx / (c · √2)    (c=1, 2-D)
```

With `dx = 0.1` world-units this gives `dt ≈ 0.0707`. Each grid cell is 10 cm; a frequency of 0.5 gives wavelength λ = 1/f = 2 m = 20 cells (well-resolved — 20 cells/λ is the standard FDTD accuracy rule).

### CPML absorbing boundaries

Convolutional PML (CPML, Gedney 1996) on all 4 sides with:
- **10-cell PML** thickness
- Cubic polynomial conductivity grading
- Target reflection coefficient R₀ = 10⁻⁸ (−160 dB)

CPML adds 4 auxiliary arrays (`psi_Hxy`, `psi_Hyx`, `psi_Ezx`, `psi_Ezy`). Each step:
```
psi_new = b · psi_old  +  c · (raw H or E diff)
field   = standard update  +  (psi_new term)
```
where `b = exp(−σ·dt)` and `c = b − 1` (negative). Outside the PML, `b=1, c=0`, so the standard Yee update is unchanged.

### Materials

Per-cell `eps_r` and `sigma_c` arrays. The E-field update coefficients are:
```
Ca = (eps_r/dt − σ/2) / (eps_r/dt + σ/2)     [decay factor]
Cb = 1 / (dx · (eps_r/dt + σ/2))             [curl coefficient, includes 1/dx]
```
`sigma_c ≫ 1` → Ca ≈ −1, Cb ≈ 0 → near-PEC (field is rapidly absorbed each step).

### Source types

| Type | Behaviour |
|---|---|
| **Soft CW** | `Ez[src] += A·sin(2πft)` — allows outgoing waves to pass through |
| **Hard CW** | `Ez[src]  = A·sin(2πft)` — hard wall, reflects incoming waves |
| **Gaussian pulse** | `Ez[src] += A·exp(−½((t−T₀)/τ)²)·cos(2πft)` — broadband; use for cavity/resonator |

### Visualization

The Ez field is mapped to a **diverging blue–white–red** RGBA texture each frame:
- `Ez > 0` → white → red (positive field)
- `Ez < 0` → blue → white (negative field)
- `Ez = 0` → fully transparent

The texture is rendered as a flat quad on the **Y=0 plane** of the 3D scene using alpha blending, so it overlays the existing field-line visualization.

### Files

| File | Role |
|---|---|
| `src/simulation/FDTDSolver.h` | `FDTDSolver`, `FDTDSource`, `FDTDObstacle` structs + API |
| `src/simulation/FDTDSolver.cpp` | Yee update loop, CPML coefficients, material build, colormap |
| `src/main.cpp` | GL texture upload, textured quad shader, FDTD tab UI, preset lambda |

---

### How to test the FDTD solver

#### 1. Sanity check — point source radiation
1. **File → Load Preset → FDTD: Point Source**
2. Click **Run** in the FDTD tab (or press **Run** and watch the overlay appear on Y=0)
3. **Expected:** circular wave rings expand outward from the centre, disappear at the edges (no reflections) — confirms CPML is working
4. Increase **Steps/Frame** to 100 to speed up
5. Check there are no reflections after ~300 steps

#### 2. Double slit interference (Young's experiment)
1. **File → Load Preset → FDTD: Double Slit**
2. Click **Run**
3. After ~500 steps you should see alternating bright/dark vertical interference fringes on the right side of the barrier
4. Count the fringes — number ≈ `d·sin(θ)/λ` where d = slit separation, λ = 2 world-units

#### 3. Waveguide mode
1. **File → Load Preset → FDTD: Parallel-Plate Waveguide**
2. Run — the wave should propagate cleanly between the plates without leaking
3. Observe the half-sinusoid cross-section shape of Ez (TEM₀ mode)
4. Try changing the source frequency: below the cutoff frequency the mode becomes evanescent (exponential decay)

#### 4. Dielectric lens refraction
1. **File → Load Preset → FDTD: Dielectric Lens**
2. Run — expect the wave to slow and bend through the dielectric block, then converge on the right side
3. The phase accumulation inside the dielectric (eps_r=4, n=2) means the wavelength halves inside the block

#### 5. Cavity resonator (ring-down)
1. **File → Load Preset → FDTD: Cavity Resonator**
2. Set **Steps/Frame = 100** for speed
3. Run — the Gaussian pulse excites all cavity modes simultaneously, then they ring as standing waves
4. Identify the fundamental TM₁₁ mode (one half-cycle in each dimension)

#### 6. Custom experiment: add an obstacle live
1. Load **FDTD: Point Source**, click Run
2. In the **FDTD tab → Obstacles**, click **+**
3. Drag `ix0/ix1/iy0/iy1` to position the obstacle
4. Set `sigma = 1e10` (PEC) or `eps_r = 4` (dielectric)
5. Click **Apply Obstacle** — material rebuilds while the simulation continues

#### 7. Verify CPML effectiveness (numerical test)
1. Load **FDTD: Point Source**, measure max Ez at the grid boundary after 500 steps
2. It should be < 0.001 (−60 dB relative to source amplitude 1.0)
3. Reducing `npml` to 4 cells should noticeably increase boundary reflections

#### 8. Reflection / Refraction (Fresnel + Snell's Law)
1. **File → Load Preset → FDTD: Reflection/Refraction**, click **Run**
2. A full-width plane wave enters from the left (eps_r=1 region)
3. **Expected:** wavelength halves inside the dielectric (n=2, λ→λ/2); reflected wave (~11% power) travels back left
4. View the **Ez(x) profile** plot at the bottom of the FDTD tab: standing-wave ripple on the left, clean sinusoid on the right
5. Analytical: Γ = (n₂−n₁)/(n₂+n₁) = (2−1)/(2+1) ≈ 0.333

#### 9. Skin Depth in a Conductor
1. **File → Load Preset → FDTD: Skin Depth**, click **Run**
2. Plane wave hits a lossy conductor (σ=5 S/m) occupying the right half of the grid
3. **Expected:** Ez decays exponentially inside; the FDTD tab shows the analytical skin depth δ = 1/√(π·f·μ₀·σ) ≈ 0.36 m
4. The **Ez(x) profile** confirms the exponential decay envelope visually
5. Increase σ via the Obstacle editor to watch δ shrink

---

## 12. Laplace / Poisson Solver

The **Laplace/Poisson Solver** (Inspector → **Laplace tab**) solves the 2-D electrostatic boundary-value problem on a uniform rectangular grid using **Successive Over-Relaxation (SOR)** and displays the electric potential φ as a coloured overlay on the 3D viewport.

### What it solves

Laplace equation (charge-free regions):
```
∇²φ = 0
```
Poisson equation (free charge density ρ):
```
∇²φ = −ρ/ε₀
```

Finite-difference form (central differences, square grid):
```
φᵢⱼ = (φᵢ₊₁,ⱼ + φᵢ₋₁,ⱼ + φᵢ,ⱼ₊₁ + φᵢ,ⱼ₋₁ + ρᵢⱼ·dx²/ε₀) / 4
```

### SOR Algorithm (Red-Black Gauss-Seidel)

All interior nodes are coloured like a checkerboard: **red** (i+j even) and **black** (i+j odd).
Each SOR sweep:
1. Update all red nodes using current black-neighbour values
2. Update all black nodes using freshly-updated red values
3. Apply over-relaxation: `φ_new = (1−ω)·φ_old + ω·φ_GS`

```
ω = 1.85  (default; empirically fast for 120×120 grids)
```
- `ω = 1.0` → plain Gauss-Seidel (slow)
- `1.0 < ω < 2.0` → SOR (faster)
- `ω ≥ 2.0` → diverges

### Boundary Conditions

```cpp
struct PoissonBC {
    int    ix0, iy0, ix1, iy1;  // conductor rectangle in grid indices
    double voltage;              // Dirichlet value (volts)
    bool   active;
    char   name[32];             // UI display name
};
```

**Apply BCs** stamps every active rectangle into the `fixed[]` map and locks `phi[]` to the specified voltage.  
**Reset** clears φ (keeps the BC list) so iteration restarts from scratch.

### E-field Derivation

```
Ex(i,j) = −(φ[i+1,j] − φ[i−1,j]) / (2·dx)
Ez(i,j) = −(φ[i,j+1] − φ[i,j−1]) / (2·dz)
```

E-arrows are drawn on a coarse grid (`arrowSkip` spacing) with two arrowhead wing lines.

### Visualisation

φ is mapped to a **blue–white–red** RGBA texture on the Y=0 plane:
- Blue → most negative voltage
- White → zero / neutral
- Red → most positive voltage

### Files

| File | Role |
|---|---|
| `src/simulation/PoissonSolver.h` | `PoissonSolver`, `PoissonBC` structs + API |
| `src/simulation/PoissonSolver.cpp` | Red-black SOR, central-difference E, blue-white-red colourmap |
| `src/main.cpp` | GL texture upload, E-arrow draw, BC wireframes, Laplace tab UI, `loadPoissonPreset(n)` |

### Preset walkthroughs

#### Parallel-Plate Capacitor
1. **File → Load Preset → Laplace: Parallel-Plate Capacitor**
2. Click **Run** — φ converges in ~500 iterations
3. Between the plates: uniform field (uniform E); at the edges: curved fringing field lines
4. Theory: E = V/d for infinite plates; finite plates show ~10–30% fringe correction

#### Coaxial Cable
1. **File → Load Preset → Laplace: Coaxial Cable**
2. Inner conductor (20×20 cells) at +1 V; outer boundary grounded (0 V)
3. After convergence, φ matches V(r) = V₀·ln(r_out/r) / ln(r_out/r_in)
4. E-arrows point purely radially outward — confirms coaxial symmetry

#### Fringing Fields
1. **File → Load Preset → Laplace: Fringing Fields**
2. Two plates that don't fully overlap; field lines curve around the open ends

#### Point Charge (Poisson equation)
1. **File → Load Preset → Poisson: Point Charge**
2. A 3×3-cell source term (ρ ≠ 0) at the grid centre drives the full Poisson RHS
3. Solution φ ≈ kq/r; E-arrows radiate outward — confirms Coulomb's Law numerically

---

## 13. Transmission Line Simulator

The **Transmission Line Simulator** (Inspector → **TLine tab**) solves the 1-D telegrapher equations using a staggered Yee FDTD grid. It models voltage and current wave propagation, standing waves, and impedance mismatch in real time.

### What it solves

Lossless telegrapher equations:
```
−∂V/∂z = L' · ∂I/∂t
−∂I/∂z = C' · ∂V/∂t
```

Derived line parameters:
```
Z₀ = √(L'/C')      ← characteristic impedance (Ω)
vp = 1/√(L'·C')    ← phase velocity (m/s)
λ  = vp / f         ← wavelength at frequency f
```

### Yee Grid Layout

```
V:  |0|   |1|   |2|   ...   |N-1|
I:     |0|   |1|   ...  |N-2|
```

V lives at **integer** nodes 0..N-1; I lives at **half-integer** nodes (stored as I[0..N-2]).

Leapfrog update:
```
V[i]^(n+1) = V[i]^n  −  (dt/dz/C') · (I[i]^n − I[i−1]^n)
I[i]^(n+1) = I[i]^n  −  (dt/dz/L') · (V[i+1]^(n+1) − V[i]^(n+1))
```

CFL stability condition: `dt = 0.99 · dz / vp`

### Source

| Type | Equation |
|---|---|
| CW | `V[src] += A·sin(2πft)` (soft) |
| Pulse | `V[src] += A·exp(−(t−t₀)²/(2σ²))·sin(2πft)` — Gaussian-modulated sinusoid |

Soft injection adds to the node so outgoing reflected pulses can pass back through.

### Load Boundary Conditions

| Load | BC equation | Γ |
|---|---|---|
| Matched | V[N−1] = V[N−2] − Z₀·I[N−2] | 0 |
| Open | V[N−1] extrapolated (I=0) | +1 |
| Short | V[N−1] = 0 | −1 |
| Resistive (ZL) | V[N−1] = ZL·I[N−2] | (ZL−Z₀)/(ZL+Z₀) |

### Left-End Absorbing BC (1st-order Mur)

Prevents reflections from the driven end:
```
V[0]^(n+1) = V[1]^n + k · (V[1]^(n+1) − V[0]^n)
k = (vp·dt − dz) / (vp·dt + dz)
```

### Standing Waves and SWR

With a mismatched load (Γ ≠ 0), forward and reflected waves superpose into a **standing wave pattern**:

```
|Γ| = (Vmax − Vmin) / (Vmax + Vmin)
SWR = (1 + |Γ|) / (1 − |Γ|)
```

Measured from the right two-thirds of the V array after ≥200 steps; displayed live in the TLine tab.

### Files

| File | Role |
|---|---|
| `src/simulation/TLSolver.h` | `TLSolver` struct: grid, source, load, plot arrays, ABC state |
| `src/simulation/TLSolver.cpp` | `reset()`, `step()`, `updatePlot()`, `reflCoeff()`, `swr()` |
| `src/main.cpp` | Per-frame stepping, `loadTLPreset(n)`, TLine tab UI, V/I `PlotLines` |

### Preset walkthroughs

#### Matched Load
1. **File → Load Preset → TLine: Matched Load**, click **Run**
2. Gaussian pulse travels right-to-left and disappears at the end (no reflection)
3. V(z) shows a clean travelling pulse; I(z) is its mirror image (I = V/Z₀)
4. |Γ| ≈ 0, SWR ≈ 1.0 after the pulse passes

#### Open Circuit
1. **File → Load Preset → TLine: Open Circuit**, click **Run**
2. After ~1 wavelength travel time, a standing wave builds: voltage antinode at the open end
3. V(z) and I(z) are 90° out of phase; where V is maximum, I is zero
4. SWR → ∞ (displayed as "inf")

#### Short Circuit
1. **File → Load Preset → TLine: Short Circuit**, click **Run**
2. Voltage node (zero crossing) forced at the short end; reflected wave is phase-inverted
3. Current antinode at the short end (maximum current)

#### Resistive Mismatch (ZL = 2Z₀)
1. **File → Load Preset → TLine: Resistive Mismatch**, click **Run**
2. V envelope oscillates between Vmax and Vmin — partial standing wave
3. After ~500 steps: |Γ| ≈ 0.333, SWR ≈ 2.0 — confirming Γ = (ZL−Z₀)/(ZL+Z₀) = 1/3
4. Try the ZL slider at 0.5 (ZL = 0.5Z₀): same SWR=2 but reflected wave is phase-inverted

---

## 14. Keyboard Shortcuts

| Shortcut | Action |
|---|---|
| `Ctrl+Z` | Undo |
| `Ctrl+Y` | Redo |
| `Ctrl+D` | Duplicate selected object |
| `Ctrl+N` | New scene |
| `Ctrl+S` | Save Scene (opens file dialog) |
| `Ctrl+O` | Open Scene (opens file dialog) |
| `Del` | Delete selected object |
| Right-drag | Orbit camera (yaw + pitch) |
| Middle-drag | Pan camera target |
| Scroll | Zoom |
| Left-click object | Select |
| Left-drag object | Move in XZ plane |
| Shift + left-drag | Axis-snap drag (locks to dominant axis: X or Z) |
| `Numpad 1` | Front view |
| `Ctrl+Numpad 1` | Back view |
| `Numpad 3` | Right view |
| `Ctrl+Numpad 3` | Left view |
| `Numpad 7` | Top view |
| `Ctrl+Numpad 7` | Bottom view |
| `Numpad 5` | Toggle orthographic / perspective |
| `Numpad 2/4/6/8` | Rotate view 15° increments |
| `Numpad +` / `-` | Zoom in / out |
| `.` or `Numpad .` | Focus selected object |
| `F` | Frame all objects |
| `G` | Grab mode (move selected object with mouse) |
| `X` / `Y` / `Z` (in grab) | Lock grab movement to that axis |
| `Enter` or LMB (in grab) | Confirm grab |
| `Escape` (in grab) | Cancel grab, restore position |
| `T` | Toggle left (Outliner) panel |
| `N` | Toggle right (Properties/Inspector) panel |

---

## 15. Ideas for New Features

### Easy

| Idea | Hint |
|---|---|
| **PNG screenshots** | Add `stb_image_write.h` (single header) → replace `saveTGA` with `stbi_write_png` |
| **Save test particles** | Extend `saveScene`/`loadScene` to serialise `testParticles` vector |
| **Equipotential lines** | Compute V = Σ kq/r on a 2D grid; draw iso-contours on the heat map plane |
| **Object lock (no drag)** | Add `bool locked` to `SimObject`; skip in `hitTestObjects` |
| **Colour field lines by strength** | Modulate line colour by `field.length()` at each step — blue (weak) to red (strong) |
| **Duplicate to grid** | Loop `quickAdd` in a 3×3×3 box with position offsets |
| **Object visibility toggle from hierarchy** | Click eye icon in scene list rather than Properties tab |

### Medium

| Idea | Hint |
|---|---|
| **Electric potential V heat map** | V = Σ kq/r; add `FieldKind::Potential` to `HeatMap`; new heat map option in Visualization tab |
| **Animated particle stream** | Emitter struct: emit a new `TestParticle` every N frames from a configurable position/direction |
| **Divergence / curl visualiser** | Sample field at 6 neighbours, finite-difference ∇·E and ∇×B; overlay as small coloured arrows |
| **Multiple viewports** | `glViewport()` into 4 screen quadrants — same scene, 4 fixed-camera angles |
| **Charge-density colouring** | Heat map variant: colour solenoid cross-section by `|J|` (current density) |
| **3D probe drag** | Click anywhere in the viewport to place the probe point interactively |
| **Scene thumbnail in title bar** | `glReadPixels` a small 128×128 region, display in the File menu as a preview |

### Medium (next to implement)

| Idea | Hint |
|---|---|
| ~~**Gaussian Surface Flux Integrator**~~ | **Implemented** — see §10 |
| **Equipotential lines** | Compute V = Σ kq/r on a 2D grid; draw iso-contour lines on the heat-map plane |
| **Animated particle stream** | Emitter struct: emit a new `TestParticle` every N frames from a configurable position/direction |
| **3D field probe drag** | Click anywhere in the viewport to place the probe point interactively |

### Hard

| Idea | Hint |
|---|---|
| ~~**FDTD EM simulation**~~ | **Implemented** — see §11 |
| ~~**Laplace/Poisson Solver**~~ | **Implemented** — see §12 |
| ~~**Transmission Line Simulator**~~ | **Implemented** — see §13 |
| **Streamtubes** | Replace field lines with procedural cylinders (circle cross-section extruded along trace) |
| **Python scripting** | `pybind11` binding of `EMSimulation`; run `.py` scripts to build scenes programmatically |
| **VR / stereoscopic** | Two `glViewport` passes with slightly offset cameras + barrel-distortion post-process |
| **Energy density volume** | Shade 3D voxels by `u = ½ε₀\|E\|² + \|B\|²/(2μ₀)` |
| **RLC oscillator** | Solve LC/RLC ODE, animate current arrows on wire objects in sync with oscillation |

---

## Quick Reference: Where is Each Feature?

| Feature | File | Key function/struct |
|---|---|---|
| 3D vector math | `src/math/Vec3.h` | `struct Vec3` |
| Camera matrices | `src/math/Mat4.h` | `lookAt`, `perspective`, `inverse` |
| Coordinate conversions | `src/math/CoordinateTransforms.cpp` | `cartesianToSpherical`, etc. |
| All physics formulas | `src/simulation/EMSimulation.cpp` | `ePointCharge`, `bSolenoid`, etc. |
| Object data struct | `src/simulation/EMSimulation.h` | `struct SimObject` |
| Simple time step | `src/simulation/EMSimulation.cpp` | `stepTime` |
| Lorentz force step | `src/simulation/EMSimulation.cpp` | `stepTimeWithForces` |
| Solenoid B field | `src/simulation/EMSimulation.cpp` | `bCircularLoop`, `bSolenoid` |
| GPU drawing | `src/rendering/SimpleRenderer.cpp` | `addLine`, `addPoint`, `render` |
| Field line tracing | `src/main.cpp` | `traceDirection`, `buildLine` |
| Object visuals | `src/main.cpp` | `drawObjectInScene`, `drawSolenoidViz` |
| Solenoid helix draw | `src/main.cpp` | `drawSolenoidViz` |
| EM wave animation | `src/main.cpp` | `struct EMWave`, `renderEMWaves` |
| Test particles | `src/main.cpp` | `struct TestParticle`, `stepTestParticles`, `renderTestParticles` |
| Field heat map | `src/main.cpp` | `struct HeatMap`, `renderHeatMap`, `heatColor` |
| Save / load scene | `src/main.cpp` | `saveScene`, `loadScene` |
| Screenshot export | `src/main.cpp` | `saveTGA` |
| Mouse drag (+ Shift-snap) | `src/main.cpp` | `hitTestObjects`, `intersectRayPlane`, `dragSnapped` |
| Camera orbit | `src/main.cpp` | `processMouseCamera` |
| Undo / redo | `src/main.cpp` | `undoStack`, `redoStack`, `pushUndo`, `doUndo`, `doRedo` |
| Preset scenes | `src/main.cpp` | `loadPreset(n)` lambda |
| FDTD solver (structs) | `src/simulation/FDTDSolver.h` | `FDTDSolver`, `FDTDSource`, `FDTDObstacle` |
| FDTD solver (physics) | `src/simulation/FDTDSolver.cpp` | `reset`, `step`, `updateColorMap`, `rebuildMaterials` |
| FDTD GL overlay | `src/main.cpp` | `fdtdQuadProg`, `fdtdTexture` textured quad |
| FDTD presets | `src/main.cpp` | `loadFDTDPreset(n)` lambda (n=0..6) |
| Gaussian Surface (struct) | `src/main.cpp` | `struct GaussSurface`, before `PoyntingViz` |
| Gaussian Surface (render) | `src/main.cpp` | `renderGaussSurface()` |
| Gaussian Surface (flux loop) | `src/main.cpp` | main loop, `if (gaussSurface.visible)` block |
| Poynting vector slice (struct) | `src/main.cpp` | `struct PoyntingViz` |
| Poynting vector slice (render) | `src/main.cpp` | `renderPoynting()` |
| Laplace/Poisson solver (structs) | `src/simulation/PoissonSolver.h` | `PoissonSolver`, `PoissonBC` |
| Laplace/Poisson solver (physics) | `src/simulation/PoissonSolver.cpp` | `reset`, `iterate`, `updateColorMap`, `Ex`, `Ez` |
| Laplace GL overlay | `src/main.cpp` | `poissonTexture`, E-arrow draw, BC wireframes |
| Laplace presets | `src/main.cpp` | `loadPoissonPreset(n)` lambda (n=0..3) |
| Transmission line (structs) | `src/simulation/TLSolver.h` | `TLSolver`, `SourceType`, `LoadType` |
| Transmission line (physics) | `src/simulation/TLSolver.cpp` | `reset`, `step`, `updatePlot`, `reflCoeff`, `swr` |
| TLine presets | `src/main.cpp` | `loadTLPreset(n)` lambda (n=0..3) |
| CSV export | `src/main.cpp` | File → Export CSV… inline loop, `simulation.sampleAt` |
| Probe sparklines | `src/main.cpp` | `probeHistE`, `probeHistB`, `ImGui::PlotLines` |
| Native file dialogs | `src/FileDialogs.h/.cpp` | `fd::saveFileDialog`, `fd::openFileDialog` |
| All UI panels | `src/main.cpp` | `main()` — ImGui calls |

---

*Last updated: 2026-03-05 — Coordinate EM Simulator v3.1 (Gaussian Surface Flux Integrator · Poynting Vector Slice · Blender-style neutral UI theme · Collapsible Visualization panels · TLine per-frame stepping fix)*

