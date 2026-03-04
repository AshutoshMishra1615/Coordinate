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
11. [Ideas for New Features](#11-ideas-for-new-features)

---

## 1. What This Project Is

This is an **Electromagnetism (EM) Simulator** — a program that lets you:

- Place virtual electromagnetic objects in 3D space (charged spheres, wires, magnets, solenoids, etc.)
- See the electric field (**E**) lines and magnetic field (**B**) lines drawn in 3D
- Probe the exact field value at any point in space
- Give objects a velocity so they move over time (simulate)
- Watch the **Lorentz force** push charged objects around based on each other's fields
- Fire **test particles** through a field and watch them curve
- See a **2D field heat map** — a colour slice showing field strength across a plane
- Visualize animated EM wave propagation
- **Save and load scenes** to/from a text file
- **Export a screenshot** (TGA format, no extra dependencies)
- Use Cartesian, Spherical, or Cylindrical coordinate systems interchangeably

It is **interactive**: run it as a window you can orbit with the mouse.

---

## 2. Project Folder Structure

```
Coordinate/
│
├── CMakeLists.txt          ← Build instructions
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
    ├── main.cpp            ← Entry point + all UI logic (~1850 lines)
    ├── math/
    │   ├── Vec3.h
    │   ├── Mat4.h
    │   ├── CoordinateTransforms.h
    │   └── CoordinateTransforms.cpp
    ├── simulation/
    │   ├── EMSimulation.h
    │   └── EMSimulation.cpp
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

~1850 lines. Handles all UI, camera, scene management, field-line tracing, and new feature rendering.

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
| `saveTGA()` | `glReadPixels` + 18-byte TGA header + BGR pixels |
| `saveScene()` | OBJECT/WAVE text blocks → file |
| `loadScene()` | Parse file → restore scene |

### Main Loop

```
Each frame:
1. glfwPollEvents()
2. processMouseCamera()         ← orbit/pan/zoom
3. if isSimulating:
     stepTestParticles(...)
     stepTimeWithForces(dt)  or  stepTime(dt)
4. ImGui panels
5. 3D render:
     drawAxes(), drawObjectInScene() × all
     renderFieldLines()  (E pass)
     renderFieldLines()  (B pass)
     renderEMWaves()
     renderHeatMap()     (if visible)
     renderTestParticles() (if visible)
     renderer.render(vp)
6. ImGui overlay
7. if doScreenshot → saveTGA()
8. glfwSwapBuffers()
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
| Scene path + Save Scene | Write all objects+waves to `.em` text file |
| Open Scene | Load `.em` file (clears current scene) |
| Screenshot path + Export Screenshot | Capture TGA at end of this frame |
| New Scene | Clear everything |

**Objects** — one item per type, including Add Solenoid.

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

**Duplicate** (offset +1.5 x) and **Delete** (red) buttons.

#### Visualization

| Section | Controls |
|---|---|
| Layer toggles | Objects, E-lines, B-lines, axes, waves, particles |
| Field line quality | Seeds/object, step size, max steps, bounds, arrow spacing |
| Object display | Sphere scale, plane half-size |
| **Field Heat Map** | Enable, center, normal, size, resolution, field kind, auto-range |
| Custom Background Field | Uniform E and B vectors |
| Camera | Readout + preset buttons |

#### Particles
- **Show Particles** + **Add Particle**
- List: checkbox visible / selectable / X delete
- Selected particle: name, position, velocity, mass, charge, colour, max trail, active toggle, clear trail

#### Waves
List of EM wave objects + per-wave properties.

#### Camera
Readout (eye position, target) + Top / Front / Side preset buttons.

---

### Field Probe (bottom strip)

1. Choose coordinate mode (Cartesian / Spherical / Cylindrical)
2. Enter three values
3. **Compute**
4. Output: all three representations + E vector + B vector + magnitudes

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

**Save:** File menu → type path → **Save Scene**.  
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

**Load:** Type path → **Open Scene** (clears current scene first).  
Field order within blocks doesn't matter; unknown lines are silently skipped.

> Test particles are **not** saved — they are session-only.

---

### Screenshot Export

File menu → set path (e.g. `capture.tga`) → **Export Screenshot**.

Captured at the **end of that frame** (after all 3D + ImGui rendering, before the swap) — captures exactly what you see.

**Format:** 24-bit TGA. 18-byte header + raw BGR pixels. No library needed.
```bash
# Convert to PNG:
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

## 11. Ideas for New Features

### Easy

| Idea | Hint |
|---|---|
| **PNG screenshots** | Add `stb_image_write.h` (single header) → replace `saveTGA` with `stbi_write_png` |
| **Save test particles** | Extend `saveScene`/`loadScene` to serialise `testParticles` vector |
| **Equipotential lines** | Compute V = Σ kq/r on a 2D grid; draw iso-contours on the heat map plane |
| **Object lock (no drag)** | Add `bool locked` to `SimObject`; skip in `hitTestObjects` |
| **Colour field lines by strength** | Modulate line colour by `field.length()` at each step |
| **Duplicate to grid** | Loop `quickAdd` in a 3×3×3 box with position offsets |

### Medium

| Idea | Hint |
|---|---|
| **Electric potential V plot** | V = Σ kq/r; use `HeatMap` infrastructure to sample on grid |
| **Animated particle stream** | Emit a new `TestParticle` every N frames from a configurable source |
| **Divergence / curl visualiser** | Sample field at 6 neighbours, finite-difference ∇·E and ∇×B |
| **Undo / redo** | Push `simulation.getObjects()` + `waves` snapshots to a `std::deque` |
| **Multiple viewports** | `glViewport()` into 4 screen quadrants — same scene, 4 camera angles |
| **Capacitor preset** | Two `InfinitePlane` objects at ±0.5 m with ±σ; show fringe fields |
| **Charge-density colouring** | Heat map variant: colour the solenoid cross-section by `|J|` (current density) |

### Hard

| Idea | Hint |
|---|---|
| **FDTD EM simulation** | Yee-grid interleaved E/B update — solves real Maxwell equations in 3D |
| **Streamtubes** | Replace field lines with procedural cylinders (cross-section circle extruded along trace) |
| **Python scripting** | `pybind11` binding of `EMSimulation`; run `.py` scripts to set up scenes |
| **VR / stereoscopic** | Two `glViewport` passes with slightly offset cameras + lens distortion |
| **Energy density volume** | Shade 3D voxels by `u = ½ε₀|E|² + |B|²/(2μ₀)` |
| **RLC oscillator** | Solve ODE, animate current arrows on physical wire objects in sync |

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
| Mouse drag | `src/main.cpp` | `hitTestObjects`, `intersectRayPlane` |
| Camera orbit | `src/main.cpp` | `processMouseCamera` |
| All UI panels | `src/main.cpp` | `main()` — ImGui calls |

---

*Last updated: 2026-03-01 — Coordinate EM Simulator v2.1*

