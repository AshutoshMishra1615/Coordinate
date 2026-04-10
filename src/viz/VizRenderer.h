#pragma once

struct GLFWwindow;

#include "math/Vec3.h"
#include "math/Mat4.h"
#include "rendering/SimpleRenderer.h"
#include "simulation/EMSimulation.h"
#include "viz/VizTypes.h"

#include <cstdint>
#include <utility>
#include <vector>

// ─── Visualization renderer: pure functions extracted from main.cpp ──────────
// All functions in the anonymous namespace are stateless rendering helpers.

namespace vizrt {

constexpr double kPi = 3.14159265358979323846;

enum class FieldKind { Electric, Magnetic };

// ── Coordinate / colour helpers ──────────────────────────────────────────────
void onScrollCallback(GLFWwindow* w, double xOffset, double yOffset);
coord::Vec3 colorForCharge(double charge);
coord::Vec3 heatColor(float t);
void makeBasis(const coord::Vec3& axis, coord::Vec3& b1, coord::Vec3& b2);

// ── Arrow / primitive drawing ────────────────────────────────────────────────
void addArrowFromSegment(coord::SimpleRenderer& renderer,
    const coord::Vec3& from, const coord::Vec3& to,
    const coord::Vec3& color, double size);
void drawSphereApprox(coord::SimpleRenderer& renderer,
    const coord::Vec3& center, double radius, const coord::Vec3& color);
void drawPlanePatch(coord::SimpleRenderer& renderer,
    const coord::Vec3& center, const coord::Vec3& normal,
    double halfSize, const coord::Vec3& color);
void drawAxes(coord::SimpleRenderer& renderer, double extent);
void drawGrid(coord::SimpleRenderer& renderer, float camDist);

// ── Camera ───────────────────────────────────────────────────────────────────
void processMouseCamera(GLFWwindow* window, float& yaw, float& pitch,
    float& distance, coord::Vec3& target, bool mouseCapturedByUi);

// ── Object-specific renderers ────────────────────────────────────────────────
void drawObjectInScene(coord::SimpleRenderer& renderer,
    const coord::SimObject& o, float sphereScale, float planeHalf);

// ── Field lines ──────────────────────────────────────────────────────────────
void renderFieldLines(coord::SimpleRenderer& renderer,
    const coord::EMSimulation& simulation, FieldKind kind,
    int seedsPerObject, double stepSize, int maxSteps, double bounds,
    int arrowEvery, const coord::Vec3& eColor, const coord::Vec3& bColor);

// ── EM Waves visual ──────────────────────────────────────────────────────────
void renderEMWaves(coord::SimpleRenderer& renderer,
    const std::vector<coord::EMWave>& waves, double simTime);

// ── Test particles ───────────────────────────────────────────────────────────
void stepTestParticles(std::vector<coord::TestParticle>& particles,
    const coord::EMSimulation& sim, double dt);
void renderTestParticles(coord::SimpleRenderer& renderer,
    const std::vector<coord::TestParticle>& particles);

// ── Heat map ─────────────────────────────────────────────────────────────────
void renderHeatMap(coord::SimpleRenderer& renderer,
    const coord::EMSimulation& sim, const coord::HeatMap& hm);

// ── Gauss surface ────────────────────────────────────────────────────────────
void renderGaussSurface(coord::SimpleRenderer& renderer,
    const coord::GaussSurface& gs);

// ── Poynting vector ──────────────────────────────────────────────────────────
void renderPoynting(coord::SimpleRenderer& renderer,
    const coord::EMSimulation& sim, const coord::PoyntingViz& pv);

// ── Ray-casting helpers ──────────────────────────────────────────────────────
coord::Vec3 unprojectNDC(float nx, float ny, float nz,
    const coord::Mat4& invVP);
std::pair<coord::Vec3, coord::Vec3> rayFromMouse(
    double mouseX, double mouseY, float fw, float fh,
    const coord::Mat4& invVP);
double intersectRayPlane(const coord::Vec3& rayO, const coord::Vec3& rayD,
    const coord::Vec3& planeN, double planeD);
int hitTestObjects(const coord::EMSimulation& sim,
    const coord::Vec3& rayO, const coord::Vec3& rayD,
    double threshold = 1.5);

// ── Screenshot ───────────────────────────────────────────────────────────────
void saveTGA(const char* filename, int w, int h);

} // namespace vizrt
