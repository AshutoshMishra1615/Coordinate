#include "viz/VizRenderer.h"

#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace vizrt {

using coord::EMWave;
using coord::TestParticle;
using coord::HeatMap;
using coord::GaussSurface;
using coord::PoyntingViz;

static double gScrollDelta = 0.0;

void onScrollCallback(GLFWwindow*, double, double yOffset) {
    gScrollDelta += yOffset;
}

coord::Vec3 colorForCharge(double charge) {
    if (charge > 0.0) {
        return {1.0, 0.25, 0.25};
    }
    if (charge < 0.0) {
        return {0.25, 0.45, 1.0};
    }
    return {0.8, 0.8, 0.8};
}

void addArrowFromSegment(coord::SimpleRenderer& renderer, const coord::Vec3& from, const coord::Vec3& to, const coord::Vec3& color, double size) {
    const coord::Vec3 vector = to - from;
    const double length = vector.length();
    if (length < 1e-12) {
        return;
    }

    const coord::Vec3 direction = vector / length;
    const coord::Vec3 tip = from + direction * (length * 0.55);

    const coord::Vec3 up = (std::abs(direction.y) > 0.95) ? coord::Vec3{1.0, 0.0, 0.0} : coord::Vec3{0.0, 1.0, 0.0};
    const coord::Vec3 side = cross(direction, up).normalized();
    const coord::Vec3 back = direction * (-size);
    const coord::Vec3 wing = side * (size * 0.4);

    renderer.addLine(tip, tip + back + wing, color);
    renderer.addLine(tip, tip + back - wing, color);
}

void drawSphereApprox(coord::SimpleRenderer& renderer, const coord::Vec3& center, double radius, const coord::Vec3& color) {
    constexpr int segmentCount = 48;
    for (int i = 0; i < segmentCount; ++i) {
        const double a0 = (2.0 * 3.14159265358979323846 * i) / static_cast<double>(segmentCount);
        const double a1 = (2.0 * 3.14159265358979323846 * (i + 1)) / static_cast<double>(segmentCount);

        const coord::Vec3 xy0{center.x + radius * std::cos(a0), center.y + radius * std::sin(a0), center.z};
        const coord::Vec3 xy1{center.x + radius * std::cos(a1), center.y + radius * std::sin(a1), center.z};
        renderer.addLine(xy0, xy1, color);

        const coord::Vec3 yz0{center.x, center.y + radius * std::cos(a0), center.z + radius * std::sin(a0)};
        const coord::Vec3 yz1{center.x, center.y + radius * std::cos(a1), center.z + radius * std::sin(a1)};
        renderer.addLine(yz0, yz1, color);

        const coord::Vec3 xz0{center.x + radius * std::cos(a0), center.y, center.z + radius * std::sin(a0)};
        const coord::Vec3 xz1{center.x + radius * std::cos(a1), center.y, center.z + radius * std::sin(a1)};
        renderer.addLine(xz0, xz1, color);
    }
}

void drawPlanePatch(coord::SimpleRenderer& renderer, const coord::Vec3& center, const coord::Vec3& normal, double halfSize, const coord::Vec3& color) {
    const coord::Vec3 n = normal.normalized();
    const coord::Vec3 helper = (std::abs(n.y) > 0.9) ? coord::Vec3{1.0, 0.0, 0.0} : coord::Vec3{0.0, 1.0, 0.0};
    const coord::Vec3 tangent = cross(n, helper).normalized();
    const coord::Vec3 bitangent = cross(n, tangent).normalized();

    const coord::Vec3 p0 = center + tangent * halfSize + bitangent * halfSize;
    const coord::Vec3 p1 = center - tangent * halfSize + bitangent * halfSize;
    const coord::Vec3 p2 = center - tangent * halfSize - bitangent * halfSize;
    const coord::Vec3 p3 = center + tangent * halfSize - bitangent * halfSize;

    renderer.addLine(p0, p1, color);
    renderer.addLine(p1, p2, color);
    renderer.addLine(p2, p3, color);
    renderer.addLine(p3, p0, color);
    renderer.addLine(center, center + n * halfSize * 0.8, color);
}

void drawAxes(coord::SimpleRenderer& renderer, double extent) {
    // Lifted slightly above Y=0 to avoid Z-fighting with the floor grid
    constexpr double Y = 0.003;
    renderer.addLine({-extent, Y, 0.0}, {extent, Y, 0.0}, {1.0, 0.25, 0.25}); // X — red
    renderer.addLine({0.0, -extent, 0.0}, {0.0, extent, 0.0}, {0.25, 1.0, 0.25}); // Y — green (full range)
    renderer.addLine({0.0, Y, -extent}, {0.0, Y, extent}, {0.3, 0.6, 1.0});  // Z — blue
}

// Blender-style multi-scale floor grid on Y=0
void drawGrid(coord::SimpleRenderer& renderer, float camDist) {
    // Level 1 — 1-unit cells, ±20 m (visible when close)
    if (camDist < 30.0f) {
        const coord::Vec3 c{0.10f, 0.11f, 0.19f};
        for (int i = -20; i <= 20; ++i) {
            const float p = static_cast<float>(i);
            renderer.addLine({p, 0.0f, -20.0f}, {p, 0.0f,  20.0f}, c);
            renderer.addLine({-20.0f, 0.0f, p}, { 20.0f, 0.0f, p}, c);
        }
    }
    // Level 2 — 10-unit cells, ±200 m; every 10th line brighter (100-unit boundary)
    if (camDist < 300.0f) {
        const coord::Vec3 cFine  {0.08f, 0.09f, 0.17f};
        const coord::Vec3 cBold  {0.15f, 0.17f, 0.28f};
        for (int i = -20; i <= 20; ++i) {
            const float p = static_cast<float>(i) * 10.0f;
            const coord::Vec3& col = (i % 10 == 0) ? cBold : cFine;
            renderer.addLine({p,      0.0f, -200.0f}, {p,      0.0f,  200.0f}, col);
            renderer.addLine({-200.0f, 0.0f, p},      { 200.0f, 0.0f, p},     col);
        }
    }
    // Level 3 — 100-unit cells, ±2000 m; every 10th line brighter (1000-unit boundary)
    {
        const coord::Vec3 cFine {0.07f, 0.08f, 0.14f};
        const coord::Vec3 cBold {0.12f, 0.14f, 0.22f};
        for (int i = -20; i <= 20; ++i) {
            const float p = static_cast<float>(i) * 100.0f;
            const coord::Vec3& col = (i % 10 == 0) ? cBold : cFine;
            renderer.addLine({p,       0.0f, -2000.0f}, {p,       0.0f,  2000.0f}, col);
            renderer.addLine({-2000.0f, 0.0f, p},       { 2000.0f, 0.0f, p},      col);
        }
    }
}

void processMouseCamera(GLFWwindow* window, float& yaw, float& pitch, float& distance, coord::Vec3& target, bool mouseCapturedByUi) {
    static bool initialized = false;
    static double previousX = 0.0;
    static double previousY = 0.0;

    double mouseX = 0.0;
    double mouseY = 0.0;
    glfwGetCursorPos(window, &mouseX, &mouseY);

    if (!initialized) {
        previousX = mouseX;
        previousY = mouseY;
        initialized = true;
    }

    const double deltaX = mouseX - previousX;
    const double deltaY = mouseY - previousY;
    previousX = mouseX;
    previousY = mouseY;

    if (!mouseCapturedByUi) {
        const bool orbitPressed = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
        const bool panPressed = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;

        if (orbitPressed) {
            yaw += static_cast<float>(deltaX * 0.005);
            pitch += static_cast<float>(-deltaY * 0.005);
            pitch = std::clamp(pitch, -1.5f, 1.5f);
        }

        const coord::Vec3 eye{
            distance * std::cos(pitch) * std::cos(yaw),
            distance * std::sin(pitch),
            distance * std::cos(pitch) * std::sin(yaw)
        };
        const coord::Vec3 forward = (target - eye).normalized();
        const coord::Vec3 right = cross(forward, {0.0, 1.0, 0.0}).normalized();
        const coord::Vec3 up = cross(right, forward).normalized();

        if (panPressed) {
            const double panScale = static_cast<double>(distance) * 0.0018;
            target = target - right * (deltaX * panScale) + up * (deltaY * panScale);
        }

        if (std::abs(gScrollDelta) > 1e-9) {
            distance *= static_cast<float>(std::pow(0.90, gScrollDelta));
            distance = std::clamp(distance, 1.0f, 200.0f);
            gScrollDelta = 0.0;
        }
    } else {
        gScrollDelta = 0.0;
    }
}

coord::Vec3 sampleFieldVector(const coord::EMSimulation& simulation, const coord::Vec3& point, FieldKind kind) {
    const coord::FieldSample sample = simulation.sampleAt(point);
    return (kind == FieldKind::Electric) ? sample.electric : sample.magnetic;
}

std::vector<coord::Vec3> traceDirection(
    const coord::EMSimulation& simulation,
    const coord::Vec3& seed,
    FieldKind kind,
    int sign,
    double stepSize,
    int maxSteps,
    double bounds
) {
    std::vector<coord::Vec3> points;
    points.reserve(maxSteps + 1);
    points.push_back(seed);

    coord::Vec3 current = seed;
    for (int i = 0; i < maxSteps; ++i) {
        const coord::Vec3 field = sampleFieldVector(simulation, current, kind);
        const double magnitude = field.length();
        if (magnitude < 1e-12) {
            break;
        }

        const coord::Vec3 direction = field / magnitude;
        const coord::Vec3 next = current + direction * (stepSize * static_cast<double>(sign));
        if (next.length() > bounds) {
            break;
        }
        points.push_back(next);
        current = next;
    }

    return points;
}

std::vector<coord::Vec3> buildLine(
    const coord::EMSimulation& simulation,
    const coord::Vec3& seed,
    FieldKind kind,
    double stepSize,
    int maxSteps,
    double bounds
) {
    std::vector<coord::Vec3> backward = traceDirection(simulation, seed, kind, -1, stepSize, maxSteps, bounds);
    std::vector<coord::Vec3> forward = traceDirection(simulation, seed, kind, +1, stepSize, maxSteps, bounds);

    std::vector<coord::Vec3> full;
    if (!backward.empty()) {
        for (std::size_t i = backward.size(); i-- > 1;) {
            full.push_back(backward[i]);
        }
    }
    full.push_back(seed);
    for (std::size_t i = 1; i < forward.size(); ++i) {
        full.push_back(forward[i]);
    }
    return full;
}

std::vector<coord::Vec3> fibonacciSphere(int count) {
    std::vector<coord::Vec3> directions;
    directions.reserve(count);

    const double goldenAngle = kPi * (3.0 - std::sqrt(5.0));
    for (int i = 0; i < count; ++i) {
        const double t = (count == 1) ? 0.0 : static_cast<double>(i) / static_cast<double>(count - 1);
        const double y = 1.0 - 2.0 * t;
        const double radius = std::sqrt(std::max(0.0, 1.0 - y * y));
        const double theta = goldenAngle * i;
        directions.push_back({std::cos(theta) * radius, y, std::sin(theta) * radius});
    }

    return directions;
}

void makeBasis(const coord::Vec3& axis, coord::Vec3& b1, coord::Vec3& b2) {
    const coord::Vec3 helper = (std::abs(axis.y) > 0.9) ? coord::Vec3{1.0, 0.0, 0.0} : coord::Vec3{0.0, 1.0, 0.0};
    b1 = cross(axis, helper).normalized();
    b2 = cross(axis, b1).normalized();
}

// ── Draw: infinite line charge ──────────────────────────────────────────────
void drawLineChargeViz(coord::SimpleRenderer& renderer, const coord::SimObject& o, double dispHalf) {
    const coord::Vec3 axis = o.direction.normalized();
    const coord::Vec3 col  = colorForCharge(o.linearChargeDensity);
    renderer.addLine(o.position - axis * dispHalf, o.position + axis * dispHalf, col);
    const coord::Vec3 h = (std::abs(axis.y) > 0.9) ? coord::Vec3{1,0,0} : coord::Vec3{0,1,0};
    const coord::Vec3 perp = cross(axis, h).normalized() * 0.18;
    for (int i = -static_cast<int>(dispHalf); i <= static_cast<int>(dispHalf); ++i) {
        renderer.addLine(o.position + axis * (double)i - perp,
                         o.position + axis * (double)i + perp, col);
    }
}

// ── Draw: finite line charge ──────────────────────────────────────────────────
void drawFiniteLineViz(coord::SimpleRenderer& renderer, const coord::SimObject& o) {
    const coord::Vec3 axis  = o.direction.normalized();
    const coord::Vec3 start = o.position;
    const coord::Vec3 end   = o.position + axis * o.length;
    const coord::Vec3 col   = colorForCharge(o.linearChargeDensity);
    renderer.addLine(start, end, col);
    renderer.addPoint(start, col);
    renderer.addPoint(end, col);
    const coord::Vec3 h    = (std::abs(axis.y) > 0.9) ? coord::Vec3{1,0,0} : coord::Vec3{0,1,0};
    const coord::Vec3 perp = cross(axis, h).normalized() * 0.15;
    const int ticks = std::max(2, static_cast<int>(o.length * 2));
    for (int i = 0; i <= ticks; ++i) {
        const coord::Vec3 p = start + (end - start) * (static_cast<double>(i) / ticks);
        renderer.addLine(p - perp, p + perp, col);
    }
}

// ── Draw: electric dipole   (+)red ─── (-)blue ───────────────────────────────
void drawElectricDipoleViz(coord::SimpleRenderer& renderer, const coord::SimObject& o) {
    const coord::Vec3 axis = o.direction.normalized();
    const coord::Vec3 posP = o.position + axis * (o.separation * 0.5);
    const coord::Vec3 posN = o.position - axis * (o.separation * 0.5);
    renderer.addPoint(posP, {1.0, 0.2, 0.2});
    renderer.addPoint(posN, {0.25, 0.45, 1.0});
    renderer.addLine(posN, posP, {0.7, 0.7, 0.8});
}

// ── Draw: bar magnet  N=red  S=blue ──────────────────────────────────────────
void drawMagnetViz(coord::SimpleRenderer& renderer, const coord::SimObject& o, double dispR) {
    const coord::Vec3 axis = o.momentDir.normalized();
    const coord::Vec3 pN   = o.position + axis * (o.length * 0.5);
    const coord::Vec3 pS   = o.position - axis * (o.length * 0.5);
    renderer.addLine(pS, pN, {0.85, 0.85, 0.85});
    drawSphereApprox(renderer, pN, std::max(0.1, dispR), {1.0, 0.2, 0.2});
    drawSphereApprox(renderer, pS, std::max(0.1, dispR), {0.2, 0.4, 1.0});
    renderer.addLine(pN, pN + axis * (dispR * 1.8), {1.0, 0.25, 0.25});
}

// ── Draw: current wire with direction arrows ──────────────────────────────────
void drawCurrentWireViz(coord::SimpleRenderer& renderer, const coord::SimObject& o) {
    const coord::Vec3 col   = {0.3, 0.9, 1.0};
    const coord::Vec3 axis  = o.direction.normalized();
    const coord::Vec3 start = o.position - axis * (o.length * 0.5);
    const coord::Vec3 end   = o.position + axis * (o.length * 0.5);
    renderer.addLine(start, end, col);
    renderer.addPoint(start, col);
    renderer.addPoint(end,   col);
    const int ac = std::max(2, static_cast<int>(o.length * 1.5));
    for (int i = 1; i < ac; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(ac);
        const coord::Vec3 p = start + (end - start) * t;
        addArrowFromSegment(renderer, p - axis * 0.22, p + axis * 0.22, col, 0.22);
    }
}

void drawSolenoidViz(coord::SimpleRenderer& renderer, const coord::SimObject& o) {
    const coord::Vec3 axis  = o.direction.normalized();
    coord::Vec3 b1{}, b2{};
    makeBasis(axis, b1, b2);
    const coord::Vec3 start = o.position - axis * (o.length * 0.5);
    const coord::Vec3 end   = o.position + axis * (o.length * 0.5);
    const coord::Vec3 col   = {0.4, 0.9, 0.4};   // green coil
    const coord::Vec3 colN  = {1.0, 0.2, 0.2};   // red  N-end
    const coord::Vec3 colS  = {0.2, 0.4, 1.0};   // blue S-end
    // segments per turn: more turns → fewer per turn so total stays ≤ 240
    const int segsPerTurn = std::max(8, 240 / std::max(1, o.turns));
    const int totalSegs   = segsPerTurn * std::max(1, o.turns);
    coord::Vec3 prev = start + b1 * o.radius;
    for (int i = 1; i <= totalSegs; ++i) {
        const double t     = static_cast<double>(i) / static_cast<double>(totalSegs);
        const double angle = 2.0 * kPi * o.turns * t;
        const coord::Vec3 cur = start + axis * (o.length * t)
                              + b1 * (std::cos(angle) * o.radius)
                              + b2 * (std::sin(angle) * o.radius);
        renderer.addLine(prev, cur, col);
        prev = cur;
    }
    // End-cap circles (N=red at start, S=blue at end)
    const int capSegs = 24;
    for (int i = 0; i < capSegs; ++i) {
        const double a0 = 2.0 * kPi * i       / capSegs;
        const double a1 = 2.0 * kPi * (i + 1) / capSegs;
        renderer.addLine(
            start + b1*std::cos(a0)*o.radius + b2*std::sin(a0)*o.radius,
            start + b1*std::cos(a1)*o.radius + b2*std::sin(a1)*o.radius, colN);
        renderer.addLine(
            end   + b1*std::cos(a0)*o.radius + b2*std::sin(a0)*o.radius,
            end   + b1*std::cos(a1)*o.radius + b2*std::sin(a1)*o.radius, colS);
    }
}

// ── Dispatch draw for any object type ────────────────────────────────────────
void drawObjectInScene(coord::SimpleRenderer& renderer, const coord::SimObject& o,
                       float sphereScale, float planeHalf)
{
    switch (o.type) {
        case coord::ObjectType::PointCharge:
            renderer.addPoint(o.position, colorForCharge(o.charge)); break;
        case coord::ObjectType::ChargedSphere:
            drawSphereApprox(renderer, o.position,
                std::max(0.05, o.radius * sphereScale), colorForCharge(o.charge)); break;
        case coord::ObjectType::InfinitePlane:
            drawPlanePatch(renderer, o.position, o.normal, planeHalf, {1.0, 1.0, 0.2}); break;
        case coord::ObjectType::LineCharge:
            drawLineChargeViz(renderer, o, planeHalf + 2.0); break;
        case coord::ObjectType::FiniteLineCharge:
            drawFiniteLineViz(renderer, o); break;
        case coord::ObjectType::ElectricDipole:
            drawElectricDipoleViz(renderer, o); break;
        case coord::ObjectType::Magnet:
            drawMagnetViz(renderer, o, 0.3 * sphereScale); break;
        case coord::ObjectType::CurrentWire:
            drawCurrentWireViz(renderer, o); break;
        case coord::ObjectType::Solenoid:
            drawSolenoidViz(renderer, o); break;
    }
}

// ── Comprehensive field-line renderer (all 8 types) ───────────────────────────
void renderFieldLines(
    coord::SimpleRenderer& renderer,
    const coord::EMSimulation& simulation,
    FieldKind kind,
    int seedsPerObject,
    double stepSize,
    int maxSteps,
    double bounds,
    int arrowEvery,
    const coord::Vec3& eColor,
    const coord::Vec3& bColor
) {
    const coord::Vec3 color = (kind == FieldKind::Electric) ? eColor : bColor;
    const std::vector<coord::Vec3> sphereDirs = fibonacciSphere(std::max(6, seedsPerObject));

    for (const coord::SimObject& object : simulation.getObjects()) {
        if (!object.visible) continue;
        std::vector<coord::Vec3> seeds;

        switch (object.type) {
            // ----- POINT CHARGE / CHARGED SPHERE (E radial) -----
            case coord::ObjectType::PointCharge:
            case coord::ObjectType::ChargedSphere: {
                if (kind != FieldKind::Electric) break;
                if (std::abs(object.charge) < 1e-20) break;
                const double sr = (object.type == coord::ObjectType::ChargedSphere)
                    ? std::max(0.06, object.radius + 0.06) : 0.2;
                for (const coord::Vec3& d : sphereDirs)
                    seeds.push_back(object.position + d * sr);
                break;
            }
            // ----- INFINITE PLANE (E perp to plane) -----
            case coord::ObjectType::InfinitePlane: {
                if (kind != FieldKind::Electric) break;
                if (std::abs(object.surfaceChargeDensity) < 1e-20) break;
                const coord::Vec3 n = object.normal.normalized();
                coord::Vec3 t{}, b{};
                makeBasis(n, t, b);
                const int g = std::max(2, static_cast<int>(std::sqrt((double)seedsPerObject)));
                const double h = 1.6;
                for (int i = 0; i < g; ++i)
                    for (int j = 0; j < g; ++j) {
                        const double u = -h + 2.0*h*i/std::max(1,g-1);
                        const double v = -h + 2.0*h*j/std::max(1,g-1);
                        const coord::Vec3 base = object.position + t*u + b*v;
                        seeds.push_back(base + n * 0.06);
                        seeds.push_back(base - n * 0.06);
                    }
                break;
            }
            // ----- INFINITE LINE CHARGE (E radial from axis) -----
            case coord::ObjectType::LineCharge: {
                if (kind != FieldKind::Electric) break;
                if (std::abs(object.linearChargeDensity) < 1e-20) break;
                const coord::Vec3 axis = object.direction.normalized();
                coord::Vec3 b1{}, b2{};
                makeBasis(axis, b1, b2);
                const int rc = std::max(6, seedsPerObject);
                for (int ri = -2; ri <= 2; ++ri)
                    for (int i = 0; i < rc; ++i) {
                        const double a = 2.0*kPi*i/rc;
                        seeds.push_back(object.position + axis*(ri*2.5)
                            + (b1*std::cos(a) + b2*std::sin(a)) * 0.35);
                    }
                break;
            }
            // ----- FINITE LINE CHARGE -----
            case coord::ObjectType::FiniteLineCharge: {
                if (kind != FieldKind::Electric) break;
                if (std::abs(object.linearChargeDensity) < 1e-20) break;
                const coord::Vec3 axis = object.direction.normalized();
                coord::Vec3 b1{}, b2{};
                makeBasis(axis, b1, b2);
                const int rc = std::max(6, seedsPerObject/2);
                const int sp = std::max(2, seedsPerObject/rc);
                for (int si = 0; si < sp; ++si) {
                    const double t = (sp == 1) ? 0.5 :
                        static_cast<double>(si)/(sp-1);
                    const coord::Vec3 along = object.position + axis*(object.length*t);
                    for (int i = 0; i < rc; ++i) {
                        const double a = 2.0*kPi*i/rc;
                        seeds.push_back(along + (b1*std::cos(a)+b2*std::sin(a))*0.35);
                    }
                }
                break;
            }
            // ----- ELECTRIC DIPOLE (E from +q to -q outside) -----
            case coord::ObjectType::ElectricDipole: {
                if (kind != FieldKind::Electric) break;
                const coord::Vec3 axis = object.direction.normalized();
                const coord::Vec3 posP = object.position + axis*(object.separation*0.5);
                const coord::Vec3 posN = object.position - axis*(object.separation*0.5);
                for (const coord::Vec3& d : sphereDirs) {
                    seeds.push_back(posP + d * 0.2);
                    seeds.push_back(posN + d * 0.2);
                }
                break;
            }
            // ----- BAR MAGNET (B loops from N to S) -----
            case coord::ObjectType::Magnet: {
                if (kind != FieldKind::Magnetic) break;
                const coord::Vec3 axis = object.momentDir.normalized();
                const coord::Vec3 pN   = object.position + axis*(object.length*0.5);
                const coord::Vec3 pS   = object.position - axis*(object.length*0.5);
                const double sr = 0.32;
                for (const coord::Vec3& d : sphereDirs) {
                    seeds.push_back(pN + d * sr);
                    seeds.push_back(pS + d * sr);
                }
                break;
            }
            // ----- CURRENT WIRE (B concentric circles around wire) -----
            case coord::ObjectType::CurrentWire: {
                if (kind != FieldKind::Magnetic) break;
                if (std::abs(object.current) < 1e-20) break;
                const coord::Vec3 axis  = object.direction.normalized();
                coord::Vec3 b1{}, b2{};
                makeBasis(axis, b1, b2);
                // Use fewer, closer seeds: closer radius means the wire's
                // LOCAL field is stronger relative to any nearby solenoid.
                const int rc = std::max(6, seedsPerObject / 2);
                const int sp = std::max(2, seedsPerObject / rc);
                for (int si = 0; si < sp; ++si) {
                    const double t = static_cast<double>(si+1)/static_cast<double>(sp+1) - 0.5;
                    const coord::Vec3 along = object.position + axis*(object.length*t);
                    for (int i = 0; i < rc; ++i) {
                        const double a = 2.0*kPi*i/rc;
                        // 0.25 m: close enough that wire's own B dominates
                        seeds.push_back(along + (b1*std::cos(a)+b2*std::sin(a))*0.25);
                    }
                }
                break;
            }
            // ----- SOLENOID (B loops through and around coil) -----
            // NOTE: seeds are capped hard because bSolenoid is expensive
            // (turns × 48 Biot-Savart segments per sampleAt call).
            case coord::ObjectType::Solenoid: {
                if (kind != FieldKind::Magnetic) break;
                const coord::Vec3 axis  = object.direction.normalized();
                coord::Vec3 b1{}, b2{};
                makeBasis(axis, b1, b2);
                const coord::Vec3 start = object.position - axis*(object.length*0.5);
                // -- Exterior ring seeds (show field looping back outside) --
                // Hard cap: max 6 angular positions × 2 end planes = 12 seeds
                const int rExt = 6;
                for (int si = 0; si < 2; ++si) {
                    const double t   = (si == 0) ? 0.1 : 0.9;
                    const coord::Vec3 along = start + axis*(object.length*t);
                    for (int i = 0; i < rExt; ++i) {
                        const double a = 2.0*kPi*i/rExt;
                        seeds.push_back(along + (b1*std::cos(a)+b2*std::sin(a))*(object.radius*1.5));
                    }
                }
                // -- Interior axial seeds (show uniform B inside) --
                // 4 seeds just off-axis near the centre
                const int rIn = 4;
                const coord::Vec3 mid = object.position;
                for (int i = 0; i < rIn; ++i) {
                    const double a = 2.0*kPi*i/rIn;
                    seeds.push_back(mid + (b1*std::cos(a)+b2*std::sin(a))*(object.radius*0.35));
                }
                break;
            }
        }

        for (const coord::Vec3& seed : seeds) {
            const std::vector<coord::Vec3> line =
                buildLine(simulation, seed, kind, stepSize, maxSteps, bounds);
            if (line.size() < 2) continue;
            for (std::size_t i = 1; i < line.size(); ++i) {
                renderer.addLine(line[i-1], line[i], color);
                if (arrowEvery > 0 && static_cast<int>(i) % arrowEvery == 0)
                    addArrowFromSegment(renderer, line[i-1], line[i], color, stepSize * 0.9);
            }
        }
    }
}


coord::Vec3 unprojectNDC(float nx, float ny, float nz, const coord::Mat4& invVP) {
    const auto& m = invVP.m;
    float ox = m[0]*nx + m[4]*ny + m[8]*nz  + m[12];
    float oy = m[1]*nx + m[5]*ny + m[9]*nz  + m[13];
    float oz = m[2]*nx + m[6]*ny + m[10]*nz + m[14];
    float ow = m[3]*nx + m[7]*ny + m[11]*nz + m[15];
    if (std::abs(ow) > 1e-8f) { ox/=ow; oy/=ow; oz/=ow; }
    return {ox, oy, oz};
}

std::pair<coord::Vec3, coord::Vec3> rayFromMouse(
    double mouseX, double mouseY, float fw, float fh, const coord::Mat4& invVP)
{
    const float ndcX = static_cast<float>(2.0 * mouseX / fw - 1.0);
    const float ndcY = static_cast<float>(1.0 - 2.0 * mouseY / fh);
    coord::Vec3 nearP = unprojectNDC(ndcX, ndcY, -1.0f, invVP);
    coord::Vec3 farP  = unprojectNDC(ndcX, ndcY,  1.0f, invVP);
    return {nearP, (farP - nearP).normalized()};
}

// t where ray(t) = rayO + t*rayD lies on plane dot(planeN, p) = planeD
// Returns negative on miss.
double intersectRayPlane(const coord::Vec3& rayO, const coord::Vec3& rayD,
                          const coord::Vec3& planeN, double planeD)
{
    const double denom = dot(planeN, rayD);
    if (std::abs(denom) < 1e-9) return -1.0;
    return (planeD - dot(planeN, rayO)) / denom;
}

// Returns index of the closest visible object whose position is within
// `threshold` world-units of the ray, or -1.
int hitTestObjects(const coord::EMSimulation& sim,
                   const coord::Vec3& rayO, const coord::Vec3& rayD,
                   double threshold)
{
    int    best     = -1;
    double bestDist = 1e30;
    for (int i = 0; i < static_cast<int>(sim.objectCount()); ++i) {
        const coord::SimObject& o = sim.getObjects()[i];
        if (!o.visible) continue;
        const coord::Vec3 oc = o.position - rayO;
        const double      t  = dot(oc, rayD);
        if (t < 0.0) continue;
        const double d2 = (oc - rayD * t).length();
        if (d2 < threshold && d2 < bestDist) {
            bestDist = d2;
            best     = i;
        }
    }
    return best;
}

// ─── EM wave visual renderer ─────────────────────────────────────────────────
void renderEMWaves(coord::SimpleRenderer& renderer,
                   const std::vector<EMWave>& waves,
                   double simTime)
{
    for (const EMWave& wave : waves) {
        if (!wave.visible) continue;
        const coord::Vec3 kDir = coord::Vec3{wave.direction.x,
                                              wave.direction.y,
                                              wave.direction.z}.normalized();
        // Orthogonalise ePol against kDir
        coord::Vec3 ep{wave.ePol.x, wave.ePol.y, wave.ePol.z};
        ep = (ep - kDir * dot(ep, kDir));
        if (ep.length() < 1e-9) {
            const coord::Vec3 h = (std::abs(kDir.y) > 0.9)
                ? coord::Vec3{1,0,0} : coord::Vec3{0,1,0};
            ep = cross(kDir, h);
        }
        ep = ep.normalized();
        const coord::Vec3 bPol = cross(kDir, ep).normalized();

        const double k     = 2.0 * kPi / static_cast<double>(wave.wavelength);
        const double omega = 2.0 * kPi * static_cast<double>(wave.frequency);
        const double step  = 0.4;
        const int    steps = static_cast<int>(static_cast<double>(wave.displayLen) / step) + 1;

        const coord::Vec3 orig{wave.origin.x, wave.origin.y, wave.origin.z};

        // Draw propagation axis (grey)
        renderer.addLine(orig, orig + kDir * static_cast<double>(wave.displayLen), {0.35,0.35,0.35});

        for (int si = 0; si <= steps; ++si) {
            const double dist  = static_cast<double>(si) * step;
            const double phase = k * dist - omega * simTime;
            const double amp   = std::sin(phase) * static_cast<double>(wave.amplitude);
            const coord::Vec3 base = orig + kDir * dist;
            if (std::abs(amp) < 1e-4) continue;
            // E arrow (orange)
            const coord::Vec3 etip = base + ep * amp;
            renderer.addLine(base, etip, {1.0, 0.65, 0.1});
            addArrowFromSegment(renderer, base, etip, {1.0, 0.65, 0.1},
                std::abs(amp) * 0.35);
            // B arrow (cyan, same amplitude — purely visual)
            const coord::Vec3 btip = base + bPol * amp;
            renderer.addLine(base, btip, {0.3, 0.95, 1.0});
            addArrowFromSegment(renderer, base, btip, {0.3, 0.95, 1.0},
                std::abs(amp) * 0.35);
        }
    }
}

// ─── Heat-colour map (blue→cyan→green→yellow→red) ─────────────────────────────
coord::Vec3 heatColor(float t) {
    t = std::max(0.0f, std::min(1.0f, t));
    if (t < 0.25f) return {0.0, t * 4.0, 1.0};
    if (t < 0.50f) return {0.0, 1.0, 1.0 - (t - 0.25f) * 4.0};
    if (t < 0.75f) return {(t - 0.50f) * 4.0, 1.0, 0.0};
    return {1.0, 1.0 - (t - 0.75f) * 4.0, 0.0};
}

void stepTestParticles(std::vector<TestParticle>& particles,
                       const coord::EMSimulation& sim, double dt)
{
    for (TestParticle& p : particles) {
        if (!p.visible || !p.active) continue;
        const coord::FieldSample fs = sim.sampleAt(p.position);
        // F = q(E + v×B)
        const coord::Vec3 force =
            (fs.electric + cross(p.velocity, fs.magnetic)) * p.charge;
        p.velocity = p.velocity + force * (dt / p.mass);
        p.position = p.position + p.velocity * dt;
        p.trail.push_back(p.position);
        while (static_cast<int>(p.trail.size()) > p.maxTrail)
            p.trail.erase(p.trail.begin());
    }
}

void renderTestParticles(coord::SimpleRenderer& renderer,
                          const std::vector<TestParticle>& particles)
{
    for (const TestParticle& p : particles) {
        if (!p.visible) continue;
        const coord::Vec3 col{p.color[0], p.color[1], p.color[2]};
        const std::size_t tsz = p.trail.size();
        for (std::size_t i = 1; i < tsz; ++i) {
            const float fade = static_cast<float>(i) / static_cast<float>(tsz);
            renderer.addLine(p.trail[i-1], p.trail[i],
                coord::Vec3{col.x*fade, col.y*fade, col.z*fade});
        }
        renderer.addPoint(p.position, col);
    }
}

void renderHeatMap(coord::SimpleRenderer& renderer,
                   const coord::EMSimulation& sim, const HeatMap& hm)
{
    if (!hm.visible) return;
    const coord::Vec3 n = coord::Vec3{hm.normal.x, hm.normal.y, hm.normal.z}.normalized();
    coord::Vec3 b1{}, b2{};
    makeBasis(n, b1, b2);
    const int   res  = std::max(4, std::min(hm.resolution, 80));
    const double hs  = static_cast<double>(hm.size);
    // Collect magnitudes
    std::vector<float> vals(res * res);
    float mx = 0.0f;
    for (int i = 0; i < res; ++i)
        for (int j = 0; j < res; ++j) {
            const double u = -hs + 2.0*hs*i/(res-1);
            const double v = -hs + 2.0*hs*j/(res-1);
            const coord::FieldSample fs = sim.sampleAt(hm.center + b1*u + b2*v);
            const float mag = static_cast<float>(
                hm.fieldKind == 0 ? fs.electric.length() : fs.magnetic.length());
            vals[i*res+j] = mag;
            mx = std::max(mx, mag);
        }
    const float rmax  = hm.autoRange ? mx : hm.maxVal;
    const float rng   = rmax - (hm.autoRange ? 0.0f : hm.minVal) + 1e-30f;
    const float rmin  = hm.autoRange ? 0.0f : hm.minVal;
    for (int i = 0; i < res; ++i)
        for (int j = 0; j < res; ++j) {
            const double u = -hs + 2.0*hs*i/(res-1);
            const double v = -hs + 2.0*hs*j/(res-1);
            const coord::Vec3 pt = hm.center + b1*u + b2*v;
            const float t = (vals[i*res+j] - rmin) / rng;
            renderer.addPoint(pt, heatColor(t));
        }
}

void renderGaussSurface(coord::SimpleRenderer& renderer, const GaussSurface& gs)
{
    if (!gs.visible) return;

    // Colour by enclosed-charge sign
    coord::Vec3 col;
    if (std::abs(gs.qEnc) < 1e-15)
        col = {0.55, 0.55, 0.55};
    else if (gs.qEnc > 0)
        col = {1.0, 0.55, 0.1};    // orange → positive charge
    else
        col = {0.15, 0.75, 1.0};   // cyan  → negative charge

    // Three orthogonal great circles (32 segments each)
    constexpr int kSegs = 32;
    const double r = gs.radius;
    for (int ci = 0; ci < 3; ++ci) {
        for (int s = 0; s < kSegs; ++s) {
            const double a0 = 2.0*kPi* s      / kSegs;
            const double a1 = 2.0*kPi*(s + 1) / kSegs;
            coord::Vec3 p0, p1;
            if (ci == 0) {        // XZ plane (equator in world)
                p0 = {r*std::cos(a0), 0.0,           r*std::sin(a0)};
                p1 = {r*std::cos(a1), 0.0,           r*std::sin(a1)};
            } else if (ci == 1) { // XY plane
                p0 = {r*std::cos(a0), r*std::sin(a0), 0.0};
                p1 = {r*std::cos(a1), r*std::sin(a1), 0.0};
            } else {              // YZ plane
                p0 = {0.0,           r*std::cos(a0), r*std::sin(a0)};
                p1 = {0.0,           r*std::cos(a1), r*std::sin(a1)};
            }
            renderer.addLine(gs.center + p0, gs.center + p1, col);
        }
    }
}

void renderPoynting(coord::SimpleRenderer& renderer,
                    const coord::EMSimulation& sim, const PoyntingViz& pv)
{
    if (!pv.visible) return;
    constexpr double mu0 = 1.25663706212e-6;
    const coord::Vec3 n = pv.normal.normalized();
    coord::Vec3 b1{}, b2{};
    makeBasis(n, b1, b2);
    const int   res  = std::max(2, std::min(pv.resolution, 40));
    const double hs  = static_cast<double>(pv.size) * 0.5;
    const double step = (res > 1) ? (2.0 * hs / (res - 1)) : 1.0;

    // First pass: find max |S| for auto-scaling
    double maxS = 1e-30;
    std::vector<coord::Vec3> svecs(res * res);
    for (int i = 0; i < res; ++i)
        for (int j = 0; j < res; ++j) {
            const double u = -hs + step * i;
            const double v = -hs + step * j;
            const coord::Vec3 pt = pv.center + b1*u + b2*v;
            const coord::FieldSample fs = sim.sampleAt(pt);
            const coord::Vec3 S = cross(fs.electric, fs.magnetic) * (1.0 / mu0);
            svecs[i*res+j] = S;
            maxS = std::max(maxS, S.length());
        }

    const double arrowLen = step * 0.8 * static_cast<double>(pv.scale);
    const double invMax   = pv.autoScale ? (arrowLen / maxS) : (static_cast<double>(pv.scale) / maxS);

    for (int i = 0; i < res; ++i)
        for (int j = 0; j < res; ++j) {
            const double u = -hs + step * i;
            const double v = -hs + step * j;
            const coord::Vec3 base = pv.center + b1*u + b2*v;
            const coord::Vec3 S    = svecs[i*res+j];
            const double mag = S.length();
            if (mag < 1e-30) continue;
            const coord::Vec3 tip = base + S * invMax;
            // Heat colour: dim yellow at low S, bright red at high S
            const float t = static_cast<float>(mag / maxS);
            const coord::Vec3 col = {0.4 + 0.6*t, 0.9 - 0.7*t, 0.05};
            renderer.addLine(base, tip, col);
            addArrowFromSegment(renderer, base, tip, col, mag * invMax * 0.35);
        }
}

// ─── Screenshot (TGA, no dependencies) ──────────────────────────────────────────
void saveTGA(const char* filename, int w, int h) {
    std::vector<std::uint8_t> px(static_cast<std::size_t>(w * h * 3));
    glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
    FILE* f = std::fopen(filename, "wb");
    if (!f) return;
    std::uint8_t hdr[18] = {};
    hdr[2]  = 2;                                           // uncompressed true-colour
    hdr[12] = static_cast<std::uint8_t>(w & 0xff);
    hdr[13] = static_cast<std::uint8_t>(w >> 8);
    hdr[14] = static_cast<std::uint8_t>(h & 0xff);
    hdr[15] = static_cast<std::uint8_t>(h >> 8);
    hdr[16] = 24;                                          // bits per pixel
    std::fwrite(hdr, 1, 18, f);
    // glReadPixels = bottom-to-top, TGA default = bottom-to-top: they match.
    // Just swap RGB → BGR as TGA expects.
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const int i = (y * w + x) * 3;
            std::uint8_t bgr[3] = {px[i+2], px[i+1], px[i]};
            std::fwrite(bgr, 1, 3, f);
        }
    std::fclose(f);
}

} // namespace vizrt
