#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "imgui.h"
#include "backends/imgui_impl_glfw.h"
#include "backends/imgui_impl_opengl3.h"

#include "math/CoordinateTransforms.h"
#include "math/Mat4.h"
#include "rendering/SimpleRenderer.h"
#include "simulation/EMSimulation.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

double gScrollDelta = 0.0;

enum class FieldKind {
    Electric,
    Magnetic
};

void onScroll(GLFWwindow*, double, double yOffset) {
    gScrollDelta += yOffset;
}

coord::Vec3 toVec3(const float values[3]) {
    return {values[0], values[1], values[2]};
}

coord::Vec3 resolvePointFromMode(int mode, const float values[3]) {
    if (mode == 1) {
        return coord::sphericalToCartesian({values[0], values[1], values[2]});
    }
    if (mode == 2) {
        return coord::cylindricalToCartesian({values[0], values[1], values[2]});
    }
    return toVec3(values);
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
    renderer.addLine({-extent, 0.0, 0.0}, {extent, 0.0, 0.0}, {1.0, 0.2, 0.2});
    renderer.addLine({0.0, -extent, 0.0}, {0.0, extent, 0.0}, {0.2, 1.0, 0.2});
    renderer.addLine({0.0, 0.0, -extent}, {0.0, 0.0, extent}, {0.2, 0.5, 1.0});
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

// ─── EM Wave (visual plane wave) ────────────────────────────────────────────
struct EMWave {
    char   name[32]   = "Wave";
    bool   visible    = true;
    coord::Vec3 origin    {0.0, 0.0, 0.0};
    coord::Vec3 direction {1.0, 0.0, 0.0};   // propagation direction
    coord::Vec3 ePol      {0.0, 1.0, 0.0};   // E-field polarisation (perp to dir)
    float  frequency  = 0.5f;   // Hz  (visual time scale)
    float  wavelength = 4.0f;   // m   (visual spatial scale)
    float  amplitude  = 1.5f;   // arrow scale
    float  displayLen = 16.0f;  // how long to draw the wave
};

// ─── Ray-casting helpers ─────────────────────────────────────────────────────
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
                   double threshold = 1.5)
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

// ─── Test Particle ─────────────────────────────────────────────────────────────────
struct TestParticle {
    char        name[32]   = "Particle";
    bool        visible    = true;
    bool        active     = false;
    coord::Vec3 position   {};
    coord::Vec3 velocity   {};
    double      mass       = 1e-12;   // kg
    double      charge     = 1e-9;    // C
    int         maxTrail   = 400;
    float       color[3]   = {1.0f, 0.5f, 0.1f};
    std::vector<coord::Vec3> trail;
};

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

// ─── Field Heat Map (2D slice coloured by magnitude) ─────────────────────────
struct HeatMap {
    bool        visible    = false;
    coord::Vec3 center     {};
    coord::Vec3 normal     {0.0, 1.0, 0.0};
    float       size       = 8.0f;
    int         resolution = 28;
    int         fieldKind  = 0;   // 0 = |E|,  1 = |B|
    float       minVal     = 0.0f;
    float       maxVal     = 1.0f;
    bool        autoRange  = true;
};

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

// ─── Scene Save / Load ───────────────────────────────────────────────────────────
void saveScene(const char* path, const coord::EMSimulation& sim,
               const std::vector<EMWave>& waves)
{
    FILE* f = std::fopen(path, "w");
    if (!f) return;
    std::fprintf(f, "# Coordinate EM Simulator Scene v1\nVERSION 1\n");
    for (const coord::SimObject& o : sim.getObjects()) {
        std::fprintf(f, "OBJECT\n");
        std::fprintf(f, "type %d\n",    static_cast<int>(o.type));
        std::fprintf(f, "name %s\n",    o.name.c_str());
        std::fprintf(f, "visible %d\n", static_cast<int>(o.visible));
        std::fprintf(f, "pos %.10e %.10e %.10e\n",
            o.position.x,  o.position.y,  o.position.z);
        std::fprintf(f, "vel %.10e %.10e %.10e\n",
            o.velocity.x,  o.velocity.y,  o.velocity.z);
        std::fprintf(f, "dir %.10e %.10e %.10e\n",
            o.direction.x, o.direction.y, o.direction.z);
        std::fprintf(f, "nrm %.10e %.10e %.10e\n",
            o.normal.x,    o.normal.y,    o.normal.z);
        std::fprintf(f, "mdir %.10e %.10e %.10e\n",
            o.momentDir.x, o.momentDir.y, o.momentDir.z);
        std::fprintf(f, "charge %.10e\n",  o.charge);
        std::fprintf(f, "lambda %.10e\n",  o.linearChargeDensity);
        std::fprintf(f, "sigma %.10e\n",   o.surfaceChargeDensity);
        std::fprintf(f, "radius %.10e\n",  o.radius);
        std::fprintf(f, "length %.10e\n",  o.length);
        std::fprintf(f, "sep %.10e\n",     o.separation);
        std::fprintf(f, "mstr %.10e\n",    o.momentStrength);
        std::fprintf(f, "current %.10e\n", o.current);
        std::fprintf(f, "turns %d\n",      o.turns);
        std::fprintf(f, "mass %.10e\n",    o.mass);
        std::fprintf(f, "END\n");
    }
    for (const EMWave& w : waves) {
        std::fprintf(f, "WAVE\n");
        std::fprintf(f, "wname %s\n", w.name);
        std::fprintf(f, "wvis %d\n",  static_cast<int>(w.visible));
        std::fprintf(f, "worig %.6f %.6f %.6f\n",
            (float)w.origin.x, (float)w.origin.y, (float)w.origin.z);
        std::fprintf(f, "wdir %.6f %.6f %.6f\n",
            (float)w.direction.x, (float)w.direction.y, (float)w.direction.z);
        std::fprintf(f, "wpol %.6f %.6f %.6f\n",
            (float)w.ePol.x, (float)w.ePol.y, (float)w.ePol.z);
        std::fprintf(f, "wfreq %.6f\n",   w.frequency);
        std::fprintf(f, "wlen %.6f\n",    w.wavelength);
        std::fprintf(f, "wamp %.6f\n",    w.amplitude);
        std::fprintf(f, "wdisplen %.6f\n",w.displayLen);
        std::fprintf(f, "END\n");
    }
    std::fclose(f);
}

void loadScene(const char* path, coord::EMSimulation& sim,
               std::vector<EMWave>& waves)
{
    FILE* f = std::fopen(path, "r");
    if (!f) return;
    sim.clearAll(); waves.clear();

    char line[256];
    coord::SimObject curObj{};
    EMWave           curWave{};
    bool inObj = false, inWave = false;

    while (std::fgets(line, sizeof(line), f)) {
        char* nl = std::strchr(line, '\n'); if (nl) *nl = '\0';
        if (std::strncmp(line, "OBJECT", 6) == 0)
           { curObj = {}; inObj = true;  inWave = false; }
        else if (std::strncmp(line, "WAVE", 4) == 0)
           { curWave = {}; inWave = true; inObj = false; }
        else if (std::strncmp(line, "END", 3) == 0) {
            if (inObj)  { sim.addObject(curObj); inObj  = false; }
            if (inWave) { waves.push_back(curWave); inWave = false; }
        } else if (inObj) {
            double d1, d2, d3; int iv;
            if      (std::sscanf(line, "type %d",    &iv) == 1)
                curObj.type = static_cast<coord::ObjectType>(iv);
            else if (std::sscanf(line, "visible %d", &iv) == 1) curObj.visible = iv;
            else if (std::sscanf(line, "turns %d",   &iv) == 1) curObj.turns   = iv;
            else if (std::sscanf(line, "pos %lf %lf %lf",  &curObj.position.x,  &curObj.position.y,  &curObj.position.z)  == 3) {}
            else if (std::sscanf(line, "vel %lf %lf %lf",  &curObj.velocity.x,  &curObj.velocity.y,  &curObj.velocity.z)  == 3) {}
            else if (std::sscanf(line, "dir %lf %lf %lf",  &curObj.direction.x, &curObj.direction.y, &curObj.direction.z) == 3) {}
            else if (std::sscanf(line, "nrm %lf %lf %lf",  &curObj.normal.x,    &curObj.normal.y,    &curObj.normal.z)    == 3) {}
            else if (std::sscanf(line, "mdir %lf %lf %lf", &curObj.momentDir.x, &curObj.momentDir.y, &curObj.momentDir.z) == 3) {}
            else if (std::sscanf(line, "charge %lf",  &curObj.charge)               == 1) {}
            else if (std::sscanf(line, "lambda %lf",  &curObj.linearChargeDensity)  == 1) {}
            else if (std::sscanf(line, "sigma %lf",   &curObj.surfaceChargeDensity) == 1) {}
            else if (std::sscanf(line, "radius %lf",  &curObj.radius)               == 1) {}
            else if (std::sscanf(line, "length %lf",  &curObj.length)               == 1) {}
            else if (std::sscanf(line, "sep %lf",     &curObj.separation)           == 1) {}
            else if (std::sscanf(line, "mstr %lf",    &curObj.momentStrength)       == 1) {}
            else if (std::sscanf(line, "current %lf", &curObj.current)              == 1) {}
            else if (std::sscanf(line, "mass %lf",    &curObj.mass)                 == 1) {}
            else if (std::strncmp(line, "name ", 5) == 0) curObj.name = line + 5;
        } else if (inWave) {
            float fa, fb, fc; int iv;
            if      (std::sscanf(line, "wvis %d",    &iv) == 1) curWave.visible = iv;
            else if (std::sscanf(line, "worig %f %f %f", &fa,&fb,&fc)==3) curWave.origin    ={fa,fb,fc};
            else if (std::sscanf(line, "wdir %f %f %f",  &fa,&fb,&fc)==3) curWave.direction ={fa,fb,fc};
            else if (std::sscanf(line, "wpol %f %f %f",  &fa,&fb,&fc)==3) curWave.ePol      ={fa,fb,fc};
            else if (std::sscanf(line, "wfreq %f",  &fa)==1) curWave.frequency  = fa;
            else if (std::sscanf(line, "wlen %f",   &fa)==1) curWave.wavelength = fa;
            else if (std::sscanf(line, "wamp %f",   &fa)==1) curWave.amplitude  = fa;
            else if (std::sscanf(line, "wdisplen %f",&fa)==1) curWave.displayLen = fa;
            else if (std::strncmp(line, "wname ", 6) == 0)
                std::strncpy(curWave.name, line+6, 31);
        }
    }
    std::fclose(f);
}

} // namespace

int main() {
    // ── GLFW ──────────────────────────────────────────────────────────────
    if (!glfwInit()) { std::fprintf(stderr, "GLFW init failed\n"); return -1; }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    GLFWwindow* window = glfwCreateWindow(1400, 830, "Coordinate EM Simulator", nullptr, nullptr);
    if (!window) { std::fprintf(stderr, "Window creation failed\n"); glfwTerminate(); return -1; }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    glfwSetScrollCallback(window, onScroll);

    // ── GLAD ──────────────────────────────────────────────────────────────
    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
        std::fprintf(stderr, "GLAD init failed\n"); glfwTerminate(); return -1;
    }
    glEnable(GL_DEPTH_TEST);

    // ── ImGui ─────────────────────────────────────────────────────────────
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    ImGui::StyleColorsDark();

    // Custom professional dark theme
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 4.0f; style.FrameRounding = 3.0f;
    style.ScrollbarRounding = 3.0f; style.GrabRounding = 3.0f;
    style.WindowPadding = ImVec2(8,8); style.FramePadding = ImVec2(5,4);
    style.ItemSpacing  = ImVec2(6,5);  style.IndentSpacing = 14.0f;
    ImVec4* C = style.Colors;
    C[ImGuiCol_WindowBg]        = {0.09f,0.09f,0.13f,1.0f};
    C[ImGuiCol_ChildBg]         = {0.07f,0.07f,0.11f,1.0f};
    C[ImGuiCol_TitleBg]         = {0.06f,0.06f,0.10f,1.0f};
    C[ImGuiCol_TitleBgActive]   = {0.12f,0.20f,0.34f,1.0f};
    C[ImGuiCol_MenuBarBg]       = {0.08f,0.10f,0.16f,1.0f};
    C[ImGuiCol_Header]          = {0.18f,0.36f,0.60f,0.7f};
    C[ImGuiCol_HeaderHovered]   = {0.24f,0.48f,0.76f,0.85f};
    C[ImGuiCol_HeaderActive]    = {0.20f,0.42f,0.70f,1.0f};
    C[ImGuiCol_Button]          = {0.16f,0.32f,0.54f,0.9f};
    C[ImGuiCol_ButtonHovered]   = {0.24f,0.48f,0.76f,1.0f};
    C[ImGuiCol_ButtonActive]    = {0.13f,0.28f,0.48f,1.0f};
    C[ImGuiCol_Tab]             = {0.13f,0.22f,0.38f,0.9f};
    C[ImGuiCol_TabHovered]      = {0.24f,0.46f,0.74f,0.9f};
    C[ImGuiCol_TabActive]       = {0.18f,0.36f,0.60f,1.0f};
    C[ImGuiCol_FrameBg]         = {0.13f,0.13f,0.20f,1.0f};
    C[ImGuiCol_FrameBgHovered]  = {0.18f,0.18f,0.28f,1.0f};
    C[ImGuiCol_SliderGrab]      = {0.25f,0.52f,0.86f,1.0f};
    C[ImGuiCol_SliderGrabActive]= {0.34f,0.66f,1.00f,1.0f};
    C[ImGuiCol_CheckMark]       = {0.30f,0.65f,1.00f,1.0f};
    C[ImGuiCol_Separator]       = {0.22f,0.28f,0.40f,1.0f};
    C[ImGuiCol_SeparatorActive] = {0.26f,0.50f,0.80f,1.0f};
    C[ImGuiCol_ScrollbarBg]     = {0.07f,0.07f,0.11f,1.0f};
    C[ImGuiCol_ScrollbarGrab]   = {0.18f,0.32f,0.52f,1.0f};

    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    // ── Renderer ──────────────────────────────────────────────────────────
    coord::SimpleRenderer renderer;
    if (!renderer.initialize()) {
        std::fprintf(stderr, "Renderer init failed\n"); return -1;
    }

    // ── Simulation state ──────────────────────────────────────────────────
    coord::EMSimulation simulation;
    int  selectedIndex   = -1;

    // ── Camera ────────────────────────────────────────────────────────────
    float cameraYaw      = 0.7f;
    float cameraPitch    = 0.35f;
    float cameraDistance = 14.0f;
    coord::Vec3 cameraTarget{0.0, 0.0, 0.0};

    // ── Display toggles ───────────────────────────────────────────────────
    bool showObjects       = true;
    bool showAxes          = true;
    bool showElectricLines = true;
    bool showMagneticLines = true;

    // ── Field line quality ────────────────────────────────────────────────
    int   seedsPerObject = 18;
    float lineStepSize   = 0.18f;
    int   lineMaxSteps   = 100;
    float fieldBounds    = 14.0f;
    int   arrowEvery     = 8;

    // ── Object display ────────────────────────────────────────────────────
    float sphereScale   = 1.0f;
    float planeHalfSize = 2.5f;

    // ── Field probe ───────────────────────────────────────────────────────
    int   probeMode      = 0;
    float probeIn[3]    = {2.0f, 0.0f, 0.0f};
    coord::FieldSample probeSample{};
    bool  probeHasResult = false;

    // ── Object dragging (left-click + drag in viewport) ───────────────────
    bool         isDragging      = false;
    int          dragIdx         = -1;
    coord::Vec3  dragPlaneNormal {0.0, 1.0, 0.0};
    double       dragPlaneD      = 0.0;
    coord::Vec3  dragOffset      {};
    // VP matrix for current frame (populated each render, used for drag)
    coord::Mat4  currentVP       = coord::Mat4::identity();

    // ── Simulation time-stepping ──────────────────────────────────────────
    bool   isSimulating  = false;
    double simTime       = 0.0;
    double lastFrameTime = glfwGetTime();

    // ── Global coordinate display mode ────────────────────────────────────
    // 0 = Cartesian, 1 = Spherical, 2 = Cylindrical
    int coordDisplayMode = 0;

    // ── EM Waves ──────────────────────────────────────────────────────────
    std::vector<EMWave> waves;
    int   selectedWaveIndex = -1;
    bool  showWaves         = true;

    // ── Test Particles ────────────────────────────────────────────────────
    std::vector<TestParticle> testParticles;
    int  selectedParticle   = -1;
    bool showParticles      = true;

    // ── Heat Map ──────────────────────────────────────────────────────────
    HeatMap heatMap;

    // ── Physics options ───────────────────────────────────────────────────
    bool   useLorentzForces = false;

    // ── Screenshot state ──────────────────────────────────────────────────
    bool   doScreenshot     = false;
    char   scenePath[256]   = "scene.em";
    char   ssPath[128]      = "screenshot.tga";

    // ── Quick-add helper ──────────────────────────────────────────────────
    auto quickAdd = [&](coord::ObjectType type) {
        coord::SimObject o;
        o.type        = type;
        o.visible     = true;
        o.name        = std::string(coord::objectTypeName(type)) + " "
                      + std::to_string(simulation.objectCount() + 1);
        o.charge               = 1e-6;
        o.linearChargeDensity  = 1e-6;
        o.surfaceChargeDensity = 1e-6;
        o.momentStrength       = 1.0;
        o.current              = 1.0;
        o.length               = 4.0;
        o.radius               = 0.8;
        o.separation           = 0.5;
        o.turns                = 20;
        simulation.addObject(o);
        selectedIndex = static_cast<int>(simulation.objectCount()) - 1;
    };

    // Panel layout constants
    const float kLeftW   = 260.0f;
    const float kRightW  = 310.0f;
    const float kProbeH  = 108.0f;
    const float kMenuH   = 20.0f;
    const ImGuiWindowFlags kFixed =
        ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
        ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoBringToFrontOnFocus;

    // ── MAIN LOOP ─────────────────────────────────────────────────────────
    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        processMouseCamera(window, cameraYaw, cameraPitch, cameraDistance,
                           cameraTarget, io.WantCaptureMouse);

        // ── Simulation time-stepping ──────────────────────────────────────
        const double nowT = glfwGetTime();
        const double dt   = nowT - lastFrameTime;
        lastFrameTime = nowT;
        if (isSimulating) {
            simTime += dt;
            stepTestParticles(testParticles, simulation, dt);
            if (useLorentzForces)
                simulation.stepTimeWithForces(dt);
            else
                simulation.stepTime(dt);
        }

        // ── Object dragging (left-click in viewport, prev-frame VP) ──────
        if (!io.WantCaptureMouse) {
            double mx = 0, my = 0;
            glfwGetCursorPos(window, &mx, &my);
            static bool prevLeft = false;
            const bool  leftNow  =
                glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;

            if (leftNow && !prevLeft) {
                // Ray-cast with last frame's VP
                int ww = 0, wh = 0;
                glfwGetFramebufferSize(window, &ww, &wh);
                const coord::Mat4 invVP = coord::Mat4::inverse(currentVP);
                auto [rO, rD] = rayFromMouse(mx, my, (float)ww, (float)wh, invVP);
                const int hit = hitTestObjects(simulation, rO, rD, 1.5);
                if (hit >= 0) {
                    isDragging = true;
                    dragIdx    = hit;
                    coord::SimObject& obj = simulation.getObject((std::size_t)hit);
                    // Drag plane: camera-facing plane at object depth
                    const coord::Vec3 camPos{
                        cameraTarget.x + cameraDistance * std::cos(cameraPitch) * std::cos(cameraYaw),
                        cameraTarget.y + cameraDistance * std::sin(cameraPitch),
                        cameraTarget.z + cameraDistance * std::cos(cameraPitch) * std::sin(cameraYaw)
                    };
                    dragPlaneNormal = (camPos - obj.position).normalized();
                    dragPlaneD      = dot(dragPlaneNormal, obj.position);
                    const double t0 = intersectRayPlane(rO, rD, dragPlaneNormal, dragPlaneD);
                    if (t0 > 0) dragOffset = obj.position - (rO + rD * t0);
                    else        dragOffset = {};
                    selectedIndex = hit;
                }
            } else if (leftNow && isDragging && dragIdx >= 0) {
                int ww = 0, wh = 0;
                glfwGetFramebufferSize(window, &ww, &wh);
                const coord::Mat4 invVP = coord::Mat4::inverse(currentVP);
                auto [rO, rD] = rayFromMouse(mx, my, (float)ww, (float)wh, invVP);
                const double t = intersectRayPlane(rO, rD, dragPlaneNormal, dragPlaneD);
                if (t > 0)
                    simulation.getObject((std::size_t)dragIdx).position =
                        rO + rD * t + dragOffset;
            } else if (!leftNow) {
                isDragging = false;
                dragIdx    = -1;
            }
            prevLeft = leftNow;
        } else {
            isDragging = false;
            dragIdx    = -1;
        }

        int dispW = 0, dispH = 0;
        glfwGetFramebufferSize(window, &dispW, &dispH);
        const float fw = static_cast<float>(dispW);
        const float fh = static_cast<float>(dispH);
        const float panelH = fh - kMenuH - kProbeH;

        // ── MAIN MENU BAR ──────────────────────────────────────────────────
        if (ImGui::BeginMainMenuBar()) {
            if (ImGui::BeginMenu("File")) {
                ImGui::TextDisabled("Scene file:");
                ImGui::SetNextItemWidth(175);
                ImGui::InputText("##sp", scenePath, sizeof(scenePath));
                if (ImGui::MenuItem("Save Scene"))
                    saveScene(scenePath, simulation, waves);
                if (ImGui::MenuItem("Open Scene")) {
                    loadScene(scenePath, simulation, waves);
                    selectedIndex = -1; selectedWaveIndex = -1;
                }
                ImGui::Separator();
                ImGui::TextDisabled("Screenshot file:");
                ImGui::SetNextItemWidth(175);
                ImGui::InputText("##ssp", ssPath, sizeof(ssPath));
                if (ImGui::MenuItem("Export Screenshot")) doScreenshot = true;
                ImGui::Separator();
                if (ImGui::MenuItem("New Scene", "Ctrl+N")) {
                    simulation.clearAll(); selectedIndex = -1;
                    waves.clear(); selectedWaveIndex = -1;
                    testParticles.clear(); selectedParticle = -1;
                }
                ImGui::Separator();
                if (ImGui::MenuItem("Exit")) glfwSetWindowShouldClose(window, GLFW_TRUE);
                ImGui::EndMenu();
            }
            if (ImGui::BeginMenu("Objects")) {
                if (ImGui::MenuItem("Add Point Charge"))            quickAdd(coord::ObjectType::PointCharge);
                if (ImGui::MenuItem("Add Charged Sphere"))          quickAdd(coord::ObjectType::ChargedSphere);
                if (ImGui::MenuItem("Add Plane Sheet"))             quickAdd(coord::ObjectType::InfinitePlane);
                if (ImGui::MenuItem("Add Line Charge (Infinite)"))  quickAdd(coord::ObjectType::LineCharge);
                if (ImGui::MenuItem("Add Finite Line Charge"))      quickAdd(coord::ObjectType::FiniteLineCharge);
                if (ImGui::MenuItem("Add Electric Dipole"))         quickAdd(coord::ObjectType::ElectricDipole);
                if (ImGui::MenuItem("Add Bar Magnet"))              quickAdd(coord::ObjectType::Magnet);
                if (ImGui::MenuItem("Add Current Wire"))            quickAdd(coord::ObjectType::CurrentWire);
                if (ImGui::MenuItem("Add Solenoid"))                quickAdd(coord::ObjectType::Solenoid);
                ImGui::Separator();
                if (ImGui::MenuItem("Remove Selected", "Del", false, selectedIndex >= 0)) {
                    simulation.removeObject(static_cast<std::size_t>(selectedIndex));
                    selectedIndex = -1;
                }
                if (ImGui::MenuItem("Clear All")) { simulation.clearAll(); selectedIndex = -1; }
                ImGui::EndMenu();
            }
            if (ImGui::BeginMenu("View")) {
                ImGui::MenuItem("Show Objects",        nullptr, &showObjects);
                ImGui::MenuItem("Show Axes",           nullptr, &showAxes);
                ImGui::MenuItem("Show Electric Lines", nullptr, &showElectricLines);
                ImGui::MenuItem("Show Magnetic Lines", nullptr, &showMagneticLines);
                ImGui::MenuItem("Show EM Waves",       nullptr, &showWaves);
                ImGui::Separator();
                if (ImGui::MenuItem("Reset Camera"))  { cameraYaw=0.7f; cameraPitch=0.35f; cameraDistance=14.0f; cameraTarget={0,0,0}; }
                if (ImGui::MenuItem("Top View"))      { cameraYaw=0.0f; cameraPitch=1.55f; }
                if (ImGui::MenuItem("Front View"))    { cameraYaw=0.0f; cameraPitch=0.0f; }
                if (ImGui::MenuItem("Side View"))     { cameraYaw=1.57f; cameraPitch=0.0f; }
                ImGui::EndMenu();
            }
            if (ImGui::BeginMenu("Simulation")) {
                ImGui::TextColored({0.4f,0.9f,0.5f,1.0f}, "Time Simulation");
                ImGui::Text("Sim time: %.3f s", simTime);
                if (isSimulating) {
                    if (ImGui::MenuItem("Stop Simulation")) isSimulating = false;
                } else {
                    if (ImGui::MenuItem("Run Simulation"))  isSimulating = true;
                }
                if (ImGui::MenuItem("Reset Sim Time")) { simTime = 0.0; isSimulating = false; }
                ImGui::Separator();
                ImGui::MenuItem("Lorentz Forces (Objects)", nullptr, &useLorentzForces);
                ImGui::TextDisabled("Enables F=q(E+vxB) between charged objects");
                ImGui::Separator();
                ImGui::Text("Field Line Quality");
                ImGui::SetNextItemWidth(170); ImGui::SliderInt("Seeds / Object", &seedsPerObject, 4, 48);
                ImGui::SetNextItemWidth(170); ImGui::SliderFloat("Step Size",    &lineStepSize, 0.04f, 0.50f, "%.3f");
                ImGui::SetNextItemWidth(170); ImGui::SliderInt("Max Steps",      &lineMaxSteps,  20, 400);
                ImGui::SetNextItemWidth(170); ImGui::SliderFloat("Bounds (m)",   &fieldBounds,  2.0f, 50.0f);
                ImGui::SetNextItemWidth(170); ImGui::SliderInt("Arrow Spacing",  &arrowEvery,   2, 20);
                ImGui::EndMenu();
            }
            if (ImGui::BeginMenu("Help")) {
                ImGui::TextDisabled("Coordinate EM Simulator v2.0");
                ImGui::Separator();
                ImGui::TextDisabled("Right-drag  = Orbit camera");
                ImGui::TextDisabled("Middle-drag = Pan camera");
                ImGui::TextDisabled("Scroll      = Zoom in / out");
                ImGui::TextDisabled("Del key     = Remove selected");
                ImGui::EndMenu();
            }
            // Quick-add toolbar strip inside menu bar
            ImGui::Text("|");
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.12f,0.28f,0.48f,0.9f));
            if (ImGui::SmallButton("+ Point"))   quickAdd(coord::ObjectType::PointCharge);    ImGui::SameLine();
            if (ImGui::SmallButton("+ Sphere"))  quickAdd(coord::ObjectType::ChargedSphere);  ImGui::SameLine();
            if (ImGui::SmallButton("+ Plane"))   quickAdd(coord::ObjectType::InfinitePlane);  ImGui::SameLine();
            if (ImGui::SmallButton("+ InfLine")) quickAdd(coord::ObjectType::LineCharge);     ImGui::SameLine();
            if (ImGui::SmallButton("+ FinLine")) quickAdd(coord::ObjectType::FiniteLineCharge); ImGui::SameLine();
            if (ImGui::SmallButton("+ Dipole"))  quickAdd(coord::ObjectType::ElectricDipole); ImGui::SameLine();
            if (ImGui::SmallButton("+ Magnet"))  quickAdd(coord::ObjectType::Magnet);         ImGui::SameLine();
            if (ImGui::SmallButton("+ Wire"))    quickAdd(coord::ObjectType::CurrentWire);    ImGui::SameLine();
            if (ImGui::SmallButton("+ Solenoid")) quickAdd(coord::ObjectType::Solenoid);
            ImGui::PopStyleColor();
            // Simulation controls
            ImGui::SameLine(0, 16);
            if (isSimulating) {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.55f,0.12f,0.12f,0.9f));
                if (ImGui::SmallButton("  Stop  ")) isSimulating = false;
                ImGui::PopStyleColor();
            } else {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.12f,0.46f,0.22f,0.9f));
                if (ImGui::SmallButton("  Run   ")) isSimulating = true;
                ImGui::PopStyleColor();
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Reset t")) { simTime = 0.0; isSimulating = false; }
            ImGui::SameLine();
            ImGui::TextColored({0.4f,0.9f,0.5f,1.0f}, " t=%.2fs", (float)simTime);
            ImGui::EndMainMenuBar();
        }

        // ── SCENE HIERARCHY (left panel) ───────────────────────────────────
        ImGui::SetNextWindowPos(ImVec2(0.0f, kMenuH));
        ImGui::SetNextWindowSize(ImVec2(kLeftW, panelH));
        ImGui::Begin("Scene##panel", nullptr, kFixed);

        ImGui::TextColored({0.45f,0.75f,1.0f,1.0f}, "SCENE HIERARCHY");
        ImGui::TextDisabled("Right-drag: orbit  |  Wheel: zoom");
        ImGui::Separator();

        if (simulation.objectCount() == 0) {
            ImGui::TextDisabled("  (empty)");
            ImGui::TextDisabled("  Use toolbar or Objects menu");
        } else {
            ImGui::BeginChild("##objList", ImVec2(0, -38), true);
            const std::size_t cnt = simulation.objectCount();
            for (std::size_t i = 0; i < cnt; ++i) {
                coord::SimObject& obj = simulation.getObject(i);
                ImGui::PushID(static_cast<int>(i));
                // Visibility checkbox
                if (ImGui::Checkbox("##v", &obj.visible)) { /* live update */ }
                ImGui::SameLine();
                // Selectable row with type in prefix
                const bool sel = (selectedIndex == static_cast<int>(i));
                char lbl[80];
                std::snprintf(lbl, sizeof(lbl), "[%s] %s",
                    coord::objectTypeName(obj.type), obj.name.c_str());
                if (ImGui::Selectable(lbl, sel,
                        ImGuiSelectableFlags_None, ImVec2(0,0)))
                    selectedIndex = static_cast<int>(i);
                // Delete button at far right
                ImGui::SameLine(ImGui::GetContentRegionAvail().x - 14.0f);
                if (ImGui::SmallButton("X")) {
                    simulation.removeObject(i);
                    if (selectedIndex == static_cast<int>(i))      selectedIndex = -1;
                    else if (selectedIndex > static_cast<int>(i))  --selectedIndex;
                    ImGui::PopID(); break;
                }
                ImGui::PopID();
            }
            ImGui::EndChild();
        }
        if (ImGui::Button("Clear All", ImVec2(-1, 0))) {
            simulation.clearAll(); selectedIndex = -1;
        }
        ImGui::End();

        // ── INSPECTOR (right panel: Properties + Visualization tabs) ────────
        ImGui::SetNextWindowPos(ImVec2(fw - kRightW, kMenuH));
        ImGui::SetNextWindowSize(ImVec2(kRightW, panelH));
        ImGui::Begin("Inspector##panel", nullptr, kFixed);

        if (ImGui::BeginTabBar("##tabs")) {

            // ── PROPERTIES TAB ────────────────────────────────────────────
            if (ImGui::BeginTabItem("Properties")) {
                const bool valid = selectedIndex >= 0
                    && selectedIndex < static_cast<int>(simulation.objectCount());
                if (!valid) {
                    ImGui::Spacing();
                    ImGui::TextDisabled("No object selected.");
                    ImGui::TextDisabled("Click an item in the\nscene hierarchy.");
                } else {
                    coord::SimObject& o =
                        simulation.getObject(static_cast<std::size_t>(selectedIndex));

                    ImGui::TextColored({0.4f,0.9f,0.5f,1.0f},
                        "%s", coord::objectTypeName(o.type));
                    ImGui::Separator();

                    // Name
                    static char nameBuf[64] = {};
                    std::strncpy(nameBuf, o.name.c_str(), 63);
                    if (ImGui::InputText("Name##nm", nameBuf, 64))
                        o.name = nameBuf;
                    ImGui::Checkbox("Visible##vis", &o.visible);
                    ImGui::Spacing();

                    // ── Position (all types) ──────────────────────────────
                    ImGui::TextColored({0.8f,0.8f,0.3f,1.0f}, "Position");
                    // Coordinate system display selector
                    static const char* cdModes[] = {"Cartesian (x,y,z)",
                        "Spherical (r,\xce\xb8,\xcf\x86)", "Cylindrical (\xcf\x81,\xcf\x86,z)"};
                    ImGui::SetNextItemWidth(-1);
                    ImGui::Combo("##cdm", &coordDisplayMode, cdModes, 3);
                    if (coordDisplayMode == 0) {
                        float pos[3] = {(float)o.position.x,(float)o.position.y,(float)o.position.z};
                        if (ImGui::InputFloat3("x y z##pos", pos))
                            o.position = {pos[0],pos[1],pos[2]};
                    } else if (coordDisplayMode == 1) {
                        const auto sph = coord::cartesianToSpherical(o.position);
                        float sv[3] = {(float)sph.r, (float)sph.theta, (float)sph.phi};
                        if (ImGui::InputFloat3("r \xce\xb8 \xcf\x86##pos", sv)) {
                            coord::Spherical ns{sv[0], sv[1], sv[2]};
                            o.position = coord::sphericalToCartesian(ns);
                        }
                        ImGui::TextDisabled("  r=%.3f  \xce\xb8=%.2f\xc2\xb0  \xcf\x86=%.2f\xc2\xb0",
                            (float)sph.r,
                            (float)(sph.theta * 180.0 / kPi),
                            (float)(sph.phi   * 180.0 / kPi));
                    } else {
                        const auto cyl = coord::cartesianToCylindrical(o.position);
                        float cv[3] = {(float)cyl.rho, (float)cyl.phi, (float)cyl.z};
                        if (ImGui::InputFloat3("\xcf\x81 \xcf\x86 z##pos", cv)) {
                            coord::Cylindrical nc{cv[0], cv[1], cv[2]};
                            o.position = coord::cylindricalToCartesian(nc);
                        }
                        ImGui::TextDisabled("  \xcf\x81=%.3f  \xcf\x86=%.2f\xc2\xb0  z=%.3f",
                            (float)cyl.rho,
                            (float)(cyl.phi * 180.0 / kPi),
                            (float)cyl.z);
                    }

                    // ── Axis direction (line/wire/dipole) ────────────────
                    const bool hasAxis =
                        o.type == coord::ObjectType::LineCharge ||
                        o.type == coord::ObjectType::FiniteLineCharge ||
                        o.type == coord::ObjectType::ElectricDipole ||
                        o.type == coord::ObjectType::CurrentWire;
                    if (hasAxis) {
                        ImGui::TextColored({0.8f,0.8f,0.3f,1.0f}, "Axis Direction");
                        float dir[3]={(float)o.direction.x,(float)o.direction.y,(float)o.direction.z};
                        if (ImGui::InputFloat3("##dir", dir))
                            o.direction = coord::Vec3{dir[0],dir[1],dir[2]}.normalized();
                    }

                    // ── Sheet normal ─────────────────────────────────────
                    if (o.type == coord::ObjectType::InfinitePlane) {
                        ImGui::TextColored({0.8f,0.8f,0.3f,1.0f}, "Surface Normal");
                        float nrm[3]={(float)o.normal.x,(float)o.normal.y,(float)o.normal.z};
                        if (ImGui::InputFloat3("##nrm", nrm))
                            o.normal = coord::Vec3{nrm[0],nrm[1],nrm[2]}.normalized();
                    }

                    // ── Velocity (moving charge → B field) ───────────────
                    if (o.type == coord::ObjectType::PointCharge ||
                        o.type == coord::ObjectType::ChargedSphere) {
                        ImGui::TextColored({0.8f,0.8f,0.3f,1.0f}, "Velocity  (B-field source)");
                        float vel[3]={(float)o.velocity.x,(float)o.velocity.y,(float)o.velocity.z};
                        if (ImGui::InputFloat3("##vel", vel))
                            o.velocity = {vel[0],vel[1],vel[2]};
                    }

                    ImGui::Spacing();
                    ImGui::TextColored({0.8f,0.8f,0.3f,1.0f}, "Parameters");
                    ImGui::Separator();

                    // Point / sphere / dipole charge
                    if (o.type == coord::ObjectType::PointCharge   ||
                        o.type == coord::ObjectType::ChargedSphere ||
                        o.type == coord::ObjectType::ElectricDipole) {
                        float q = (float)o.charge;
                        if (ImGui::DragFloat("Charge  q (C)",&q,1e-7f,-1e-3f,1e-3f,"%.4e"))
                            o.charge = q;
                    }
                    // Sphere radius
                    if (o.type == coord::ObjectType::ChargedSphere) {
                        float r = (float)o.radius;
                        if (ImGui::DragFloat("Radius (m)", &r, 0.05f, 0.05f, 20.0f, "%.3f"))
                            o.radius = r;
                    }
                    // Plane surface charge density
                    if (o.type == coord::ObjectType::InfinitePlane) {
                        float s = (float)o.surfaceChargeDensity;
                        if (ImGui::DragFloat("σ  (C/m²)",&s,1e-7f,-1e-3f,1e-3f,"%.4e"))
                            o.surfaceChargeDensity = s;
                    }
                    // Linear charge density
                    if (o.type == coord::ObjectType::LineCharge ||
                        o.type == coord::ObjectType::FiniteLineCharge) {
                        float lam = (float)o.linearChargeDensity;
                        if (ImGui::DragFloat("λ  (C/m)", &lam,1e-7f,-1e-3f,1e-3f,"%.4e"))
                            o.linearChargeDensity = lam;
                    }
                    // Length
                    if (o.type == coord::ObjectType::FiniteLineCharge ||
                        o.type == coord::ObjectType::CurrentWire ||
                        o.type == coord::ObjectType::Magnet) {
                        float len = (float)o.length;
                        if (ImGui::DragFloat("Length (m)", &len, 0.1f, 0.1f, 100.0f, "%.2f"))
                            o.length = len;
                    }
                    // Dipole separation
                    if (o.type == coord::ObjectType::ElectricDipole) {
                        float sep = (float)o.separation;
                        if (ImGui::DragFloat("Separation (m)",&sep,0.02f,0.02f,20.0f,"%.3f"))
                            o.separation = sep;
                    }
                    // Magnetic dipole moment
                    if (o.type == coord::ObjectType::Magnet) {
                        float md[3]={(float)o.momentDir.x,(float)o.momentDir.y,(float)o.momentDir.z};
                        if (ImGui::InputFloat3("Moment dir",&md[0]))
                            o.momentDir = coord::Vec3{md[0],md[1],md[2]}.normalized();
                        float ms = (float)o.momentStrength;
                        if (ImGui::DragFloat("Moment (A·m²)",&ms,0.05f,0.0f,1e6f,"%.3f"))
                            o.momentStrength = ms;
                    }
                    // Current wire
                    if (o.type == coord::ObjectType::CurrentWire) {
                        float cur = (float)o.current;
                        if (ImGui::DragFloat("Current  I (A)",&cur,0.1f,-1e4f,1e4f,"%.2f"))
                            o.current = cur;
                    }
                    // Solenoid
                    if (o.type == coord::ObjectType::Solenoid) {
                        float cur = (float)o.current;
                        if (ImGui::DragFloat("Current  I (A)##sol",&cur,0.1f,-1e4f,1e4f,"%.2f"))
                            o.current = cur;
                        float r = (float)o.radius;
                        if (ImGui::DragFloat("Coil Radius (m)##sol",&r,0.05f,0.1f,20.0f,"%.3f"))
                            o.radius = r;
                        float len = (float)o.length;
                        if (ImGui::DragFloat("Length (m)##sol",&len,0.1f,0.1f,100.0f,"%.2f"))
                            o.length = len;
                        int t = o.turns;
                        if (ImGui::DragInt("Turns N",&t,1,2,300))
                            o.turns = t;
                    }
                    // Mass (for Lorentz force simulation)
                    if (o.type == coord::ObjectType::PointCharge ||
                        o.type == coord::ObjectType::ChargedSphere) {
                        float m = (float)o.mass;
                        if (ImGui::DragFloat("Mass (kg)##m",&m,1e-13f,1e-20f,1.0f,"%.3e"))
                            o.mass = (double)m;
                    }

                    ImGui::Spacing(); ImGui::Separator();
                    if (ImGui::Button("Duplicate", ImVec2(120,0))) {
                        coord::SimObject copy = o;
                        copy.name += " copy"; copy.position.x += 1.5;
                        simulation.addObject(copy);
                        selectedIndex = static_cast<int>(simulation.objectCount()-1);
                    }
                    ImGui::SameLine();
                    ImGui::PushStyleColor(ImGuiCol_Button,{0.5f,0.1f,0.1f,0.9f});
                    if (ImGui::Button("Delete", ImVec2(-1,0))) {
                        simulation.removeObject(static_cast<std::size_t>(selectedIndex));
                        selectedIndex = -1;
                    }
                    ImGui::PopStyleColor();
                }
                ImGui::EndTabItem();
            }

            // ── VISUALIZATION TAB ──────────────────────────────────────────
            if (ImGui::BeginTabItem("Visualization")) {
                ImGui::TextColored({0.45f,0.75f,1.0f,1.0f}, "DISPLAY");
                ImGui::Separator();
                ImGui::Checkbox("Objects",       &showObjects);  ImGui::SameLine(110);
                ImGui::Checkbox("Axes",          &showAxes);
                ImGui::Checkbox("Electric Lines",&showElectricLines); ImGui::SameLine(110);
                ImGui::Checkbox("Magnetic Lines",&showMagneticLines);
                ImGui::Spacing();
                ImGui::TextColored({0.45f,0.75f,1.0f,1.0f}, "FIELD LINES");
                ImGui::Separator();
                ImGui::SetNextItemWidth(-1); ImGui::SliderInt("Seeds / Object", &seedsPerObject, 4, 48);
                ImGui::SetNextItemWidth(-1); ImGui::SliderFloat("Step Size",   &lineStepSize, 0.04f,0.50f,"%.3f");
                ImGui::SetNextItemWidth(-1); ImGui::SliderInt("Max Steps",     &lineMaxSteps, 20, 400);
                ImGui::SetNextItemWidth(-1); ImGui::SliderFloat("Bounds (m)",  &fieldBounds,  2.0f, 50.0f);
                ImGui::SetNextItemWidth(-1); ImGui::SliderInt("Arrow Spacing", &arrowEvery,   2, 20);
                ImGui::Spacing();
                ImGui::TextColored({0.45f,0.75f,1.0f,1.0f}, "OBJECT DISPLAY");
                ImGui::Separator();
                ImGui::SetNextItemWidth(-1); ImGui::SliderFloat("Sphere Scale",    &sphereScale,   0.2f, 3.0f);
                ImGui::SetNextItemWidth(-1); ImGui::SliderFloat("Plane Half-Size", &planeHalfSize, 0.5f, 8.0f);
                ImGui::Spacing();
                ImGui::TextColored({0.45f,0.75f,1.0f,1.0f}, "FIELD HEAT MAP");
                ImGui::Separator();
                ImGui::Checkbox("Show Heat Map", &heatMap.visible);
                {
                    static const char* fk[] = {"|E| (V/m)", "|B| (T)"};
                    ImGui::SetNextItemWidth(-1);
                    ImGui::Combo("Field##hk", &heatMap.fieldKind, fk, IM_ARRAYSIZE(fk));
                }
                {
                    float cn[3]={(float)heatMap.center.x,(float)heatMap.center.y,(float)heatMap.center.z};
                    if (ImGui::InputFloat3("Center##hc", cn))
                        heatMap.center = {cn[0],cn[1],cn[2]};
                }
                {
                    float nv[3]={(float)heatMap.normal.x,(float)heatMap.normal.y,(float)heatMap.normal.z};
                    if (ImGui::InputFloat3("Normal##hn", nv))
                        heatMap.normal = coord::Vec3{nv[0],nv[1],nv[2]}.normalized();
                }
                ImGui::SetNextItemWidth(-1); ImGui::SliderFloat("Size (m)##hs",&heatMap.size,1.0f,30.0f);
                ImGui::SetNextItemWidth(-1); ImGui::SliderInt("Resolution##hr",&heatMap.resolution,4,64);
                ImGui::Checkbox("Auto-range##har",&heatMap.autoRange);
                if (!heatMap.autoRange) {
                    ImGui::SetNextItemWidth(-1); ImGui::DragFloat("Min##hmn",&heatMap.minVal,1.0f,0.0f,1e20f,"%.3e");
                    ImGui::SetNextItemWidth(-1); ImGui::DragFloat("Max##hmx",&heatMap.maxVal,1.0f,0.0f,1e20f,"%.3e");
                }
                ImGui::Spacing();
                ImGui::TextColored({0.45f,0.75f,1.0f,1.0f}, "CUSTOM BACKGROUND FIELD");
                ImGui::Separator();
                ImGui::TextDisabled("Uniform E or B added to all samples:");
                {
                    float ue[3] = {(float)simulation.uniformE.x,
                                   (float)simulation.uniformE.y,
                                   (float)simulation.uniformE.z};
                    if (ImGui::InputFloat3("E (V/m)##ue", ue))
                        simulation.uniformE = {ue[0], ue[1], ue[2]};
                }
                {
                    float ub[3] = {(float)simulation.uniformB.x,
                                   (float)simulation.uniformB.y,
                                   (float)simulation.uniformB.z};
                    if (ImGui::InputFloat3("B (T)##ub", ub))
                        simulation.uniformB = {ub[0], ub[1], ub[2]};
                }
                if (ImGui::Button("Clear Custom Field", ImVec2(-1,0))) {
                    simulation.uniformE = {}; simulation.uniformB = {};
                }
                ImGui::Spacing();
                ImGui::TextColored({0.45f,0.75f,1.0f,1.0f}, "CAMERA");
                ImGui::Separator();
                ImGui::Text("Yaw %.2f  Pitch %.2f  Dist %.1f",cameraYaw,cameraPitch,cameraDistance);
                if (ImGui::Button("Reset Camera", ImVec2(-1,0)))  { cameraYaw=0.7f; cameraPitch=0.35f; cameraDistance=14.0f; cameraTarget={0,0,0}; }
                if (ImGui::Button("Top View",   ImVec2(-1,0)))  { cameraYaw=0;    cameraPitch=1.55f;}
                if (ImGui::Button("Front View", ImVec2(-1,0)))  { cameraYaw=0;    cameraPitch=0;    }
                if (ImGui::Button("Side View",  ImVec2(-1,0)))  { cameraYaw=1.57f;cameraPitch=0;   }
                ImGui::EndTabItem();
            }

            // ── PARTICLES TAB ──────────────────────────────────────────────────
            if (ImGui::BeginTabItem("Particles")) {
                ImGui::TextColored({0.45f,0.75f,1.0f,1.0f}, "TEST PARTICLES");
                ImGui::TextDisabled("Simulate q in E+B fields");
                ImGui::Separator();
                ImGui::Checkbox("Show Particles", &showParticles);
                ImGui::SameLine();
                if (ImGui::Button("Add Particle")) {
                    TestParticle p;
                    std::snprintf(p.name, 32, "Particle %d",
                        static_cast<int>(testParticles.size()) + 1);
                    testParticles.push_back(p);
                    selectedParticle = static_cast<int>(testParticles.size()) - 1;
                }
                // Particle list
                ImGui::BeginChild("##partList", ImVec2(0, 80), true);
                for (int pi = 0; pi < static_cast<int>(testParticles.size()); ++pi) {
                    ImGui::PushID(pi);
                    ImGui::Checkbox("##pv", &testParticles[pi].visible); ImGui::SameLine();
                    const bool sel = (selectedParticle == pi);
                    if (ImGui::Selectable(testParticles[pi].name, sel))
                        selectedParticle = pi;
                    ImGui::SameLine(ImGui::GetContentRegionAvail().x - 14.0f);
                    if (ImGui::SmallButton("X")) {
                        testParticles.erase(testParticles.begin() + pi);
                        if (selectedParticle >= static_cast<int>(testParticles.size()))
                            selectedParticle = static_cast<int>(testParticles.size()) - 1;
                        ImGui::PopID(); break;
                    }
                    ImGui::PopID();
                }
                ImGui::EndChild();
                // Selected particle parameters
                if (selectedParticle >= 0 &&
                    selectedParticle < static_cast<int>(testParticles.size())) {
                    TestParticle& p = testParticles[selectedParticle];
                    ImGui::Separator();
                    ImGui::InputText("Name##pn", p.name, 32);
                    ImGui::Checkbox("Active (simulate)##pac", &p.active);
                    float pos[3]={(float)p.position.x,(float)p.position.y,(float)p.position.z};
                    if (ImGui::InputFloat3("Position##pp", pos))
                        p.position = {pos[0], pos[1], pos[2]};
                    float vel[3]={(float)p.velocity.x,(float)p.velocity.y,(float)p.velocity.z};
                    if (ImGui::InputFloat3("Velocity##pv2", vel))
                        p.velocity = {vel[0], vel[1], vel[2]};
                    float m = (float)p.mass;
                    if (ImGui::DragFloat("Mass (kg)##pm",&m,1e-14f,1e-20f,1.0f,"%.3e"))
                        p.mass = m;
                    float q = (float)p.charge;
                    if (ImGui::DragFloat("Charge (C)##pq",&q,1e-11f,-1e-3f,1e-3f,"%.4e"))
                        p.charge = q;
                    ImGui::ColorEdit3("Color##pc", p.color);
                    ImGui::DragInt("Max Trail Length##pt", &p.maxTrail, 10, 10, 2000);
                    ImGui::SameLine();
                    if (ImGui::Button("Clear Trail")) p.trail.clear();
                }
                ImGui::EndTabItem();
            }

            // ── WAVES TAB ──────────────────────────────────────────────────
            if (ImGui::BeginTabItem("Waves")) {
                ImGui::TextColored({0.45f,0.75f,1.0f,1.0f}, "EM WAVE VISUALISER");
                ImGui::TextDisabled("Animated plane waves (visual only)");
                ImGui::Separator();
                ImGui::Checkbox("Show All Waves", &showWaves);
                ImGui::SameLine();
                if (ImGui::Button("Add Wave")) {
                    EMWave w;
                    std::snprintf(w.name, 32, "Wave %d",
                        static_cast<int>(waves.size()) + 1);
                    w.origin = {0,0,0};
                    waves.push_back(w);
                    selectedWaveIndex = static_cast<int>(waves.size()) - 1;
                }
                // Wave list
                ImGui::BeginChild("##waveList", ImVec2(0, 80), true);
                for (int wi = 0; wi < static_cast<int>(waves.size()); ++wi) {
                    ImGui::PushID(wi);
                    ImGui::Checkbox("##wv", &waves[wi].visible); ImGui::SameLine();
                    const bool sel = (selectedWaveIndex == wi);
                    if (ImGui::Selectable(waves[wi].name, sel))
                        selectedWaveIndex = wi;
                    ImGui::SameLine(ImGui::GetContentRegionAvail().x - 14.0f);
                    if (ImGui::SmallButton("X")) {
                        waves.erase(waves.begin() + wi);
                        if (selectedWaveIndex >= static_cast<int>(waves.size()))
                            selectedWaveIndex = static_cast<int>(waves.size()) - 1;
                        ImGui::PopID(); break;
                    }
                    ImGui::PopID();
                }
                ImGui::EndChild();
                // Selected wave parameters
                if (selectedWaveIndex >= 0 &&
                    selectedWaveIndex < static_cast<int>(waves.size())) {
                    EMWave& w = waves[selectedWaveIndex];
                    ImGui::Separator();
                    ImGui::InputText("Name##wn", w.name, 32);
                    float orig[3] = {(float)w.origin.x,(float)w.origin.y,(float)w.origin.z};
                    if (ImGui::InputFloat3("Origin##wo", orig))
                        w.origin = {orig[0],orig[1],orig[2]};
                    float dir[3] = {(float)w.direction.x,(float)w.direction.y,(float)w.direction.z};
                    if (ImGui::InputFloat3("Direction##wd", dir))
                        w.direction = coord::Vec3{dir[0],dir[1],dir[2]}.normalized();
                    float ep[3] = {(float)w.ePol.x,(float)w.ePol.y,(float)w.ePol.z};
                    if (ImGui::InputFloat3("E Polariz.##wp", ep))
                        w.ePol = coord::Vec3{ep[0],ep[1],ep[2]}.normalized();
                    ImGui::DragFloat("Frequency (Hz)##wf", &w.frequency, 0.01f, 0.01f, 10.0f, "%.2f");
                    ImGui::DragFloat("Wavelength (m)##wl", &w.wavelength, 0.1f, 0.5f, 30.0f, "%.2f");
                    ImGui::DragFloat("Amplitude##wa",     &w.amplitude,  0.05f, 0.1f, 5.0f, "%.2f");
                    ImGui::DragFloat("Display Len (m)##wdl",&w.displayLen,0.5f,2.0f,40.0f,"%.1f");
                }
                ImGui::EndTabItem();
            }

            ImGui::EndTabBar();
        }
        ImGui::End();

        // ── FIELD PROBE (bottom strip) ─────────────────────────────────────
        ImGui::SetNextWindowPos(ImVec2(0.0f, fh - kProbeH));
        ImGui::SetNextWindowSize(ImVec2(fw, kProbeH));
        ImGui::Begin("Field Probe##panel", nullptr,
            kFixed | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoTitleBar);

        ImGui::TextColored({0.45f,0.75f,1.0f,1.0f}, "FIELD PROBE");
        ImGui::SameLine(115);
        static const char* cModes[] = {
            "Cartesian (x,y,z)", "Spherical (r,\xce\xb8,\xcf\x86)", "Cylindrical (\xcf\x81,\xcf\x86,z)"
        };
        ImGui::SetNextItemWidth(210);
        ImGui::Combo("##pm", &probeMode, cModes, IM_ARRAYSIZE(cModes));
        ImGui::SameLine();
        const char* L0 = probeMode==0?"x":(probeMode==1?"r"  :"\xcf\x81");
        const char* L1 = probeMode==0?"y":(probeMode==1?"\xce\xb8":"\xcf\x86");
        const char* L2 = probeMode==0?"z":(probeMode==1?"\xcf\x86":"z");
        ImGui::Text("%s",L0); ImGui::SameLine(); ImGui::SetNextItemWidth(68);
        ImGui::InputFloat("##p0",&probeIn[0],0,0,"%.3f"); ImGui::SameLine();
        ImGui::Text("%s",L1); ImGui::SameLine(); ImGui::SetNextItemWidth(68);
        ImGui::InputFloat("##p1",&probeIn[1],0,0,"%.3f"); ImGui::SameLine();
        ImGui::Text("%s",L2); ImGui::SameLine(); ImGui::SetNextItemWidth(68);
        ImGui::InputFloat("##p2",&probeIn[2],0,0,"%.3f"); ImGui::SameLine();
        if (ImGui::Button("Compute##pr")) {
            const coord::Vec3 pt = resolvePointFromMode(probeMode, probeIn);
            probeSample  = simulation.sampleAt(pt);
            probeHasResult = true;
        }

        // Coordinate conversion
        {
            const coord::Vec3 pt = resolvePointFromMode(probeMode, probeIn);
            const auto sph = coord::cartesianToSpherical(pt);
            const auto cyl = coord::cartesianToCylindrical(pt);
            ImGui::Text(
                "Cart: (%.3f, %.3f, %.3f)   "
                "Sph: r=%.3f \xce\xb8=%.3f \xcf\x86=%.3f   "
                "Cyl: \xcf\x81=%.3f \xcf\x86=%.3f z=%.3f",
                pt.x, pt.y, pt.z,
                sph.r, sph.theta, sph.phi,
                cyl.rho, cyl.phi, cyl.z);
        }
        if (probeHasResult) {
            ImGui::TextColored({1.0f,0.65f,0.15f,1.0f},
                "E: (%.4e, %.4e, %.4e)   |E|= %.4e V/m",
                probeSample.electric.x, probeSample.electric.y, probeSample.electric.z,
                probeSample.electric.length());
            ImGui::SameLine(0, 20);
            ImGui::TextColored({0.3f,0.9f,1.0f,1.0f},
                "B: (%.4e, %.4e, %.4e)   |B|= %.4e T",
                probeSample.magnetic.x, probeSample.magnetic.y, probeSample.magnetic.z,
                probeSample.magnetic.length());
        } else {
            ImGui::TextDisabled("(press Compute to evaluate E and B at the probe point)");
        }
        ImGui::End();

        // ── 3D RENDER PASS ─────────────────────────────────────────────────
        ImGui::Render();
        glViewport(0, 0, dispW, dispH);
        glClearColor(0.055f, 0.055f, 0.085f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        const float aspect = dispH > 0
            ? static_cast<float>(dispW) / static_cast<float>(dispH) : 1.0f;
        cameraDistance = std::clamp(cameraDistance, 0.5f, 400.0f);

        const coord::Vec3 eye {
            cameraTarget.x + cameraDistance * std::cos(cameraPitch) * std::cos(cameraYaw),
            cameraTarget.y + cameraDistance * std::sin(cameraPitch),
            cameraTarget.z + cameraDistance * std::cos(cameraPitch) * std::sin(cameraYaw)
        };
        const coord::Mat4 proj = coord::Mat4::perspective(
            45.0f * 3.14159265f / 180.0f, aspect, 0.01f, 500.0f);
        const coord::Mat4 viewMat = coord::Mat4::lookAt(eye, cameraTarget, {0,1,0});
        const coord::Mat4 vp = proj * viewMat;
        currentVP = vp;   // save for next-frame drag ray-casting

        renderer.beginFrame();
        if (showAxes) drawAxes(renderer, 6.0);

        if (showObjects)
            for (const coord::SimObject& o : simulation.getObjects())
                if (o.visible)
                    drawObjectInScene(renderer, o, sphereScale, planeHalfSize);

        if (showElectricLines)
            renderFieldLines(renderer, simulation, FieldKind::Electric,
                seedsPerObject, lineStepSize, lineMaxSteps, fieldBounds, arrowEvery,
                {1.0,0.65,0.1}, {1.0,0.65,0.1});

        if (showMagneticLines)
            renderFieldLines(renderer, simulation, FieldKind::Magnetic,
                seedsPerObject, lineStepSize, lineMaxSteps, fieldBounds, arrowEvery,
                {0.3,0.95,1.0}, {0.3,0.95,1.0});

        if (showWaves)
            renderEMWaves(renderer, waves, simTime);

        if (heatMap.visible)
            renderHeatMap(renderer, simulation, heatMap);

        if (showParticles)
            renderTestParticles(renderer, testParticles);

        renderer.render(vp, 10.0f);

        glDisable(GL_DEPTH_TEST);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glEnable(GL_DEPTH_TEST);

        // Screenshot (captured after all rendering, before swap)
        if (doScreenshot) {
            doScreenshot = false;
            saveTGA(ssPath, dispW, dispH);
            std::fprintf(stderr, "Screenshot saved: %s\n", ssPath);
        }

        glfwSwapBuffers(window);
    }

    // ── Shutdown ───────────────────────────────────────────────────────────
    renderer.shutdown();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}