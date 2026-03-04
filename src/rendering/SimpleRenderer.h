#pragma once

#include <vector>

#include "math/Mat4.h"
#include "math/Vec3.h"

namespace coord {

struct LineVertex {
    float px;
    float py;
    float pz;
    float r;
    float g;
    float b;
};

class SimpleRenderer {
public:
    bool initialize();
    void shutdown();

    void beginFrame();
    void addLine(const Vec3& from, const Vec3& to, const Vec3& color);
    void addPoint(const Vec3& point, const Vec3& color);
    void render(const Mat4& viewProjection, float pointSize = 8.0f);

private:
    unsigned int program = 0;
    unsigned int vao = 0;
    unsigned int vbo = 0;

    std::vector<LineVertex> lineVertices;
    std::vector<LineVertex> pointVertices;
};

} // namespace coord
