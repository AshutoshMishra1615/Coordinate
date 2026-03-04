#pragma once

#include <algorithm>
#include <array>
#include <cmath>

#include "math/Vec3.h"

namespace coord {

struct Mat4 {
    std::array<float, 16> m{};

    static Mat4 identity() {
        Mat4 result;
        result.m = {
            1.0f, 0.0f, 0.0f, 0.0f,
            0.0f, 1.0f, 0.0f, 0.0f,
            0.0f, 0.0f, 1.0f, 0.0f,
            0.0f, 0.0f, 0.0f, 1.0f
        };
        return result;
    }

    static Mat4 perspective(float fovYRadians, float aspect, float zNear, float zFar) {
        Mat4 result{};
        const float f = 1.0f / std::tan(fovYRadians * 0.5f);

        result.m = {
            f / aspect, 0.0f, 0.0f, 0.0f,
            0.0f, f, 0.0f, 0.0f,
            0.0f, 0.0f, (zFar + zNear) / (zNear - zFar), -1.0f,
            0.0f, 0.0f, (2.0f * zFar * zNear) / (zNear - zFar), 0.0f
        };
        return result;
    }

    // Orthographic projection (used when isOrtho = true)
    static Mat4 ortho(float left, float right, float bottom, float top, float zNear, float zFar) {
        Mat4 result{};
        result.m = {
            2.0f/(right-left),               0.0f,                            0.0f,                          0.0f,
            0.0f,                            2.0f/(top-bottom),               0.0f,                          0.0f,
            0.0f,                            0.0f,                           -2.0f/(zFar-zNear),             0.0f,
            -(right+left)/(right-left), -(top+bottom)/(top-bottom), -(zFar+zNear)/(zFar-zNear),  1.0f
        };
        return result;
    }

    // Gauss-Jordan 4×4 matrix inverse (used for mouse ray unprojection)
    static Mat4 inverse(const Mat4& in) {
        float a[4][8]{};
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c)
                a[r][c] = in.m[c * 4 + r];   // column-major → row-major
            a[r][4 + r] = 1.0f;
        }
        for (int col = 0; col < 4; ++col) {
            int pivot = col;
            for (int r = col + 1; r < 4; ++r)
                if (std::abs(a[r][col]) > std::abs(a[pivot][col])) pivot = r;
            for (int k = 0; k < 8; ++k) std::swap(a[col][k], a[pivot][k]);
            const float div = a[col][col];
            if (std::abs(div) < 1e-12f) return identity();
            for (int k = 0; k < 8; ++k) a[col][k] /= div;
            for (int r = 0; r < 4; ++r) {
                if (r == col) continue;
                const float f = a[r][col];
                for (int k = 0; k < 8; ++k) a[r][k] -= f * a[col][k];
            }
        }
        Mat4 result{};
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                result.m[c * 4 + r] = a[r][4 + c];
        return result;
    }

    static Mat4 lookAt(const Vec3& eye, const Vec3& center, const Vec3& up) {
        const Vec3 f = (center - eye).normalized();
        const Vec3 s = cross(f, up.normalized()).normalized();
        const Vec3 u = cross(s, f);

        Mat4 result = identity();
        result.m = {
            static_cast<float>(s.x), static_cast<float>(u.x), static_cast<float>(-f.x), 0.0f,
            static_cast<float>(s.y), static_cast<float>(u.y), static_cast<float>(-f.y), 0.0f,
            static_cast<float>(s.z), static_cast<float>(u.z), static_cast<float>(-f.z), 0.0f,
            static_cast<float>(-dot(s, eye)), static_cast<float>(-dot(u, eye)), static_cast<float>(dot(f, eye)), 1.0f
        };
        return result;
    }
};

inline Mat4 operator*(const Mat4& left, const Mat4& right) {
    Mat4 result{};
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            float value = 0.0f;
            for (int k = 0; k < 4; ++k) {
                value += left.m[k * 4 + row] * right.m[col * 4 + k];
            }
            result.m[col * 4 + row] = value;
        }
    }
    return result;
}

} 
