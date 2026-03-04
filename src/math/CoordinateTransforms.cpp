#include "math/CoordinateTransforms.h"

#include <algorithm>
#include <cmath>

namespace coord {

namespace {
constexpr double kEpsilon = 1e-12;
}

Spherical cartesianToSpherical(const Vec3& cartesian) {
    Spherical result{};
    result.r = cartesian.length();

    if (result.r < kEpsilon) {
        return result;
    }

    const double cosTheta = std::clamp(cartesian.z / result.r, -1.0, 1.0);
    result.theta = std::acos(cosTheta);
    result.phi = std::atan2(cartesian.y, cartesian.x);
    return result;
}

Vec3 sphericalToCartesian(const Spherical& spherical) {
    const double sinTheta = std::sin(spherical.theta);
    const double cosTheta = std::cos(spherical.theta);
    const double cosPhi = std::cos(spherical.phi);
    const double sinPhi = std::sin(spherical.phi);

    return {
        spherical.r * sinTheta * cosPhi,
        spherical.r * sinTheta * sinPhi,
        spherical.r * cosTheta
    };
}

Cylindrical cartesianToCylindrical(const Vec3& cartesian) {
    Cylindrical result{};
    result.rho = std::sqrt(cartesian.x * cartesian.x + cartesian.y * cartesian.y);
    result.phi = std::atan2(cartesian.y, cartesian.x);
    result.z = cartesian.z;
    return result;
}

Vec3 cylindricalToCartesian(const Cylindrical& cylindrical) {
    return {
        cylindrical.rho * std::cos(cylindrical.phi),
        cylindrical.rho * std::sin(cylindrical.phi),
        cylindrical.z
    };
}

} // namespace coord
