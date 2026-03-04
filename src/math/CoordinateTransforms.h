#pragma once

#include "math/Vec3.h"

namespace coord {

struct Spherical {
    double r = 0.0;
    double theta = 0.0;
    double phi = 0.0;
};

struct Cylindrical {
    double rho = 0.0;
    double phi = 0.0;
    double z = 0.0;
};

Spherical cartesianToSpherical(const Vec3& cartesian);
Vec3 sphericalToCartesian(const Spherical& spherical);

Cylindrical cartesianToCylindrical(const Vec3& cartesian);
Vec3 cylindricalToCartesian(const Cylindrical& cylindrical);

} // namespace coord
