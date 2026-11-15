#ifndef NVEC3D_H
#define NVEC3D_H
#include "nvec3.h"
// this sets up the nvec3d as expected by the rest of the code
using nvec3d = ntv::nvec3<double>;
using point3d = ntv::nvec3<double>;

inline bool near_zero_nvec3d(const nvec3d& v) {
    // Return true if the vector is close to zero in all dimensions.
    auto s = 1e-8;
    return (std::fabs(v[0]) < s) && (std::fabs(v[1]) < s) && (std::fabs(v[2]) < s);
}

inline nvec3d random_nvec3d() {
    return nvec3d(random_double(), random_double(), random_double());
}

inline nvec3d random_nvec3d(double min, double max) {
    return nvec3d(random_double(min,max), random_double(min,max), random_double(min,max));
}

inline nvec3d random_unit_nvec3d() {
    while (true) {
        auto p = random_nvec3d(-1,1);
        auto lensq = p.length2();
        if (1e-160 < lensq && lensq <= 1)
            return p / sqrt(lensq);
    }
}

inline nvec3d random_on_hemisphere(const nvec3d& normal) {
    nvec3d on_unit_sphere = random_unit_nvec3d();
    if (on_unit_sphere.dot(normal) > 0.0) // In the same hemisphere as the normal
        return on_unit_sphere;
    else
        return -on_unit_sphere;
}

inline nvec3d random_in_unit_disk() {
    while (true) {
        auto p = nvec3d(random_double(-1,1), random_double(-1,1), 0);
        if (p.length2() < 1)
            return p;
    }
}


inline nvec3d reflect(const nvec3d& v, const nvec3d& n) {
    return v - 2 * v.dot(n) * n;
}

inline nvec3d refract(const nvec3d& uv, const nvec3d& n, double etai_over_etat) {
    auto cos_theta = std::fmin(-uv.dot(n), 1.0);
    nvec3d r_out_perp =  etai_over_etat * (uv + cos_theta*n);
    nvec3d r_out_parallel = -std::sqrt(std::fabs(1.0 - r_out_perp.length2())) * n;
    return r_out_perp + r_out_parallel;
}

#endif
