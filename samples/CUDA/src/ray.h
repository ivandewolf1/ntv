#ifndef RAYH
#define RAYH
#include "nvec3f.h"

class ray
{
    public:
        __device__ ray() {}
        __device__ ray(const nvec3f& a, const nvec3f& b) { A = a; B = b; }
        __device__ nvec3f origin() const       { return A; }
        __device__ nvec3f direction() const    { return B; }
        __device__ nvec3f point_at_parameter(float t) const { return A + t*B; }

        nvec3f A;
        nvec3f B;
};

#endif // RAYH
