#ifndef NVEC3F_H
#define NVEC3F_H
// NTL_HD=__host__ __device__ is set by CMake for CUDA compiles
#include "nvec3.h"

// this sets up the nvec3f as expected by the rest of the code
using nvec3f = ntv::nvec3<float>;
using point3f = ntv::nvec3<float>;

#endif
