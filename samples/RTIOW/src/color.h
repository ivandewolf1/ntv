#ifndef COLOR_H
#define COLOR_H

#include "nvec3d.h"

using color = nvec3d;

inline double linear_to_gamma(double linear_component) {
    if (linear_component > 0)
        return std::sqrt(linear_component);

    return 0;
}

void write_color(float* image, int width, int x, int y, const color& pixel_color) {
    auto* p = &image[3 * (y * width + x)];
    // we do NOT gamma for openEXR, it expects linear color.
    p[0] = pixel_color[0];
    p[1] = pixel_color[1];
    p[2] = pixel_color[2];
}

#endif
