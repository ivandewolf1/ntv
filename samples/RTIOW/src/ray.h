#ifndef RAY_H
#define RAY_H

#include "nvec3d.h"

class ray {
  public:
    ray() {}

    ray(const point3d& origin, const nvec3d& direction) : orig(origin), dir(direction) {}

    const point3d& origin() const  { return orig; }
    const nvec3d& direction() const { return dir; }

    point3d at(double t) const {
        return orig + t*dir;
    }

  private:
    point3d orig;
    nvec3d dir;
};

#endif