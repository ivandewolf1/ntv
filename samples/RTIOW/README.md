# RTIOW — Ray Tracing in One Weekend (ntv sample)

A C++17 port of the final scene from  
*[Ray Tracing in One Weekend](https://raytracing.github.io/books/RayTracingInOneWeekend.html)*  
that uses **ntv** (`ntv::nvec3`) instead of the book’s hand-rolled `vec3`.  
Most of this .md file was generated with ai.,  most of the source code was generated with ctrl-c ctrl-v. 

The structure of the book’s code is preserved (camera, materials, spheres,
hittables, intervals). The interesting part is how the math layer is swapped
onto ntv with only thin adapters.

![Final scene render](sample.jpg)

## Citation

This sample is based on:

> Peter Shirley, Trevor David Black, Steve Hollasch.
> *[Ray Tracing in One Weekend](https://raytracing.github.io/books/RayTracingInOneWeekend.html)*.
> [RayTracing/raytracing.github.io](https://github.com/RayTracing/raytracing.github.io)

The original amazing project is dedicated to the public domain under
[CC0 1.0 Universal](https://creativecommons.org/publicdomain/zero/1.0/).
if you haven't, you really should go walk through this course.

OpenEXR output uses a tiny tiled writer adapted from Chris Kulla’s
[nanoexr](https://gist.github.com/fpsunflower/e5c99116ff94114d1cbe)
gist (`src/nanoexr.h`). Thank you, Chris.

> Chris Kulla.
> [Tiny OpenEXR output (nanoexr)](https://gist.github.com/fpsunflower/e5c99116ff94114d1cbe).



## Build & run

```bash
cd samples/RTIOW
mkdir -p build && cd build
cmake ..
cmake --build .
./rtiow
```

Output is written to `build/test.exr` (OpenEXR via `nanoexr.h`).

Default settings in `main.cc` are the book’s final-scene values (1200×675,
500 samples, depth 50, shallow DOF). Expect a long render, 
it took nearly 5 hours to render on my laptop.

## Layout


| File                                     | Role                                               |
| ---------------------------------------- | -------------------------------------------------- |
| `src/main.cc`                            | Final random sphere scene + camera setup           |
| `src/camera.h`                           | Camera, sampling, recursive `ray_color`, EXR write |
| `src/material.h`                         | Lambertian / metal / dielectric                    |
| `src/sphere.h`, `hittable*.h`            | Geometry + hit list                                |
| `src/ray.h`, `interval.h`, `rtweekend.h` | Book utilities                                     |
| `src/nvec3d.h`                           | ntv aliases + RTIOW-only vector helpers            |
| `src/color.h`                            | `color` alias + linear buffer write                |
| `src/nanoexr.h`                          | Minimal tiled OpenEXR writer (Chris Kulla)         |
| `sample.jpg`                             | Completed final-scene render                       |




## Differences from the book (ntv usage)



### Vector type

The book defines its own `vec3` / `point3` / `color` with free functions
(`dot`, `cross`, `unit_vector`, …).

Here those types are aliases onto ntv:

```cpp
using nvec3d  = ntv::nvec3<double>;
using point3d = ntv::nvec3<double>;
using color   = nvec3d;
```

(`src/nvec3d.h`, `src/color.h`)

### API mapping


| Book                      | This sample (ntv)                          |
| ------------------------- | ------------------------------------------ |
| `v.x()` / `.y()` / `.z()` | `v[0]` / `v[1]` / `v[2]`                   |
| `dot(u, v)`               | `u.dot(v)`                                 |
| `cross(u, v)`             | `u.cross(v)`                               |
| `unit_vector(v)`          | `v.normalized()`                           |
| `v.length_squared()`      | `v.length2()`                              |
| `v * u` (Hadamard)        | same — ntv’s `operator*` is component-wise |


No derived `vec3` wrapper is used. Inheriting from `nvec3` to re-add book-style
accessors is awkward because arithmetic operators return `nvec3`, not the
derived type.

### Helpers that are not available on ntv

Random vectors, `near_zero`, `reflect`, and `refract` are sample-local free
functions in `nvec3d.h`. They depend on RTIOW’s `random_double` and are implemented in the .h specificcally for this project.

### Output format

The book writes gamma-corrected PPM to stdout. This sample:

- accumulates into a linear `float` RGB buffer
- **does not** apply gamma (OpenEXR expects linear)
- writes `build/test.exr` through `nanoexr.h`

`linear_to_gamma` remains in `color.h` if you want a display-referred path later.

**Why OpenEXR?** PPM is fine for the book’s teaching loop, but EXR keeps the
render in linear HDR float, so bright speculars and glass aren’t crushed into
8-bit display space. You can view, grade, or convert later without re-rendering.
That’s a nice-to-have for a sample meant to show ntv in a real graphics pipeline.

**Why** `nanoexr.h`**?** Full OpenEXR is a heavy dependency for a small header-only
math demo. Christopher Kulla’s tiny tiled writer
([nanoexr](https://gist.github.com/fpsunflower/e5c99116ff94114d1cbe))
is a single short header: drop it in, pass a float RGB buffer, done. Thank you,
Christopher Kulla — it’s a perfect fit for this sample.

### Other small deltas

- Progress is reported as even milestones (`10%` … `100%`) while scanlines finish,
instead of the book’s stderr sweep.
- CMake builds a standalone `rtiow` target with includes for `src/` and
`../../src` (ntv headers).



## License

- **Book / original RTIOW sources:** CC0 1.0
- `nanoexr.h` **(Chris Kulla):** originally published without a clear license on
[gist](https://gist.github.com/fpsunflower/e5c99116ff94114d1cbe); permission for
use in this project is being confirmed with the author
- **ntv and this sample’s adaptations:** same MIT license as the rest of the
repository

