# Overview

**ntv** (*nano templated vectors*) is a small, header-only C++ math kit for 2D/3D vectors, matrices, and quaternions. Scalar type is a template parameter (float, double, …), and an optional NTL_HD prefix keeps the same headers usable from CUDA.  It is meant to be *used*, not studied — short headers, no framework, no dependencies beyond the standard library.

## Philosophy

**Brevity over features.** Each type lives in one `.h` file. There is little or no error checking, no virtuals, and no attempt to cover every graphics or linear-algebra edge case. If an operation is useful and fits in a few lines, it is there; if not, it is left out.

The design bias is practical geometry work — pixels, UVs, transforms, look-at, SRT — not a full Eigen-style toolkit. Prefer a clear, tiny API you can keep in your head over a large one you must look up.

Much of this page of docs is AI generated (based on my prompt), but much of the code was written back in 2019, and AI helped me clean it up and finish it. 

## Lightweight

- **Header-only** — drop `src/` on your include path and `#include` what you need.
- **No third-party deps** — optional `iostream` lives in [`ntv_io`](ntv_io.md) so the math headers stay CUDA-friendly.
- **Small surface** — a handful of types; most apps only need one or two headers.
- **Templated on scalar** — typically `float` or `double`; same code path for both.

## Flexible

Use only the pieces you want:

| Header | Role |
|--------|------|
| [`nvec2`](nvec2.md) | 2D vectors (UVs, pixels, screen space) |
| [`nvec3`](nvec3.md) | 3D vectors |
| [`nquat`](nquat.md) | Unit quaternions for 3d rotation |
| [`nmat3`](nmat3.md) | 3×3 matrices (3D linear / 2D affine) |
| [`nmat4`](nmat4.md) | 4×4 affine transforms |
| [`ntv_io`](ntv_io.md) | Optional `operator<<` for debugging |

Dependency sketch:

- `nvec2` / `nvec3` stand alone.
- `nquat` needs `nvec3`.
- `nmat3` needs `nvec2`, `nvec3`, and `nquat`.
- `nmat4` needs `nvec3` and `nmat3`.
- Neither matrix header requires the other.

**CUDA:** before including, `#define NTL_HD __host__ __device__`. It defaults to empty on the host.

**Conventions (short):** matrices are **row-major**; rotations are **right-handed**. Affine multiplies `nmat4 * nvec3` and `nmat3 * nvec2` treat the vector as a point (implicit `w = 1`) and do not divide by `w`. `nvec3 * nvec3` is a piecewise multiply, NOT a dot product.

## Docs

- [nvec2](nvec2.md) · [nvec3](nvec3.md) · [nquat](nquat.md)
- [nmat3](nmat3.md) · [nmat4](nmat4.md) · [ntv_io](ntv_io.md)

See the [README](../README.md) for build/test instructions and project origin.
