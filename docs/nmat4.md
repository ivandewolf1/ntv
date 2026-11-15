# nmat4

Row-major 4×4 matrix for affine geometric transforms. Header: [`src/nmat4.h`](../src/nmat4.h).

```cpp
#include "nmat4.h"
using ntv::nmat4;
using ntv::nvec3;
```

Depends on [`nvec3`](nvec3.md) and [`nmat3`](nmat3.md). For printing, include [`ntv_io`](ntv_io.md).

**Storage:** sixteen scalars in row-major order — index `i` is `n[i]`, element `(r, c)` is `n[r*4 + c]`. Translation lives in column 3: `(0,3)`, `(1,3)`, `(2,3)`.

**Conventions:** right-handed rotations; `M * v` is column-vector style. Affine `nmat4 * nvec3` treats the vector as a point (`w = 1`) and does **not** divide by `w`. See also [overview](overview.md).

this doc was largely generated with AI, but it did an excellent job.

---

## Constructors

### `nmat4()`

Default constructs the **identity**.  Multiplying an nvec3 by this will leave the vector unchanged.

```cpp
nmat4<double> I;           // 4×4 identity. 
```

### `nmat4(const T& s)`

Fills all sixteen elements with `s`.

```cpp
nmat4<double> Z(0);        // useful as a zero accumulator
nmat4<float>  F(1.f);      // all ones (not identity)
```

### `nmat4(const nmat3& m)`

Starts as identity, then copies the upper-left 3×3 from `m`. Translation stays zero; `m(3,3)` stays `1`.

```cpp
nmat3<double> R3;
R3.rotate(nvec3<double>(0, 1, 0), 0.4);
nmat4<double> R4(R3);      // same linear part, no translation
```

---

## Element access

(Also hosts the compound scalar / matrix add-subtract ops in the header.)

### Compound updates

| API | Meaning |
|-----|---------|
| `+=`, `-=` | Element-wise with another `nmat4` |
| `*=`, `/=` | Element-wise with a scalar |

```cpp
M += N;
M *= 2.0;
```

### `operator[]` / `operator()`

| API | Meaning |
|-----|---------|
| `m[i]` | Flat index `0…15` (row-major) |
| `m(r, c)` | Element at row `r`, column `c` |

```cpp
m(0, 3) = 10;              // translate x
double t = m[3];           // same slot
```

---

## Matrix–scalar operators

Friends returning a new matrix:

- `m * s`, `s * m`, `m / s`

```cpp
nmat4<double> A = m * 0.5;
nmat4<double> B = 2.0 * m;
```

---

## Matrix–vector operators

### `rowVMult(index, v)`

Dots row `index`’s first three elements with `v`, then adds the row’s translation term `n[index*4 + 3]`.

### `operator*(const nmat4& m, const nvec3& v)` — affine

Returns `(rowVMult(0), rowVMult(1), rowVMult(2))`. Bottom row is unused; no homogeneous divide.

```cpp
nmat4<double> T;
T.translate(nvec3<double>(1, 2, 3));
nvec3<double> p = T * nvec3<double>(4, 5, 6);  // (5, 7, 9)
```

---

## Matrix–matrix3 operators

### `operator=(const nmat3& m)`

Resets to identity, then copies the 3×3 linear block (same as the `nmat3` constructor).

### `asM3() const`

Extracts the upper-left 3×3 as an [`nmat3`](nmat3.md).

```cpp
nmat4<double> M;
M.rotate(nvec3<double>(0, 1, 0), 0.5);
nmat3<double> R = M.asM3();
M = R;                     // linear part only; translation cleared
```

---

## Matrix–matrix4 operators

| API | Meaning |
|-----|---------|
| `+`, `-` | Element-wise |
| `A * B` | Matrix product |
| `*=` | `*this = (*this) * m` (post-multiply) |

```cpp
nmat4<double> A, B;
A.translate(nvec3<double>(1, 0, 0));
B.setRotation(nvec3<double>(0, 1, 0), 0.3);
nmat4<double> C = A * B;   // apply B, then A
A *= B;
```

---

## Equality

| API | Meaning |
|-----|---------|
| `==` / `!=` | Exact equality of all sixteen elements |
| `almostEqual(m, eps)` | Per-element `fabs` ≤ `eps` |

Prefer `almostEqual` after rotations, inverses, or extract/rebuild.

```cpp
if (A.almostEqual(B, 1e-6)) { /* ... */ }
```

---

## Element access (rows / cols)

Same names as [`nmat3`](nmat3.md). Row/col helpers use the first three components (affine xyz); `setRow` / `setRows` leave each row’s `w` alone; `setCol` / `setCols` leave the bottom row alone. `getCol(3)` is translation.

| API | Meaning |
|-----|---------|
| `get(r, c)` | Const element by value |
| `setRows(a,b,c)` / `setCols(a,b,c)` | First three rows/cols as `nvec3` |
| `setRow(i, v)` / `getRow(i)` | One row’s xyz |
| `setCol(i, v)` / `getCol(i)` | One column’s xyz |
| `set(m)` | Copy all sixteen elements from `m` |

```cpp
nvec3<double> t = M.getCol(3);     // translation
M.setRow(0, nvec3<double>(1, 0, 0));
```

---

## Utility functions

### `identity()`

Sets `*this` to `I`.

### `setRotation(Axis, angle)` / `rotate(Axis, angle)`

Right-hand Rodrigues about `Axis` by `angle` (**radians**).

- `setRotation` — replaces `*this` with that rotation (identity + 3×3).
- `rotate` — post-multiplies: `*this = *this * R`.

```cpp
nmat4<double> R;
R.setRotation(nvec3<double>(0, 1, 0), M_PI / 2);
// +Z → +X, +X → −Z

nmat4<double> M;
M.translate(nvec3<double>(1, 0, 0));
M.rotate(nvec3<double>(0, 1, 0), 0.2);   // then rotate
```

### `setRotation(Rot)` / `rotate(Rot)` — XYZ Euler

`Rot` is `(rx, ry, rz)` in **radians**. Builds `R = Rx * Ry * Rz` (right-hand), matching [`extract`](#extract).

- `setRotation` — replace with that Euler rotation.
- `rotate` — post-multiply by it.

```cpp
nmat4<double> E;
E.setRotation(nvec3<double>(0.1, 0.2, 0.3));

nmat4<double> A;
A.setRotation(nvec3<double>(0, 1, 0), 0.7);
nmat4<double> B;
B.setRotation(nvec3<double>(0, 0.7, 0));
// A.almostEqual(B, 1e-6)  // axis-angle Y vs Euler Y
```

### `translate(v)`

Adds `v` into the translation column (`n[3]`, `n[7]`, `n[11]`). Does not rebuild the matrix — incremental.

```cpp
M.translate(nvec3<double>(1.2, 2.3, 3.4));
```

### `scale(v)` — column scaling

Multiplies column `c` of the upper 3×3 by `v[c]` (for each row). Leaves translation / bottom row alone.

```cpp
M.scale(nvec3<double>(2, 3, 4));
```

### `transpose()`

In-place transpose (`void`, same as `nmat3`).

### `determinant()` / `determinant2d(a,b,c,d)`

Full 4×4 determinant, plus a 2×2 minor helper on flat indices. Mostly used by inverse / internals.

### `adjoint() const`

Adjugate = transpose of the cofactor matrix. Satisfies `A * adj(A) ≈ det(A) * I`.

### `inverse() const`

`adj(A) / det(A)`. If `det == 0`, returns **identity**.

```cpp
nmat4<double> Inv = M.inverse();
// M * Inv ≈ I when M is invertible
```

### `extract(Trans, Rot, Scl)`

Decomposes an affine matrix into:

| Out | Source |
|-----|--------|
| `Scl` | Lengths of the first three columns |
| `Trans` | Column 3 (`getCol(3)`) |
| `Rot` | XYZ Euler (radians) matching `setRotation(Rot)` |

Assumes positive scales; zero or reflected scales are not handled carefully.

```cpp
nmat4<double> M;
M.setRotation(nvec3<double>(0.1, 0.2, 0.3));
M.scale(nvec3<double>(2, 3, 4));
M.translate(nvec3<double>(1, 2, 3));

nvec3<double> t, r, s;
M.extract(t, r, s);

nmat4<double> M2;
M2.setRotation(r);
M2.scale(s);
M2.translate(t);           // ~ M for well-behaved SRT
```

### `lookat(from, to)` / `lookat(from, to, up)`

Builds a **view matrix**: view-style linear part from [`nmat3::lookat`](nmat3.md) with `look = (to - from).normalized()`, and translation `t = -R * from` so `M * from ≈ 0` and `M * look_dir ≈ +Z`. Two-arg form uses `up = (0,1,0)`.

```cpp
nmat4<double> L;
L.lookat(nvec3<double>(5, 0, 0), nvec3<double>(6, 0, 1));
nvec3<double> eye = L * nvec3<double>(5, 0, 0);  // ~ (0, 0, 0)
L.lookat(from, to, nvec3<double>(0, 0, 1));       // custom up
```

---

## See also

- [overview](overview.md) · [nmat3](nmat3.md) · [nvec3](nvec3.md) · [nquat](nquat.md)
- [README](../README.md)
