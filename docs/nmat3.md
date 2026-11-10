# nmat3

Row-major 3×3 matrix for geometric transforms. Header: `[src/nmat3.h](../src/nmat3.h)`.

```cpp
#include "nmat3.h"
using ntv::nmat3;
using ntv::nvec3;
```

Depends on `[nvec2](nvec2.md)`, `[nvec3](nvec3.md)`, and `[nquat](nquat.md)`. For printing, include `[ntv_io](ntv_io.md)`.

**Storage:** nine scalars in row-major order — index `i` is `n[i]`, element `(r, c)` is `n[r*3 + c]`.

**Conventions:** right-handed rotations; `M * v` is column-vector style (rows of `M` dotted with `v`). See also [overview](overview.md).

this doc was largely generated with AI, but it did an excellent job.
---

## Constructors

### `nmat3()`

Default constructs the **identity**.

```cpp
nmat3<double> I;           // diag(1,1,1)
```



### `nmat3(const nvec3& a, const nvec3& b, const nvec3& c)`

Builds from three **row** vectors (`a`, `b`, `c`).

```cpp
nmat3<float> M(
  nvec3<float>(1, 0, 0),
  nvec3<float>(0, 1, 0),
  nvec3<float>(0, 0, 1));  // identity via rows
```



### `nmat3(T zz, T zo, T zt, T oz, T oo, T ot, T tz, T to, T tt)`

Nine-scalar ctor in row-major order: row0 `(zz,zo,zt)`, row1 `(oz,oo,ot)`, row2 `(tz,to,tt)`.

```cpp
nmat3<double> M(1, 2, 3, 4, 5, 6, 7, 8, 9);
//  [ 1 2 3 ]
//  [ 4 5 6 ]
//  [ 7 8 9 ]
```

---



## Element access



### `operator[]` / `operator()` / `get`

I include 3 styles of access to allow for personal preferences.


| API           | Meaning                                      |
| ------------- | -------------------------------------------- |
| `m[i]`        | Flat index `0…8` (row-major)                 |
| `m(r, c)`     | Element at row `r`, column `c`               |
| `m.get(r, c)` | Same as `m(r,c)`, const-only return by value |


```cpp
m(1, 2) = 0.5;
float x = m.get(1, 2);
m[5] = x;              // (1,2) in flat layout
```



### Rows and columns


| API                                 | Meaning                           |
| ----------------------------------- | --------------------------------- |
| `setRows(a,b,c)` / `setCols(a,b,c)` | Replace all three rows or columns |
| `setRow(i, v)` / `getRow(i)`        | One row as `nvec3`                |
| `setCol(i, v)` / `getCol(i)`        | One column as `nvec3`             |


```cpp
m.setRow(2, nvec3<double>(0, 0, 1));
nvec3<double> c0 = m.getCol(0);
```

---



## Matrix–scalar operators

Element-wise scale:

- `m *= s`, `m /= s`
- `m * s`, `s * m`, `m / s` (friends; return a new matrix)

```cpp
nmat3<double> A = m * 2.0;
nmat3<double> B = 0.5 * m;
A /= 2.0;
```

---



## Matrix–vector operators



### `operator*(const nvec3& v)` — linear 3D

Standard `M * v` (no translation term; all nine elements participate).

```cpp
nvec3<double> v(1, 0, 0);
nvec3<double> w = R * v;
```



### `operator*(const nvec2& v)` — 2D affine

Treats `v` as `(x, y, 1)`, returns `(x', y')`. Uses the first two rows; the bottom row is ignored. No `w`-divide — same affine style as `nmat4 * nvec3`. I doubt this will see much use, but... I kinda like affine matrix transforms.

```cpp
nmat3<double> T;          // identity by default
T(0, 2) = 10;             // translate x
T(1, 2) = 20;             // translate y
nvec2<double> p = T * nvec2<double>(1, 2);  // (11, 22)
```

Useful for UV / pixel transforms packed into a 3×3.

---



## Matrix–quaternion operators

Round-trip with `[nquat](nquat.md)`. Conversion assumes a **right-hand** rotation matrix matching `nquat * v`.

### `fromNquat(const nquat& q)`

Overwrites `*this` with the rotation matrix for `q` (typically unit).

### `toNquat() const`

Extracts a quaternion from the current matrix (trace / largest-diagonal branches).

```cpp
nquat<double> q;
q.fromAxisAngle(nvec3<double>(0, 1, 0), 0.4);

nmat3<double> R;
R.fromNquat(q);
nquat<double> q2 = R.toNquat();   // ~ q (up to sign)
```

`R * v` and `q * v` agree for the same rotation when `R` came from `fromNquat(q)`.

---



## Matrix–matrix operators


| API        | Meaning                               |
| ---------- | ------------------------------------- |
| `+=`, `-=` | Element-wise compound                 |
| `+`, `-`   | Element-wise binary                   |
| `A * B`    | Matrix product                        |
| `*=`       | `*this = (*this) * m` (post-multiply) |


Composition applies **on the right**: `M *= R` means “then apply `R`” in the usual column-vector reading of `M * R * v`.

```cpp
nmat3<double> A, B;
A.rotate(nvec3<double>(0, 1, 0), 0.2);
B.rotate(nvec3<double>(1, 0, 0), 0.3);
nmat3<double> C = A * B;   // apply B, then A
A *= B;                    // same as A = A * B
```

---



## Equality


| API                   | Meaning                                            |
| --------------------- | -------------------------------------------------- |
| `==` / `!=`           | Exact bitwise/scalar equality of all nine elements |
| `almostEqual(m, eps)` | `fabs` per element ≤ `eps`                         |


Prefer `almostEqual` after any trig or inverse.

```cpp
if (A.almostEqual(B, 1e-6)) { /* ... */ }
```

---



## Mutators



### `identity()`

Sets the matrix to `I`. Multiplying an identity matrix and a vector leaves the vector unchanged.

### `transpose()`

In-place transpose.

```cpp
nmat3<double> M(1, 2, 3, 4, 5, 6, 7, 8, 9);
M.transpose();
//  [ 1 4 7 ]
//  [ 2 5 8 ]
//  [ 3 6 9 ]
```

---



## Utility functions



### `rotate(Axis, angle)`

Right-hand Rodrigues rotation by `angle` (**radians**) about `Axis`. Composes as `*this = *this * R` (local / post-multiply). No-ops for near-zero angle or near-zero axis length.

```cpp
nmat3<double> R;
R.rotate(nvec3<double>(0, 1, 0), M_PI / 2);
// +Z → +X, +X → −Z
```



### `determinant()` / `determinant2d(a,b,c,d)`

`determinant()` is the 3×3 det. `determinant2d` is a 2×2 minor helper over flat indices (`n[a]*n[d] - n[c]*n[b]`); mostly internal, exposed if you need it.

### `inverse() const`

Returns the inverse via cofactors. If `det == 0`, returns **identity** (same singular policy as `nmat4`).

```cpp
nmat3<double> Inv = M.inverse();
// M * Inv ≈ I when M is invertible
```



### `lookat(look)` / `lookat(look, up)`

**View-style** linear basis: `setRows(right, up′, forward)` so forward is **row 2** and `M * look ≈ (0,0,1)`.

- One-arg form is `lookat(look, (0,1,0))`.
- If `look` and `up` are nearly parallel, a fallback up is chosen.

```cpp
nmat3<double> L;
L.lookat(nvec3<double>(1, 0, 1), nvec3<double>(0, 1, 0));
nvec3<double> look = nvec3<double>(1, 0, 1).normalized();
nvec3<double> fwd = L.getRow(2);   // ~ look
nvec3<double> z = L * look;        // ~ (0, 0, 1)
```

---



## See also

- [overview](overview.md) · [nmat4](nmat4.md) · [nquat](nquat.md) · [nvec2](nvec2.md) · [nvec3](nvec3.md)
- [README](../README.md)

