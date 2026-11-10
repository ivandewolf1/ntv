# nvec3

Templated 3D vector — the workhorse type for positions, directions, and scales. Header: [`src/nvec3.h`](../src/nvec3.h).

```cpp
#include "nvec3.h"
using ntv::nvec3;
```

Standalone — no other ntv headers required. Used by [`nquat`](nquat.md), [`nmat3`](nmat3.md), and [`nmat4`](nmat4.md). For printing, include [`ntv_io`](ntv_io.md).

**Storage:** `n[0]` = x, `n[1]` = y, `n[2]` = z.

**Note:** `operator*` between two vectors is **Hadamard** (component-wise), **not** a dot product — use `dot` for that. See also [overview](overview.md) and [`nvec2`](nvec2.md).

---

## Constructors

### `nvec3()`

`(0, 0, 0)`.

### `nvec3(T x, T y, T z)`

Component ctor.

### `nvec3(const T s)`

Fills all three components with `s`.

```cpp
nvec3<double> a;              // (0, 0, 0)
nvec3<double> b(1.0, 2.0, 3.0);
nvec3<float>  c(1.f);         // (1, 1, 1)
```

---

## Accessors

| API | Meaning |
|-----|---------|
| `v[i]` | Component `0…2` |
| `set(x, y, z)` | Assign all three |

```cpp
v[2] = 1.0;
v.set(1.0, 0.0, 0.0);
```

---

## Compound operators

| API | Meaning |
|-----|---------|
| `+=`, `-=` | Vector add/sub |
| `*=`, `/=` (vector) | Component-wise (Hadamard) |
| `*=`, `/=` (scalar) | Scale (`/= 0` yields NaNs, same as `/`) |

```cpp
v += nvec3<double>(0, 1, 0);
v *= 2.0;
v *= nvec3<double>(1, 0.5, 0.25);   // Hadamard
```

---

## Vector–vector operators

| API | Meaning |
|-----|---------|
| unary `-` | Negate |
| `+`, `-` | Component-wise add/sub |
| `*` | **Hadamard** product — not dot |
| `/` | Component-wise divide (can yield NaNs) |

```cpp
nvec3<double> a(2, 4, 6), b(2, 2, 2);
nvec3<double> h = a * b;       // (4, 8, 12)
double d = a.dot(b);           // 24
```

---

## Vector–scalar operators

Both orders where it matters:

- `v + s`, `s + v`
- `v - s`, `s - v`
- `v * s`, `s * v`
- `v / s`, `s / v`

`v / s` and `s / v` can produce NaNs on zero.

```cpp
nvec3<double> w = 2.0 * v;
nvec3<double> u = v + 0.1;
```

---

## Equality

| API | Meaning |
|-----|---------|
| `==` / `!=` | Exact component equality |
| `almostEqual(v, eps)` | Per-component `fabs` ≤ `eps` |

```cpp
if (a.almostEqual(b, 1e-6)) { /* ... */ }
```

---

## Utility functions

### `length2()` / `length()`

Squared and Euclidean length.

### `normalize()` / `normalized()`

- `normalize()` — in-place; leaves the vector unchanged if `length2 < 1e-6`.
- `normalized()` — returns a unit copy; if nearly zero length, divides by `1` (returns a copy of self).

```cpp
nvec3<double> n = v.normalized();
v.normalize();
```

### `dot(v)`

3D dot product.

### `cross(v)`

Right-hand cross product; returns an `nvec3`.

```cpp
nvec3<double> x(1, 0, 0), y(0, 1, 0);
nvec3<double> z = x.cross(y);   // (0, 0, 1)
```

### `lerp(v, t)`

Linear interpolate: `*this + t * (v - *this)`.

```cpp
nvec3<double> p = nvec3<double>(0, 0, 0).lerp(nvec3<double>(10, 0, 0), 0.3);
// (3, 0, 0)
```

---

## With matrices and quaternions

| API | Meaning |
|-----|---------|
| [`nmat3 * nvec3`](nmat3.md) | Linear 3×3 transform |
| [`nmat4 * nvec3`](nmat4.md) | Affine 4×4 (implicit `w = 1`, no divide) |
| [`nquat * nvec3`](nquat.md) | Rotate by unit quaternion |

```cpp
nmat4<double> T;
T.translate(nvec3<double>(1, 2, 3));
nvec3<double> p = T * nvec3<double>(0, 0, 0);  // (1, 2, 3)

nquat<double> q;
q.fromAxisAngle(nvec3<double>(0, 1, 0), M_PI / 2);
nvec3<double> w = q * nvec3<double>(0, 0, 1);  // ~ (1, 0, 0)
```

---

## See also

- [overview](overview.md) · [nvec2](nvec2.md) · [nmat3](nmat3.md) · [nmat4](nmat4.md) · [nquat](nquat.md) · [ntv_io](ntv_io.md)
- [README](../README.md)
