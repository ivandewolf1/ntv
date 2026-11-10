# nvec2

Templated 2D vector for UVs, pixels, and screen-space work. Header: [`src/nvec2.h`](../src/nvec2.h).

```cpp
#include "nvec2.h"
using ntv::nvec2;
```

Standalone — no other ntv headers required. For printing, include [`ntv_io`](ntv_io.md). Affine 2D transforms use [`nmat3 * nvec2`](nmat3.md).

**Storage:** `n[0]` = x, `n[1]` = y.

**Note:** There is no `cross`. `operator*` between two vectors is **Hadamard** (component-wise), not a dot product — use `dot` for that. See also [overview](overview.md).

---

## Constructors

### `nvec2()`

`(0, 0)`.

### `nvec2(T x, T y)`

Component ctor.

### `nvec2(const T s)`

Fills both components with `s`.

```cpp
nvec2<double> a;           // (0, 0)
nvec2<double> b(1.5, 2.5);
nvec2<float>  c(3.f);      // (3, 3)
```

---

## Accessors

| API | Meaning |
|-----|---------|
| `v[i]` | Component `0` or `1` |
| `set(x, y)` | Assign both components |

```cpp
v[0] = 10;
v.set(1.0, 2.0);
```

---

## Compound operators

| API | Meaning |
|-----|---------|
| `+=`, `-=` | Vector add/sub |
| `*=`, `/=` (vector) | Component-wise (Hadamard) |
| `*=`, `/=` (scalar) | Scale (`/= 0` yields NaNs, same as `/`) |

```cpp
v += nvec2<double>(1, 0);
v *= 2.0;
v *= nvec2<double>(0.5, 0.25);   // Hadamard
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
nvec2<double> a(2, 4), b(2, 2);
nvec2<double> h = a * b;       // (4, 8)
double d = a.dot(b);           // 12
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
nvec2<double> w = 2.0 * v;
nvec2<double> u = v + 0.1;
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
nvec2<double> n = v.normalized();
v.normalize();
```

### `dot(v)`

2D dot product.

### `lerp(v, t)`

Linear interpolate: `*this + t * (v - *this)`.

```cpp
nvec2<double> p = nvec2<double>(0, 0).lerp(nvec2<double>(10, 0), 0.3);
// (3, 0)
```

---

## With matrices

[`nmat3`](nmat3.md) provides 2D affine multiply: `M * nvec2` treats the vector as `(x, y, 1)` and returns `(x', y')` (no w-divide).

```cpp
nmat3<double> T;
T(0, 2) = 10;
T(1, 2) = 20;
nvec2<double> p = T * nvec2<double>(1, 2);  // (11, 22)
```

There is no `nmat4 * nvec2` or `nquat * nvec2`.

---

## See also

- [overview](overview.md) · [nvec3](nvec3.md) · [nmat3](nmat3.md) · [ntv_io](ntv_io.md)
- [README](../README.md)
