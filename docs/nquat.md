# nquat

Templated quaternion for 3D rotations. Header: [`src/nquat.h`](../src/nquat.h).

```cpp
#include "nquat.h"
using ntv::nquat;
using ntv::nvec3;
```

Depends on [`nvec3`](nvec3.md). For printing, include [`ntv_io`](ntv_io.md). Convert to/from matrices via [`nmat3::fromNquat` / `toNquat`](nmat3.md).

**Storage:** `n[0], n[1], n[2]` = imaginary (i, j, k); `n[3]` = real (scalar). Same order as MathFu-style layouts.

**Conventions:** right-handed. `q * v` rotates a vector (assumes a **unit** quaternion). `qA * qB` composes rotations so `(qA * qB) * v == qA * (qB * v)`. See also [overview](overview.md).

this doc was largely generated with AI, but it did an excellent job.

---

## Constructors

### `nquat()`

Default constructs the **identity** `(0, 0, 0, 1)`.

```cpp
nquat<double> q;           // no rotation
```

### `nquat(T i, T j, T k, T r)`

Components in imaginary-then-real order.

```cpp
nquat<float> q(0.f, 0.f, 0.f, 1.f);
```

### `nquat(T r, nvec3& ijk)`

Real first, then imag vector (`const nvec3&`).

```cpp
nquat<double> q(0.4, nvec3<double>(0.1, 0.2, 0.3));
```

---

## Element access

| API | Meaning |
|-----|---------|
| `q[i]` | Flat access: `0…2` imag, `3` real |
| `set(r, ijk)` | Set real + imag vector |
| `real()` | Scalar part `n[3]` |
| `imag()` | Vector part as `nvec3` |

```cpp
q.set(1.0, nvec3<double>(0, 0, 0));
double w = q.real();
nvec3<double> xyz = q.imag();
```

---

## Mutators

### `operator*=(s)`

Scales all four components by `s`.

### `identity()`

Sets `(0, 0, 0, 1)`.

### `normalize()`

In-place unit length. If `length2 < 1e-12`, leaves the quaternion unchanged (no NaNs).

### `fromAxisAngle(axis, angle)`

Sets `*this` to a right-hand rotation about `axis` by `angle` (**radians**), then normalizes.

```cpp
nquat<double> q;
q.fromAxisAngle(nvec3<double>(0, 1, 0), M_PI / 2);
// +Z → +X, +X → −Z
```

---

## Builders

### `normalized() const`

Returns a unit copy via `normalize()` (near-zero input returned unchanged).

### `conjugate() const`

Returns `(-i, -j, -k, r)`. Always valid as a conjugate; for a **unit** quaternion this is also the inverse rotation.

```cpp
nquat<double> qc = q.conjugate();
```

---

## Quaternion–vector operator

### `operator*(const nvec3& v) const`

Rotates `v` by this quaternion. Assumes unit length.

```cpp
nvec3<double> w = q * nvec3<double>(0, 0, 1);
```

---

## Quaternion–quaternion operator

### `operator*(qA, qB)`

Hamilton product. Apply `qB` first, then `qA`, when rotating vectors:

```cpp
nquat<double> a, b;
a.fromAxisAngle(nvec3<double>(1, 0, 0), 0.3);
b.fromAxisAngle(nvec3<double>(0, 1, 0), 0.4);

nvec3<double> v(1, 2, 3);
nvec3<double> u1 = (a * b) * v;
nvec3<double> u2 = a * (b * v);   // same
```

---

## Utility functions

### `length2()` / `length()`

Squared and Euclidean length of the 4-tuple.

### `dot(qB)`

4D dot product (`real` + `imag` dots). Used by slerp for the shortest-arc test.

### `almostEqual(q, eps)`

Per-component `fabs` ≤ `eps`. Prefer this over exact equality after normalize / slerp.

```cpp
if (q.almostEqual(q2, 1e-6)) { /* ... */ }
```

### `toAxisAngle(axis, angle)`

Writes a unit axis and angle in **radians**. Flips sign so `real ≥ 0` when choosing the representative. Near-identity → `axis = (1,0,0)`, `angle = 0`.

```cpp
nvec3<double> axis;
double angle;
q.toAxisAngle(axis, angle);
```

### `scaleAngle(s) const`

Extracts axis/angle, returns a new quat with angle multiplied by `s` (same axis). Handy for partial turns and as a slerp building block.

```cpp
nquat<double> half = q.scaleAngle(0.5);   // half the rotation
```

### `slerp(q2, tau) const`

Spherical linear interpolation from `*this` toward `q2` at `tau` in `[0, 1]`. Both sides are normalized; the short arc is chosen (`dot < 0` flips `q2`). Near-parallel quats fall back to normalized lerp.

```cpp
nquat<double> q0;                          // identity
nquat<double> q1;
q1.fromAxisAngle(nvec3<double>(0, 1, 0), M_PI / 2);

nquat<double> mid = q0.slerp(q1, 0.5);
```

### `perpendicular(v) const`

Helper: a vector roughly perpendicular to `v` (tries `X × v`, then `Y × v`). Used by antiparallel `RotateFromTo`.

### `RotateFromTo(v1, v2)`

Sets `*this` to a rotation taking direction `v1` to `v2` (both normalized internally).

| Case | Behavior |
|------|----------|
| Nearly parallel | `identity()` |
| Nearly antiparallel | 180° about a perpendicular axis |
| Otherwise | Shortest rotation via `set(1 + dot, v1 × v2)` + normalize |

```cpp
nquat<double> q;
q.RotateFromTo(nvec3<double>(0, 0, 1), nvec3<double>(0, 1, 0));
nvec3<double> w = q * nvec3<double>(0, 0, 1);  // ~ (0,1,0)
```

---

## See also

- [overview](overview.md) · [nmat3](nmat3.md) · [nvec3](nvec3.md)
- [README](../README.md)
