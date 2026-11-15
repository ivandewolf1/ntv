# ntv_io

Optional `operator<<` overloads for ntv types. Header: [`src/ntv_io.h`](../src/ntv_io.h).

```cpp
#include "ntv_io.h"
#include <iostream>
```

Math headers intentionally **omit** `<iostream>` so they stay CUDA-friendly. Pull this in only on the host when you want to print.

Includes [`nvec2`](nvec2.md), [`nvec3`](nvec3.md), [`nmat3`](nmat3.md), [`nmat4`](nmat4.md), and [`nquat`](nquat.md).

---

## Why a separate header

| Math headers | `ntv_io.h` |
|--------------|------------|
| No iostream | Host-only streams |
| Safe with `NTL_HD` / device compiles | Not for device code |
| Minimal deps (`<cmath>` etc.) | Pulls all ntv types + iostream |

---

## `operator<<` overloads

All live in namespace `ntv` and return `std::ostream&`.

### `nvec2`

Format: `(x, y)`

```cpp
std::cout << ntv::nvec2<double>(1.5, 2.5);
// (1.5, 2.5)
```

### `nvec3`

Format: `(x, y, z)`

```cpp
std::cout << ntv::nvec3<float>(1.f, 2.f, 3.f);
// (1, 2, 3)
```

### `nmat3`

Three lines, **row-major** (matches storage):

```text
(m00, m01, m02)
(m10, m11, m12)
(m20, m21, m22)
```

```cpp
ntv::nmat3<double> M;
std::cout << M;
```

### `nmat4`

Four lines, **row-major** (matches storage):

```text
(m00, m01, m02, m03)
(m10, m11, m12, m13)
(m20, m21, m22, m23)
(m30, m31, m32, m33)
```

For a typical affine matrix, translation appears as the last element of the first three rows: `(…, tx)`, `(…, ty)`, `(…, tz)`.

```cpp
ntv::nmat4<double> T;
T.translate(ntv::nvec3<double>(1, 2, 3));
std::cout << T;
```

### `nquat`

One line after a leading newline: `(i, j, k, r)` — imag then real, matching storage.

```cpp
ntv::nquat<double> q;
std::cout << q;
//
// (0, 0, 0, 1)
```

---

## Example

```cpp
#include "nmat4.h"
#include "ntv_io.h"
#include <iostream>

int main() {
  ntv::nmat4<double> M;
  M.setRotation(ntv::nvec3<double>(0, 1, 0), 0.5);
  M.translate(ntv::nvec3<double>(1, 2, 3));
  std::cout << "M:" << M << "\n";
  std::cout << "t: " << M.getCol(3) << "\n";
}
```

---

## See also

- [overview](overview.md) · [nvec2](nvec2.md) · [nvec3](nvec3.md) · [nmat3](nmat3.md) · [nmat4](nmat4.md) · [nquat](nquat.md)
- [README](../README.md)
