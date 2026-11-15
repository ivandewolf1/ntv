// Optional stream operators for ntv types (host only)
// 2026
// Ivan DeWolf
//
// Include this for operator<<. Math headers intentionally omit iostream
// so they stay CUDA-friendly.
// API notes: docs/ntv_io.md

#pragma once
#include <iostream>
#include "nvec2.h"
#include "nvec3.h"
#include "nmat3.h"
#include "nmat4.h"
#include "nquat.h"

namespace ntv {

template <typename T>
inline std::ostream& operator<<(std::ostream& s, const nvec2<T>& v) {
  return s << "(" << v[0] << ", " << v[1] << ")";
}

template <typename T>
inline std::ostream& operator<<(std::ostream& s, const nvec3<T>& v) {
  return s << "(" << v[0] << ", " << v[1] << ", " << v[2] << ")";
}

template <typename T>
inline std::ostream& operator<<(std::ostream& s, const nmat3<T>& m) {
  s << "\n(" << m[0] << ", " << m[1] << ", " << m[2] << ")";
  s << "\n(" << m[3] << ", " << m[4] << ", " << m[5] << ")";
  s << "\n(" << m[6] << ", " << m[7] << ", " << m[8] << ")";
  return s;
}

template <typename T>
inline std::ostream& operator<<(std::ostream& s, const nmat4<T>& m) {
  // row-major lines (matches storage and nmat3)
  s << "\n(" << m[0] << ", " << m[1] << ", " << m[2] << ", " << m[3] << ")";
  s << "\n(" << m[4] << ", " << m[5] << ", " << m[6] << ", " << m[7] << ")";
  s << "\n(" << m[8] << ", " << m[9] << ", " << m[10] << ", " << m[11] << ")";
  s << "\n(" << m[12] << ", " << m[13] << ", " << m[14] << ", " << m[15] << ")";
  return s;
}

template <typename T>
inline std::ostream& operator<<(std::ostream& s, const nquat<T>& q) {
  return s << "\n(" << q[0] << ", " << q[1] << ", " << q[2] << ", " << q[3] << ")";
}

} // namespace ntv

//Copyright 2026 Ivan DeWolf
//Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:
//The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
//THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
