#pragma once

#include <cmath>
#include <iostream>
#include "nvec2.h"
#include "nvec3.h"
#include "nmat3.h"
#include "nmat4.h"
#include "nquat.h"

#ifndef M_PI
#  define M_PI 3.14159265358979323846
#endif

extern int g_fails;

inline void expect_true(bool ok, const char* what) {
  if (!ok) {
    std::cerr << "FAIL: " << what << "\n";
    ++g_fails;
  }
}

template <typename T>
inline void expect_near(T got, T exp, T eps, const char* what) {
  expect_true(std::fabs(got - exp) <= eps, what);
}

template <typename T>
inline void expect_vec2(const ntv::nvec2<T>& got, const ntv::nvec2<T>& exp, T eps, const char* what) {
  expect_true(got.almostEqual(exp, eps), what);
}

template <typename T>
inline void expect_vec(const ntv::nvec3<T>& got, const ntv::nvec3<T>& exp, T eps, const char* what) {
  expect_true(got.almostEqual(exp, eps), what);
}

template <typename T>
inline void expect_mat(const ntv::nmat3<T>& got, const ntv::nmat3<T>& exp, T eps, const char* what) {
  expect_true(got.almostEqual(exp, eps), what);
}

template <typename T>
inline void expect_mat4(const ntv::nmat4<T>& got, const ntv::nmat4<T>& exp, T eps, const char* what) {
  expect_true(got.almostEqual(exp, eps), what);
}

template <typename T>
inline void expect_quat(const ntv::nquat<T>& got, const ntv::nquat<T>& exp, T eps, const char* what) {
  expect_true(got.almostEqual(exp, eps), what);
}

void nvec2Test();
void nvec3Test();
void nmat3Test();
void nmat4Test();
void nquatTest();
