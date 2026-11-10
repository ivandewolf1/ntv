#include <iostream>
#include "tests.h"

using namespace ntv;

void
nvec2Test()
{
  const double eps = 1e-9;
  const int fails_before = g_fails;
  std::cout << "*************** test nvec2 *********************\n";

  // constructors
  {
    nvec2<double> A;
    nvec2<double> B(0.1, 0.2);
    nvec2<double> C(0.4);
    nvec2<double> D(B);
    expect_vec2(A, nvec2<double>(0, 0), eps, "default ctor");
    expect_vec2(B, nvec2<double>(0.1, 0.2), eps, "xy ctor");
    expect_vec2(C, nvec2<double>(0.4, 0.4), eps, "scalar ctor");
    expect_vec2(D, B, eps, "copy ctor");
  }

  // assignment / compounds / accessors
  {
    nvec2<double> A, B, C, D;
    A = 1.2345;
    expect_vec2(A, nvec2<double>(1.2345, 1.2345), eps, "assign scalar");
    C = nvec2<double>(0.4);
    B = C;
    expect_vec2(B, C, eps, "assign vector");

    A = 1;
    B = 0.1;
    A += B;
    expect_vec2(A, nvec2<double>(1.1, 1.1), eps, "operator+=");
    A -= B;
    expect_vec2(A, nvec2<double>(1, 1), eps, "operator-=");

    A *= 2;
    B /= 2;
    expect_vec2(A, nvec2<double>(2, 2), eps, "operator*= scalar");
    expect_vec2(B, nvec2<double>(0.05, 0.05), eps, "operator/= scalar");

    C = 3;
    C[1] = 0.3;
    D.set(10, 9);
    expect_vec2(C, nvec2<double>(3, 0.3), eps, "operator[] write");
    expect_vec2(D, nvec2<double>(10, 9), eps, "set()");

    nvec2<double> H(2, 4);
    H *= nvec2<double>(0.5, 0.25);
    expect_vec2(H, nvec2<double>(1, 1), eps, "operator*= hadamard");
    H /= nvec2<double>(1, 2);
    expect_vec2(H, nvec2<double>(1, 0.5), eps, "operator/= hadamard");
  }

  // vector–vector operators
  {
    nvec2<double> A, B, C, D, E;
    A = B = C = D = 0.25;
    A = B + C;
    B = A - D;
    C = A * B;
    D = A / B;
    E = -D;
    expect_vec2(A, nvec2<double>(0.5, 0.5), eps, "operator+ vec");
    expect_vec2(B, nvec2<double>(0.25, 0.25), eps, "operator- vec");
    expect_vec2(C, nvec2<double>(0.125, 0.125), eps, "operator* hadamard");
    expect_vec2(D, nvec2<double>(2, 2), eps, "operator/ hadamard");
    expect_vec2(E, nvec2<double>(-2, -2), eps, "unary operator-");
  }

  // vector–scalar operators (both orders)
  {
    nvec2<double> A, B, C, D, E;
    A = B = C = D = E = 1.5;
    A = C + 0.1;
    B = 0.1 + C;
    C = A - -1;
    D = 0.1 - A;
    expect_vec2(A, nvec2<double>(1.6, 1.6), eps, "vec + scalar");
    expect_vec2(B, nvec2<double>(1.6, 1.6), eps, "scalar + vec");
    expect_vec2(C, nvec2<double>(2.6, 2.6), eps, "vec - scalar");
    expect_vec2(D, nvec2<double>(-1.5, -1.5), eps, "scalar - vec");

    A = B = C = D = E = 1.5;
    A = C * 2;
    B = 2 * C;
    C = E / 2;
    D = 2 / E;
    expect_vec2(A, nvec2<double>(3, 3), eps, "vec * scalar");
    expect_vec2(B, nvec2<double>(3, 3), eps, "scalar * vec");
    expect_vec2(C, nvec2<double>(0.75, 0.75), eps, "vec / scalar");
    expect_vec2(D, nvec2<double>(2.0 / 1.5, 2.0 / 1.5), eps, "scalar / vec");
  }

  // equality
  {
    nvec2<double> A = 1, B = 1, E = 2;
    expect_true(A == B, "operator== true");
    expect_true(!(A == E), "operator== false");
    expect_true(A != E, "operator!= true");
    expect_true(!(A != B), "operator!= false");
    expect_true(A.almostEqual(B, eps), "almostEqual equal");
    expect_true(!A.almostEqual(E, eps), "almostEqual unequal");
  }

  // utilities
  {
    nvec2<double> A = 1;
    nvec2<double> B = A.normalized() * 2;
    expect_near(B.length2(), 4.0, eps, "length2 after normalized*2");
    expect_near(B.length(), 2.0, eps, "length after normalized*2");
    A.normalize();
    expect_near(A.length(), 1.0, eps, "normalize length");

    A = 1;
    B = 1;
    B[1] = 0.5;
    expect_near(A.dot(B), 1.5, eps, "dot");

    nvec2<double> L = nvec2<double>(0, 0).lerp(nvec2<double>(10, 0), 0.3);
    expect_vec2(L, nvec2<double>(3, 0), eps, "lerp");

    nvec2<double> Z(0, 0);
    nvec2<double> Z2 = Z;
    Z.normalize();
    expect_vec2(Z, Z2, eps, "normalize near-zero leaves unchanged");
    expect_vec2(Z.normalized(), Z2, eps, "normalized near-zero ~ unchanged");
  }

  // nmat3 * nvec2 affine
  {
    nmat3<double> T;
    T.identity();
    T(0, 2) = 10; // translate x
    T(1, 2) = 20; // translate y
    expect_vec2(T * nvec2<double>(1, 2), nvec2<double>(11, 22), eps, "nmat3*nvec2 translate");

    const double s2 = std::sqrt(0.5);
    nmat3<double> R;
    R.identity();
    R(0, 0) = s2;  R(0, 1) = -s2;
    R(1, 0) = s2;  R(1, 1) = s2; // RH 45° about Z in 2D
    expect_vec2(R * nvec2<double>(1, 0), nvec2<double>(s2, s2), 1e-6, "nmat3*nvec2 rotate");
  }

  // float smoke
  {
    nvec2<float> A(1.f, 2.f);
    nvec2<float> B = A * 2.f;
    expect_vec2(B, nvec2<float>(2.f, 4.f), 1e-6f, "float vec * scalar");
  }

  const int nfail = g_fails - fails_before;
  if (nfail == 0)
    std::cout << "nvec2: ok\n";
  else
    std::cout << "nvec2: " << nfail << " failed\n";
}
