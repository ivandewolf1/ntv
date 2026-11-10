#include <iostream>
#include "tests.h"

using namespace ntv;

void
nvec3Test()
{
  const double eps = 1e-9;
  const int fails_before = g_fails;
  std::cout << "*************** test nvec3 *********************\n";

  // constructors
  {
    nvec3<double> A;
    nvec3<double> B(0.1, 0.2, 0.3);
    nvec3<double> C(0.4);
    nvec3<double> D(B);
    expect_vec(A, nvec3<double>(0, 0, 0), eps, "default ctor");
    expect_vec(B, nvec3<double>(0.1, 0.2, 0.3), eps, "xyz ctor");
    expect_vec(C, nvec3<double>(0.4, 0.4, 0.4), eps, "scalar ctor");
    expect_vec(D, B, eps, "copy ctor");
  }

  // assignment / compounds / accessors
  {
    nvec3<double> A, B, C, D;
    A = 1.2345;
    expect_vec(A, nvec3<double>(1.2345, 1.2345, 1.2345), eps, "assign scalar");
    C = nvec3<double>(0.4);
    B = C;
    expect_vec(B, C, eps, "assign vector");

    A = 1;
    B = 0.1;
    A += B;
    expect_vec(A, nvec3<double>(1.1, 1.1, 1.1), eps, "operator+=");
    A -= B;
    expect_vec(A, nvec3<double>(1, 1, 1), eps, "operator-=");

    A *= 2;
    B /= 2;
    expect_vec(A, nvec3<double>(2, 2, 2), eps, "operator*= scalar");
    expect_vec(B, nvec3<double>(0.05, 0.05, 0.05), eps, "operator/= scalar");

    C = 3;
    C[1] = 0.3;
    D.set(10, 9, 8);
    expect_vec(C, nvec3<double>(3, 0.3, 3), eps, "operator[] write");
    expect_vec(D, nvec3<double>(10, 9, 8), eps, "set()");

    nvec3<double> H(2, 4, 8);
    H *= nvec3<double>(0.5, 0.25, 0.125);
    expect_vec(H, nvec3<double>(1, 1, 1), eps, "operator*= hadamard");
    H /= nvec3<double>(1, 2, 4);
    expect_vec(H, nvec3<double>(1, 0.5, 0.25), eps, "operator/= hadamard");
  }

  // vector–vector operators
  {
    nvec3<double> A, B, C, D, E;
    A = B = C = D = 0.25;
    A = B + C;
    B = A - D;
    C = A * B;
    D = A / B;
    E = -D;
    expect_vec(A, nvec3<double>(0.5, 0.5, 0.5), eps, "operator+ vec");
    expect_vec(B, nvec3<double>(0.25, 0.25, 0.25), eps, "operator- vec");
    expect_vec(C, nvec3<double>(0.125, 0.125, 0.125), eps, "operator* hadamard");
    expect_vec(D, nvec3<double>(2, 2, 2), eps, "operator/ hadamard");
    expect_vec(E, nvec3<double>(-2, -2, -2), eps, "unary operator-");
  }

  // vector–scalar operators (both orders)
  {
    nvec3<double> A, B, C, D, E;
    A = B = C = D = E = 1.5;
    A = C + 0.1;
    B = 0.1 + C;
    C = A - -1;
    D = 0.1 - A;
    expect_vec(A, nvec3<double>(1.6, 1.6, 1.6), eps, "vec + scalar");
    expect_vec(B, nvec3<double>(1.6, 1.6, 1.6), eps, "scalar + vec");
    expect_vec(C, nvec3<double>(2.6, 2.6, 2.6), eps, "vec - scalar");
    expect_vec(D, nvec3<double>(-1.5, -1.5, -1.5), eps, "scalar - vec");

    A = B = C = D = E = 1.5;
    A = C * 2;
    B = 2 * C;
    C = E / 2;
    D = 2 / E;
    expect_vec(A, nvec3<double>(3, 3, 3), eps, "vec * scalar");
    expect_vec(B, nvec3<double>(3, 3, 3), eps, "scalar * vec");
    expect_vec(C, nvec3<double>(0.75, 0.75, 0.75), eps, "vec / scalar");
    expect_vec(D, nvec3<double>(2.0/1.5, 2.0/1.5, 2.0/1.5), eps, "scalar / vec");
  }

  // equality
  {
    nvec3<double> A = 1, B = 1, E = 2;
    expect_true(A == B, "operator== true");
    expect_true(!(A == E), "operator== false");
    expect_true(A != E, "operator!= true");
    expect_true(!(A != B), "operator!= false");
    expect_true(A.almostEqual(B, eps), "almostEqual equal");
    expect_true(!A.almostEqual(E, eps), "almostEqual unequal");
  }

  // utilities
  {
    nvec3<double> A = 1;
    nvec3<double> B = A.normalized() * 2;
    expect_near(B.length2(), 4.0, eps, "length2 after normalized*2");
    expect_near(B.length(), 2.0, eps, "length after normalized*2");
    A.normalize();
    expect_near(A.length(), 1.0, eps, "normalize length");

    A = 1;
    B = 1;
    B[1] = 0.5;
    nvec3<double> C = A.cross(B);
    expect_near(A.dot(B), 2.5, eps, "dot");
    expect_vec(C, nvec3<double>(0.5, 0, -0.5), eps, "cross");

    nvec3<double> L = nvec3<double>(0, 0, 0).lerp(nvec3<double>(10, 0, 0), 0.3);
    expect_vec(L, nvec3<double>(3, 0, 0), eps, "lerp");

    nvec3<double> Z(0, 0, 0);
    nvec3<double> Z2 = Z;
    Z.normalize();
    expect_vec(Z, Z2, eps, "normalize near-zero leaves unchanged");
    expect_vec(Z.normalized(), Z2, eps, "normalized near-zero ~ unchanged");
  }

  // float instantiation smoke
  {
    nvec3<float> A(1.f, 2.f, 3.f);
    nvec3<float> B = A * 2.f;
    expect_vec(B, nvec3<float>(2.f, 4.f, 6.f), 1e-6f, "float vec * scalar");
  }

  const int nfail = g_fails - fails_before;
  if (nfail == 0)
    std::cout << "nvec3: ok\n";
  else
    std::cout << "nvec3: " << nfail << " failed\n";
}
