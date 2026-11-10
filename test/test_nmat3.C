#include <iostream>
#include "tests.h"

using namespace ntv;

void
nmat3Test()
{
  const double eps = 1e-9;
  const int fails_before = g_fails;
  std::cout << "*************** test nmat3 *********************\n";

  // constructors / identity default
  {
    nmat3<double> A;
    nmat3<double> I;
    I.identity();
    expect_mat(A, I, eps, "default ctor is identity");

    nmat3<double> B(
      nvec3<double>(1, 2, 3),
      nvec3<double>(4, 5, 6),
      nvec3<double>(7, 8, 9));
    expect_near(B(0, 0), 1.0, eps, "rows ctor (0,0)");
    expect_near(B(1, 2), 6.0, eps, "rows ctor (1,2)");
    expect_near(B(2, 2), 9.0, eps, "rows ctor (2,2)");

    nmat3<double> C(1, 2, 3, 4, 5, 6, 7, 8, 9);
    expect_mat(C, B, eps, "9-arg ctor matches rows ctor");

    nmat3<double> D(C);
    expect_mat(D, C, eps, "copy ctor");
  }

  // accessors / compounds / scalar ops
  {
    nmat3<double> A;
    A[7] = 3.141;
    A(1, 2) = 2.718;
    expect_near(A[5], 2.718, eps, "operator() and [] alias (1,2)");
    expect_near(A.get(2, 1), 3.141, eps, "get(2,1)");

    nmat3<double> B = A;
    nmat3<double> C;
    nmat3<double> D;
    nmat3<double> I; // default identity
    C -= A;
    D += A;
    expect_mat(B, A, eps, "assign");
    expect_mat(D, I + A, eps, "operator+=");
    expect_mat(C, I - A, eps, "operator-=");

    A *= 2;
    B /= 2;
    expect_near(A(1, 2), 5.436, eps, "operator*= scalar");
    expect_near(B(1, 2), 1.359, eps, "operator/= scalar");

    nmat3<double> S = A * 0.5;
    nmat3<double> S2 = 0.5 * A;
    nmat3<double> Q = A / 2;
    expect_mat(S, S2, eps, "s*m == m*s");
    expect_mat(S, Q, eps, "m*0.5 == m/2");
  }

  // matrix–vector and matrix–matrix
  {
    const double s2 = std::sqrt(0.5);
    nmat3<double> R;
    R.identity();
    R(0, 0) = s2;  R(0, 2) = s2;   // RH 45° about Y
    R(2, 0) = -s2; R(2, 2) = s2;
    nvec3<double> v = R * nvec3<double>(1, 0, 0);
    expect_vec(v, nvec3<double>(s2, 0, -s2), 1e-6, "M * v (45 deg Y)");

    nmat3<double> A(1, 2, 3, 0, 1, 4, 5, 6, 0);
    nmat3<double> B(2, 0, 1, 0, 1, 0, 1, 0, 2);
    nmat3<double> C = A + B;
    nmat3<double> D = A - B;
    expect_near(C(0, 0), 3.0, eps, "mat +");
    expect_near(D(0, 0), -1.0, eps, "mat -");

    nmat3<double> P = A * B;
    expect_near(P(0, 0), 1.0*2+2.0*0+3.0*1, eps, "mat * (0,0)");
    expect_near(P(1, 2), 0.0*1+1.0*0+4.0*2, eps, "mat * (1,2)");

    nmat3<double> M = A;
    M *= B;
    expect_mat(M, P, eps, "operator*= mat");
  }

  // equality
  {
    nmat3<double> A; A.identity();
    nmat3<double> B; B.identity();
    nmat3<double> C(1, 0, 0, 0, 1, 0, 0, 0, 2);
    expect_true(A == B, "operator== true");
    expect_true(!(A == C), "operator== false");
    expect_true(A != C, "operator!= true");
    expect_true(A.almostEqual(B, eps), "almostEqual equal");
    expect_true(!A.almostEqual(C, eps), "almostEqual unequal");
  }

  // row/col accessors
  {
    nmat3<double> A;
    A.setRows(nvec3<double>(1, 2, 3), nvec3<double>(4, 5, 6), nvec3<double>(7, 8, 9));
    expect_vec(A.getRow(2), nvec3<double>(7, 8, 9), eps, "getRow");
    A.setRow(1, nvec3<double>(10, 11, 12));
    expect_vec(A.getRow(1), nvec3<double>(10, 11, 12), eps, "setRow");

    nmat3<double> B;
    B.setCols(nvec3<double>(1, 2, 3), nvec3<double>(4, 5, 6), nvec3<double>(7, 8, 9));
    expect_vec(B.getCol(0), nvec3<double>(1, 2, 3), eps, "setCols/getCol");
    B.setCol(2, nvec3<double>(9, 8, 7));
    expect_vec(B.getCol(2), nvec3<double>(9, 8, 7), eps, "setCol");
  }

  // transpose, det, inverse, rotate
  {
    nmat3<double> A(1, 2, 3, 0, 1, 4, 5, 6, 0);
    nmat3<double> At = A;
    At.transpose();
    expect_near(At(0, 1), A(1, 0), eps, "transpose (0,1)");
    expect_near(At(2, 0), A(0, 2), eps, "transpose (2,0)");
    expect_near(A.determinant(), 1.0, eps, "determinant");

    nmat3<double> Inv = A.inverse();
    expect_mat(A * Inv, nmat3<double>(), eps, "A * inv(A) == I");
    expect_mat(Inv * A, nmat3<double>(), eps, "inv(A) * A == I");

    nmat3<double> Z;
    for (int i = 0; i < 9; ++i) Z[i] = 0;
    expect_mat(Z.inverse(), nmat3<double>(), eps, "singular inverse -> I");

    const double s2 = std::sqrt(0.5);
    nmat3<double> R;
    R.identity();
    R.rotate(nvec3<double>(0, 1, 0), 45.0 * M_PI / 180.0);
    expect_near(R.determinant(), 1.0, 1e-6, "rotate preserves det~1");
    expect_mat(R * R.inverse(), nmat3<double>(), 1e-6, "rotate inverse");
    expect_vec(R * nvec3<double>(0, 0, 1), nvec3<double>(s2, 0, s2), 1e-6, "RH 45 Y: Z");
    expect_vec(R * nvec3<double>(1, 0, 0), nvec3<double>(s2, 0, -s2), 1e-6, "RH 45 Y: X");
  }

  // quat convert + lookat + cross-type RH agreement
  {
    nmat3<double> R;
    R.identity();
    R.rotate(nvec3<double>(0, 1, 0), 0.4);
    nquat<double> q = R.toNquat();
    nmat3<double> R2;
    R2.fromNquat(q);
    expect_mat(R2, R, 1e-6, "toNquat/fromNquat roundtrip");

    nquat<double> qY;
    qY.fromAxisAngle(nvec3<double>(0, 1, 0), M_PI / 2);
    nmat3<double> MY;
    MY.rotate(nvec3<double>(0, 1, 0), M_PI / 2);
    nmat3<double> fromQ;
    fromQ.fromNquat(qY);
    expect_vec(MY * nvec3<double>(0, 0, 1), qY * nvec3<double>(0, 0, 1), 1e-6, "mat3 vs quat +90 Y");
    expect_mat(MY, fromQ, 1e-6, "mat3 rotate vs fromNquat");

    nmat3<double> L;
    L.lookat(nvec3<double>(1, 0, 1), nvec3<double>(0, 1, 0));
    nvec3<double> look = nvec3<double>(1, 0, 1).normalized();
    expect_vec(L.getRow(2), look, 1e-6, "lookat(up) forward row");
    expect_vec(L * look, nvec3<double>(0, 0, 1), 1e-6, "lookat(up) M*look ~ +Z");

    nmat3<double> L2;
    L2.lookat(nvec3<double>(0, 1, 0));
    expect_vec(L2.getRow(2), nvec3<double>(0, 1, 0), 1e-5, "lookat(+Y) forward row");
    expect_vec(L2 * nvec3<double>(0, 1, 0), nvec3<double>(0, 0, 1), 1e-5, "lookat(+Y) M*look ~ +Z");

    nmat3<double> L1, L1u;
    L1.lookat(nvec3<double>(1, 0, 1));
    L1u.lookat(nvec3<double>(1, 0, 1), nvec3<double>(0, 1, 0));
    expect_mat(L1, L1u, 1e-6, "one-arg lookat == lookat(look,+Y)");
  }

  const int nfail = g_fails - fails_before;
  if (nfail == 0)
    std::cout << "nmat3: ok\n";
  else
    std::cout << "nmat3: " << nfail << " failed\n";
}
