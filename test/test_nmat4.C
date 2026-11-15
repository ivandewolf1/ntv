#include <iostream>
#include "tests.h"

using namespace ntv;

void
nmat4Test()
{
  const double eps = 1e-9;
  const int fails_before = g_fails;
  std::cout << "*************** test nmat4 *********************\n";

  // constructors
  {
    nmat4<double> A;
    nmat4<double> I;
    I.identity();
    expect_mat4(A, I, eps, "default ctor is identity");

    nmat4<double> B(3.14);
    for (int i = 0; i < 16; ++i)
      expect_near(B[i], 3.14, eps, "fill ctor");

    nmat3<double> m3(
      nvec3<double>(1, 2, 3),
      nvec3<double>(4, 5, 6),
      nvec3<double>(7, 8, 9));
    nmat4<double> C(m3);
    expect_near(C(0, 0), 1.0, eps, "nmat3 ctor (0,0)");
    expect_near(C(2, 2), 9.0, eps, "nmat3 ctor (2,2)");
    expect_near(C(3, 3), 1.0, eps, "nmat3 ctor keeps w");
    expect_near(C(0, 3), 0.0, eps, "nmat3 ctor translation 0");

    nmat4<double> D(C);
    expect_mat4(D, C, eps, "copy ctor");
  }

  // accessors / compounds / scalar ops
  {
    nmat4<double> A;
    A[3] = 3.141;
    A(1, 3) = 2.718;
    expect_near(A.get(0, 3), 3.141, eps, "[] and get alias translation x");
    expect_near(A(1, 3), 2.718, eps, "operator()");

    nmat4<double> B = A;
    nmat4<double> C;
    nmat4<double> D;
    nmat4<double> I;
    C -= A;
    D += A;
    expect_mat4(B, A, eps, "assign");
    expect_mat4(D, I + A, eps, "operator+=");
    expect_mat4(C, I - A, eps, "operator-=");

    A *= 2;
    B /= 2;
    expect_near(A(1, 3), 5.436, eps, "operator*= scalar");
    expect_near(B(1, 3), 1.359, eps, "operator/= scalar");

    nmat4<double> S = A * 0.5;
    nmat4<double> S2 = 0.5 * A;
    nmat4<double> Q = A / 2;
    expect_mat4(S, S2, eps, "s*m == m*s");
    expect_mat4(S, Q, eps, "m*0.5 == m/2");
  }

  // affine M*v, matrix–matrix
  {
    const double s2 = std::sqrt(0.5);
    nmat4<double> R;
    R.identity();
    R(0, 0) = s2;  R(0, 2) = s2;   // RH 45° about Y
    R(2, 0) = -s2; R(2, 2) = s2;
    expect_vec(R * nvec3<double>(1, 0, 0), nvec3<double>(s2, 0, -s2), 1e-6, "M*v rotate");

    nmat4<double> T;
    T.translate(nvec3<double>(1, 2, 3));
    expect_vec(T * nvec3<double>(4, 5, 6), nvec3<double>(5, 7, 9), eps, "M*v translate (affine)");

    nmat4<double> A(1);
    nmat4<double> B(2);
    nmat4<double> Sum = A + B;
    nmat4<double> Diff = A - B;
    expect_near(Sum[0], 3.0, eps, "mat +");
    expect_near(Diff[0], -1.0, eps, "mat -");

    nmat4<double> P = T * R;
    nmat4<double> M = T;
    M *= R;
    expect_mat4(M, P, eps, "operator*= mat");
  }

  // equality / almostEqual
  {
    nmat4<double> A;
    nmat4<double> B;
    nmat4<double> C(2);
    expect_true(A == B, "operator== true");
    expect_true(!(A == C), "operator== false");
    expect_true(A != C, "operator!= true");
    expect_true(A.almostEqual(B, eps), "almostEqual equal");
    expect_true(!A.almostEqual(C, eps), "almostEqual unequal");
  }

  // set / rows / cols / asM3
  {
    nmat4<double> A(1);
    nmat4<double> B;
    B.set(A);
    expect_mat4(B, A, eps, "set");

    B.setRow(2, nvec3<double>(1.2, 2.3, 3.4));
    expect_vec(B.getRow(2), nvec3<double>(1.2, 2.3, 3.4), eps, "setRow/getRow");
    expect_vec(B.getCol(0), nvec3<double>(1, 1, 1.2), eps, "getCol");

    nmat4<double> R;
    R.setRows(nvec3<double>(1, 2, 3), nvec3<double>(4, 5, 6), nvec3<double>(7, 8, 9));
    expect_vec(R.getRow(1), nvec3<double>(4, 5, 6), eps, "setRows");
    R.setCol(2, nvec3<double>(9, 8, 7));
    expect_vec(R.getCol(2), nvec3<double>(9, 8, 7), eps, "setCol");
    R.setCols(nvec3<double>(1, 0, 0), nvec3<double>(0, 1, 0), nvec3<double>(0, 0, 1));
    expect_vec(R.getCol(0), nvec3<double>(1, 0, 0), eps, "setCols");

    nmat3<double> m3(
      nvec3<double>(1, 0, 0),
      nvec3<double>(0, 1, 0),
      nvec3<double>(0, 0, 1));
    nmat4<double> C;
    C = m3;
    expect_mat(C.asM3(), m3, eps, "operator=(nmat3)/asM3");
  }

  // rotate / translate / scale / transpose
  {
    const double s2 = std::sqrt(0.5);
    nmat4<double> R;
    R.rotate(nvec3<double>(0, 1, 0), 45.0 * M_PI / 180.0);
    expect_near(R.determinant(), 1.0, 1e-6, "axis rotate det~1");
    expect_vec(R * nvec3<double>(0, 0, 1), nvec3<double>(s2, 0, s2), 1e-6, "RH 45 Y: Z");
    expect_vec(R * nvec3<double>(1, 0, 0), nvec3<double>(s2, 0, -s2), 1e-6, "RH 45 Y: X");

    nmat4<double> Ra, Re;
    Ra.setRotation(nvec3<double>(0, 1, 0), 0.7);
    Re.setRotation(nvec3<double>(0, 0.7, 0));
    expect_mat4(Ra, Re, 1e-6, "axis-angle vs euler Y");

    // agree with nquat (right-hand)
    nquat<double> qY;
    qY.fromAxisAngle(nvec3<double>(0, 1, 0), M_PI / 2);
    nmat4<double> MY;
    MY.setRotation(nvec3<double>(0, 1, 0), M_PI / 2);
    expect_vec(MY * nvec3<double>(0, 0, 1), qY * nvec3<double>(0, 0, 1), 1e-6, "mat4 vs quat +90 Y");

    nmat4<double> Tr;
    Tr.translate(nvec3<double>(1.2, 2.3, 3.4));
    expect_vec(Tr.getCol(3), nvec3<double>(1.2, 2.3, 3.4), eps, "translate");

    nmat4<double> S;
    S.scale(nvec3<double>(2, 4, 6));
    expect_near(S(0, 0), 2.0, eps, "scale xx");
    expect_near(S(1, 1), 4.0, eps, "scale yy");
    expect_near(S(2, 2), 6.0, eps, "scale zz");

    nmat4<double> M(0);
    M(0, 2) = 0.12345;
    M(2, 0) = 9.0;
    nmat4<double> Mt = M;
    Mt.transpose();
    expect_near(Mt(2, 0), 0.12345, eps, "transpose (2,0)");
    expect_near(Mt(0, 2), 9.0, eps, "transpose (0,2)");
  }

  // determinant / inverse / adjoint / singular
  {
    expect_near(nmat4<double>().determinant(), 1.0, eps, "det(I)");

    nmat4<double> D;
    const double s2 = std::sqrt(0.5);
    D(0, 0) = s2;  D(0, 2) = s2;
    D(2, 0) = -s2; D(2, 2) = s2;
    nmat4<double> Di = D.inverse();
    expect_mat4(D * Di, nmat4<double>(), 1e-6, "D * inv(D) == I");
    expect_mat4(Di * D, nmat4<double>(), 1e-6, "inv(D) * D == I");

    nmat4<double> A;
    A.setRotation(nvec3<double>(0.2, 0.3, 0.4));
    A.scale(nvec3<double>(2, 3, 4));
    A.translate(nvec3<double>(1, 2, 3));
    nmat4<double> P = A * A.adjoint();
    nmat4<double> DetI(0);
    for (int i = 0; i < 4; ++i) DetI(i, i) = A.determinant();
    expect_mat4(P, DetI, 1e-6, "A * adj(A) == det(A)*I");
    expect_mat4(A * A.inverse(), nmat4<double>(), 1e-6, "SRT inverse");

    nmat4<double> Z(0);
    expect_mat4(Z.inverse(), nmat4<double>(), eps, "singular inverse -> I");
  }

  // extract / lookat
  {
    nmat4<double> A;
    A.setRotation(nvec3<double>(5 * M_PI / 180.0, 10 * M_PI / 180.0, 20 * M_PI / 180.0));
    nvec3<double> t, r, s;
    A.extract(t, r, s);
    nmat4<double> A2;
    A2.setRotation(r);
    A2.scale(s);
    A2.translate(t);
    expect_mat4(A2, A, 1e-6, "extract roundtrip (rotation)");
    expect_vec(s, nvec3<double>(1, 1, 1), 1e-6, "extract unit scale");

    nmat4<double> B;
    B.rotate(nvec3<double>(5 * M_PI / 180.0, 10 * M_PI / 180.0, 20 * M_PI / 180.0));
    B.scale(nvec3<double>(2, 3, 4));
    B.extract(t, r, s);
    expect_vec(s, nvec3<double>(2, 3, 4), 1e-6, "extract scale");
    nmat4<double> B2;
    B2.setRotation(r);
    B2.scale(s);
    expect_mat4(B2, B, 1e-5, "extract roundtrip (RS)");

    nmat4<double> L;
    L.lookat(nvec3<double>(0, 0, 0), nvec3<double>(1, 0, 1));
    nvec3<double> look = nvec3<double>(1, 0, 1).normalized();
    expect_vec(L.getRow(2), look, 1e-6, "lookat forward row");
    expect_vec(L * look, nvec3<double>(0, 0, 1), 1e-6, "lookat M*look ~ +Z");
    expect_vec(L.getCol(3), nvec3<double>(0, 0, 0), eps, "lookat from=0 translation");

    nvec3<double> from(5, 0, 0), to(6, 0, 1);
    nmat4<double> L2;
    L2.lookat(from, to);
    expect_vec(L2 * from, nvec3<double>(0, 0, 0), 1e-6, "lookat M*from ~ 0");
    expect_vec(L2 * to, nvec3<double>(0, 0, (to - from).length()), 1e-5, "lookat M*to on +Z");

    nmat4<double> L2y;
    L2y.lookat(from, to, nvec3<double>(0, 1, 0));
    expect_mat4(L2y, L2, 1e-6, "lookat(from,to,+Y) == lookat(from,to)");

    nvec3<double> fromX(0, 0, 0), toX(1, 0, 0);
    nmat4<double> Lup;
    Lup.lookat(fromX, toX, nvec3<double>(0, 0, 1));
    nvec3<double> lookX(1, 0, 0);
    expect_vec(Lup * fromX, nvec3<double>(0, 0, 0), 1e-6, "lookat(up) M*from ~ 0");
    expect_vec(Lup * lookX, nvec3<double>(0, 0, 1), 1e-6, "lookat(up) M*look ~ +Z");
    nmat4<double> Ldef;
    Ldef.lookat(fromX, toX); // default up +Y
    expect_true(!Lup.almostEqual(Ldef, 1e-6), "lookat custom up differs from default +Y");
  }

  const int nfail = g_fails - fails_before;
  if (nfail == 0)
    std::cout << "nmat4: ok\n";
  else
    std::cout << "nmat4: " << nfail << " failed\n";
}
