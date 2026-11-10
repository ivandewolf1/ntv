#include <iostream>
#include "tests.h"

using namespace ntv;

void
nquatTest()
{
  const double eps = 1e-9;
  const int fails_before = g_fails;
  std::cout << "*************** test nquat *********************\n";

  // constructors / accessors
  {
    nquat<double> A;
    expect_near(A.real(), 1.0, eps, "default real");
    expect_vec(A.imag(), nvec3<double>(0, 0, 0), eps, "default imag");
    expect_near(A.length(), 1.0, eps, "default length");

    nquat<double> B(0.1, 0.2, 0.3, 0.4);
    expect_near(B[0], 0.1, eps, "ijk r ctor [0]");
    expect_near(B[3], 0.4, eps, "ijk r ctor real");

    nvec3<double> imag(0.1, 0.2, 0.3);
    nquat<double> C(0.4, imag);
    expect_quat(C, B, eps, "r+imag ctor");

    nquat<double> D(B);
    expect_quat(D, B, eps, "copy ctor");
  }

  // normalize / scalar / identity multiply
  {
    nquat<double> B(0.578591, 0.578591, 0.578591, 0.815618);
    B.normalize();
    expect_near(B.length(), 1.0, 1e-6, "normalize length");

    nquat<double> Z(0, 0, 0, 0);
    nquat<double> Z2 = Z;
    Z.normalize();
    expect_quat(Z, Z2, eps, "normalize near-zero leaves unchanged");

    nquat<double> A;
    expect_quat(A * B, B, 1e-6, "identity * q");
    expect_quat(B * A, B, 1e-6, "q * identity");

    nquat<double> S = B;
    S *= 2.0;
    expect_near(S.length(), 2.0, 1e-6, "operator*= scalar");
  }

  // conjugate / almostEqual
  {
    nquat<double> Q(0.1, 0.2, 0.3, 0.4);
    Q.normalize();
    nquat<double> Qc = Q.conjugate();
    expect_vec(Qc.imag(), Q.imag() * -1.0, eps, "conjugate imag");
    expect_near(Qc.real(), Q.real(), eps, "conjugate real");
    expect_true(Q.almostEqual(Q, eps), "almostEqual equal");
    expect_true(!Q.almostEqual(Qc, eps), "almostEqual unequal");
  }

  // fromAxisAngle / rotate vector
  {
    nquat<double> qY;
    qY.fromAxisAngle(nvec3<double>(0, 1, 0), M_PI / 2);
    expect_near(qY.length(), 1.0, 1e-6, "fromAxisAngle unit");
    expect_vec(qY * nvec3<double>(0, 0, 1), nvec3<double>(1, 0, 0), 1e-6, "90 Y: Z->X");
    expect_vec(qY * nvec3<double>(1, 0, 0), nvec3<double>(0, 0, -1), 1e-6, "90 Y: X->-Z");

    nvec3<double> axis;
    double angle = 0;
    qY.toAxisAngle(axis, angle);
    expect_vec(axis, nvec3<double>(0, 1, 0), 1e-5, "toAxisAngle axis");
    expect_near(angle, M_PI / 2, 1e-5, "toAxisAngle angle");
  }

  // quat composition vs nested rotate
  {
    nquat<double> a, b;
    a.fromAxisAngle(nvec3<double>(1, 0, 0), 0.3);
    b.fromAxisAngle(nvec3<double>(0, 1, 0), 0.4);
    nvec3<double> v(1, 2, 3);
    expect_vec((a * b) * v, a * (b * v), 1e-6, "compose vs nested rotate");
  }

  // RotateFromTo
  {
    nquat<double> qp;
    qp.RotateFromTo(nvec3<double>(0, 0, 1), nvec3<double>(0, 0, 1));
    expect_vec(qp * nvec3<double>(0, 0, 1), nvec3<double>(0, 0, 1), 1e-6, "fromto parallel");

    nquat<double> qg;
    qg.RotateFromTo(nvec3<double>(0, 0, 1), nvec3<double>(0, 1, 0));
    expect_vec(qg * nvec3<double>(0, 0, 1), nvec3<double>(0, 1, 0), 1e-5, "fromto +Z->+Y");

    nquat<double> qa;
    qa.RotateFromTo(nvec3<double>(0, 0, 1), nvec3<double>(0, 0, -1));
    expect_vec(qa * nvec3<double>(0, 0, 1), nvec3<double>(0, 0, -1), 1e-5, "fromto +Z->-Z");

    nvec3<double> toV(13, 3, 2);
    nquat<double> qLook;
    qLook.RotateFromTo(nvec3<double>(0, 0, 1), toV);
    expect_vec(qLook * nvec3<double>(0, 0, 1), toV.normalized(), 1e-5, "fromto +Z->arbitrary");
  }

  // slerp / scaleAngle
  {
    nquat<double> q0;
    nquat<double> q1;
    q1.fromAxisAngle(nvec3<double>(0, 1, 0), M_PI / 2);

    nquat<double> at0 = q0.slerp(q1, 0.0);
    nquat<double> at1 = q0.slerp(q1, 1.0);
    expect_vec(at0 * nvec3<double>(0, 0, 1), nvec3<double>(0, 0, 1), 1e-5, "slerp t=0");
    expect_vec(at1 * nvec3<double>(0, 0, 1), nvec3<double>(1, 0, 0), 1e-5, "slerp t=1");

    nquat<double> mid = q0.slerp(q1, 0.5);
    expect_near(mid.length(), 1.0, 1e-6, "slerp mid unit");

    nquat<double> half = q1.scaleAngle(0.5);
    expect_vec(half * nvec3<double>(0, 0, 1), mid * nvec3<double>(0, 0, 1), 1e-4, "scaleAngle ~ slerp mid");
  }

  // float smoke
  {
    nquat<float> q;
    q.fromAxisAngle(nvec3<float>(0, 1, 0), float(M_PI / 2));
    expect_vec(q * nvec3<float>(0, 0, 1), nvec3<float>(1, 0, 0), 1e-5f, "float 90 Y");
  }

  const int nfail = g_fails - fails_before;
  if (nfail == 0)
    std::cout << "nquat: ok\n";
  else
    std::cout << "nquat: " << nfail << " failed\n";
}
