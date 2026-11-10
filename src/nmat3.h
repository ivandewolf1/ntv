
// Nano templated matrix3 library
// Note that matrices are row-major
// 2026
// Ivan DeWolf
// This is not documented, or written for ease of comprehension. 
// Basically, this is not meant to be read, It's meant to be used.
// for CUDA, before including: #define NTV_HD __host__ __device__

#pragma once
#include <cmath>
#include "nvec2.h"
#include "nvec3.h"
#include "nquat.h"
#ifndef NTV_HD
#  define NTV_HD
#endif
namespace ntv {
template <typename T>
class nmat3 // nano matrix 3, row-major 3x3 matrices for geometric transforms
{
 public:
  // ------------------------------------------------- constructors
  NTV_HD nmat3(){this->identity();}
  NTV_HD nmat3(const nvec3<T>& a, const nvec3<T>& b, const nvec3<T>& c){setRows(a,b,c);}
  NTV_HD nmat3(T zz,T zo,T zt,T oz,T oo,T ot,T tz,T to,T tt) {
    n[0]=zz;n[1]=zo;n[2]=zt;n[3]=oz;n[4]=oo;n[5]=ot;n[6]=tz;n[7]=to;n[8]=tt;}
  // ----------------------------------------------- element access
  NTV_HD T& operator [] (int i) { return n[i]; }
  NTV_HD const T& operator[](int i) const { return n[i]; }
  NTV_HD T& operator() (int r, int c) { return n[(r*3) + c]; }
  NTV_HD const T& operator()(int r, int c) const { return n[(r * 3) + c]; }
  NTV_HD T get(int r, int c) const { return n[(r*3) + c]; }// get() is const
  NTV_HD void setCols(const nvec3<T>& a, const nvec3<T>& b, const nvec3<T>& c){n[0]=a[0]; n[1]=b[0]; n[2]=c[0];
    n[3]=a[1]; n[4]=b[1]; n[5]=c[1];n[6]=a[2]; n[7]=b[2]; n[8]=c[2];}
  NTV_HD void setRows(const nvec3<T>& a, const nvec3<T>& b, const nvec3<T>& c){
    n[0]=a[0]; n[1]=a[1]; n[2]=a[2];n[3]=b[0]; n[4]=b[1]; n[5]=b[2];n[6]=c[0]; n[7]=c[1]; n[8]=c[2];}
  NTV_HD void setRow(int i,const nvec3<T>& v){n[(3*i)+0]=v[0]; n[(3*i)+1]=v[1]; n[(3*i)+2]=v[2];}
  NTV_HD nvec3<T> getRow(int i)const{return nvec3<T>(n[(3*i)+0], n[(3*i)+1], n[(3*i)+2]);}
  NTV_HD void setCol(int i,const nvec3<T>& v){n[(3*0)+i]=v[0]; n[(3*1)+i]=v[1]; n[(3*2)+i]=v[2];}
  NTV_HD nvec3<T> getCol(int i)const{return nvec3<T>(n[(3*0)+i], n[(3*1)+i], n[(3*2)+i]);}
  // -------------------------------------------- matrix3 scalar operators
  NTV_HD nmat3& operator *= (const T& s){for(int i=0; i<9; ++i)n[i]*=s;return *this;}
  NTV_HD nmat3& operator /= (const T& s){for(int i=0; i<9; ++i)n[i]/=s;return *this;}
  NTV_HD friend nmat3 operator*(const nmat3& m,T s){nmat3 out;for(int i=0; i<9; ++i)out[i]=m[i]*s;return out;}
  NTV_HD friend nmat3 operator*(T s, const nmat3& m){return m*s;}
  NTV_HD friend nmat3 operator/(const nmat3& m,T s){nmat3 out;for(int i=0; i<9; ++i)out[i]=m[i]/s;return out;}
  // ------------------------------------------- matrix3 vector operators (this needs to be highly performant)
  NTV_HD nvec3<T> operator*(const nvec3<T>& v) const {return nvec3<T>(n[0]*v[0] + n[1]*v[1] + n[2]*v[2],
        n[3]*v[0] + n[4]*v[1] + n[5]*v[2],n[6]*v[0] + n[7]*v[1] + n[8]*v[2]);}
  // 2D affine: treat v as (x,y,1), return xy (no w-divide)
  NTV_HD nvec2<T> operator*(const nvec2<T>& v) const {
    return nvec2<T>(n[0]*v[0] + n[1]*v[1] + n[2], n[3]*v[0] + n[4]*v[1] + n[5]);}
  // ----------------------------------------- matrix3 quaternion operators
  NTV_HD void fromNquat(const nquat<T>& q) {
    const nvec3<T> qv = q.imag();const T w = q.real();
    const T x2=qv[0]*qv[0], y2=qv[1]*qv[1], z2=qv[2]*qv[2], sx=w*qv[0], sy=w*qv[1], sz=w*qv[2], xz=qv[0]*qv[2], yz=qv[1]*qv[2], xy=qv[0]*qv[1];
    // right-hand R for column vectors (matches nquat * v)
    n[0]=1-2*(y2+z2); n[1]=2*(xy-sz); n[2]=2*(xz+sy);
    n[3]=2*(xy+sz);  n[4]=1-2*(x2+z2); n[5]=2*(yz-sx);
    n[6]=2*(xz-sy);  n[7]=2*(yz+sx);  n[8]=1-2*(x2+y2);
  }
  NTV_HD nquat<T> toNquat() const {
    const T trace = get(0, 0) + get(1, 1) + get(2, 2);
    if (trace > 0) { T s=std::sqrt(trace+1)*2; T oneOverS=T(1)/s; T r=T(0.25)*s;
      nvec3<T> v{(n[7]-n[5])*oneOverS,(n[2]-n[6])*oneOverS,(n[3]-n[1])*oneOverS}; return nquat<T>(r, v);}
    if (n[0]>n[4]&&n[0]>n[8]) { T s=std::sqrt(n[0]-n[4]-n[8]+1)*2; T oneOverS=T(1)/s; T r=(n[7]-n[5])*oneOverS;
      nvec3<T> v{ T(0.25)*s, (n[3]+n[1])*oneOverS, (n[6]+n[2])*oneOverS }; return nquat<T>(r, v); }
    if (n[4] > n[8]) { T s=std::sqrt(n[4]-n[0]-n[8]+1)*2; T oneOverS=T(1)/s; T r=(n[2]-n[6])*oneOverS;
      nvec3<T> v{ (n[3]+n[1])*oneOverS, T(0.25)*s, (n[5]+n[7])*oneOverS }; return nquat<T>(r, v); }
    T s=std::sqrt(n[8]-n[0]-n[4]+1)*2; T oneOverS=T(1)/s; T r=(n[3]-n[1])*oneOverS;
    nvec3<T> v{ (n[6]+n[2])*oneOverS, (n[5]+n[7])*oneOverS, T(0.25)*s }; return nquat<T>(r, v);
  }
  // ----------------------------------------- matrix3 matrix3 operators
  NTV_HD nmat3& operator += (const nmat3& m){for(int i=0; i<9; ++i)n[i]+=m[i];return *this;}
  NTV_HD nmat3& operator -= (const nmat3& m){for(int i=0; i<9; ++i)n[i]-=m[i];return *this;}
  NTV_HD nmat3 operator+(const nmat3& m) const {nmat3 out;for(int i=0; i<9; ++i)out[i]=n[i]+m[i];return out;}
  NTV_HD nmat3 operator-(const nmat3& m) const {nmat3 out;for(int i=0; i<9; ++i)out[i]=n[i]-m[i];return out;}
  NTV_HD friend nmat3 operator*(const nmat3& A, const nmat3& B) {nmat3 out;for (int i = 0; i < 3; ++i) {
    for(int j=0; j<3; ++j) {T sum{};for (int k=0; k<3; ++k) {sum += A.get(i,k)*B.get(k,j);}out(i,j)=sum;}}return out;}
  NTV_HD nmat3& operator *= (const nmat3& m){ *this = (*this) * m; return *this; }
  // -------------------------------------------- equality functions
  NTV_HD bool operator == (const nmat3& m)const{for(int i=0; i<9; ++i)if(n[i]!=m[i])return false;return true;}
  NTV_HD bool operator != (const nmat3& m)const{return !(*this==m);}
  NTV_HD bool almostEqual(const nmat3& m,T eps)const{for(int i=0;i<9;++i){if(std::fabs(n[i]-m.n[i])>eps)return false;}return true;}
  // ---------------------------------------------- mutators
  NTV_HD void identity(){n[0]=1;n[1]=0;n[2]=0;n[3]=0;n[4]=1;n[5]=0;n[6]=0;n[7]=0;n[8]=1;}
  NTV_HD void transpose(){nvec3<T> A,B,C;A.set(n[0],n[3],n[6]);
    B.set(n[1],n[4],n[7]);C.set(n[2],n[5],n[8]);setRows(A,B,C);}
  // --------------------------------------------- utility functions
  NTV_HD void rotate(const nvec3<T>& Axis, T angle) {// angle in Radians
    if(std::abs(angle)<1e-7 || (Axis.length2()<1e-12))return;
    T c=std::cos(angle);T s=std::sin(angle);T t=T(1)-c;nvec3<T> a=Axis.normalized();T x=a[0];T y=a[1];T z=a[2];
    nmat3<T> R(nvec3<T>(t*x*x + c,t*x*y - s*z,t*x*z + s*y),nvec3<T>(t*x*y + s*z,t*y*y + c,t*y*z - s*x),
      nvec3<T>(t*x*z - s*y,t*y*z + s*x,t*z*z + c));*this = *this*R;}
  NTV_HD T determinant2d(int a, int b, int c, int d)const{return n[a] * n[d] - n[c] * n[b];}
  NTV_HD T determinant()const{T ab=determinant2d(3,6,4,7);T ac=determinant2d(3,6,5,8);
    T bc=determinant2d(4,7,5,8);T a=n[0]*bc;T b=n[1]*ac;T c=n[2]*ab;return a-b+c;}
  NTV_HD nmat3<T> inverse() const {nmat3<T> a;a.n[0]=(n[4]*n[8]-n[5]*n[7]);a.n[1]=-(n[1]*n[8]-n[2]*n[7]);a.n[2]=(n[1]*n[5]-n[2]*n[4]);
    a.n[3]=-(n[3]*n[8]-n[5]*n[6]);a.n[4]=(n[0]*n[8]-n[2]*n[6]);a.n[5]=-(n[0]*n[5]-n[2]*n[3]);
    a.n[6]=(n[3]*n[7]-n[4]*n[6]);a.n[7]=-(n[0]*n[7]-n[1]*n[6]);a.n[8]=(n[0]*n[4]-n[1]*n[3]);
    const T det = n[0]*a.n[0] + n[1]*a.n[3] + n[2]*a.n[6];if (det == T(0)) return nmat3<T>();
    const T invDet = T(1) / det;for (int i = 0; i < 9; ++i) a.n[i] *= invDet;return a;}
  // view-style linear: setRows(right, up, forward) so M * look ≈ (0,0,1); forward is row 2
  NTV_HD void lookat(nvec3<T> look){lookat(look, nvec3<T>(T(0),T(1),T(0)));}
  NTV_HD void lookat(nvec3<T> look, nvec3<T> up){nvec3<T> f = look.normalized();nvec3<T> u = up.normalized();
    if (std::abs(f.dot(u)) > 0.9999) u = (std::abs(f[2])<0.9999) ? nvec3<T>(T(0),T(0),T(1)):nvec3<T>(T(1),T(0),T(0));
    nvec3<T> r = u.cross(f);if (r.dot(r) > 0) r /= std::sqrt(r.dot(r));else r = nvec3<T>(T(1), T(0), T(0));
    nvec3<T> u2 = f.cross(r);setRows(r, u2, f);}
private:
  T n[9];
};
} //end ntv namespace

//Copyright 2025 Ivan DeWolf
//Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:
//The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
//THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
