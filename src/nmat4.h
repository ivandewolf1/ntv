// nano templated row-major matrix4 library
// 2026
// Ivan DeWolf
//
// this was written with the goal of brevity and ease of use.
// all code is in this .h file
// there is no error checking,
// this was not optimized for execution speed or minimizing RAM usage.
// this was not written to handle every possible requirement.
// API notes: docs/nmat4.md — meant to be used more than read.
// for CUDA, before including: #define NTL_HD __host__ __device__
// no self respecting AI would choose this coding style, that was all me. 
// I did use AI to clean up the code and write tests, but I wrote the initial version.

#pragma once
#include <cmath>
#include "nvec3.h"
#include "nmat3.h"
#ifndef NTL_HD
#  define NTL_HD
#endif
namespace ntv {
template <typename T>
class nmat4 // nano matrix 4, row-major 4x4 matrices for geometric transforms
{
public:
  // ------------------------------------------------- constructors
  NTL_HD nmat4(){this->identity();}
  NTL_HD nmat4(const T& s){for(int i=0; i<16; ++i)n[i]=s;}
  NTL_HD nmat4(const nmat3<T>& m){identity();for(int i=0; i<3; ++i)for(int j=0; j<3; ++j)(*this)(i,j)=m(i,j);}
  // ----------------------------------------------- element access
  NTL_HD nmat4& operator += (const nmat4& m){for(int i=0; i<16; ++i)n[i]+=m[i];return *this;}
  NTL_HD nmat4& operator -= (const nmat4& m){for(int i=0; i<16; ++i)n[i]-=m[i];return *this;}
  NTL_HD nmat4& operator *= (const T& s){for(int i=0; i<16; ++i)n[i]*=s;return *this;}
  NTL_HD nmat4& operator /= (const T& s){for(int i=0; i<16; ++i)n[i]/=s;return *this;}
  NTL_HD T& operator [] (int i){return n[i];}
  NTL_HD const T& operator [] (int i)const{return n[i];}
  NTL_HD T& operator()(int r, int c){return n[(r*4) + c];}
  NTL_HD const T& operator()(int r, int c)const{return n[(r*4) + c];}
  NTL_HD T get(int r, int c)const{return n[(r*4) + c];}
  // first three of rows/cols (affine xyz); leaves w / bottom row alone unless col index 3
  NTL_HD void setCols(const nvec3<T>& a, const nvec3<T>& b, const nvec3<T>& c){setCol(0,a);setCol(1,b);setCol(2,c);}
  NTL_HD void setRows(const nvec3<T>& a, const nvec3<T>& b, const nvec3<T>& c){setRow(0,a);setRow(1,b);setRow(2,c);}
  NTL_HD void setRow(int i,const nvec3<T>& v){n[(4*i)+0]=v[0]; n[(4*i)+1]=v[1]; n[(4*i)+2]=v[2];}
  NTL_HD nvec3<T> getRow(int i)const{return nvec3<T>(n[(4*i)+0], n[(4*i)+1], n[(4*i)+2]);}
  NTL_HD void setCol(int i,const nvec3<T>& v){n[(4*0)+i]=v[0]; n[(4*1)+i]=v[1]; n[(4*2)+i]=v[2];}
  NTL_HD nvec3<T> getCol(int i)const{return nvec3<T>(n[(4*0)+i], n[(4*1)+i], n[(4*2)+i]);}
  NTL_HD void set(const nmat4& m){for(int i=0; i<16; ++i)n[i]=m[i];}
  // ---------------------------------------------- matrix4 scalar operators
  NTL_HD friend nmat4 operator*(const nmat4& m, T s){nmat4 out;for(int i=0; i<16; ++i)out[i]=m[i]*s;return out;}
  NTL_HD friend nmat4 operator*(T s, const nmat4& m) { return m * s; }
  NTL_HD friend nmat4 operator/(const nmat4& m, T s){nmat4 out;for(int i=0; i<16; ++i)out[i]=m[i]/s;return out;}
  // ------------------------------------------------ matrix4 vector operators
  NTL_HD T rowVMult(int index, const nvec3<T>& v)const{T out = T(0.0);
    for(int i=0;i<3;++i)out+=n[(index*4)+i]*v[i];return out+n[(index*4)+3];}
  NTL_HD friend nvec3<T> operator*(const nmat4& m, const nvec3<T>& v){
    return nvec3<T>(m.rowVMult(0, v), m.rowVMult(1, v), m.rowVMult(2, v));}//affine only
  // ------------------------------------------- matrix4 matrix3 operator
  NTL_HD nmat4& operator=(const nmat3<T>& m){this->identity();
    for(int i=0; i<3; ++i)for(int j=0; j<3; ++j)(*this)(i,j)=m(i,j);return *this;}
  NTL_HD nmat3<T> asM3()const{nmat3<T> out;
    for(int i=0; i<3; ++i)for(int j=0; j<3; ++j)out(i,j)=n[(i*4)+j];return out;}
  // ------------------------------------------- matrix4 matrix4 operators
  NTL_HD nmat4 operator+(const nmat4& m)const{nmat4 out;for(int i=0; i<16; ++i)out[i]=n[i]+m[i];return out;}
  NTL_HD nmat4 operator-(const nmat4& m)const{nmat4 out;for(int i=0; i<16; ++i)out[i]=n[i]-m[i];return out;}
  NTL_HD friend nmat4 operator*(const nmat4& mA, const nmat4& mB){nmat4 out(0);
    for(int i=0;i<4;++i)for(int j=0;j<4;++j)for(int k=0;k<4;++k)out(i,j)+=mA.get(i,k)*mB.get(k,j);return out;}
  NTL_HD nmat4& operator*=(const nmat4& m){*this=(*this)*m;return *this;}
  // ---------------------------------------- equality operators
  NTL_HD bool operator==(const nmat4& m)const{for(int i=0; i<16; ++i)if(n[i]!=m[i])return false;return true;}
  NTL_HD bool operator!=(const nmat4& m)const{return !(*this==m);}
  NTL_HD bool almostEqual(const nmat4& m,T eps)const{
    for(int i=0;i<16;++i){if(std::fabs(n[i]-m.n[i])>eps)return false;}return true;}
  // ------------------------------------------ utility functions
  NTL_HD void identity(){ for(int i=0;i<4;++i)for(int j=0;j<4;++j)if(i==j)n[i*4+j]=1;else n[i*4+j]=0;}
  NTL_HD void transpose(){
    nmat4<T> holder;
    for(int c=0;c<4;++c)for(int r=0;r<4;++r)holder(c,r) = n[(r*4) + c];
    for(int i=0; i<16; ++i)n[i] = holder[i];}
  NTL_HD void setRotation(const nvec3<T>& Axis, T angle) {nvec3<T> a=Axis.normalized();identity();
    T c = std::cos(angle); T s = std::sin(angle); T t = T(1) - c; nvec3<T> A,B,C;
    A.set(t*a[0]*a[0] + c, t*a[0]*a[1] - s*a[2], t*a[0]*a[2] + s*a[1]);
    B.set(t*a[0]*a[1] + s*a[2], t*a[1]*a[1] + c, t*a[1]*a[2] - s*a[0]);
    C.set(t*a[0]*a[2] - s*a[1], t*a[1]*a[2] + s*a[0], t*a[2]*a[2] + c);
    setRows(A, B, C);}
  NTL_HD void rotate(const nvec3<T>& Axis, T angle) {nmat4<T> Mr, result(0); Mr.setRotation(Axis, angle);
    for(int i=0;i<4;++i)for(int j=0;j<4;++j)for(int k=0;k<4;++k)result(i,j)+=get(i,k)*Mr.get(k,j);set(result);}
  NTL_HD void setRotation(const nvec3<T>& Rot){identity();nmat4<T> xyz[3];int idxA,idxB,idxC,idxD;
    for(int i=0; i<3; ++i){
      T Crot = std::cos(Rot[i]); T Srot = std::sin(Rot[i]);
      if(i==0){idxA=1;idxB=2;idxC=1;idxD=2;}
      if(i==1){idxA=0;idxB=2;idxC=2;idxD=0;}
      if(i==2){idxA=0;idxB=1;idxC=0;idxD=1;}
      xyz[i](idxA,idxA)=Crot; xyz[i](idxB,idxB)=Crot; xyz[i](idxC,idxD)=-Srot; xyz[i](idxD,idxC)=Srot;}
    set(xyz[0]*xyz[1]*xyz[2]);}
  NTL_HD void rotate(const nvec3<T>& Rot) {
    nmat4<T> Mr, result(0); Mr.setRotation(Rot);
    for(int i=0;i<4;++i)for(int j=0;j<4;++j)for(int k=0;k<4;++k)result(i,j)+=get(i,k)*Mr.get(k,j);
    set(result);}
  NTL_HD void translate(const nvec3<T>& v){n[3]+=v[0]; n[7]+=v[1]; n[11]+=v[2];}
  NTL_HD void scale(const nvec3<T>& v){for(int r=0; r<3; ++r){for(int c=0; c<3; ++c){n[(r*4)+c] *= v[c];}}}// column scaling
  NTL_HD T determinant2d(int a, int b, int c, int d)const{return n[a] * n[d] - n[c] * n[b];}
  NTL_HD T determinant()const{
    T ab=determinant2d(8,12,9,13);
    T ac=determinant2d(8,12,10,14);
    T ad=determinant2d(8,12,11,15);
    T bc=determinant2d(9,13,10,14);
    T bd=determinant2d(9,13,11,15);
    T cd=determinant2d(10,14,11,15);
    T ABC=n[4]*bc-n[5]*ac+n[6]*ab;
    T ACD=n[4]*cd-n[6]*ad+n[7]*ac;
    T ABD=n[4]*bd-n[5]*ad+n[7]*ab;
    T BCD=n[5]*cd-n[6]*bd+n[7]*bc;
    T one=n[0]*BCD;T two=n[1]*ACD;T three=n[2]*ABD;T four=n[3]*ABC;
    return one-two+three-four;}
  // adjugate = transpose of cofactor matrix
  NTL_HD nmat4 adjoint() const {
    const T a00=get(0,0), a01=get(0,1), a02=get(0,2), a03=get(0,3);
    const T a10=get(1,0), a11=get(1,1), a12=get(1,2), a13=get(1,3);
    const T a20=get(2,0), a21=get(2,1), a22=get(2,2), a23=get(2,3);
    const T a30=get(3,0), a31=get(3,1), a32=get(3,2), a33=get(3,3);
    // cofactors C_ij = (-1)^{i+j} * minor_ij
    const T c00 =  det3(a11,a12,a13, a21,a22,a23, a31,a32,a33);
    const T c01 = -det3(a10,a12,a13, a20,a22,a23, a30,a32,a33);
    const T c02 =  det3(a10,a11,a13, a20,a21,a23, a30,a31,a33);
    const T c03 = -det3(a10,a11,a12, a20,a21,a22, a30,a31,a32);
    const T c10 = -det3(a01,a02,a03, a21,a22,a23, a31,a32,a33);
    const T c11 =  det3(a00,a02,a03, a20,a22,a23, a30,a32,a33);
    const T c12 = -det3(a00,a01,a03, a20,a21,a23, a30,a31,a33);
    const T c13 =  det3(a00,a01,a02, a20,a21,a22, a30,a31,a32);
    const T c20 =  det3(a01,a02,a03, a11,a12,a13, a31,a32,a33);
    const T c21 = -det3(a00,a02,a03, a10,a12,a13, a30,a32,a33);
    const T c22 =  det3(a00,a01,a03, a10,a11,a13, a30,a31,a33);
    const T c23 = -det3(a00,a01,a02, a10,a11,a12, a30,a31,a32);
    const T c30 = -det3(a01,a02,a03, a11,a12,a13, a21,a22,a23);
    const T c31 =  det3(a00,a02,a03, a10,a12,a13, a20,a22,a23);
    const T c32 = -det3(a00,a01,a03, a10,a11,a13, a20,a21,a23);
    const T c33 =  det3(a00,a01,a02, a10,a11,a12, a20,a21,a22);
    // store C^T
    nmat4 out(0);
    out.n[0]=c00; out.n[1]=c10; out.n[2]=c20; out.n[3]=c30;
    out.n[4]=c01; out.n[5]=c11; out.n[6]=c21; out.n[7]=c31;
    out.n[8]=c02; out.n[9]=c12; out.n[10]=c22; out.n[11]=c32;
    out.n[12]=c03; out.n[13]=c13; out.n[14]=c23; out.n[15]=c33;
    return out;
  }
  NTL_HD nmat4 inverse()const{return adjoint()*(T(1)/determinant());}
  NTL_HD void extract(nvec3<T>& Trans,nvec3<T>& Rot,nvec3<T>& Scl)const{
    for(int i=0; i<3; ++i)Scl[i] = getCol(i).length(); Trans=getCol(3);
    // right-hand XYZ Euler matching setRotation: R = Rx * Ry * Rz
    Rot[0]=std::atan2(-(get(1,2)/Scl[2]),(get(2,2)/Scl[2]));
    T cosYangle = std::sqrt(std::pow((get(0,0)/Scl[0]), 2) + std::pow((get(0,1)/Scl[1]), 2));
    Rot[1]=std::atan2((get(0,2)/Scl[2]), cosYangle);
    T s=std::sin(Rot[0]); T c=std::cos(Rot[0]);
    Rot[2]=std::atan2(c*(get(1,0)/Scl[0])+s*(get(2,0)/Scl[0]), c*(get(1,1)/Scl[1])+s*(get(2,1)/Scl[1]));
  }
  // view matrix: view-style linear (M*look≈+Z) and translation -R*from so M*from≈0
  NTL_HD void lookat(const nvec3<T>& from, const nvec3<T>& to, const nvec3<T>& up) {
    nvec3<T> look=(to-from).normalized();nmat3<T> m3;m3.lookat(look,up);*this=m3;
    nvec3<T> t=-(m3*from);n[3]=t[0];n[7]=t[1];n[11]=t[2];}
  NTL_HD void lookat(const nvec3<T>& from, const nvec3<T>& to){lookat(from,to,nvec3<T>(T(0),T(1),T(0)));}
private:
  NTL_HD static T det3(T a,T b,T c, T d,T e,T f, T g,T h,T i){return a*(e*i-f*h)-b*(d*i-f*g)+c*(d*h-e*g);}
  T n[16];
};
} //end ntv namespace

//Copyright 2026 Ivan DeWolf
//Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:
//The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
//THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
