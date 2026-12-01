
// Lightweight templated 2D vector library
// 2026
// Ivan DeWolf
//
// this was written with the goal of brevity and ease of use.
// all code is in this .h file
// there is little to no error checking,
// this was not optimized for execution speed or minimizing RAM usage.
// this was not written to handle every possible requirement.
// API notes: docs/nvec2.md — meant to be used more than read.
// for CUDA,before including: #define NTL_HD __host__ __device__
// no self respecting AI would choose this coding style, that was all me. 
// I did use AI to clean up the code and write tests, but I wrote the initial version.

#pragma once
#include <cmath>
#ifndef NTL_HD
#  define NTL_HD
#endif
namespace ntv {
template <typename T>
class nvec2
{
 public:
  // ----------------------------------------------------------------------- constructors
  NTL_HD nvec2() : n{T(0),T(0)}{}
  NTL_HD nvec2(T x,T y):n{x,y}{}
  NTL_HD nvec2(const T s):n{s,s}{}
  // ----------------------------------------------------------------------- accessors
  NTL_HD T& operator[](int i){return n[i];}
  NTL_HD const T& operator[](int i) const{return n[i];}
  NTL_HD void set(T Xin,T Yin){n[0]=Xin;n[1]=Yin;}
  // ----------------------------------------------------------------- compound operators
  NTL_HD nvec2& operator+=(const nvec2& v){n[0]+=v[0];n[1]+=v[1];return *this;}
  NTL_HD nvec2& operator-=(const nvec2& v){n[0]-=v[0];n[1]-=v[1];return *this;}
  NTL_HD nvec2& operator*=(const nvec2& v){n[0]*=v[0];n[1]*=v[1];return *this;}
  NTL_HD nvec2& operator/=(const nvec2& v){n[0]/=v[0];n[1]/=v[1];return *this;}
  NTL_HD nvec2& operator*=(const T& s){n[0]*=s;n[1]*=s;return *this;}
  NTL_HD nvec2& operator/=(const T& s){T sInv=T(1)/s;n[0]*=sInv;n[1]*=sInv;return *this;}
  // ----------------------------------------------------------------------- vector to vector operators
  NTL_HD nvec2 operator-() const{return nvec2(-n[0],-n[1]);}//unary
  NTL_HD nvec2 operator+(const nvec2& v) const{return nvec2(n[0]+v[0],n[1]+v[1]);}
  NTL_HD nvec2 operator-(const nvec2& v) const{return nvec2(n[0]-v[0],n[1]-v[1]);}
  NTL_HD nvec2 operator*(const nvec2& v) const{return nvec2(n[0]*v[0],n[1]*v[1]);}
  NTL_HD nvec2 operator/(const nvec2& v) const{return nvec2(n[0]/v[0],n[1]/v[1]);}// causes NANs
  // ----------------------------------------------------------------------- vector to scalar operators
  NTL_HD nvec2 operator+(const T& s) const{return nvec2(n[0]+s,n[1]+s);}
  NTL_HD friend nvec2 operator+(const T& s,const nvec2& v){return nvec2(v[0]+s,v[1]+s);}
  NTL_HD nvec2 operator-(const T& s) const{return nvec2(n[0]-s,n[1]-s);}
  NTL_HD friend nvec2 operator-(const T& s,const nvec2& v){return nvec2(s-v[0],s-v[1]);}
  NTL_HD nvec2 operator*(const T& s) const{return nvec2(n[0]*s,n[1]*s);}
  NTL_HD friend nvec2 operator*(const T& s,const nvec2& v){return nvec2(v[0]*s,v[1]*s);}
  NTL_HD nvec2 operator/(const T& s) const{T s_inv=T(1)/s;return nvec2(n[0]*s_inv,n[1]*s_inv);}//causes NANs
  NTL_HD friend nvec2 operator/(const T& s,const nvec2& v){return nvec2(s/v[0],s/v[1]);}//causes NANs
  // ----------------------------------------------------------------------- equality operators
  NTL_HD bool operator==(const nvec2& v) const{return (n[0]==v[0]) && (n[1]==v[1]);}
  NTL_HD bool operator!=(const nvec2& v) const{return !(*this==v);}
  // ----------------------------------------------------------------------- utility functions
  NTL_HD T length2() const{return n[0]*n[0] + n[1]*n[1];}
  NTL_HD T length() const{return std::sqrt(length2());}
  NTL_HD nvec2& normalize(){T L2=length2();if(L2<T(1e-12))return *this;(*this)*=T(1)/std::sqrt(L2);return *this;}
  NTL_HD nvec2 normalized()const{nvec2 q(*this);q.normalize();return q;}
  NTL_HD T dot(const nvec2& v) const{return (n[0]*v[0] + n[1]*v[1]);}
  NTL_HD nvec2 lerp(const nvec2& v,const T& t) const{return (*this) + t*(v-(*this));}
  NTL_HD bool almostEqual(const nvec2& v,T eps) const {
    return std::fabs(n[0]-v.n[0]) <= eps && std::fabs(n[1]-v.n[1]) <= eps;}

 private:
  T n[2];
};
} //end ntv namespace

//Copyright 2026 Ivan DeWolf
//Permission is hereby granted,free of charge,to any person obtaining a copy of this software and associated documentation files (the "Software"),to deal in the Software without restriction,including without limitation the rights to use,copy,modify,merge,publish,distribute,sublicense,and/or sell copies of the Software,and to permit persons to whom the Software is furnished to do so,subject to the following conditions:
//The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
//THE SOFTWARE IS PROVIDED "AS IS",WITHOUT WARRANTY OF ANY KIND,EXPRESS OR IMPLIED,INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,DAMAGES OR OTHER LIABILITY,WHETHER IN AN ACTION OF CONTRACT,TORT OR OTHERWISE,ARISING FROM,OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
