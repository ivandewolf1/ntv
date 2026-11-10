
// Lightweight templated vector library
// 2026
// Ivan DeWolf
//
// this was written with the goal of brevity and ease of use.
// all code is in this .h file
// there is little to no error checking, 
// this was not optimized for execution speed or mimimizing RAM usage.
// this was not written to handle every possible requirement.
// this is not documented, or written for ease of comprehension.
// This is not documented, or written for ease of comprehension. 
// Basically, this is not meant to be read, It's meant to be used.
// for CUDA, before including: #define NTV_HD __host__ __device__

#pragma once
#include <cmath>
#ifndef NTV_HD
#  define NTV_HD
#endif
namespace ntv {
template <typename T>
class nvec3
{
 public:
  // ----------------------------------------------------------------------- constructors
  NTV_HD nvec3() : n{T(0), T(0), T(0)} {}
  NTV_HD nvec3(T x, T y, T z) : n{x, y, z} {}
  NTV_HD nvec3(const T s) : n{s, s, s} {}
  // ----------------------------------------------------------------------- accessors
  NTV_HD T& operator[](int i) { return n[i]; }
  NTV_HD const T& operator[](int i) const { return n[i]; }
  NTV_HD void set(T Xin, T Yin, T Zin) { n[0]=Xin; n[1]=Yin; n[2]=Zin; }
  // ----------------------------------------------------------------- compound operators
  NTV_HD nvec3& operator+=(const nvec3& v) { n[0]+=v[0]; n[1]+=v[1]; n[2]+=v[2]; return *this; }
  NTV_HD nvec3& operator-=(const nvec3& v) { n[0]-=v[0]; n[1]-=v[1]; n[2]-=v[2]; return *this; }
  NTV_HD nvec3& operator*=(const nvec3& v) { n[0]*=v[0]; n[1]*=v[1]; n[2]*=v[2]; return *this; }
  NTV_HD nvec3& operator/=(const nvec3& v) { n[0]/=v[0]; n[1]/=v[1]; n[2]/=v[2]; return *this; }
  NTV_HD nvec3& operator*=(const T& s) { n[0]*=s; n[1]*=s; n[2]*=s; return *this; }
  NTV_HD nvec3& operator/=(const T& s) { auto sInv=1.0/s; n[0]*=sInv; n[1]*=sInv; n[2]*=sInv; return *this; }
  // ----------------------------------------------------------------------- vector to vector operators
  NTV_HD nvec3 operator-() const { return nvec3(-n[0],-n[1],-n[2]); }//unary
  NTV_HD nvec3 operator+(const nvec3& v) const { return nvec3(n[0]+v[0], n[1]+v[1], n[2]+v[2]); }
  NTV_HD nvec3 operator-(const nvec3& v) const { return nvec3(n[0]-v[0], n[1]-v[1], n[2]-v[2]); }
  NTV_HD nvec3 operator*(const nvec3& v) const { return nvec3(n[0]*v[0], n[1]*v[1], n[2]*v[2]); }// NOT a dot product
  NTV_HD nvec3 operator/(const nvec3& v) const { return nvec3(n[0]/v[0], n[1]/v[1], n[2]/v[2]); }// causes NANs
  // ----------------------------------------------------------------------- vector to scalar operators
  NTV_HD nvec3 operator+(const T& s) const { return nvec3(n[0]+s, n[1]+s, n[2]+s); }
  NTV_HD friend nvec3 operator+(const T& s, const nvec3& v) { return nvec3(v[0]+s, v[1]+s, v[2]+s); }
  NTV_HD nvec3 operator-(const T& s) const { return nvec3(n[0]-s, n[1]-s, n[2]-s); }
  NTV_HD friend nvec3 operator-(const T& s, const nvec3& v) { return nvec3(s-v[0], s-v[1], s-v[2]); }
  NTV_HD nvec3 operator*(const T& s) const { return nvec3(n[0]*s, n[1]*s, n[2]*s); }
  NTV_HD friend nvec3 operator*(const T& s, const nvec3& v) { return nvec3(v[0]*s, v[1]*s, v[2]*s); }
  NTV_HD nvec3 operator/(const T& s) const { T s_inv=1.0/s; return nvec3(n[0]*s_inv, n[1]*s_inv, n[2]*s_inv); }//causes NANs
  NTV_HD friend nvec3 operator/(const T& s, const nvec3& v) { return nvec3(s/v[0], s/v[1], s/v[2]); }//causes NANs
  // ----------------------------------------------------------------------- equality operators
  NTV_HD bool operator==(const nvec3& v) const { return (n[0]==v[0]) && (n[1]==v[1]) && (n[2]==v[2]); }
  NTV_HD bool operator!=(const nvec3& v) const { return !(*this==v); }
  // ----------------------------------------------------------------------- utility functions
  NTV_HD T length2() const { return n[0]*n[0] + n[1]*n[1] + n[2]*n[2]; }
  NTV_HD T length() const { return std::sqrt(length2()); }
  NTV_HD nvec3& normalize() { T L2=length2(); if(L2<1e-6) return *this; (*this)/=std::sqrt(L2); return *this; }
  NTV_HD nvec3 normalized() const { T L=length(); if(L<1e-6) L=1.0; return nvec3(n[0]/L, n[1]/L, n[2]/L); }
  NTV_HD T dot(const nvec3& v) const { return (n[0]*v[0] + n[1]*v[1] + n[2]*v[2]); }
  NTV_HD nvec3 cross(const nvec3& v) const {
    return nvec3(n[1]*v[2]-n[2]*v[1], n[2]*v[0]-n[0]*v[2], n[0]*v[1]-n[1]*v[0]); }
  NTV_HD nvec3 lerp(const nvec3& v, const T& t) const { return (*this) + t*(v-(*this)); }
  NTV_HD bool almostEqual(const nvec3& v, T eps) const {
    return std::fabs(n[0]-v.n[0]) <= eps && std::fabs(n[1]-v.n[1]) <= eps && std::fabs(n[2]-v.n[2]) <= eps; }

 private:
  T n[3];
};
} //end ntv namespace

//Copyright 2026 Ivan DeWolf
//Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:
//The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
//THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
