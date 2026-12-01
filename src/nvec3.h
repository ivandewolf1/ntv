
// Lightweight templated vector library
// 2026
// Ivan DeWolf
//
// this was written with the goal of brevity and ease of use.
// all code is in this .h file
// there is little to no error checking,
// this was not optimized for execution speed or minimizing RAM usage.
// this was not written to handle every possible requirement.
// API notes: docs/nvec3.md — meant to be used more than read.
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
class nvec3
{
 public:
  // ----------------------------------------------------------------------- constructors
  NTL_HD nvec3() : n{T(0),T(0),T(0)}{}
  NTL_HD nvec3(T x,T y,T z):n{x,y,z}{}
  NTL_HD nvec3(const T s):n{s,s,s}{}
  // ----------------------------------------------------------------------- accessors
  NTL_HD T& operator[](int i){return n[i];}
  NTL_HD const T& operator[](int i)const{return n[i];}
  NTL_HD void set(T Xin,T Yin,T Zin){n[0]=Xin; n[1]=Yin; n[2]=Zin;}
  // ----------------------------------------------------------------- compound operators
  NTL_HD nvec3& operator+=(const nvec3& v){n[0]+=v[0]; n[1]+=v[1]; n[2]+=v[2]; return *this;}
  NTL_HD nvec3& operator-=(const nvec3& v){n[0]-=v[0]; n[1]-=v[1]; n[2]-=v[2]; return *this;}
  NTL_HD nvec3& operator*=(const nvec3& v){n[0]*=v[0]; n[1]*=v[1]; n[2]*=v[2]; return *this;}
  NTL_HD nvec3& operator/=(const nvec3& v){n[0]/=v[0]; n[1]/=v[1]; n[2]/=v[2]; return *this;}
  NTL_HD nvec3& operator*=(const T& s){n[0]*=s; n[1]*=s; n[2]*=s; return *this;}
  NTL_HD nvec3& operator/=(const T& s){T sInv=T(1)/s; n[0]*=sInv; n[1]*=sInv; n[2]*=sInv; return *this;}
  // ----------------------------------------------------------------------- vector to vector operators
  NTL_HD nvec3 operator-()const{return nvec3(-n[0],-n[1],-n[2]);}//unary
  NTL_HD nvec3 operator+(const nvec3& v)const{return nvec3(n[0]+v[0],n[1]+v[1],n[2]+v[2]);}
  NTL_HD nvec3 operator-(const nvec3& v)const{return nvec3(n[0]-v[0],n[1]-v[1],n[2]-v[2]);}
  NTL_HD nvec3 operator*(const nvec3& v)const{return nvec3(n[0]*v[0],n[1]*v[1],n[2]*v[2]);}// NOT a dot product
  NTL_HD nvec3 operator/(const nvec3& v)const{return nvec3(n[0]/v[0],n[1]/v[1],n[2]/v[2]);}// causes NANs
  // ----------------------------------------------------------------------- vector to scalar operators
  NTL_HD nvec3 operator+(const T& s) const{return nvec3(n[0]+s,n[1]+s,n[2]+s);}
  NTL_HD friend nvec3 operator+(const T& s,const nvec3& v){return nvec3(v[0]+s,v[1]+s,v[2]+s);}
  NTL_HD nvec3 operator-(const T& s) const{return nvec3(n[0]-s,n[1]-s,n[2]-s);}
  NTL_HD friend nvec3 operator-(const T& s,const nvec3& v){return nvec3(s-v[0],s-v[1],s-v[2]);}
  NTL_HD nvec3 operator*(const T& s) const{return nvec3(n[0]*s,n[1]*s,n[2]*s);}
  NTL_HD friend nvec3 operator*(const T& s,const nvec3& v){return nvec3(v[0]*s,v[1]*s,v[2]*s);}
  NTL_HD nvec3 operator/(const T& s) const{T s_inv=T(1)/s;return nvec3(n[0]*s_inv,n[1]*s_inv,n[2]*s_inv);}//causes NANs
  NTL_HD friend nvec3 operator/(const T& s,const nvec3& v){return nvec3(s/v[0],s/v[1],s/v[2]);}//causes NANs
  // ----------------------------------------------------------------------- equality operators
  NTL_HD bool operator==(const nvec3& v)const{return (n[0]==v[0]) && (n[1]==v[1]) && (n[2]==v[2]);}
  NTL_HD bool operator!=(const nvec3& v)const{return !(*this==v);}
  // ----------------------------------------------------------------------- utility functions
  NTL_HD T length2() const{return n[0]*n[0] + n[1]*n[1] + n[2]*n[2];}
  NTL_HD T length() const{return std::sqrt(length2());}
  NTL_HD nvec3& normalize(){T L2=length2();if(L2<1e-12)return *this;(*this)*=T(1)/std::sqrt(L2);return *this;}
  NTL_HD nvec3 normalized()const{nvec3 q(*this);q.normalize();return q;}
  NTL_HD T dot(const nvec3& v)const{return (n[0]*v[0] + n[1]*v[1] + n[2]*v[2]);}
  NTL_HD nvec3 cross(const nvec3& v)const{return nvec3(n[1]*v[2]-n[2]*v[1],n[2]*v[0]-n[0]*v[2],n[0]*v[1]-n[1]*v[0]);}
  NTL_HD nvec3 lerp(const nvec3& v,const T& t)const {return (*this)+t*(v-(*this));}
  NTL_HD bool almostEqual(const nvec3& v,T eps)const{
    return std::fabs(n[0]-v.n[0])<=eps && std::fabs(n[1]-v.n[1])<=eps && std::fabs(n[2]-v.n[2])<=eps;}

 private:
  T n[3];
};
} //end ntv namespace

//Copyright 2026 Ivan DeWolf
//Permission is hereby granted,free of charge,to any person obtaining a copy of this software and associated documentation files (the "Software"),to deal in the Software without restriction,including without limitation the rights to use,copy,modify,merge,publish,distribute,sublicense,and/or sell copies of the Software,and to permit persons to whom the Software is furnished to do so,subject to the following conditions:
//The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
//THE SOFTWARE IS PROVIDED "AS IS",WITHOUT WARRANTY OF ANY KIND,EXPRESS OR IMPLIED,INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,DAMAGES OR OTHER LIABILITY,WHETHER IN AN ACTION OF CONTRACT,TORT OR OTHERWISE,ARISING FROM,OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
