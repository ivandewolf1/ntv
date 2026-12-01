// Lightweight templated quaternion library
// 2026
// Ivan DeWolf
//
// this was written with the goal of brevity and ease of use.
// all code is in this .h file
// there is no error checking,
// this was not optimized for execution speed or minimizing RAM usage.
// this was not written to handle every possible requirement.
// see https://google.github.io/mathfu/quaternion_8h_source.html
// API notes: docs/nquat.md — meant to be used more than read.
// for CUDA,before including: #define NTL_HD __host__ __device__
// no self respecting AI would choose this coding style, that was all me. 
// I did use AI to clean up the code and write tests, but I wrote the initial version.

#pragma once
#include <cmath>
#include "nvec3.h"
#ifndef NTL_HD
#  define NTL_HD
#endif
namespace ntv {
    template <typename T>
    class nquat // nano quaternion,quaternions for geometric transforms
    {
    public:
        // ------------------------------------------------- constructors
        NTL_HD nquat(){this->identity();}
        NTL_HD nquat(T i,T j,T k,T r):n{i,j,k,r}{}
        NTL_HD nquat(T r,const nvec3<T>& ijk):n{ijk[0],ijk[1],ijk[2],r}{}
        // ----------------------------------------------- element access operators
        NTL_HD T& operator [] (int i){return n[i];}
        NTL_HD const T& operator[](int i)const{return n[i];}
        NTL_HD void set(T r,const nvec3<T>& ijk){n[0]=ijk[0];n[1]=ijk[1];n[2]=ijk[2];n[3]=r;}
        NTL_HD T real()const{return n[3];}//real,scalar component of this quaternion
        NTL_HD nvec3<T> imag()const{return nvec3<T>(n[0],n[1],n[2]);}//imaginary,vector component of this quaternion
        // ---------------------------------------------- mutators
        NTL_HD nquat& operator *= (const T& s){n[0]*=s;n[1]*=s;n[2]*=s;n[3]*=s;return *this;}
        NTL_HD void identity(){n[0]=0;n[1]=0;n[2]=0;n[3]=1;}
        NTL_HD void normalize(){T L2=length2();if(L2<T(1e-12))return;*this*=T(1)/std::sqrt(L2);}
        NTL_HD void fromAxisAngle(const nvec3<T>& axis,T angle){T halfAngle=T(0.5)*angle;
            set(std::cos(halfAngle),axis.normalized()*std::sin(halfAngle));normalize();}
        // ----------------------------------------------- builders
        NTL_HD nquat normalized()const{nquat q(*this);q.normalize();return q;}
        NTL_HD nquat conjugate()const{return nquat(-n[0],-n[1],-n[2],n[3]);}// for unit q this is the inverse
        // ------------------------------------------- quaternion vector operator (rotate vector) assumes unit quat
        NTL_HD nvec3<T> operator*(const nvec3<T>& v)const{
            T rr=real()+real();return rr*imag().cross(v)+(rr*real()-1)*v+2*imag().dot(v)*imag();}
        // ----------------------------------------- quaternion quaternion operator
        NTL_HD friend nquat operator*(const nquat& qA,const nquat& qB){
            T r = qA.real()*qB.real()-qA.imag().dot(qB.imag());
            nvec3<T> i = qA.real()*qB.imag()+qB.real()*qA.imag()+qA.imag().cross(qB.imag());return nquat(r,i);}
       // --------------------------------------------- utility functions
        NTL_HD T length2() const {return n[0]*n[0] + n[1]*n[1] + n[2]*n[2] + n[3]*n[3];}
        NTL_HD T length() const {return std::sqrt(length2());}
        NTL_HD T dot(const nquat& qB)const{return real()*qB.real()+imag().dot(qB.imag());}
        NTL_HD bool almostEqual(const nquat& q,T eps) const{
            for(int i=0;i<4;++i){if(std::fabs(n[i]-q.n[i])>eps)return false;}return true;}

        NTL_HD nquat scaleAngle(T s) const {
            nvec3<T> axis;T angle;toAxisAngle(axis,angle);
            nquat q;q.fromAxisAngle(axis,angle * s);return q;}
        NTL_HD void toAxisAngle(nvec3<T>& axis,T& angle) const {
            axis=real()>=T(0)?imag():-imag();T v2=axis.length();
            if (v2 == T(0)){axis.set(1,0,0);angle=0;return;}
            axis.normalize();T wabs=real()>=T(0)?real():-real();angle=T(2)*std::atan2(v2,wabs);}
        NTL_HD nquat slerp(const nquat& q2,T tau) const { // spherical LERP, standard quat tool
            nquat qa=this->normalized();nquat qb=q2.normalized();T d=qa.dot(qb);if (d<T(0)){qb*=T(-1);d=-d;}
            if (d > T(0.9995)){const T Tinv=T(1)-tau;
                nquat res(qa[0]*Tinv+qb[0]*tau,qa[1]*Tinv+qb[1]*tau,qa[2]*Tinv+qb[2]*tau,qa[3]*Tinv+qb[3]*tau);
                return res.normalized();}
            nquat rel = (qa.conjugate() * qb).scaleAngle(tau);return qa * rel;}
        NTL_HD nvec3<T> perpendicular(const nvec3<T>& v)const {
            nvec3<T> axis = nvec3<T>(1,0,0).cross(v);
            if(axis.length2()<0.05)axis=nvec3<T>(0,1,0).cross(v);
            return axis;}
        NTL_HD void RotateFromTo(const nvec3<T> &v1,const nvec3<T> &v2){
            nvec3<T> start=v1.normalized();nvec3<T> end=v2.normalized();T dot_product=start.dot(end);
            if(dot_product>=0.99999847691){identity();return;} //cos(0.1°)=0.99999847691
            if(dot_product<=-0.99999847691){nvec3<T> axis=perpendicular(start).normalized();
                fromAxisAngle(axis,std::acos(T(-1)));return;}
            nvec3<T> crossProd = start.cross(end);set(T(1) + dot_product,crossProd);normalize();}
    private:
        T n[4];
    };
} //end ntv namespace


//Copyright 2026 Ivan DeWolf
//Permission is hereby granted,free of charge,to any person obtaining a copy of this software and associated documentation files (the "Software"),to deal in the Software without restriction,including without limitation the rights to use,copy,modify,merge,publish,distribute,sublicense,and/or sell copies of the Software,and to permit persons to whom the Software is furnished to do so,subject to the following conditions:
//The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
//THE SOFTWARE IS PROVIDED "AS IS",WITHOUT WARRANTY OF ANY KIND,EXPRESS OR IMPLIED,INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,DAMAGES OR OTHER LIABILITY,WHETHER IN AN ACTION OF CONTRACT,TORT OR OTHERWISE,ARISING FROM,OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
