/*
 * GNU GENERAL PUBLIC LICENSE
 *
 * Copyright (C) 2017-2026
 * Created by Leonardo Parisi (leonardo.parisi[at]gmail.com)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */


#ifndef _H_MPL_VISION_CAMERA_H_
#define _H_MPL_VISION_CAMERA_H_

#include <cstdlib>
#include <cstdio>

#include <cmath>
#include <cfloat>

#include <opencv2/opencv.hpp>

#include <mpl/vision/utils.hpp>

//*****************************************************************************/
// namespace mpl::vision
//*****************************************************************************/
namespace mpl::vision {
  
  //*****************************************************************************/
  // camera_t
  //*****************************************************************************/
  class camera_t {
    
  public:
    
    // internal parameter of the camera
    cv::Mat K;
    
    // projection matrix of the camera
    cv::Mat P;
    
    // rotation angles
    cv::Vec3d R;
    
     // translation vector
    cv::Vec3d T;
    
    // distortion coefficients
    std::vector<double> distCoeffs;

    // sensor size (in pixel unit)
    cv::Size sensor;
    
    // sensor pixel size (in meter)
    double pixelSize;

    // lens focal length (in meter)
    cv::Point2d focalLength;

    // openGL near and far clipping planes
    double farClippingPlan;
    double nearClippingPlan;
    
    // openGL model view matrix
    cv::Mat glModelViewMatrix;
    
    // openGL projection matrix
    cv::Mat glProjectionMatrix;
    
    //****************************************************************************/
    // updateGlMatrices - aggiorna le matrici OpenGL da R (matrice 3x3) e T
    //****************************************************************************/
    // La modelview OpenGL (column-major) e' [R | T] con T vettore di
    // traslazione della trasformazione mondo->camera (P = K [R | T])
    //****************************************************************************/
    // [USO] MPL: camera.hpp(2)
    inline void updateGlMatrices(const cv::Mat & rotationalMatrix) {

      const double * _R = (const double *) rotationalMatrix.data;
      const double * _T = (const double *) &T[0];

      // update GL model view matrix
      float * _MM = (float *) glModelViewMatrix.data;

      _MM[0]  = (float)_R[0];   _MM[1]  = (float)_R[3];   _MM[2]  = (float)_R[6];   _MM[3]  = 0.0f;
      _MM[4]  = (float)_R[1];   _MM[5]  = (float)_R[4];   _MM[6]  = (float)_R[7];   _MM[7]  = 0.0f;
      _MM[8]  = (float)_R[2];   _MM[9]  = (float)_R[5];   _MM[10] = (float)_R[8];   _MM[11] = 0.0f;
      _MM[12] = (float)_T[0];   _MM[13] = (float)_T[1];   _MM[14] = (float)_T[2];   _MM[15] = 1.0f;

      // update GL projection matrix
      double width  = sensor.width  * pixelSize; // lunghezza sensore in metri
      double height = sensor.height * pixelSize; // altezza sensore in metri

      float n2n  = (float)(2.0 * nearClippingPlan);
      float n2nf = (float)(n2n * farClippingPlan);
      float nmf  = (float)(nearClippingPlan - farClippingPlan);
      float npf  = (float)(nearClippingPlan + farClippingPlan);

      float * _MP = (float *) glProjectionMatrix.data;

      _MP[0]  = (float)(n2n/width);    _MP[1]  = 0.0f;                   _MP[2]  = 0.0f;       _MP[3]  = 0.0f;
      _MP[4]  = 0.0f;                  _MP[5]  = (float)(n2nf/height);   _MP[6]  = 0.0f;       _MP[7]  = 0.0f;
      _MP[8]  = 0.0f;         _MP[9]  = 0.0f;           _MP[10] = npf/nmf;    _MP[11] = n2nf/nmf;
      _MP[12] = 0.0f;         _MP[13] = 0.0f;           _MP[14] = -1.0f;      _MP[15] = 0.0f;

    }

    //****************************************************************************/
    // update - ricostruisce P da K, R (angoli) e T, e aggiorna le matrici GL
    //****************************************************************************/
    // Contratto della classe: K, R, T sono la sorgente di verita'; i setter
    // li modificano e chiamano update() che ricostruisce P = K [R | T].
    // La direzione opposta (P -> K, R, T) e' updateFromProjection(), usata
    // da setProjectionMatrix() e dai loader.
    //****************************************************************************/
    // [USO] MPL: camera.hpp(28) | COBBS: cells.cpp(15), cells4x.cpp(6), cells4xLineage.cpp(6), gui.hpp(5), simulaZ.cpp(3), +2 file  [nome comune: possibili falsi positivi]
    inline void update() {

      cv::Mat rotationalMatrix;

      cv::Rodrigues(R, rotationalMatrix);

      // P = K [R | T]
      cv::Mat RT(3, 4, CV_64F);

      rotationalMatrix.copyTo(RT(cv::Rect(0, 0, 3, 3)));

      RT.at<double>(0,3) = T[0];
      RT.at<double>(1,3) = T[1];
      RT.at<double>(2,3) = T[2];

      cv::Mat prj = K * RT;

      prj.copyTo(P);

      updateGlMatrices(rotationalMatrix);

    }

    //****************************************************************************/
    // updateFromProjection - ricava K, R (angoli) e T da P
    //****************************************************************************/
    // cv::decomposeProjectionMatrix restituisce il centro camera C come
    // vettore omogeneo 4x1: va diviso per la quarta componente; il vettore
    // di traslazione della trasformazione mondo->camera e' t = -R*C
    //****************************************************************************/
    // [USO] MPL: camera.hpp(5)
    inline void updateFromProjection() {

      cv::Mat rotationalMatrix;
      cv::Mat C4;

      cv::decomposeProjectionMatrix(P, K, rotationalMatrix, C4);

      double cw = C4.at<double>(3);

      // [USO] MPL: utils.hpp(5), distance.hpp(3), math.hpp(2), alphaShape.hpp(2), mvee.hpp, +2 file | COBBS: cells4x.cpp(7), cells4xLineage.cpp(7), temi.cpp(3), clustering.cpp(2), como.cpp(2), +2 file | LIBS: histo2D.hpp(2), ellipse.hpp, custom_math.hpp
      if(std::abs(cw) <= DBL_EPSILON) {
        fprintf(stderr, "mpl::vision::camera_t::updateFromProjection() error: degenerate projection matrix (camera center at infinity)\n");
        abort();
      }

      double Cx = C4.at<double>(0) / cw;
      double Cy = C4.at<double>(1) / cw;
      double Cz = C4.at<double>(2) / cw;

      const double * _R = (const double *) rotationalMatrix.data;

      T[0] = -(_R[0]*Cx + _R[1]*Cy + _R[2]*Cz);
      T[1] = -(_R[3]*Cx + _R[4]*Cy + _R[5]*Cz);
      T[2] = -(_R[6]*Cx + _R[7]*Cy + _R[8]*Cz);

      cv::Rodrigues(rotationalMatrix, R);

      updateGlMatrices(rotationalMatrix);

    }
      
  public:
    
    //****************************************************************************/
    // camera_t
    //****************************************************************************/
    camera_t() {

      // K e P azzerate: gli elementi non impostati dai setter non devono
      // contenere memoria non inizializzata
      K = cv::Mat::zeros(3, 3, CV_64F);

      K.at<double>(2,2) = 1;

      P = cv::Mat::zeros(3, 4, CV_64F);

      distCoeffs.resize(8, 0.0);

      pixelSize = 1.0;

      nearClippingPlan = 0.1;
      farClippingPlan  = 1000.0;

      glModelViewMatrix  = cv::Mat::zeros(4, 4, CV_32F);

      glProjectionMatrix = cv::Mat::zeros(4, 4, CV_32F);

    }
    
    
    //****************************************************************************/
    // set/get focal length
    //****************************************************************************/
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    inline void setFocalLength(double value) {
      
      ((double*)K.data)[0] = ((double*)K.data)[4] = value / pixelSize;
      
      focalLength.x = focalLength.y = value;
      
      update();
    
    }
    
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    inline void setFocalLength(double valueX, double valueY) {
      
      ((double*)K.data)[0] = valueX / pixelSize;
      ((double*)K.data)[4] = valueY / pixelSize;
      
      focalLength.x = valueX; focalLength.y = valueY;
    
      update();
      
    }

    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    template<typename type> inline type getFocalLength() const {
      
      static_assert(std::is_same<type, cv::Point_<float>   >::value ||
                    std::is_same<type, cv::Point_<double>  >::value ||
                    std::is_same<type, cv::Vec<float,2>    >::value ||
                    std::is_same<type, cv::Vec<double,2>   >::value, "use a undefine specialization");
      
      // NOTE: from C++17 change in
      // if constexpr(true) ;
      
      return type(focalLength.x, focalLength.y);
      
    }
    
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    template <typename type> inline void getFocalLength(type & valueX, type & valueY) const { valueX = focalLength.x; valueY = focalLength.y; }
    
    
    //****************************************************************************/
    // set/get omega
    //****************************************************************************/
    // [USO] COBBS: temi.cpp(2) | LIBS: inparams.hpp  [conteggio cumulativo degli overload]
    inline void setOmega(double value) {
      
      ((double*)K.data)[0] = ((double*)K.data)[4] = value;
      
      focalLength.x = focalLength.y = value * pixelSize;
      
      update();
      
    }
    
    // [USO] COBBS: temi.cpp(2) | LIBS: inparams.hpp  [conteggio cumulativo degli overload]
    inline void setOmega(double valueX, double valueY) {
      
      ((double*)K.data)[0] = valueX;
      ((double*)K.data)[4] = valueY;
      
      focalLength.x = valueX * pixelSize; focalLength.y = valueY * pixelSize;
      
      update();
      
    }
    
    // [USO] MPL: testVision.cpp, tests.cpp | COBBS: calibration.cpp(3)  [conteggio cumulativo degli overload]
    template<typename type> inline type getOmega() const {
      
      static_assert(std::is_same<type, cv::Point_<float>   >::value ||
                    std::is_same<type, cv::Point_<double>  >::value ||
                    std::is_same<type, cv::Vec<float,2>    >::value ||
                    std::is_same<type, cv::Vec<double,2>   >::value, "use a undefine specialization");
      
      // NOTE: from C++17 change in
      // if constexpr(true) ;
      
      return type(((double*)K.data)[0], ((double*)K.data)[4]);
      
    }
    
    // [USO] MPL: testVision.cpp, tests.cpp | COBBS: calibration.cpp(3)  [conteggio cumulativo degli overload]
    template <typename type> inline void getOmega(type & valueX, type & valueY) const { valueX = ((double*)K.data)[0]; valueY = ((double*)K.data)[4]; }
    
    //****************************************************************************/
    // set/get sensor (size and pixelsize)
    //****************************************************************************/
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    inline void setSensor(int width, int height, double pixelsize, bool initOpticalCenter = true){
      
      sensor.width  = width;
      sensor.height = height;

      pixelSize = pixelsize;
      
      // aggiorno la focal length in K che deve essere espressa in pixel unit
      ((double*)K.data)[0] = focalLength.x / pixelSize;
      ((double*)K.data)[4] = focalLength.y / pixelSize;
      
      if(initOpticalCenter){
        ((double*)K.data)[2] = width  * 0.5;
        ((double*)K.data)[5] = height * 0.5;
      }
      
      update();
      
    }
    
                             // [USO] MPL: camera.hpp(2)  [conteggio cumulativo degli overload]
                             inline cv::Size getSensorSize()                            const { return sensor; }
                             // [USO] MPL: camera.hpp(2)  [conteggio cumulativo degli overload]
                             inline void     getSensorSize(cv::Size & size)             const { size = sensor; }
    // [USO] MPL: camera.hpp(2)  [conteggio cumulativo degli overload]
    template <typename type> inline void     getSensorSize(type & width, type & height) const { width  = sensor.width; height = sensor.height; }
    

    // [USO] MPL: camera.hpp(2)  [conteggio cumulativo degli overload]
    inline double getPixelSize()                   const { return pixelSize;       }
    // [USO] MPL: camera.hpp(2)  [conteggio cumulativo degli overload]
    inline void   getPixelSize(double & pixelsize) const { pixelsize = pixelSize; }
    // [USO] MPL: camera.hpp(2)  [conteggio cumulativo degli overload]
    inline void   getPixelSize(float  & pixelsize) const { pixelsize = (float)pixelSize; }

    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    template <typename T1, typename T2> inline void getSensor(T1 & width, T1 & height, T2 & pixelsize) const { getSensorSize(width, height); getPixelSize(pixelsize); }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    template <typename type>            inline void getSensor(cv::Size & size, type & pixelsize)       const { getSensorSize(size); getPixelSize(pixelsize); }
    
    
    //*****************************************************************************/
    // set/get camera optical center
    //*****************************************************************************/
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    inline void setOpticalCenter(double cx, double cy) { ((double*)K.data)[2] = cx; ((double*)K.data)[5] = cy; update(); }

    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    template<typename type> inline type getOpticalCenter() const {
      
      static_assert(std::is_same<type, cv::Point_<float>   >::value ||
                    std::is_same<type, cv::Point_<double>  >::value ||
                    std::is_same<type, cv::Vec<float,2>    >::value ||
                    std::is_same<type, cv::Vec<double,2>   >::value, "use a undefine specialization");
      
      // NOTE: from C++17 change in
      // if constexpr(true) ;
      
      return type(((double*)K.data)[2], ((double*)K.data)[5]);
      
    }
    
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    template <typename type> inline void getOpticalCenter(type & valueX, type & valueY) const { valueX =  ((double*)K.data)[2]; valueY =  ((double*)K.data)[5]; }

    
    //****************************************************************************/
    // set/get distortion coefficients
    //****************************************************************************/
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    inline void setDistortionCoefficients(double k1, double k2, double p1, double p2, double k3 = 0.0, double k4 = 0.0, double k5 = 0.0, double k6 = 0.0){
      distCoeffs[0] = k1; distCoeffs[1] = k2; distCoeffs[2] = p1; distCoeffs[3] = p2;
      distCoeffs[4] = k3; distCoeffs[5] = k4; distCoeffs[6] = k5; distCoeffs[7] = k6;
    }
    
    // [USO] MPL: cameraSystem.hpp(2)  [conteggio cumulativo degli overload]
    inline const std::vector<double> & getDistortionCoefficients() const { return distCoeffs; }
    // [USO] MPL: cameraSystem.hpp(2)  [conteggio cumulativo degli overload]
    inline void getDistortionCoefficients(std::vector<double> & arg) const { arg = distCoeffs; }

    
    //****************************************************************************/
    // set/update/get translation vector
    //****************************************************************************/
    // [USO] MPL: testVision.cpp(5), tests.cpp(5)  [conteggio cumulativo degli overload]
    inline void setTranslation(double x, double y, double z)  {                         T[0] = x;      T[1] = y;      T[2] = z;      update(); }
    // [USO] MPL: testVision.cpp(5), tests.cpp(5)  [conteggio cumulativo degli overload]
    template<typename type> inline void setTranslation(const cv::Point3_<type> & arg) { T[0] = arg.x;  T[1] = arg.y;  T[2] = arg.z;  update(); }
    // [USO] MPL: testVision.cpp(5), tests.cpp(5)  [conteggio cumulativo degli overload]
    template<typename type> inline void setTranslation(const cv::Vec<type,3>   & arg) { T[0] = arg[0]; T[1] = arg[1]; T[2] = arg[2]; update(); }

                            // [USO] MPL: camera.hpp(4)  [conteggio cumulativo degli overload]
                            inline void updateTranslation(double x, double y, double z)  { T[0] += x;      T[1] += y;      T[2] += z;      update(); }
    // [USO] MPL: camera.hpp(4)  [conteggio cumulativo degli overload]
    template<typename type> inline void updateTranslation(const cv::Point3_<type> & arg) { T[0] += arg.x;  T[1] += arg.y;  T[2] += arg.z;  update(); }
    // [USO] MPL: camera.hpp(4)  [conteggio cumulativo degli overload]
    template<typename type> inline void updateTranslation(const cv::Vec<type,3>   & arg) { T[0] += arg[0]; T[1] += arg[1]; T[2] += arg[2]; update(); }
    
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    inline void getTranslation(double & x, double & y, double & z) const { x = T[0]; y = T[1]; z = T[2]; }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    inline void getTranslation(float  & x, float  & y, float  & z) const { x = (float)T[0]; y = (float)T[1]; z = (float)T[2]; }

    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    template<typename type> inline void getTranslation(cv::Point3_<type> & arg) const { arg.x  = T[0]; arg.y  = T[1]; arg.z  = T[2]; }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    template<typename type> inline void getTranslation(cv::Vec<type,3>   & arg) const { arg[0] = T[0]; arg[1] = T[1]; arg[2] = T[2]; }

    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    template<typename type> inline type getTranslation() const {
      
      static_assert(std::is_same<type, cv::Point3_<float>  >::value ||
                    std::is_same<type, cv::Point3_<double> >::value ||
                    std::is_same<type, cv::Vec<float,3>    >::value ||
                    std::is_same<type, cv::Vec<double,3>   >::value, "use a undefine specialization");
      
      // NOTE: from C++17 change in
      // if constexpr(true) ;
     
      return type(T[0], T[1], T[2]);

    }
    
    
    //****************************************************************************/
    // set/update/get rotational angle
    //****************************************************************************/
                            // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
                            inline void setRotationAngle(double x, double y, double z)  { R[0] = x;      R[1] = y;      R[2] = z;      update(); }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    template<typename type> inline void setRotationAngle(const cv::Point3_<type> & arg) { R[0] = arg.x;  R[1] = arg.y;  R[2] = arg.z;  update(); }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    template<typename type> inline void setRotationAngle(const cv::Vec<type,3>   & arg) { R[0] = arg[0]; R[1] = arg[1]; R[2] = arg[2]; update(); }

                            // [USO] MPL: camera.hpp(4)  [conteggio cumulativo degli overload]
                            inline void updateRotationAngle(double x, double y, double z)  { R[0] += x;      R[1] += y;      R[2] += z;      update(); }
    // [USO] MPL: camera.hpp(4)  [conteggio cumulativo degli overload]
    template<typename type> inline void updateRotationAngle(const cv::Point3_<type> & arg) { R[0] += arg.x;  R[1] += arg.y;  R[2] += arg.z;  update(); }
    // [USO] MPL: camera.hpp(4)  [conteggio cumulativo degli overload]
    template<typename type> inline void updateRotationAngle(const cv::Vec<type,3>   & arg) { R[0] += arg[0]; R[1] += arg[1]; R[2] += arg[2]; update(); }
    
    // [USO] MPL: testVision.cpp, tests.cpp  [conteggio cumulativo degli overload]
    inline void getRotationAngle(double & x, double & y, double & z) const { x = R[0]; y = R[1]; z = R[2]; }
    // [USO] MPL: testVision.cpp, tests.cpp  [conteggio cumulativo degli overload]
    inline void getRotationAngle(float  & x, float  & y, float  & z) const { x = (float)R[0]; y = (float)R[1]; z = (float)R[2]; }
    
    // [USO] MPL: testVision.cpp, tests.cpp  [conteggio cumulativo degli overload]
    template<typename type> inline void getRotationAngle(cv::Point3_<type> & arg) const { arg.x  = R[0]; arg.y  = R[1]; arg.z  = R[2]; }
    // [USO] MPL: testVision.cpp, tests.cpp  [conteggio cumulativo degli overload]
    template<typename type> inline void getRotationAngle(cv::Vec<type,3>   & arg) const { arg[0] = R[0]; arg[1] = R[1]; arg[2] = R[2]; }
    
    // [USO] MPL: testVision.cpp, tests.cpp  [conteggio cumulativo degli overload]
    template<typename type> inline type getRotationAngle() const {
      
      static_assert(std::is_same<type, cv::Point3_<float>  >::value ||
                    std::is_same<type, cv::Point3_<double> >::value ||
                    std::is_same<type, cv::Vec<float,3>    >::value ||
                    std::is_same<type, cv::Vec<double,3>   >::value, "use a undefine specialization");
      
      // NOTE: from C++17 change in
      // if constexpr(true) ;
      
      return type(R[0], R[1], R[2]);
      
    }
    
    
    //****************************************************************************/
    // set/update camera position
    //****************************************************************************/
    // [USO] MPL: testVision.cpp, tests.cpp | COBBS: icaro.cpp(2)  [conteggio cumulativo degli overload]
    inline void setPosition   (double x, double y, double z, double ro, double pi, double ya) { updateTranslation(x, y, z); updateRotationAngle(ro, pi, ya); update(); }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    inline void updatePosition(double x, double y, double z, double ro, double pi, double ya) { updateTranslation(x, y, z); updateRotationAngle(ro, pi, ya); update(); }
    
    // [USO] MPL: testVision.cpp, tests.cpp | COBBS: icaro.cpp(2)  [conteggio cumulativo degli overload]
    template<typename T1, typename T2> inline void setPosition   (const T1 & argT, const T2 & argR) { updateTranslation(argT); updateRotationAngle(argR); update(); }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    template<typename T1, typename T2> inline void updatePosition(const T1 & argT, const T2 & argR) { updateTranslation(argT); updateRotationAngle(argR); update(); }

    
    //****************************************************************************/
    // set/get camera
    //****************************************************************************/
    // [USO] MPL: camera.hpp
    inline void setCameraMatrix(const cv::Mat & matrix, int width, int height, double pixelsize) {
      
      //TODO:
      //assert();
      
      if(((double*)matrix.data)[0] != ((double*)matrix.data)[4]) {
        fprintf(stderr, "mpl::vision::camera_t::setCameraMatrix() error: fx and fy must be equal\n");
        abort();
      }

      // copia profonda: K non deve condividere il buffer con la matrice del chiamante
      matrix.copyTo(K);

      pixelSize     = pixelsize;

      // che salvo in metri (focale_m = focale_px * pixelSize)
      focalLength.x   = ((double*)K.data)[0] * pixelSize;
      focalLength.y   = ((double*)K.data)[4] * pixelSize;

      sensor.width  = width;
      sensor.height = height;
  
      update();
      
    }
    
    // [USO] MPL: cameraSystem.hpp(2) | COBBS: FromParameters2Prjmat.cpp(3), calibration.cpp(3)  [conteggio cumulativo degli overload]
    inline const cv::Mat getCameraMatrix()                 const { return   K.clone(); }
    // [USO] MPL: cameraSystem.hpp(2) | COBBS: FromParameters2Prjmat.cpp(3), calibration.cpp(3)  [conteggio cumulativo degli overload]
    inline void          getCameraMatrix(cv::Mat & matrix) const { matrix = K.clone(); }
    
    
    //****************************************************************************/
    // set/get projection matrix
    //****************************************************************************/
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    inline void setProjectionMatrix(const cv::Mat & matrix, int width, int height, double pixelsize){

      matrix.copyTo(P);

      // ricava K, R, T (e le matrici GL) da P
      updateFromProjection();

      pixelSize     = pixelsize;

      sensor.width  = width;
      sensor.height = height;

      focalLength.x = ((double*)K.data)[0] * pixelSize;
      focalLength.y = ((double*)K.data)[4] * pixelSize;

    }
    
    // [USO] MPL: cameraSystem.hpp(14)  [conteggio cumulativo degli overload]
    inline const cv::Mat getProjectionMatrix()                 const { return   P.clone(); }
    // [USO] MPL: cameraSystem.hpp(14)  [conteggio cumulativo degli overload]
    inline void          getProjectionMatrix(cv::Mat & matrix) const { matrix = P.clone(); }

    
    //*****************************************************************************/
    // set/get rotational matrix
    //*****************************************************************************/
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    inline void setRotationalMatrix(const cv::Mat & matrix){
      
      //TODO:
      //assert and if rotational matrix

      cv::Rodrigues(matrix, R);
    
      update();
      
    }

    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    inline const cv::Mat getRotationalMatrix()                 const { cv::Mat matrix; cv::Rodrigues(R, matrix); return matrix; }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    inline void          getRotationalMatrix(cv::Mat & matrix) const { cv::Rodrigues(R, matrix); }
    
    
    //****************************************************************************/
    // get openGL projection matrix
    //****************************************************************************/
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    inline void          getGlProjection(cv::Mat & matrix)   const { matrix =           glProjectionMatrix.clone(); }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    inline void          getGlProjection(const float *& ptr) const { ptr    = (float *) glProjectionMatrix.data;    }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    inline const float * getGlProjection()                   const { return   (float *) glProjectionMatrix.data;    }

    
    //****************************************************************************/
    // get openGL modelView matrix
    //****************************************************************************/
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    inline void          getGlModelView(cv::Mat & matrix)   const { matrix =           glModelViewMatrix.clone(); }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    inline void          getGlModelView(const float *& ptr) const { ptr    = (float *) glModelViewMatrix.data;    }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
    inline const float * getGlModelView()                   const { return   (float *) glModelViewMatrix.data;    }
    
    
    //*****************************************************************************/
    // initCamera
    //*****************************************************************************/
    // [USO] MPL: camera.hpp(2)
    void initCamera(const std::string & string) {

      std::stringstream iss(string);

      double value;

      size_t valueRead = 0;

      K = cv::Mat::zeros(3, 3, CV_64F);
      K.at<double>(2,2) = 1;

      distCoeffs.clear();

      // il ciclo su "iss >> value" (e non su iss.good()) evita di usare
      // un valore stantio/non inizializzato quando l'estrazione fallisce
      while(iss >> value){

        if(valueRead < 4) {
          if(valueRead == 0) ((double*)K.data)[0] = value;
          if(valueRead == 1) ((double*)K.data)[2] = value;
          if(valueRead == 2) ((double*)K.data)[4] = value;
          if(valueRead == 3) ((double*)K.data)[5] = value;
        } else if(valueRead < 7){
          if(valueRead == 4) sensor.width  = (int)value;
          if(valueRead == 5) sensor.height = (int)value;
          if(valueRead == 6) pixelSize     = value;
        } else distCoeffs.push_back(value);

        ++valueRead;

      }

      if(valueRead < 11){
        fprintf(stderr, "mpl::vision::camera_t::initCamera() error: too few parameters in camera matrix\n");
        abort();
      }

      focalLength.x = ((double*)K.data)[0] * pixelSize;
      focalLength.y = ((double*)K.data)[4] * pixelSize;

      update();

    }

    
    //*****************************************************************************/
    // loadCamera
    //*****************************************************************************/
    // [USO] MPL: camera.hpp(3)  [conteggio cumulativo degli overload]
    void loadCamera(FILE * file, size_t line = 0) {
      
      std::size_t lineRead = 0;
      
      char str[PATH_MAX];
      
      // ciclo su tutte le linee del file
      // [USO] COBBS: cells4xLineage.cpp(3), FromDynamicLinksLabelToDynamicLinksId.cpp, FromPijkLabelToPijkId.cpp, FromPijkToTrajectories.cpp, zero.cpp, +2 file | LIBS: cells.hpp(4), exparams.hpp, points2d.hpp
      while(fgets(str, PATH_MAX, file)){
        
        if(lineRead == line)
          initCamera(str);
        
        ++lineRead;
        
      }
      
      if(lineRead <= line){
        fprintf(stderr, "mpl::vision::camera_t::loadCamera() error: too few lines in single camera matrix\n");
        abort();
      }

      if(lineRead > line+1){
        fprintf(stderr, "mpl::vision::camera_t::loadCamera() warning: too many lines in single camera matrix\n");
      }

    }
    
    //*****************************************************************************/
    // loadCamera
    //*****************************************************************************/
    // [USO] MPL: camera.hpp(3)  [conteggio cumulativo degli overload]
    void loadCamera(const std::string & string, size_t line = 0) {

      FILE * input = mpl::io::open(string, "r");
      
      loadCamera(input, line);
      
      mpl::io::close(input);
      
    }
    
    //*****************************************************************************/
    // loadProjectionMatrix - P e' la sorgente: ricava K, R, T da P
    //*****************************************************************************/
    // [USO] MPL: utils.hpp(3), cameraSystem.hpp, camera.hpp
    inline void initProjectionMatrix(const std::string & string){ mpl::vision::initProjectionMatrix(string, P); updateFromProjection(); }
    // [USO] MPL: utils.hpp(3), camera.hpp(2)  [conteggio cumulativo degli overload]
    inline void loadProjectionMatrix(FILE * file, std::size_t line = 0){ mpl::vision::loadProjectionMatrix(file, P, line); updateFromProjection(); }
    // [USO] MPL: utils.hpp(3), camera.hpp(2)  [conteggio cumulativo degli overload]
    inline void loadProjectionMatrix(const std::string & file, std::size_t line = 0){ mpl::vision::loadProjectionMatrix(file, P, line); updateFromProjection(); }

    //*****************************************************************************/
    // loadCameraMatrix - K e' la sorgente: ricostruisce P da K, R, T
    //*****************************************************************************/
    // [USO] MPL: utils.hpp(3), camera.hpp
    inline void initCameraMatrix(const std::string & string){ mpl::vision::initCameraMatrix(string, K); update(); }
    // [USO] MPL: utils.hpp(3), camera.hpp(2)  [conteggio cumulativo degli overload]
    inline void loadCameraMatrix(FILE * file, std::size_t line = 0){ mpl::vision::loadCameraMatrix(file, K, line); update(); }
    // [USO] MPL: utils.hpp(3), camera.hpp(2)  [conteggio cumulativo degli overload]
    inline void loadCameraMatrix(const std::string & file, std::size_t line = 0){ mpl::vision::loadCameraMatrix(file, K, line); update(); }


  }; // class camera_t
  
  
} // namespace mpl::vision



#endif // _H_MPL_VISION_CAMERA_H_

