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



#ifndef _H_MPL_VISION_CAMERASYSTEM_H_
#define _H_MPL_VISION_CAMERASYSTEM_H_

#include <cstdlib>
#include <cstdio>

#include <array>
#include <tuple>
#include <type_traits>

#include <opencv2/opencv.hpp>

#include <mpl/core/stdio.hpp>

#include <mpl/math/geometry.hpp>

#include <mpl/vision/camera.hpp>
#include <mpl/vision/undistort.hpp>
#include <mpl/vision/reprojection.hpp>
#include <mpl/vision/reconstruction.hpp>
#include <mpl/vision/utils.hpp>

#define CAM(num) (size_t)(num-1)

//*****************************************************************************/
// namespace mpl::vision
//*****************************************************************************/
namespace mpl::vision {

  //*****************************************************************************/
  // namespace detail
  //*****************************************************************************/
  namespace detail {

    // Variadic trait: ::value is true only if all the template arguments
    // are exactly the same type.
    template <typename ... args>
    struct allsame : public std::false_type {};

    template <typename T>
    struct allsame<T> : public std::true_type {};

    template <typename T, typename ... args>
    struct allsame<T, T, args...> : public allsame<T, args ... > {};

  } // namespace detail

  //*****************************************************************************/
  // class cameraSystem_t
  //*****************************************************************************/
  template <std::size_t N>
  class cameraSystem_t {
    
  public:
    
    std::array<mpl::vision::camera_t, N> cameras;
    
    std::array< std::array<cv::Mat, N>, N> fundamentalMatrix;

  public:
    
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    inline std::size_t cameraNumber() const { return N; }
    
    //*****************************************************************************/
    // initFundamentalMatrix
    //*****************************************************************************/
    // [USO] MPL: cameraSystem.hpp
    void initFundamentalMatrix(){
      
      
      for(std::size_t i=0; i<N; ++i){
        
        fundamentalMatrix[i][i] = cv::Mat::eye(3,3, CV_64F);
        
        for(std::size_t j=i+1; j<N; ++j){
          
          mpl::vision::fundamentalFromProjections(cameras[i].getProjectionMatrix(), cameras[j].getProjectionMatrix(), fundamentalMatrix[i][j]);
          
          fundamentalMatrix[j][i] = fundamentalMatrix[i][j].t();
          
        }
        
      }

    }
    
    //*****************************************************************************/
    // undistort
    //*****************************************************************************/
    template<typename T>
    // [USO] MPL: undistort.hpp(4), cameraSystem.hpp(4) | COBBS: undistort.cpp(6), tofu.cpp(2), temi.cpp(2)  [conteggio cumulativo degli overload]
    void undistort(const T & src, T & dst, size_t camera) {

      if(camera >= N){
        fprintf(stderr, "mpl::vision::cameraSystem_t::undistort() error: camera index out of range\n");
        abort();
      }
      
      mpl::vision::undistort(src, dst, cameras[camera].getCameraMatrix(), cameras[camera].getDistortionCoefficients());

    }
    
    template<typename T>
    // [USO] MPL: undistort.hpp(4), cameraSystem.hpp(4) | COBBS: undistort.cpp(6), tofu.cpp(2), temi.cpp(2)  [conteggio cumulativo degli overload]
    void undistort(T & src, size_t camera) {

      if(camera >= N){
        fprintf(stderr, "mpl::vision::cameraSystem_t::undistort() error: camera index out of range\n");
        abort();
      }
      
      mpl::vision::undistort(src, src, cameras[camera].getCameraMatrix(), cameras[camera].getDistortionCoefficients());
      
    }

    
    //*****************************************************************************/
    // reproject
    //*****************************************************************************/
    template<typename T3D, class ... args>
    // [USO] MPL: reprojection.hpp(7), reconstruction.hpp(5), cameraSystem.hpp, testVision.cpp, tests.cpp | COBBS: tofu.cpp(10)
    void reproject(const T3D & point3D, args & ... list) {
      
      static_assert(sizeof...(list)==N, "Wrong params number");
      
      static_assert(detail::allsame<args ... >::value, "Params must have same types");
      
      typedef typename std::tuple_element<0, std::tuple<args...> >::type T;

      std::array<std::reference_wrapper<T>, N> points2D {list ... };
      
       for(size_t i=0; i<N; ++i)
         mpl::vision::reproject(point3D, points2D[i].get(), cameras[i].getProjectionMatrix());
      
    }

    //*****************************************************************************/
    // reconstruct
    //*****************************************************************************/
    template<typename T3D, class ... args>
    // [USO] MPL: reconstruction.hpp(6), cameraSystem.hpp(3), utils.hpp(2), testVision.cpp(2), tests.cpp(2) | COBBS: tofu.cpp(10), temi.cpp(2), dynamicCicero.cpp, cicero.cpp, como.cpp | LIBS: points3d.hpp  [conteggio cumulativo degli overload]
    void reconstruct(T3D & point3D, const args & ... list) {
      
      //static_assert(sizeof...(list)==N, "Wrong params number");
      
      static_assert(detail::allsame<args ... >::value, "Params must have same types");
      
      typedef typename std::tuple_element<0, std::tuple<args...> >::type T;
      
      std::array<std::reference_wrapper<const T>, sizeof...(list)> points2D {list ... };
      
      // [USO] MPL: geometry.hpp(4), loader.hpp | LIBS: param.hpp(2), line.hpp  [conteggio cumulativo degli overload]
      if constexpr (sizeof...(list)==3) {
        
        mpl::vision::reconstruct(points2D[0].get(), cameras[0].getProjectionMatrix(),
                            points2D[1].get(), cameras[1].getProjectionMatrix(),
                            points2D[2].get(), cameras[2].getProjectionMatrix(),
                            point3D);
        
      }
      
      static_assert(sizeof...(list)==3, "Wrong params number");

    }
    
    //*****************************************************************************/
    // reconstruct
    //*****************************************************************************/
    template<typename T3D, class ... args>
    // [USO] MPL: reconstruction.hpp(6), cameraSystem.hpp(3), utils.hpp(2), testVision.cpp(2), tests.cpp(2) | COBBS: tofu.cpp(10), temi.cpp(2), dynamicCicero.cpp, cicero.cpp, como.cpp | LIBS: points3d.hpp  [conteggio cumulativo degli overload]
    void reconstruct(T3D & point3D, size_t camA, size_t camB, const args & ... list) {
      
      //static_assert(sizeof...(list)==N, "Wrong params number");
      
      static_assert(detail::allsame<args ... >::value, "Params must have same types");
      
      typedef typename std::tuple_element<0, std::tuple<args...> >::type T;
      
      std::array<std::reference_wrapper<const T>, sizeof...(list)> points2D {list ... };
      
      // [USO] MPL: geometry.hpp(4), loader.hpp | LIBS: param.hpp(2), line.hpp  [conteggio cumulativo degli overload]
      if constexpr (sizeof...(list)==2) {
        
        mpl::vision::reconstruct(points2D[0].get(), cameras[camA].getProjectionMatrix(),
                            points2D[1].get(), cameras[camB].getProjectionMatrix(),
                            point3D);
        
      }
      
      static_assert(sizeof...(list)==2, "Wrong params number");
      
    }
    
    


    //*****************************************************************************/
    // reconstruct
    //*****************************************************************************/
    template<typename T3D, class ... args>
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    void findMatches(T3D & tuplet, double maxError, const args & ... list) {
      
      static_assert(sizeof...(list)==N, "Wrong params number");
      
      static_assert(detail::allsame<args ... >::value, "Params must have same types");
      
      typedef typename std::tuple_element<0, std::tuple<args...> >::type T;
      
      std::array<std::reference_wrapper<const T>, N> points2D {list ... };
      
      // [USO] MPL: geometry.hpp(4), loader.hpp | LIBS: param.hpp(2), line.hpp  [conteggio cumulativo degli overload]
      if constexpr (N==3) {
        
        const T & points2DC1 = points2D[0].get();
        const T & points2DC2 = points2D[1].get();
        const T & points2DC3 = points2D[2].get();

        cv::Mat prjMatC1 = cameras[0].getProjectionMatrix();
        cv::Mat prjMatC2 = cameras[1].getProjectionMatrix();
        cv::Mat prjMatC3 = cameras[2].getProjectionMatrix();

        for(size_t i=0; i<points2DC1.size(); ++i){
          
          for(size_t j=0; j<points2DC2.size(); ++j){
            
            cv::Vec3f lineEp12 = epipolarLine(points2DC1[i], CAM(1), CAM(2));
            
            double distEp1 = mpl::distance::fromLine(points2DC2[j], lineEp12);

            if(distEp1 > maxError*2) continue;
     
            for(size_t k=0; k<points2DC3.size(); ++k){
     
              double error = mpl::vision::reconstructionError(points2DC1[i], prjMatC1, points2DC2[j], prjMatC2, points2DC3[k], prjMatC3,  maxError);
              
              if(error<=maxError) {
                
                //tuplet.push_back(std::tuple<size_t, size_t, size_t, double>(i,j,k,error));
                tuplet.push_back(std::tuple<size_t, size_t, size_t>(i,j,k));   
                
              }
              
            } // for k
            
          } // for j
          
        } // for i
        
      }
      
      static_assert(N==3, "Wrong params number");
      
      //exit(0);
      
    }

    
    //*****************************************************************************/
    // reconstruct
    //*****************************************************************************/
    template<typename T3D, class ... args>
    // [USO] MPL: reconstruction.hpp(6), cameraSystem.hpp(3), utils.hpp(2), testVision.cpp(2), tests.cpp(2) | COBBS: tofu.cpp(10), temi.cpp(2), dynamicCicero.cpp, cicero.cpp, como.cpp | LIBS: points3d.hpp  [conteggio cumulativo degli overload]
    auto reconstruct(const args & ... list) { T3D out; reconstruct(out, list ...); return out; }
    
    //*****************************************************************************/
    // reconstructError
    //*****************************************************************************/
    template<class ... args>
    // [USO] MPL: testVision.cpp(2), tests.cpp(2), cameraSystem.hpp  [conteggio cumulativo degli overload]
    void reconstructError(double & error, double maxError, const args & ... list) {
      
      static_assert(sizeof...(list)==N, "Wrong params number");
      
      static_assert(detail::allsame<args ... >::value, "Params must have same types");
      
      typedef typename std::tuple_element<0, std::tuple<args...> >::type T;
      
      std::array<std::reference_wrapper<const T>, N> points2D {list ... };
      
      // [USO] MPL: geometry.hpp(4), loader.hpp | LIBS: param.hpp(2), line.hpp  [conteggio cumulativo degli overload]
      if constexpr (N==3) {
        
        error = mpl::vision::reconstructionError(points2D[0].get(), cameras[0].getProjectionMatrix(),
                                              points2D[1].get(), cameras[1].getProjectionMatrix(),
                                              points2D[2].get(), cameras[2].getProjectionMatrix(),
                                              maxError);
        
      }
      
      static_assert(N==3, "Wrong params number");
      
    }
    
    //*****************************************************************************/
    // reconstructError
    //*****************************************************************************/
    template<class ... args>
    // [USO] MPL: testVision.cpp(2), tests.cpp(2), cameraSystem.hpp  [conteggio cumulativo degli overload]
    double reconstructError(double maxError, const args & ... list) { double error; reconstructError(error, maxError, list ...); return error; }

    //*****************************************************************************/
    // epipolarLines
    //*****************************************************************************/
    template<typename T>
    // [USO] MPL: cameraSystem.hpp(2) | LIBS: handmatch.hpp(6), candidates.hpp(3)
    inline cv::Vec3f epipolarLine(const T & point, size_t cameraFrom, size_t cameraTo) {
      
      cv::Vec3f line;
      
      mpl::vision::epipolarLine(point, line, fundamentalMatrix[cameraTo][cameraFrom]);
      
      return line;
      
    }

    
    //*****************************************************************************/
    // loadProjectionMatrices
    //*****************************************************************************/
    // [USO] MPL: cameraSystem.hpp(2), testVision.cpp, tests.cpp
    void loadProjectionMatrices(const std::string & file) {

      FILE * input = mpl::io::open(file,"r");
      
      char line[PATH_MAX];
      
      size_t lineRead = 0;
      
      // ciclo su tutte le linee del file
      // [USO] COBBS: cells4xLineage.cpp(3), FromDynamicLinksLabelToDynamicLinksId.cpp, FromPijkLabelToPijkId.cpp, FromPijkToTrajectories.cpp, zero.cpp, +2 file | LIBS: cells.hpp(4), exparams.hpp, points2d.hpp
      while(fgets(line, PATH_MAX, input)){
        
        if(lineRead < N) cameras[lineRead].initProjectionMatrix(line);
        
        ++lineRead;
        
      }
      
      if(lineRead < N){
        fprintf(stderr, "mpl::vision::cameraSystem_t::loadProjectionMatrices() error: too few lines in '%s'\n", file.c_str());
        abort();
      }

      if(lineRead > N){
        fprintf(stderr, "mpl::vision::cameraSystem_t::loadProjectionMatrices() warning: too many lines in '%s'\n", file.c_str());
      }
      
      mpl::io::close(input);
      
      initFundamentalMatrix();

    }

    
  }; // class cameraSystem_t
  
  
  typedef cameraSystem_t<1> cameraSystem1_t;
  typedef cameraSystem_t<2> cameraSystem2_t;
  typedef cameraSystem_t<3> cameraSystem3_t;
  
  
  
  
  
  
  
  
  
  
  
  
  
  


} // namespace mpl::vision























#endif // _H_MPL_VISION_CAMERASYSTEM_H_
