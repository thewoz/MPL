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

#ifndef _H_MPL_CLI_PARAMS_H_
#define _H_MPL_CLI_PARAMS_H_

#include <cstdlib>
#include <cstdio>

#include <string>
#include <vector>
#include <any>
#include <variant>

#include <opencv2/opencv.hpp>


//*****************************************************************************/
// namespace mpl
//*****************************************************************************/
namespace mpl {
  
//  class param_base_t {
//
//  public:
//
//    enum type_t {INT, BOOL, REAL, STRING, IMAGE, OPTIONS, LIST, NONE};
//
//    type_t type;
//
//  };
  
  // classe base dei parametri; il distruttore virtuale serve ai dynamic_cast
  // con cui params_t verifica il tipo nei getter tipizzati
  class param_base_t {

  public:

    virtual ~param_base_t() = default;

  };
  
  template <class T>
  class param_t : public param_base_t {
    
  public:
    
    T value;
    
    // [USO] MPL: cameraSystem.hpp(12), opt.hpp(10), curl.hpp(8), params.hpp(7), opt.cpp(3), +6 file | COBBS: dynamicDebug.cpp(39), cells.cpp(36), undistort.cpp(33), main.cpp(29), cells4xLineage.cpp(24), +29 file | LIBS: points2d.hpp(38), points3d.hpp(20), track.hpp(14), handmatch.hpp(13), param.hpp(12), +10 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    T & get()  { return value; }
    
    
  };
  
  typedef param_t<int>         int_t;
  typedef param_t<double>      real_t;
  typedef param_t<bool>        bool_t;
  typedef param_t<cv::Mat>     image_t;
  typedef param_t<std::string> string_t;
  typedef param_t<cv::Mat>     mat_t;
  typedef param_t<cv::Point2f> point2d_t;
  typedef param_t<cv::Point3f> point3d_t;
  typedef param_t<cv::Size>    size2d_t;

  
  class options_t : public param_t<std::string>{
    
  public:

    std::vector<std::string> options;
    
    
    template<class... args>
    options_t(args... _values) {
      
      options =  {_values ... };
      
      value = "";
      
      //type = type_t::OPTIONS;
      
    }
    
    
    
  };
  
  
  template <class T>
  class range_param_t : public param_t<T> {
    
  public:
    
    T _min;
    T _max;
    
    range_param_t(T defaultValue, T min, T max) {
      
      param_t<T>::value = defaultValue;
      
      _min = min;
      _max = max;
      
    }
  
    // [USO] MPL: opt.hpp(2), params.hpp, tests.cpp  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    bool check() {
      
      if(param_t<T>::value >= _min && param_t<T>::value <= _max) return true;
      else return false;
      
      abort();
      
    }
    
    // [USO] MPL: orientation.hpp(4), params.hpp, range.hpp, multifit.hpp | COBBS: gui.hpp(9), main.cpp(5), histo.cpp, icaro.cpp, temi.cpp, +1 file | LIBS: trajectory2d.hpp(5), candidates.hpp(2), ellipse.hpp(2), worker.hpp  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    T min() const { return _min; }
    // [USO] MPL: orientation.hpp(12), reconstruction.hpp(9), range.hpp(3), loader.hpp(2), math.hpp(2), +4 file | COBBS: gui.hpp(21), dynamicDebug.cpp(10), main.cpp(10), cells.cpp(4), icaro.cpp(3), +5 file | LIBS: trajectory2d.hpp(5), cells.hpp, trifocal.hpp, ellipse.hpp, worker.hpp, +1 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    T max() const { return _max; }

  };
  
  
  typedef range_param_t<int>    int_range_t;
  typedef range_param_t<double> real_range_t;
  
  typedef param_t<std::vector<int>>         int_vector_t;
  typedef param_t<std::vector<double>>      real_vector_t;
  typedef param_t<std::vector<cv::Mat>>     img_vector_t;
  typedef param_t<std::vector<std::string>> string_vector_t;
  typedef param_t<std::vector<cv::Point2f>> point2d_vector_t;
  typedef param_t<std::vector<cv::Point3f>> point3d_vector_t;
  
  template <class T>
  using vector_t = param_t<std::vector<T>>;
  
  
  class params_t {
    
  public:
    
    // mappa NON proprietaria: i param_base_t* restano di proprieta' del
    // chiamante, che deve garantirne la vita per tutta la durata di params_t
    std::map<std::string, param_base_t *> params;
    
    
    param_base_t * & operator [] (const std::string & key) {
      
      return params[key];
      
    }
    
    
    template <class T>
    // [USO] MPL: orientation.hpp(4), params.hpp, range.hpp, multifit.hpp | COBBS: gui.hpp(9), main.cpp(5), histo.cpp, icaro.cpp, temi.cpp, +1 file | LIBS: trajectory2d.hpp(5), candidates.hpp(2), ellipse.hpp(2), worker.hpp  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    T min(const std::string & key){

      try {

        param_base_t * param = params.at(key);

        range_param_t<T> * typed = dynamic_cast<range_param_t<T> *>(param);

        if(typed == nullptr) {
          fprintf(stderr, "mpl::params_t::min() error: parameter '%s' is not a range parameter of the requested type\n", key.c_str());
          abort();
        }

        return typed->min();

      } catch (const std::out_of_range &) {

        fprintf(stderr, "mpl::params_t::min() error: parameter '%s' not found\n", key.c_str());
        abort();

      }

    }
    
    template <class T>
    // [USO] MPL: orientation.hpp(12), reconstruction.hpp(9), range.hpp(3), loader.hpp(2), math.hpp(2), +4 file | COBBS: gui.hpp(21), dynamicDebug.cpp(10), main.cpp(10), cells.cpp(4), icaro.cpp(3), +5 file | LIBS: trajectory2d.hpp(5), cells.hpp, trifocal.hpp, ellipse.hpp, worker.hpp, +1 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    T max(const std::string & key){

      try {

        param_base_t * param = params.at(key);

        range_param_t<T> * typed = dynamic_cast<range_param_t<T> *>(param);

        if(typed == nullptr) {
          fprintf(stderr, "mpl::params_t::max() error: parameter '%s' is not a range parameter of the requested type\n", key.c_str());
          abort();
        }

        return typed->max();

      } catch (const std::out_of_range &) {

        fprintf(stderr, "mpl::params_t::max() error: parameter '%s' not found\n", key.c_str());
        abort();

      }

    }
    
    template <class T>
    // [USO] MPL: opt.hpp(2), params.hpp, tests.cpp  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    bool check(const std::string & key){

      try {

        param_base_t * param = params.at(key);

        range_param_t<T> * typed = dynamic_cast<range_param_t<T> *>(param);

        if(typed == nullptr) {
          fprintf(stderr, "mpl::params_t::check() error: parameter '%s' is not a range parameter of the requested type\n", key.c_str());
          abort();
        }

        return typed->check();

      } catch (const std::out_of_range &) {

        fprintf(stderr, "mpl::params_t::check() error: parameter '%s' not found\n", key.c_str());
        abort();

      }
      
    }
    
    template <class T>
    // [USO] MPL: cameraSystem.hpp(12), opt.hpp(10), curl.hpp(8), params.hpp(7), opt.cpp(3), +6 file | COBBS: dynamicDebug.cpp(39), cells.cpp(36), undistort.cpp(33), main.cpp(29), cells4xLineage.cpp(24), +29 file | LIBS: points2d.hpp(38), points3d.hpp(20), track.hpp(14), handmatch.hpp(13), param.hpp(12), +10 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    T & get(const std::string & key) {

      try {

        param_base_t * param = params.at(key);

        param_t<T> * typed = dynamic_cast<param_t<T> *>(param);

        if(typed == nullptr) {
          fprintf(stderr, "mpl::params_t::get() error: parameter '%s' has a different type\n", key.c_str());
          abort();
        }

        return typed->get();

      } catch (const std::out_of_range &) {

        fprintf(stderr, "mpl::params_t::get() error: parameter '%s' not found\n", key.c_str());
        abort();

      }

    }

    template <class T>
    // [USO] MPL: cameraSystem.hpp(12), opt.hpp(10), curl.hpp(8), params.hpp(7), opt.cpp(3), +6 file | COBBS: dynamicDebug.cpp(39), cells.cpp(36), undistort.cpp(33), main.cpp(29), cells4xLineage.cpp(24), +29 file | LIBS: points2d.hpp(38), points3d.hpp(20), track.hpp(14), handmatch.hpp(13), param.hpp(12), +10 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    const T & get(const std::string & key) const {

      try {

        param_base_t * param = params.at(key);

        const param_t<T> * typed = dynamic_cast<const param_t<T> *>(param);

        if(typed == nullptr) {
          fprintf(stderr, "mpl::params_t::get() error: parameter '%s' has a different type\n", key.c_str());
          abort();
        }

        return typed->value;

      } catch (const std::out_of_range &) {

        fprintf(stderr, "mpl::params_t::get() error: parameter '%s' not found\n", key.c_str());
        abort();

      }

    }
    
  };
  
  
  
} // namespace mpl

#endif // _H_MPL_CLI_PARAMS_H_


