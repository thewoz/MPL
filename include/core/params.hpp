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
#include <map>
#include <any>
#include <variant>

#include <mpl/core/opencv.hpp>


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
    
    T & get()  { return value; }
    
    
  };
  
  typedef param_t<int>         int_t;
  typedef param_t<double>      real_t;
  typedef param_t<bool>        bool_t;
  typedef param_t<std::string> string_t;

#ifdef MPL_HAS_OPENCV
  typedef param_t<cv::Mat>     image_t;
  typedef param_t<cv::Mat>     mat_t;
  typedef param_t<cv::Point2f> point2d_t;
  typedef param_t<cv::Point3f> point3d_t;
  typedef param_t<cv::Size>    size2d_t;
#endif

  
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
  
    bool check() {
      
      if(param_t<T>::value >= _min && param_t<T>::value <= _max) return true;
      else return false;
      
      abort();
      
    }
    
    T min() const { return _min; }
    T max() const { return _max; }

  };
  
  
  typedef range_param_t<int>    int_range_t;
  typedef range_param_t<double> real_range_t;
  
  typedef param_t<std::vector<int>>         int_vector_t;
  typedef param_t<std::vector<double>>      real_vector_t;
  typedef param_t<std::vector<std::string>> string_vector_t;

#ifdef MPL_HAS_OPENCV
  typedef param_t<std::vector<cv::Mat>>     img_vector_t;
  typedef param_t<std::vector<cv::Point2f>> point2d_vector_t;
  typedef param_t<std::vector<cv::Point3f>> point3d_vector_t;
#endif
  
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


