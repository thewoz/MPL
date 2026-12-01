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

#ifndef _H_MPL_CONTAINER_RANGE_H_
#define _H_MPL_CONTAINER_RANGE_H_

#include <cstdio>
#include <cstdlib>

#include <limits>

#include <mpl/core/opencv.hpp>

//****************************************************************************/
// namespace mpl
//****************************************************************************/
namespace mpl {

  //****************************************************************************/
  //  isInside | check whether a scalar value lies within [start, end]
  //****************************************************************************/
  template <class T, class T1, class T2>
  bool isInside(const T1 & start, const T2 & end, const T & value) {
    return ((value >= start) && (value <= end));
  }

#ifdef MPL_HAS_OPENCV

  //****************************************************************************/
  //  isInside | check whether a scalar value lies within a cv::Range
  //****************************************************************************/
  template <class T>
  bool isInside(const cv::Range & range, const T & value) {
    return isInside(range.start, range.end, value);
  }

#endif // MPL_HAS_OPENCV


  //****************************************************************************/
  // class range_t
  //****************************************************************************/
  template <class T>
  class range_t {

  public:
    
    T start;
    T end;
        
    range_t() {
      start = std::numeric_limits<T>::min();
      end   = std::numeric_limits<T>::max();
    }
    
    range_t(T _start, T _end = std::numeric_limits<T>::max()) : start(_start), end(_end) { }
    
    T length() const { return (end - start + 1); }
    
    template <class V>
    bool in(V value) const { return (value<=end && value>=start); }
    
    static T inf() { return std::numeric_limits<T>::max(); }

  };
  
} // namespace mpl
  
#endif // _H_MPL_CONTAINER_RANGE_H_
