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

#include <opencv2/core.hpp>

//****************************************************************************/
// namespace mpl
//****************************************************************************/
namespace mpl {

  //****************************************************************************/
  //  isInside | check whether a scalar value lies within a cv::Range
  //****************************************************************************/
  template <class T>
  // [USO] LIBS: custom_math.hpp, histo2D.hpp
  bool isInside(const cv::Range & range, const T & value) {
    return ((value >= range.start) && (value <= range.end));
  }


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
    
    // [USO] MPL: stdio.hpp(4), opt.hpp(3), configure.hpp(2), fits.hpp | COBBS: trajectoriesDebug.cpp(12), trajectoriesCleaner.cpp(7), main.cpp | LIBS: trajectories2d.hpp(2), trajectory2d.hpp(2), param.hpp(2), track.hpp, gap.hpp, +2 file
    T length() const { return (end - start + 1); }
    
    template <class V>
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [nome comune: possibili falsi positivi]
    bool in(V value) const { return (value<=end && value>=start); }
    
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    static T inf() { return std::numeric_limits<T>::max(); }

  };
  
} // namespace mpl
  
#endif // _H_MPL_CONTAINER_RANGE_H_
