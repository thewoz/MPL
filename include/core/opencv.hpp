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

#ifndef _H_MPL_CORE_OPENCV_H_
#define _H_MPL_CORE_OPENCV_H_

// Rilevamento di OpenCV per i moduli di core/ che lo usano solo per qualche
// tipo di comodo (cv::Point, cv::Size, cv::Range, cv::Mat): opt, configure,
// params e range.
//
// Se gli header di OpenCV sono raggiungibili viene incluso <opencv2/core.hpp>
// e definita MPL_HAS_OPENCV, che abilita quelle parti; altrimenti i moduli
// compilano lo stesso, senza. Definire MPL_WITHOUT_OPENCV prima di includere
// MPL per spegnerle anche quando OpenCV e' installato.
//
// I moduli di math/ e vision/ non passano di qui: OpenCV per loro e'
// obbligatorio.
#if !defined(MPL_WITHOUT_OPENCV) && defined(__has_include)
  #if __has_include(<opencv2/core.hpp>)
    #include <opencv2/core.hpp>
    #define MPL_HAS_OPENCV 1
  #endif
#endif

#endif // _H_MPL_CORE_OPENCV_H_
