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

#ifndef _H_MPL_MATH_MATH_H_
#define _H_MPL_MATH_MATH_H_

#include <cstdio>
#include <cstdlib>

#include <cmath>

#include <vector>
#include <algorithm>
#include <random>
#include <limits>

#include <opencv2/opencv.hpp>

#include <mpl/math/matrix.hpp>

//****************************************************************************/
// namespace mpl::math
//****************************************************************************/
namespace mpl::math {

  //****************************************************************************/
  // combinations()
  //****************************************************************************/
  // [USO] MPL: math.hpp(2) | COBBS: zStat.cpp(2), acaso.cpp
  inline void combinations(size_t n, size_t k, std::vector<std::vector<size_t>> & combinations, size_t maxCombinationsNum = std::numeric_limits<size_t>::max(), bool random = false) {
    
    if(k > n){
      fprintf(stderr, "mpl::math::combinations() error: k must be <= n\n");
      abort();
    }

    if(random && maxCombinationsNum == std::numeric_limits<size_t>::max()){
      fprintf(stderr, "mpl::math::combinations() error: with random=true an explicit maxCombinationsNum is required\n");
      abort();
    }

    static std::random_device rd;
    static std::mt19937 g(rd());
    
    std::vector<bool> v(n, false);
    
    std::fill(v.end() - (std::ptrdiff_t)k, v.end(), true);
    
    size_t counter = 0;
    
    std::vector<size_t> index(n);
    for(size_t i=0; i<n; ++i) index[i] = i;
    
    if(random) {
    
      combinations.resize(maxCombinationsNum, std::vector<size_t>(k));

      for(size_t i=0; i<maxCombinationsNum; ++i) {

        std::shuffle(index.begin(), index.end(), g);

        for(size_t j=0; j<k; ++j) {
          combinations[i][j] = index[j];
        }
 
      }

    } else {
      
      std::shuffle(index.begin(), index.end(), g);
      
      do {
        
        combinations.resize(combinations.size()+1, std::vector<size_t>(k));
        
        std::vector<size_t> & combination = combinations.back();
        
        for(size_t i=0, j=0; i<n; ++i) {
          
          if(v[i]) combination[j++] = index[i];
          
        }
        
        //for(size_t i=0; i <combination.size(); ++i) std::cout << combination[i] << " "; std::cout << std::endl;
        
        counter++;
        
      } while (std::next_permutation(v.begin(), v.end()) && counter < maxCombinationsNum);
      
    }
    
  }
  
  
  //****************************************************************************/
  // polySolve()
  //****************************************************************************/
  // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
  inline size_t polySolve(const std::vector<double> & coeff, std::vector<double> & sol) {
    
    std::vector<cv::Complex<double>> roots;

    cv::solvePoly(coeff, roots);

    for(size_t i=0; i<roots.size(); i++) {

      // le radici reali calcolate numericamente hanno una parte immaginaria
      // residua ~1e-16: serve una tolleranza, non il confronto esatto con 0
      if(std::abs(roots[i].im) <= 1.0e-9 * (1.0 + std::abs(roots[i].re))) sol.push_back(roots[i].re);

    }

    return sol.size();
    
  }

  //****************************************************************************/
  // polySolve()
  //****************************************************************************/
  // [USO] MPL: utils.hpp
  inline size_t polySolveAll(const std::vector<double> & coeff, std::vector<double> & sol) {
    
    std::vector<cv::Complex<double>> roots;
    
    cv::solvePoly(coeff, roots);
    
    for(size_t i=0; i<roots.size(); i++) {
      
      sol.push_back(roots[i].re);
      
    }
    
    return sol.size();
    
  }
  
  //****************************************************************************/
  // solveCubic()
  //****************************************************************************/
  // [USO] MPL: math.hpp
  inline size_t solveCubic(const std::vector<double> & coeff, std::vector<double> & sol) {

    std::vector<double> roots;

    // coefficienti in ordine ASCENDENTE come polySolve/polySolveAll (c0 + c1 x
    // + c2 x^2 + c3 x^3); cv::solveCubic li vuole DISCENDENTI, quindi inverto
    std::vector<double> desc(coeff.rbegin(), coeff.rend());

    // cv::solveCubic restituisce il numero di radici reali trovate;
    // il filtro "!= 0" scartava anche le radici genuinamente nulle
    int rootsNum = cv::solveCubic(desc, roots);

    for(int i=0; i<rootsNum && i<(int)roots.size(); i++) {
      sol.push_back(roots[(size_t)i]);
    }

    return sol.size();

  }
  
  //****************************************************************************/
  // svd()
  //****************************************************************************/
  // [USO] MPL: utils.hpp(7), reconstruction.hpp(2) | LIBS: trifocal.hpp(6)
  inline void svd(cv::Mat & A, cv::Mat & W, cv::Mat & U, cv::Mat & V, int flags = 0) {

    // NOTE:
    //     cv::SVD::MODIFY_A e' ignorato in OpenCV
    //     cv::SVD::FULL_UV nel 99% dei casi non ci serve
    //     cv::SVD::MODIFY_A | cv::SVD::FULL_UV
    cv::SVDecomp(A, W, U, V, flags);
    
  }
    
  //****************************************************************************/
  // eigen()
  //****************************************************************************/
  // [USO] MPL: utils.hpp, mvee.hpp, math.hpp
  inline void eigen(const mpl::Mat & A, mpl::Vec & eigenvalues, mpl::Mat & eigenvectors) {

    if(A.rows != A.cols) {
      fprintf(stderr, "mpl::math::eigen() error: matrix must be square\n");
      abort();
    }

    int size = A.rows;

    eigenvalues.resize(size);

    eigenvectors.resize(size, size);

    // Trovo gli autovalori e gli auto vettori.
    // A.clone() perche' SVD::MODIFY_A altrimenti modificherebbe i dati del chiamante
    // (le copie di cv::Mat condividono il buffer).
    cv::Mat W,U,V;
    cv::SVDecomp(A.clone(), W, U, V, cv::SVD::MODIFY_A | cv::SVD::FULL_UV);

    for(int i=0; i<size; ++i) {
      eigenvalues(i) = W.at<double>(i);
      V.row(i).copyTo(eigenvectors.row(i));
    }

    // Alloco lo spazio per le soluzioni
    std::vector<std::pair<double,cv::Mat>> solution((size_t)eigenvalues.rows);
    
    // Sorto in base agli autovalori trovati
    for(int i=0; i<size; ++i) {
      solution[(size_t)i] = std::pair<double,cv::Mat>(fabs(eigenvalues(i)), eigenvectors.row(i).clone());
    }
      
    // Ordino gli autovalori
    // [USO] MPL: stdio.hpp(2), neighbors.hpp, stat.hpp | COBBS: clustering.cpp(11), main.cpp(3), tofu.cpp(2), maat.cpp(2), cells4xLineage.cpp(2), +3 file | LIBS: handmatch.hpp, pijk.hpp, features.hpp, custom_math.hpp
    std::sort(solution.begin(), solution.end(), [](const auto & a, const auto & b) { return a.first < b.first; });

    // Ricopio ordinando
    for(int i=0; i<size; ++i) {
      eigenvalues(i)      = solution[(size_t)i].first;
      solution[(size_t)i].second.copyTo(eigenvectors.row(i));
    }
    
  }

} // namespace mpl::math


#endif // _H_MPL_MATH_MATH_H_
