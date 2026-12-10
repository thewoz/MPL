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

#include <opencv2/core.hpp>

#include <mpl/math/matrix.hpp>

//****************************************************************************/
// namespace mpl::math
//****************************************************************************/
namespace mpl::math {

  //****************************************************************************/
  // combinations()
  //****************************************************************************/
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
  // Autovalori, con il loro segno e in ordine crescente, e autovettori (uno per
  // riga, di norma 1) di una matrice SIMMETRICA. Una matrice non simmetrica e'
  // un errore: i suoi autovalori possono essere complessi. Il verso di un
  // autovettore non e' definito (v e -v sono equivalenti).
  inline void eigen(const mpl::Mat & A, mpl::Vec & eigenvalues, mpl::Mat & eigenvectors) {

    if(A.rows != A.cols) {
      fprintf(stderr, "mpl::math::eigen() error: matrix must be square\n");
      abort();
    }

    // simmetrica a meno degli arrotondamenti, in proporzione ai suoi valori
    const double scale = cv::norm(A, cv::NORM_INF);

    if(cv::norm(A - A.t(), cv::NORM_INF) > 1.0e-9 * std::max(scale, 1.0)) {
      fprintf(stderr, "mpl::math::eigen() error: matrix must be symmetric\n");
      abort();
    }

    const int size = A.rows;

    // cv::eigen() li restituisce in ordine decrescente
    cv::Mat values, vectors;

    cv::eigen(A, values, vectors);

    eigenvalues.resize(size);

    eigenvectors.resize(size, size);

    for(int i=0; i<size; ++i) {
      eigenvalues(i) = values.at<double>(size-1-i);
      vectors.row(size-1-i).copyTo(eigenvectors.row(i));
    }

  }

} // namespace mpl::math


#endif // _H_MPL_MATH_MATH_H_
