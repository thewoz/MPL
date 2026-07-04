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

#ifndef _H_MPL_MATH_LAGRANGE_H_
#define _H_MPL_MATH_LAGRANGE_H_

#include <cstdlib>
#include <cstdio>
#include <cmath>

#include <vector>
#include <array>

#include <algorithm>

//*****************************************************************************/
// namespace mpl::lagrange
//*****************************************************************************/
namespace mpl::lagrange {

  //*****************************************************************************/
  // findCoefficients
  //*****************************************************************************/
  // Generate the polynomials coefficients of the lagrange interpolation
  // polynomial for the given points
  //*****************************************************************************/
  template <typename T>
  // [USO] MPL: lagrange.hpp(2), lagrange.cpp, tests.cpp
  std::vector<double> findCoefficients(const std::vector<T> & x, const std::vector<T> & y) {
    
    if(x.size() != y.size()){
      fprintf(stderr, "mpl::lagrange::findCoefficients() error: the input data must have the same length\n");
      abort();
    }
        
    std::size_t size = x.size();
    
    std::vector<double> coeff(size, 0);
    
    // ciclo su tutti i punti
    for(std::size_t i=0; i<size; ++i) {
      
      // coefficienti temporanei
      std::vector<double> tmpcoeffs(size, 0);
      
      // Start with a constant polynomial
      tmpcoeffs[0] = y[i];
      
      double prod = 1;
      
      // ciclo su tutti i punti
      for(std::size_t j=0; j<size; ++j) {

        if(i == j) continue;
        
        if(x[i] == x[j]){
          fprintf(stderr, "mpl::lagrange::findCoefficients() error: duplicate x values\n");
          abort();
        }

        prod *= x[i] - x[j];
        
        double precedent = 0;
        
        for(auto resptr=tmpcoeffs.begin(); resptr<tmpcoeffs.end(); resptr++) {
          // Compute the new coefficient of X^i based on
          // the old coefficients of X^(i-1) and X^i
          double newres = (*resptr) * (-x[j]) + precedent;
          precedent = *resptr;
          *resptr = newres;
        }
        
      }
      
      // [USO] COBBS: main.cpp
      std::transform(coeff.begin(), coeff.end(), tmpcoeffs.begin(), coeff.begin(), [=] (double oldcoeff, double add) { return oldcoeff+add/prod; } );
      
    }
    
    //printf("f(x)="); for(int i=0; i<coeff.size()-1; ++i) printf("%f*x**%d+", coeff[i],i); printf("%f*x**%d\n",coeff[coeff.size()-1], coeff.size()-1);
    
    return coeff;
    
  }
  
  //*****************************************************************************/
  // interpolate
  //*****************************************************************************/
  // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
  inline double interpolate(double x, const std::vector<double> & coefficients) {
    
    double y = 0;
    
    for(size_t i=0; i<coefficients.size(); ++i)
      y += coefficients[i] * pow(x,i);

    return y;
    
  }

} // namespace mpl::lagrange


#endif // _H_MPL_MATH_LAGRANGE_H_
