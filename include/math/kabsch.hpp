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


#ifndef _H_MPL_GEOMETRY_KABSCH_H_
#define _H_MPL_GEOMETRY_KABSCH_H_

#include <cstdlib>
#include <cstdio>

#include <cmath>

#include <vector>
#include <algorithm>

#include <opencv2/opencv.hpp>

//*****************************************************************************/
//  mpl::kabsch
//*****************************************************************************/
namespace mpl::kabsch {
  
  struct info_t {
    
    cv::Mat Q;
    cv::Mat R;
    
    cv::Mat T;
    
    double S;
    
    cv::Mat p0;
    
  };
  
  struct info2D_t {
    
    cv::Mat Q;
    cv::Mat R;
    
    cv::Mat T;
    
    double S;
    
    cv::Point2d p0;
    
  };
  
  struct info3D_t {
    
    cv::Mat Q;
    cv::Mat R;
    
    cv::Mat T;
    
    double S;
    
    cv::Point3d p0;
    
  };
  
  
  //*****************************************************************************/
  // namespace detail
  //*****************************************************************************/
  namespace detail {
  
    // [USO] MPL: kabsch.hpp
    inline cv::Mat _solve(int size, int dims, const double * P, const double * Q, cv::Mat & R, cv::Mat & T, double * S = NULL, double * barycenterP = NULL, double * barycenterQ = NULL, double /*EPS*/ = DBL_EPSILON) {

      // std::vector al posto dei vecchi calloc/free: stessi valori iniziali
      // (zero), ma niente leak se OpenCV lancia un'eccezione a meta'
      std::vector<double> p0v((size_t)dims, 0.0);
      std::vector<double> q0v((size_t)dims, 0.0);

      double * p0 = p0v.data();
      double * q0 = q0v.data();

      if(barycenterP != NULL && barycenterP[0] != DBL_MAX) {

        for(int i=0; i<dims; ++i)
          p0[i] = barycenterP[i];

      } else {

        for(int i=0; i<dims; ++i){
          const double * row = &P[i*size];
          for(int k=0; k<size; ++k){
            p0[i] += row[k];
          }
        }

        for(int i=0; i<dims; ++i){
          p0[i] /= size;
        }

      }

      if(barycenterQ != NULL && barycenterQ[0] != DBL_MAX) {

        for(int i=0; i<dims; ++i)
          q0[i] = barycenterQ[i];

      } else {

        for(int i=0; i<dims; ++i){
          const double * row = &Q[i*size];
          for(int k=0; k<size; ++k){
            q0[i] += row[k];
          }
        }

        for(int i=0; i<dims; ++i){
          q0[i] /= size;
        }

      }

      cv::Mat A = cv::Mat::zeros(dims, dims, CV_64F);

      for(int dp=0; dp<dims; ++dp){

        const double * rowP = &P[dp*size];

        for(int dq=0; dq<dims; ++dq){

          const double * rowQ = &Q[dq*size];

          for(int k=0; k<size; ++k){

            A.at<double>(dp,dq) += (rowP[k]-p0[dp]) * (rowQ[k]-q0[dq]);

          }

        }

      }

      cv::Mat W,U,V;

      cv::SVDecomp(A, W, U, V, cv::SVD::MODIFY_A | cv::SVD::FULL_UV);

      R = V.t() * U.t();

      // [USO] MPL: utils.hpp(6), kalman.hpp, stat.hpp | COBBS: como.cpp(3)
      if(cv::determinant(R) < 0){
        // V contiene V^T (output di cv::SVDecomp): l'ultima colonna della
        // vera V e' l'ultima riga della matrice memorizzata
        V.row(dims-1) *= -1.0;
        R = V.t() * U.t();
      }

      T = cv::Mat(dims, 1, CV_64F);

      for(int i=0; i<dims; ++i){
        T.at<double>(i) = q0[i] - p0[i];
      }

// compute the optimal scaling
      if(S != NULL){

        if(size > 1){

          double nom = 0.0;
          double dom = 0.0;

          std::vector<double> RPv((size_t)size, 0.0);

          double * RP = RPv.data();

          for(int ir=0; ir<dims; ++ir) {

            std::fill(RPv.begin(), RPv.end(), 0.0);

            double * rowR = R.ptr<double>(ir);

            for(int ip=0; ip<dims; ++ip){

              const double * rowP = &P[ip*size];

              for(int j=0; j<size; ++j){
                RP[j] += rowR[ip] * (rowP[j]-p0[ip]);

              }

            }

            const double * rowQ = &Q[ir*size];

            for(int j=0; j<size; ++j){
              nom += (rowQ[j]-q0[ir]) * RP[j];
              dom += RP[j] * RP[j];
            }

          }

          // dom == 0 solo se tutti i punti P coincidono col loro baricentro:
          // la scala non e' definita, meglio un errore esplicito di un inf/NaN
          if(dom <= 0.0) {
            fprintf(stderr, "mpl::kabsch::solve() error: scale is undefined (all source points coincide)\n");
            abort();
          }

          *S = nom / dom;

        } else { *S = 1.0; }

      }

      // copio p0
      cv::Mat ret;
      ret.create(dims, 1, CV_64F);

      for(int i=0; i<dims; ++i){
        ((double*)ret.data)[i] = p0[i];
      }

      return ret;
      
    }
    
  }

  //*****************************************************************************/
  // solve
  //*****************************************************************************/
  // [USO] MPL: multifit.hpp(6), mvee.hpp(3), kabsch.hpp(2), cplex.hpp(2), kabsch.cpp(2), +2 file | COBBS: kali.cpp(3), acaso.cpp | LIBS: trifocal.hpp  [nome comune: possibili falsi positivi]
  inline cv::Mat solve(const cv::Mat & P, const cv::Mat & Q, cv::Mat & R, cv::Mat & T, double * S = NULL, double * barycenterP = NULL, double * barycenterQ = NULL, double EPS = DBL_EPSILON) {
    
    // validazione sempre attiva: i vecchi assert() sparivano con -DNDEBUG
    // lasciando passare input invalidi (i cast raw sotto assumono CV_64FC1)
    if(P.type() != CV_64FC1 || Q.type() != CV_64FC1) {
      fprintf(stderr, "mpl::kabsch::solve() error: P and Q must be CV_64FC1 matrices\n");
      abort();
    }

    if(P.size() != Q.size()) {
      fprintf(stderr, "mpl::kabsch::solve() error: P and Q must have the same size\n");
      abort();
    }

    if(!P.isContinuous() || !Q.isContinuous()) {
      fprintf(stderr, "mpl::kabsch::solve() error: P and Q must be continuous matrices (no submatrix views)\n");
      abort();
    }


    return detail::_solve(P.cols, P.rows, (double*)P.data, (double*)Q.data, R, T, S, barycenterP, barycenterQ, EPS);
    
  }

  //*****************************************************************************/
  // solve3D
  //*****************************************************************************/
  // [USO] MPL: geometry.hpp
  inline cv::Point3d solve3D(const cv::Mat & P, const cv::Mat & Q, cv::Mat & R, cv::Mat & T, double * S = NULL, cv::Point3d _barycenterP = cv::Point3d(DBL_MAX,DBL_MAX,DBL_MAX),  cv::Point3d _barycenterQ = cv::Point3d(DBL_MAX,DBL_MAX,DBL_MAX), double EPS = DBL_EPSILON) {

    double barycenterP[3] = { _barycenterP.x, _barycenterP.y, _barycenterP.z };
    double barycenterQ[3] = { _barycenterQ.x, _barycenterQ.y, _barycenterQ.z };

    cv::Mat _p0 = solve(P, Q, R, T, S, barycenterP, barycenterQ, EPS);

    return cv::Point3d(((double*)_p0.data)[0],((double*)_p0.data)[1], ((double*)_p0.data)[2]);

  }

  //*****************************************************************************/
  // solve2D
  //*****************************************************************************/
  // [USO] MPL: geometry.hpp
  inline cv::Point2d solve2D(const cv::Mat & P, const cv::Mat & Q, cv::Mat & R, cv::Mat & T, double * S = NULL, cv::Point2d _barycenterP = cv::Point2d(DBL_MAX,DBL_MAX), cv::Point2d _barycenterQ = cv::Point2d(DBL_MAX,DBL_MAX), double EPS = DBL_EPSILON) {
        
    double barycenterP[2] = { _barycenterP.x, _barycenterP.y };
    double barycenterQ[2] = { _barycenterQ.x, _barycenterQ.y };

    cv::Mat _p0 = solve(P, Q, R, T, S, barycenterP, barycenterQ, EPS);

    return cv::Point2d(((double*)_p0.data)[0],((double*)_p0.data)[1]);
    
  }
  
} // mpl::kabsch

#endif // _H_MPL_GEOMETRY_KABSCH_H_
