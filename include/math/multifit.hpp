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

#ifndef _H_MPL_SOLVER_MULTIFIT_H_
#define _H_MPL_SOLVER_MULTIFIT_H_

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include <vector>

#include <opencv2/opencv.hpp>

//****************************************************************************/
// namespace mpl::multifit
//****************************************************************************/
namespace mpl::multifit {

    //****************************************************************************/
    // class data_t
    //****************************************************************************/
    class data_t {

      public:

        virtual size_t size() const = 0;

        // interfaccia polimorfa: distruttore virtuale
        virtual ~data_t() = default;

    };

    //****************************************************************************/
    // class params_t
    //****************************************************************************/
    class params_t {

    private:

      std::vector<double> params;

      bool isInited;

    public:

      // [USO] COBBS: talpa.cpp, acaso.cpp | LIBS: graph.hpp, rotary.hpp  [conteggio cumulativo degli overload]
      params_t(size_t size) : isInited(true) { params.resize(size); }

      // [USO] COBBS: talpa.cpp, acaso.cpp | LIBS: graph.hpp, rotary.hpp  [conteggio cumulativo degli overload]
      params_t() : isInited(false) { }

      double & operator [] (size_t index) {

        if(!isInited) {
          fprintf(stderr, "mpl::multifit::params_t::operator[]() error: params_t must be initialized\n");
          abort();
        }

        return params[index];


      }

      size_t size() const { return params.size(); }

    };

    //****************************************************************************/
    // callback
    //****************************************************************************/
    // [USO] MPL: multifit.hpp  [nome comune: possibili falsi positivi]
    inline void callback(const size_t iter, const cv::Mat & params) {
      printf("%lu) ", iter);
      for(int i=0; i<params.rows; ++i)
        printf("%f ", params.at<double>(i, 0));
      printf("\n");
    }

  //****************************************************************************/
  // solve() - OpenCV backend (default)
  //****************************************************************************/
  // [USO] MPL: multifit.hpp(6), mvee.hpp(3), kabsch.hpp(2), cplex.hpp(2), kabsch.cpp(2), +2 file | COBBS: kali.cpp(3), acaso.cpp | LIBS: trifocal.hpp  [nome comune: possibili falsi positivi]
  inline void solve(multifit::data_t & data, multifit::params_t & params, int (* func_f) (const cv::Mat & x, void * params, cv::Mat & f), int (* func_df) (const cv::Mat & x, void * params, cv::Mat & df), size_t max_iter = 200, double xtol = 1.0e-8, double gtol = 1.0e-8, double ftol = 1.0e-8, bool logMode = false, bool debugMode = false) {

    cv::Mat x((int)(params.size()), 1, CV_64F);
    for(size_t i=0; i<params.size(); ++i) x.at<double>((int)(i), 0) = params[i];

    cv::Mat f;
    // [USO] COBBS: acaso.cpp(2)  [conteggio cumulativo degli overload]
    if(func_f(x, &data, f) != 0) {
      fprintf(stderr, "mpl::multifit::solve() error: func_f failed\n");
      abort();
    }

    double chisq0 = cv::norm(f, cv::NORM_L2SQR);
    double chisq = chisq0;
    double lambda = 1.0e-3;
    int info = 0;
    int status = 0;

    size_t iter_count = 0;
    for(size_t iter = 0; iter < max_iter; ++iter) {
      iter_count = iter + 1;
      cv::Mat J;
      // [USO] COBBS: acaso.cpp
      if(func_df(x, &data, J) != 0) {
        fprintf(stderr, "mpl::multifit::solve() error: func_df failed\n");
        abort();
      }

      cv::Mat JtJ = J.t() * J;
      cv::Mat Jtr = J.t() * f;
      cv::Mat A = JtJ + lambda * cv::Mat::eye(JtJ.rows, JtJ.cols, JtJ.type());
      cv::Mat delta;
      if(!cv::solve(A, -Jtr, delta, cv::DECOMP_CHOLESKY)) {
        if(!cv::solve(A, -Jtr, delta, cv::DECOMP_SVD)) {
          fprintf(stderr, "mpl::multifit::solve() error: unable to solve linear system\n");
          status = -1;
          break;
        }
      }

      double step_norm = cv::norm(delta);
      double grad_norm = cv::norm(Jtr);
      if(step_norm < xtol) { info = 1; status = 0; break; }
      if(grad_norm < gtol) { info = 2; status = 0; break; }

      cv::Mat x_candidate = x + delta;
      cv::Mat f_candidate;
      // [USO] COBBS: acaso.cpp(2)  [conteggio cumulativo degli overload]
      if(func_f(x_candidate, &data, f_candidate) != 0) {
        fprintf(stderr, "mpl::multifit::solve() error: func_f failed\n");
        abort();
      }

      double chisq_candidate = cv::norm(f_candidate, cv::NORM_L2SQR);
      // [USO] MPL: utils.hpp(5), distance.hpp(3), math.hpp(2), alphaShape.hpp(2), mvee.hpp, +2 file | COBBS: cells4x.cpp(7), cells4xLineage.cpp(7), temi.cpp(3), clustering.cpp(2), como.cpp(2), +2 file | LIBS: histo2D.hpp(2), ellipse.hpp, custom_math.hpp
      if(std::abs(chisq - chisq_candidate) < ftol) { info = 3; x = x_candidate; f = f_candidate; chisq = chisq_candidate; status = 0; break; }

      if(chisq_candidate < chisq) {
        x = x_candidate;
        f = f_candidate;
        chisq = chisq_candidate;
        lambda = std::max(lambda * 0.7, 1.0e-12);
      } else {
        lambda = std::min(lambda * 2.0, 1.0e12);
      }

      if(debugMode) {
        multifit::callback(iter, x);
      }
    }

    if(logMode) {
      fprintf(stderr, "Summary:\n");
      fprintf(stderr, "Method type: OpenCV Levenberg-Marquardt\n");
      fprintf(stderr, "Status: %s\n", status == 0 ? "success" : "failure");
      fprintf(stderr, "Number of iterations: %zu\n", iter_count);
      fprintf(stderr, "Function evaluations: n/a\n");
      fprintf(stderr, "Jacobian evaluations: n/a\n");
      if(status == 0) {
        fprintf(stderr, "Reason for stopping: %s\n", (info == 1) ? "small step size" : (info == 2) ? "small gradient" : (info == 3) ? "small residual change" : "max iterations");
      }
      fprintf(stderr, "Initial |f(x)| = %g\n", chisq0);
      fprintf(stderr, "Final   |f(x)| = %g\n", chisq);
      printf("\n\n");
    }

    for(size_t i=0; i<params.size(); ++i)
      params[i] = x.at<double>((int)(i), 0);

  }

} // namespace mpl::multifit

#endif // _H_MPL_SOLVER_MULTIFIT_H_
