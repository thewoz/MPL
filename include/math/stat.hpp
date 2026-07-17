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


#ifndef _H_MPL_MATH_STAT_H_
#define _H_MPL_MATH_STAT_H_

#include <cstdlib>
#include <cstdio>

#include <cmath>

#include <vector>
#include <algorithm>

#include <opencv2/opencv.hpp>

//*****************************************************************************/
// namespace mpl::statistic
//*****************************************************************************/
namespace mpl::statistic {

  //*****************************************************************************/
  //  average
  //*****************************************************************************/
  template <typename T>
  // [USO] MPL: stat.hpp | COBBS: acaso.cpp(5), clustering.cpp(4), temi.cpp(3), trajectoriesDebug.cpp, simulaZ.cpp | LIBS: modules.hpp
  double avg(const T & set, double * stddev = nullptr){

    if(set.size() == 0){
      fprintf(stderr, "mpl::statistic::avg() error: the set is empty\n");
      abort();
    }

    double sum = 0;
    double temp = 0;

    for(const auto & value : set){
      sum  += value;
      temp += value * value;
    }

    double avg = sum / (double)set.size();

    if(stddev != nullptr){
      if(set.size() < 2){ *stddev = 0; }
      else {
        // la cancellazione numerica puo' rendere negativo l'argomento della sqrt
        double var = (temp - (set.size() * (avg*avg))) / (double)(set.size() - 1);
        *stddev = sqrt(var > 0 ? var : 0);
      }
    }

    return avg;

  }


  //*****************************************************************************/
  //  median
  //*****************************************************************************/
  template <typename T>
  // [USO] MPL: distance.hpp(2), stat.hpp | COBBS: calibration.cpp(10), clustering.cpp(3), zero.cpp(2), idra.cpp, trajectoriesDebug.cpp | LIBS: modules.hpp(3)
  double median(const T & _set, double * stddev = nullptr){

    if(_set.size() == 0){
      fprintf(stderr, "mpl::statistic::median() error: the set is empty\n");
      abort();
    }

    T set = _set;

    std::size_t halfSize = set.size() * 0.5;

    //std::nth_element(minDist.begin(), minDist.begin()+halfSize+2, minDist.end());

    std::sort(set.begin(), set.end());

    double median = 0;

    if((set.size() % 2) != 0) median = set[halfSize];
    //else median = pow((sqrt(minDist[halfSize-1]) + sqrt(minDist[halfSize])) * 0.5, 2);
    else median = (set[halfSize-1] + set[halfSize]) * 0.5;

    if(stddev != nullptr){

      double sum = 0;

      for(const auto & value : set)
        sum += (value - median) * (value - median);

      *stddev = (set.size() < 2) ? 0 : sqrt(sum / (double)(set.size()-1));

    }

    return median;

  }


  //*****************************************************************************/
  // class stat_t
  //*****************************************************************************/
  class stat_t {

  public:

    stat_t() : m_n(0) { }

    // [USO] MPL: clustering.hpp(6), histogram.hpp(4), loader.hpp(3), bimap.hpp(3), stdlib.hpp(2), +3 file | COBBS: cells4xLineage.cpp(21), calibration.cpp(12), histo.cpp(11), cells4x.cpp(11), kali.cpp(8), +11 file | LIBS: pijk.hpp(8), graph.hpp(7), handmatch.hpp(5), cells.hpp(2), candidates.hpp(2), +5 file  [nome comune: possibili falsi positivi]
    void clear() {
      m_n = 0;
    }

    // [USO] MPL: opt.cpp(7), opt.hpp(6), cplex.hpp(3), loader.hpp, histogram.hpp | COBBS: cells4xLineage.cpp(24), cells.cpp(21), trajectoriesCleaner.cpp(18), cells4x.cpp(18), talpa.cpp(15), +21 file | LIBS: modules.hpp(24), cells.hpp(19), param.hpp(5), rotary.hpp(4), trajectories2d.hpp(2), +7 file  [nome comune: possibili falsi positivi]
    inline void add(double x) {

      m_n++;

      // See Knuth TAOCP vol 2, 3rd edition, page 232
      if (m_n == 1) {
        m_oldM = m_newM = x;
        m_oldS = 0.0;
      } else {
        m_newM = m_oldM + (x - m_oldM)/m_n;
        m_newS = m_oldS + (x - m_oldM)*(x - m_newM);

        // set up for next iteration
        m_oldM = m_newM;
        m_oldS = m_newS;
      }
    }

    // [USO] MPL: geometry.hpp(34), distance.hpp(21), normalization.hpp(19), fit.hpp(17), alphaShape.hpp(16), +31 file | COBBS: clustering.cpp(111), main.cpp(104), cells4xLineage.cpp(87), cells4x.cpp(55), cells.cpp(52), +31 file | LIBS: cells.hpp(66), points2d.hpp(38), trajectories2d.hpp(24), ellipse.hpp(24), candidates.hpp(23), +25 file  [nome comune: possibili falsi positivi]
    int size() const {
      return m_n;
    }

    // [USO] COBBS: tofu.cpp(2), cells.cpp
    double mean() const {
      return (m_n > 0) ? m_newM : 0.0;
    }

    // [USO] MPL: stat.hpp
    double variance() const {
      return ( (m_n > 1) ? m_newS/(m_n - 1) : 0.0 );
    }

    // [USO] COBBS: tofu.cpp(2), histo.cpp
    double std() const {
      return std::sqrt(variance());
    }

  private:

    int m_n;
    double m_oldM, m_newM, m_oldS, m_newS;

  };


  //****************************************************************************/
  // normal_pdf()
  //****************************************************************************/
  // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
  inline double normal_pdf(double x, double mean, double sigma) {

    return (1.0/(sigma*std::sqrt(2.0*M_PI))) * std::exp(-0.5 * std::pow((x-mean) / sigma, 2));

  }

  //****************************************************************************/
  // multivariate_normal_pdf()
  //****************************************************************************/
  // [USO] MPL: kalman.hpp
  inline double multivariate_normal_pdf(const cv::Point2d & point, const cv::Point2d & mean, const cv::Mat & covariance) {

    // tutto in double qualunque sia il tipo in ingresso: la vecchia versione
    // passava per Mat_<float> (perdita di precisione sugli input double) e
    // lanciava una cv::Exception con covarianze CV_64F
    cv::Mat cov64;
    covariance.convertTo(cov64, CV_64F);

    double det = cv::determinant(cov64);

    // una covarianza valida e' definita positiva: det <= 0 produrrebbe
    // NaN silenziosi (sqrt di negativo) e un'inversa priva di senso
    if(det <= 0.0) {
      fprintf(stderr, "mpl::statistic::multivariate_normal_pdf() error: covariance matrix is singular or not positive definite (det=%g)\n", det);
      abort();
    }

    double norm = 1.0 / (2.0 * M_PI * std::sqrt(det));

    cv::Mat centered = cv::Mat_<double>(point - mean);

    double exponent = cv::Mat(-0.5 * centered.t() * cov64.inv() * centered).at<double>(0);

    return norm * std::exp(exponent);

  }

} // namespace mpl::statistic

#endif // _H_MPL_MATH_STAT_H_
