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

#ifndef _H_MPL_MATH_KALMAN_H_
#define _H_MPL_MATH_KALMAN_H_

#include <cstdio>
#include <cstdlib>

#include <mpl/math/math.hpp>
#include <mpl/math/stat.hpp>

#include <opencv2/opencv.hpp>

//****************************************************************************/
// namespace mpl
//****************************************************************************/
namespace mpl {

  //****************************************************************************/
  // class kalman
  //****************************************************************************/
  class kalman_t {
    
  private:
    
    cv::KalmanFilter KF;
        
    cv::Point2d predicted;
    
  public:
    
    //****************************************************************************/
    // kalman_t()
    //****************************************************************************/
    kalman_t() {
      
      KF = cv::KalmanFilter(4, 2, 0);
      
      // equazione del moto
      KF.transitionMatrix = (cv::Mat_<float>(4, 4) << 1,0,1,0,   0,1,0,1,  0,0,1,0,  0,0,0,1);;
      
      setIdentity(KF.measurementMatrix);
      
      // Errore funzione lineare
      cv::setIdentity(KF.processNoiseCov, cv::Scalar::all(1));
      
      // Errore sulla misura
      cv::setIdentity(KF.measurementNoiseCov, cv::Scalar::all(1));
      
      // Covarianza iterazione zero
      cv::setIdentity(KF.errorCovPost, cv::Scalar::all(.2));
      cv::setIdentity(KF.errorCovPre,  cv::Scalar::all(.1));
      
      KF.statePost = cv::Scalar::all(0);
       
    }
    
    //****************************************************************************/
    // init()
    //****************************************************************************/
    // [USO] MPL: opt.hpp(4), algorithm.hpp, log.hpp, opt.cpp | COBBS: main.cpp(12), cells4xLineage.cpp(9), icaro.cpp(9), cells4x.cpp(8), cells.cpp(8), +30 file | LIBS: param.hpp(6), exparams.hpp(5), trajectory2d.hpp(3), rotary.hpp(3), histo2D.hpp(3), +7 file  [nome comune: possibili falsi positivi]
    inline void init(const cv::Point2d & point) {
      
      KF.statePost = cv::Scalar::all(0);

      KF.statePost.at<float>(0) = (float)point.x;
      KF.statePost.at<float>(1) = (float)point.y;
      
    }
    
    //****************************************************************************/
    // correct()
    //****************************************************************************/
    // [USO] MPL: kalman.hpp | COBBS: main.cpp(2), kalman.cpp
    inline void correct(const cv::Point2d & point) {
     
      cv::Mat_<float> measurement(2,1);
      
      measurement.setTo(cv::Scalar(0));
      
      // aggiorno la misura
      measurement(0) = (float)point.x;
      measurement(1) = (float)point.y;
      
      KF.correct(measurement);

    }
    
    //****************************************************************************/
    // predict()
    //****************************************************************************/
    // [USO] MPL: kalman.hpp | COBBS: main.cpp(2), kalman.cpp
    inline cv::Point2d predict() {
      
      cv::Mat _predicted = KF.predict();

      predicted.x = _predicted.at<float>(0);
      predicted.y = _predicted.at<float>(1);
      
      return predicted;
     
    }
    
    //****************************************************************************/
    // drawPrediction()
    //****************************************************************************/
    // [USO] MPL: kalman.hpp | COBBS: kalman.cpp
    void drawPrediction(cv::Mat & image, int size = 30) {
      
      if(image.type() != CV_8UC3 && image.type() != CV_8UC1) {
        fprintf(stderr, "mpl::kalman_t::drawPrediction() error: destination image type must be CV_8UC3 or CV_8UC1\n");
        abort();
      }
      
      double norm = mpl::statistic::multivariate_normal_pdf(predicted, predicted, KF.errorCovPre(cv::Rect(0,0,2,2)));

      cv::Mat cova;
      KF.errorCovPre(cv::Rect(0,0,2,2)).convertTo(cova, CV_64F);

      double det = cv::determinant(cova);

      // una covarianza valida e' definita positiva: det <= 0 produrrebbe
      // NaN silenziosi nel disegno
      if(det <= 0.0) {
        fprintf(stderr, "mpl::kalman_t::drawPrediction() error: covariance matrix is singular or not positive definite (det=%g)\n", det);
        abort();
      }

      double norm1 = 1.0 / (2.0 * M_PI * std::sqrt(det));

      // l'inversa non dipende dal pixel: la calcolo una volta sola
      // (prima veniva ricalcolata a ogni iterazione dei loop)
      cv::Mat covaInv = cova.inv();

      // x indicizza le colonne (clamp su cols), y le righe (clamp su rows):
      // prima erano scambiati e il disegno risultava trasposto su immagini
      // non quadrate
      int fromX = (int)(predicted.x - size);
      if(fromX < 0) fromX = 0;

      int toX = (int)(predicted.x + size);
      if(toX > image.cols) toX = image.cols;

      int fromY = (int)(predicted.y - size);
      if(fromY < 0) fromY = 0;

      int toY = (int)(predicted.y + size);
      if(toY > image.rows) toY = image.rows;

      if(image.type() == CV_8UC3) {
        for(int y=fromY; y<toY; ++y) {
          for(int x=fromX; x<toX; ++x) {
            cv::Mat centered = cv::Mat_<double>(cv::Point2d(x,y) - predicted);
            double exponent = cv::Mat(-0.5 * centered.t() * covaInv * centered).at<double>(0);
            double value = norm1 * std::exp(exponent);
            uchar level = (uchar)(255 * (value / norm));
            image.at<cv::Vec3b>(y,x) = cv::Vec3b(level, level, level);
          }
        }
      }

      if(image.type() == CV_8UC1) {
        for(int y=fromY; y<toY; ++y) {
          for(int x=fromX; x<toX; ++x) {
            cv::Mat centered = cv::Mat_<double>(cv::Point2d(x,y) - predicted);
            double exponent = cv::Mat(-0.5 * centered.t() * covaInv * centered).at<double>(0);
            double value = norm1 * std::exp(exponent);
            image.at<uchar>(y,x) = (uchar)(255 * (value / norm));
          }
        }
      }

    }
    
  };
  
} // namespace mpl
  
#endif // _H_MPL_MATH_KALMAN_H_
