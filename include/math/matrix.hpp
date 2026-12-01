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

#ifndef _H_MPL_MATH_MATRIX_H_
#define _H_MPL_MATH_MATRIX_H_

#include <cstdio>

#include <string>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

//*****************************************************************************/
// namespace mpl
//*****************************************************************************/
namespace mpl {
  
//*****************************************************************************/
// Classe per una matrice generica
//*****************************************************************************/
class Mat : public cv::Mat {

  public:
  
    Mat() : cv::Mat() { }  

    Mat(const cv::MatExpr & mat) : cv::Mat(mat) { }
  
    Mat(const cv::Mat & mat) : cv::Mat(mat) { }

    Mat(int row, int col) : cv::Mat(row, col, CV_64FC1, cv::Scalar(0)) { }

    void resize(int row, int col) {
      if(empty()) create(cv::Size(col, row), CV_64FC1);
      else cv::resize(*this, *this, cv::Size(col, row));
    }

    //cv::Mat row(int i) { return this->at<cv::Mat>(i); }

    double   operator () (int i, int j) const { return this->at<double>(i,j); }
    double & operator () (int i, int j)       { return this->at<double>(i,j); }

    //*****************************************************************************/
    // print / println - stampa di matrici double (CV_64F)
    //*****************************************************************************/
    static void print(const cv::Mat & A) {

      for(int i=0; i<A.rows; ++i) {
        for(int j=0; j<A.cols; ++j)
          printf("%g ", A.at<double>(i,j));
        printf("\n");
      }

    }

    static void println(const cv::Mat & A) {

      print(A);

      printf("\n");

    }

    static void println(const std::string & str, const cv::Mat & A) {

      printf("%s", str.c_str());

      print(A);

      printf("\n");

    }

};

//*****************************************************************************/
// Classe per un vettore generico
//*****************************************************************************/
class Vec : public cv::Mat {
  
  public:
  
    Vec() { }
  
    Vec(const Vec & vec) : cv::Mat(vec) { }
  
    Vec(const cv::Mat & mat) { *this = mat; }

    Vec(int length) : cv::Mat(length, 1, CV_64FC1, cv::Scalar(0)) { }

    //*****************************************************************************/
    // resize() -
    //*****************************************************************************/
    void resize(int length) {
      if(empty()) create(cv::Size(1, length), CV_64FC1);
      else cv::resize(*this, *this, cv::Size(1, length));
    }

    //*****************************************************************************/
    // operator ()
    //*****************************************************************************/
    // NOTE: forse non serve lo 0 iniziale
    double   operator () (int i) const { return this->at<double>(i); }
    double & operator () (int i)       { return this->at<double>(i); }
  
    //*****************************************************************************/
    // operator =
    //*****************************************************************************/
    Vec & operator = (const cv::Mat & mat) {
    
      if(mat.channels() != 1) {
        fprintf(stderr, "mpl::Vec::operator=() error: matrix must have only one channel\n");
        abort();
      }

      // gli accessori di Vec usano at<double>: una matrice non CV_64F
      // verrebbe letta reinterpretando i byte (garbage silenzioso)
      if(mat.depth() != CV_64F) {
        fprintf(stderr, "mpl::Vec::operator=() error: matrix must be a 64bit float (CV_64F) one\n");
        abort();
      }

      if(mat.rows != 1 && mat.cols != 1) {
        fprintf(stderr, "mpl::Vec::operator=() error: matrix must be a 1xN or Nx1 matrix\n");
        abort();
      } 
    
      if(mat.rows == 1) {

        if(empty()) create(cv::Size(1, mat.cols), CV_64FC1);
        else cv::resize(*this, *this, cv::Size(1, mat.cols));
      
        cv::Mat tmp = mat.t();
      
        tmp.col(0).copyTo(this->col(0));
     
      }
    
      if(mat.cols == 1) {

        if(empty()) create(cv::Size(1, mat.rows), CV_64FC1);
        else cv::resize(*this, *this, cv::Size(1, mat.rows));

        mat.col(0).copyTo(this->col(0));

      }
    
      return *this;

    }
  
};

  //*****************************************************************************/
  // Classe per una matrice 3x3 double (64bit)
  //*****************************************************************************/
  class Mat3 : public cv::Mat {
    
    public:
    
      Mat3() : cv::Mat(3, 3, CV_64FC1, cv::Scalar(0)) { }
    
      Mat3(const cv::MatExpr & mat) : cv::Mat(mat) { }
    
      Mat3(const cv::Mat & mat) : cv::Mat(mat) { }

      double   operator () (int i, int j) const { return this->at<double>(i,j); }
      double & operator () (int i, int j)       { return this->at<double>(i,j); }

  };

  //*****************************************************************************/
  // Classe per una matrice 4x4 double (64bit)
  //*****************************************************************************/
  class Mat4 : public cv::Mat {

    public:

      Mat4() : cv::Mat(4, 4, CV_64FC1, cv::Scalar(0)) { }

      Mat4(const cv::MatExpr & mat) : cv::Mat(mat) { }

      Mat4(const cv::Mat & mat) : cv::Mat(mat) { }

    double   operator () (int i, int j) const { return this->at<double>(i,j); }
    double & operator () (int i, int j)       { return this->at<double>(i,j); }
    
  };
  
  //*****************************************************************************/
  // operator *
  //*****************************************************************************/
  template <typename T>
  cv::Point3_<T> operator * (const cv::Mat & M, const cv::Point3_<T> & p) {

    return cv::Mat(M * cv::Vec<T,3>(p.x, p.y, p.z)).at<cv::Point3_<T>>(0);

  }

} // namespace mpl

#endif // _H_MPL_MATH_MATRIX_H_
