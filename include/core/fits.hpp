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

#ifndef _H_MPL_EXTERNAL_FITS_H_
#define _H_MPL_EXTERNAL_FITS_H_

#include <cstdlib>
#include <cstdio>

#include <string>
#include <array>
#include <map>

#include <opencv2/core.hpp>

#include <fitsio.h>

#include <mpl/core/stdio.hpp>


//*****************************************************************************/
// namespace mpl
//*****************************************************************************/
namespace mpl {
  
  //*****************************************************************************/
  // namespace fits
  //*****************************************************************************/
  namespace fits {
    
    //*****************************************************************************/
    // solveField
    //*****************************************************************************/
    //*****************************************************************************/
    // shellQuote - racchiude una stringa tra apici singoli per la shell,
    //              gestendo gli apici singoli contenuti nel path
    //*****************************************************************************/
    inline std::string shellQuote(const std::string & str) {

      std::string quoted = "'";

      for(char c : str) {
        if(c == '\'') quoted += "'\\''";
        else          quoted += c;
      }

      quoted += '\'';

      return quoted;

    }

    inline bool solveField(const std::string & filename, const std::string & _output = "") {

      bool solved = false;

      std::string output;

      // Mi creo il path per l'immagine risolta da Astrometry
      if(_output.empty()) {
        output = mpl::io::dirname(filename) + "/" + mpl::io::name(filename) + "_solved.fit";
      } else { output = _output; }

      // i path vanno quotati: spazi o metacaratteri della shell nel nome
      // del file altrimenti spezzano (o iniettano) il comando
      std::string command = "solve-field --new-fits " + shellQuote(output) + " --no-plots --match none --rdls none --corr none --index-xyls none --overwrite --downsample 2 --tweak-order 2  --scale-units degwidth --scale-low 0.1 " + shellQuote(filename) + " 2>/dev/null";
            
      // apro la pipe
      FILE * fp = popen(command.c_str(), "r");
      
      // controllo se mi da errore
      if(fp == nullptr) {
        fprintf(stderr, "mpl::fits::solveField() error: cannot open pipe\n");
        abort();
      }
      
      std::string line;
      
      // leggo cosa passa sulla pipe
      while(mpl::io::readLine(fp, line)){
        //printf("%s", line);
        if(line.rfind("Field 1: solved", 0) == 0) {
          solved = true;
          //break;
        }
        
      }
      
      // Chiudo la pipe
      if(pclose(fp) == -1) {
        fprintf(stderr, "mpl::fits::solveField() error: cannot close pipe\n");
        abort();
      }
      
      return solved;
      
    }
  
  } // namespace fits

  
  
  //*****************************************************************************/
  // class cvFits
  //*****************************************************************************/
  class cvFits : public cv::Mat {
    
  private:
    
    // FITS's image size
    int height; int width;
    
    // Path of the FITS file
    std::string filepath;
    
    std::string filepathSolved;
    
    // Mappa dove mi segno le info nell'header del file FITS
    std::map<std::string,std::string> fitInfo;
    
    
    //*****************************************************************************/
    // splitFitsCard
    //*****************************************************************************/
    std::array<std::string,3> splitFitsCard(const std::string & str) {
      
      int mode = 0;
      
      std::array<std::string,3> splited;
      
      for(size_t i=0; i<str.length(); ++i) {
        
        if(str[i] != '=' && (str[i] != '\'' && mode <2) && str[i] != '/') {
          splited[(size_t)mode] += str[i];
        } else if((str[i] == '=' && mode <2) || str[i] == '/') { ++mode; }
        
      }
      
      return splited;
      
    }
    
    
    //*****************************************************************************/
    // Read the header of a FITS file
    //*****************************************************************************/
    void readFitsHeader(fitsfile * fptr) {
      
      // Standard string lengths defined in fitsio.h
      char card[FLEN_CARD];
      
      // Status of the cfitsio functions
      int status = 0;
      
      // Not used
      int hdutype;
      
      // Attempt to move to next HDU
      for(int i = 1; !(fits_movabs_hdu(fptr, i, &hdutype, &status)); ++i) {
        
        // Number of keywords
        int nkeys;
        // Not used
        int keypos;
        
        // Get number of keywords
        if(fits_get_hdrpos(fptr, &nkeys, &keypos, &status)) {
          fits_report_error(stderr, status);
          abort();
        }
        
        // Print the found keyword
        for(int j = 1; j <= nkeys; ++j) {
          
          if(fits_read_record(fptr, j, card, &status)) {
            fits_report_error(stderr, status);
            abort();
          }
          
          // splitto la card dell'header
          std::array<std::string,3> info = splitFitsCard(card);
          
          // e me la salvo
          fitInfo[info[0]] = info[1];
          
          //printf("%s\n",card);
          
        }
        
      }
      
      // If we got not the expected EOF error
      if(status != END_OF_FILE) {
        fits_report_error(stderr, status);
        abort();
      } else { status = 0; }
      
      long naxes[2];
      int nfound;
      
// read the NAXIS1 and NAXIS2 keyword to get image size
      if(fits_read_keys_lng(fptr, "NAXIS", 1, 2, naxes, &nfound, &status)) {
        fits_report_error(stderr, status);
        abort();
      }
      
      width  = (int)naxes[0];
      height = (int)naxes[1];
      
    }
    
    
    //*****************************************************************************/
    // Read a FITS image
    //*****************************************************************************/
    void readFitsImage() {
      
      // Pointer to the FITS file
      fitsfile * fptr;
      
      // Status of the fits functions
      int status = 0;
      
      // Open the FITS file
      if(fits_open_file(&fptr, filepath.c_str(), READONLY, &status)) {
        fits_report_error(stderr, status);
        abort();
      }
      
      // Read the FITS header
      readFitsHeader(fptr);
      
      // Alloco lo spazio in opencv
      cv::Mat tmp(height, width, CV_32FC1);
      
      // Data max/min values
      float datamin =  FLT_MAX;
      float datamax = -FLT_MAX;
      
      // Number of the read row of the image
      int row = 0;
      
      // Next pixels to be read in image
      long fpixel = 1;
      
      // Ciclo sulle righe
      while(row < height) {
        
        // Image row pointer
        float * rowPtr = tmp.ptr<float>(height-row-1);
        
// Note that even though the FITS images contains unsigned integer
// pixel values (or more accurately, signed integer pixels with
// a bias of 32768),  this routine is reading the values into a
// float array.   Cfitsio automatically performs the datatype
// conversion in cases like this.
        if(fits_read_img(fptr, TFLOAT, fpixel, width, nullptr, rowPtr, nullptr, &status) ){
          fits_report_error(stderr, status);
          abort();
        }
        
        // Cerco il massimo e il minimo
        for(int i=0; i<width; ++i) {
          //if(rowPtr[i] < datamin) datamin = rowPtr[i];
          //if(rowPtr[i] > datamax) datamax = rowPtr[i];
          if(rowPtr[i] < datamin && rowPtr[i] !=     0) datamin = rowPtr[i];
          if(rowPtr[i] > datamax && rowPtr[i] != 65535) datamax = rowPtr[i];
        }
        
        // Update the next pixel to be read in image
        fpixel += width;
        
        // Update the row read of the image
        ++row;
        
      }
      
      // Close the fits file
      if(fits_close_file(fptr, &status)) {
        fits_report_error(stderr, status);
        abort();
      } else { fptr = nullptr; }
      
      tmp.convertTo(*this, CV_8UC1, 255.0/(datamax-datamin), -255.0*datamin/(datamax-datamin));
      
    }
    
    
  public:
    
    //*****************************************************************************/
    // cvFits
    //*****************************************************************************/
    cvFits() { }
    cvFits(const std::string & _filepath) { load(_filepath); }
    
    //*****************************************************************************/
    // load
    //*****************************************************************************/
    cv::Mat load(const std::string & _filepath) {
      
      // Mi segno il path dell'immagine per solveField()
      filepath = _filepath;
      
      // Carico l'immagine e la converto in cv::Mat
      readFitsImage();
      
      return *this;
      
    }
    
    
    //*****************************************************************************/
    // solveField
    //*****************************************************************************/
    bool solveField() { return mpl::fits::solveField(filepath); }
    
  };

} // namespace mpl

#endif // _H_MPL_EXTERNAL_FITS_H_

