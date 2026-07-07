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

#ifndef _H_MPL_CORE_CURL_H_
#define _H_MPL_CORE_CURL_H_

#include <cstdio>
#include <cstdlib>

#include <cstring>
#include <cerrno>

#include <string>

#include <curl/curl.h>

//*****************************************************************************/
// namespace mpl::curl
//*****************************************************************************/
namespace mpl::curl {
  
  //*****************************************************************************/
  // get
  //*****************************************************************************/
  // [USO] MPL: cameraSystem.hpp(12), opt.hpp(10), curl.hpp(8), params.hpp(7), opt.cpp(3), +6 file | COBBS: dynamicDebug.cpp(39), cells.cpp(36), undistort.cpp(33), main.cpp(29), cells4xLineage.cpp(24), +29 file | LIBS: points2d.hpp(38), points3d.hpp(20), track.hpp(14), handmatch.hpp(13), param.hpp(12), +10 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
  inline int get(const std::string & url, const std::string & outputFile, bool pedantic = false, bool verbose = false) {

    // init curl handler
    CURL * curl = curl_easy_init();

    if(curl) {

      // apro il file di output
      FILE * input = std::tmpfile();

      // controllo se ci sono errori
      if(input == NULL) {
        if(verbose) fprintf(stderr, "mpl::curl::get() %s: cannot open the output tmp file: %s\n", (pedantic) ? "error" : "warning", strerror(errno));
        curl_easy_cleanup(curl);
        if(pedantic) abort(); else return 1;
      }

      // definico le operazioni che deve fare
      curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
      curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, NULL);
      curl_easy_setopt(curl, CURLOPT_WRITEDATA, input);

      // eseguo i comandi
      CURLcode res = curl_easy_perform(curl);

      // pulisco curl
      curl_easy_cleanup(curl);

      // controlo gli errori
      if(res != CURLE_OK) {

        if(verbose) fprintf(stderr, "mpl::curl::get() %s: cannot get the file '%s': %s\n", (pedantic) ? "error" : "warning", url.c_str(), curl_easy_strerror(res));
        if(pedantic) abort(); else return 1;

      } else {

        std::rewind(input);

        FILE * output = fopen(outputFile.c_str(), "wb");
        
        // controllo se ci sono errori
        if(output == NULL) {
          fprintf(stderr, "mpl::curl::get() error: cannot copy the file\n");
          abort();
        }
        
        char buf[BUFSIZ];
        
        size_t size;
        
        while((size = fread(buf, 1, BUFSIZ, input))) {
          fwrite(buf, 1, size, output);
        }
        
        fclose(output);
        
      }
      
      fclose(input);
      
      return 0;
      
    } else {
      if(verbose) fprintf(stderr, "mpl::curl::get() %s: cannot initialize curl\n", (pedantic) ? "error" : "warning");
      if(pedantic) abort(); else return 1;
    }
    
  }
  
  //*****************************************************************************/
  // get
  //****************************************************************************/
  // [USO] MPL: cameraSystem.hpp(12), opt.hpp(10), curl.hpp(8), params.hpp(7), opt.cpp(3), +6 file | COBBS: dynamicDebug.cpp(39), cells.cpp(36), undistort.cpp(33), main.cpp(29), cells4xLineage.cpp(24), +29 file | LIBS: points2d.hpp(38), points3d.hpp(20), track.hpp(14), handmatch.hpp(13), param.hpp(12), +10 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
  inline int get(const std::string & url, const std::string & post, const std::string & outputFile, bool pedantic = false, bool verbose = false) {

    // init curl handler
    CURL * curl = curl_easy_init();

    if(curl) {

      // scarico su un file temporaneo: NON su outputFile (prima veniva aperto,
      // riempito, poi RIAPERTO in "wb" troncandolo -> file finale vuoto)
      FILE * input = std::tmpfile();

      // controllo se ci sono errori
      if(input == NULL) {
        if(verbose) fprintf(stderr, "mpl::curl::get() %s: cannot open the output tmp file: %s\n", (pedantic) ? "error" : "warning", strerror(errno));
        curl_easy_cleanup(curl);
        if(pedantic) abort(); else return 1;
      }

      // definico le operazioni che deve fare
      curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
      curl_easy_setopt(curl, CURLOPT_POSTFIELDS, post.c_str());
      curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, NULL);
      curl_easy_setopt(curl, CURLOPT_WRITEDATA, input);

      // eseguo i comandi
      CURLcode res = curl_easy_perform(curl);

      // pulisco curl
      curl_easy_cleanup(curl);

      // controlo gli errori
      if(res != CURLE_OK) {

        if(verbose) fprintf(stderr, "mpl::curl::get() %s: cannot get the file '%s': %s\n", (pedantic) ? "error" : "warning", url.c_str(), curl_easy_strerror(res));
        fclose(input);
        if(pedantic) abort(); else return 1;

      } else {

        std::rewind(input);

        FILE * output = fopen(outputFile.c_str(), "wb");

        // controllo se ci sono errori
        if(output == NULL) {
          fprintf(stderr, "mpl::curl::get() error: cannot copy the file\n");
          fclose(input);
          abort();
        }

        char buf[BUFSIZ];

        size_t size;

        while((size = fread(buf, 1, BUFSIZ, input))) {
          fwrite(buf, 1, size, output);
        }

        fclose(output);

      }

      fclose(input);

      return 0;

    } else {
      if(verbose) fprintf(stderr, "mpl::curl::get() %s: cannot initialize curl\n", (pedantic) ? "error" : "warning");
      if(pedantic) abort(); else return 1;
    }
    
  }
  
} // namespace curl

#endif // _H_MPL_CORE_CURL_H_
