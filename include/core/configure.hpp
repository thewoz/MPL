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

#ifndef _H_MPL_CORE_CONFIGURE_H_
#define _H_MPL_CORE_CONFIGURE_H_


#include <stdlib.h>
#include <stdio.h>

#include <climits>
#include <cstring>

#include <map>
#include <string>
#include <vector>
#include <unordered_map>

#include <sstream>
#include <iostream>
#include <fstream>

#include <sys/types.h>

#include <mpl/core/stdlib.hpp>
#include <mpl/core/stdio.hpp>

#include <opencv2/opencv.hpp>

//*****************************************************************************/
// namespace
//*****************************************************************************/
namespace mpl {

  typedef std::map<std::string, std::string> dictionary_t;

  //****************************************************************************/
  // asConfigure
  //****************************************************************************/
  class configure {

  private:

    static dictionary_t params;

    //****************************************************************************/
    // lookup - cerca una chiave nel dizionario; se manca stampa l'errore
    //          (col nome del getter chiamante) e chiama abort()
    //****************************************************************************/
    // [USO] MPL: configure.hpp(7)
    static const std::string & lookup(const std::string & key, const char * caller) {

      dictionary_t::const_iterator itrKeys = params.find(key);

      if(itrKeys == params.end()) {
        fprintf(stderr, "mpl::configure::%s() error: variable \"%s\" not defined\n", caller, key.c_str());
        abort();
      }

      return itrKeys->second;

    }

  public:

    //****************************************************************************/
    // init()
    //****************************************************************************/
    // [USO] MPL: opt.hpp(4), algorithm.hpp, log.hpp, opt.cpp | COBBS: main.cpp(12), cells4xLineage.cpp(9), icaro.cpp(9), cells4x.cpp(8), cells.cpp(8), +30 file | LIBS: param.hpp(6), exparams.hpp(5), trajectory2d.hpp(3), rotary.hpp(3), histo2D.hpp(3), +7 file  [nome comune: possibili falsi positivi]
    static void init(const std::string & filePath) { load(filePath); }

    //****************************************************************************/
    // update()
    //****************************************************************************/
    // [USO] MPL: camera.hpp(28) | COBBS: cells.cpp(15), cells4x.cpp(6), cells4xLineage.cpp(6), gui.hpp(5), simulaZ.cpp(3), +2 file  [nome comune: possibili falsi positivi]
    static void update(int argc, const char * argv[]) {

      std::string arg;

      // ciclo su i vari argomenti
      for(int i=2; i<argc; ++i){

        arg.assign(argv[i]);

        // se inizia con --configure="
        if(arg.rfind("--configure=\"", 0) == 0) {

          size_t inizio = arg.find("\"");             // Trova il primo apice
          size_t fine   = arg.find("\"", inizio + 1); // Trova il secondo apice

          // se trovo i due apici
          if(inizio != std::string::npos && fine != std::string::npos) {

            // estraggo la sotto stringa tra gli apici
            std::string substr = arg.substr(inizio + 1, fine - inizio - 1);

            // divido i vari update
            std::vector<std::string> tokens = mpl::parse(substr, ";");

            // li parserizzo
            for(size_t t=0; t<tokens.size(); ++t)
              parseLine(tokens[t]);

          }

        }

      }

    }

    //****************************************************************************/
    // print()
    //****************************************************************************/
    // [USO] MPL: tests.cpp(3), matrix.hpp(2), testVision.cpp(2), loader.cpp(2), histogram.hpp | COBBS: histo.cpp(2), trajectoriesCleaner.cpp, main.cpp | LIBS: trajectories2d.hpp(4), trajectories3d.hpp(3), trajectory2d.hpp(3), inparams.hpp(2), handmatch.hpp(2), +7 file  [nome comune: possibili falsi positivi]
    static void print(FILE * output = stdout) {

      dictionary_t::const_iterator it_param;

      for(it_param=params.begin(); it_param!=params.end(); it_param++)
        fprintf(output, "%s = %s\n", it_param->first.c_str(), it_param->second.c_str());

    }

    //****************************************************************************/
    // isDefined
    //****************************************************************************/
    // [USO] MPL: opt.hpp(5) | COBBS: talpa.cpp(19), dynamicDebug.cpp(9), trajectoriesCleaner.cpp(5), trajectoriesDebug.cpp(5), clustering.cpp(4), +12 file
    static bool isDefined(const std::string & key) {

      dictionary_t::const_iterator itrKey = params.find(key);

      if(itrKey == params.end()) return false;

      return !itrKey->second.empty();

    }

    //****************************************************************************/
    // haveKey
    //****************************************************************************/
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    static bool haveKey(const std::string & key) {

      return params.find(key) != params.end();

    }

    //****************************************************************************/
    // setParam
    //****************************************************************************/
    template <class T>
    // [USO] COBBS: idra.cpp(8)  [conteggio cumulativo degli overload]
    static void setParam(const std::string & key, const T & value) {

      std::stringstream oss;
      oss << value;

      params[key] = oss.str();

    }

    //****************************************************************************/
    // setParam
    //****************************************************************************/
    template <class T>
    // [USO] COBBS: idra.cpp(8)  [conteggio cumulativo degli overload]
    static void setParam(const std::string & key, const cv::Point_<T> & value) {

      char str[PATH_MAX];

      snprintf(str, PATH_MAX, "%e,%e", value.x, value.y);

      params[key] = std::string(str);

    }

    //****************************************************************************/
    // isEqual
    //****************************************************************************/
    // [USO] MPL: opt.hpp(3), configure.hpp(2), stdlib.hpp | COBBS: idra.cpp(35), tofu.cpp(20), kali.cpp(12), argo.cpp(8), temi.cpp(7), +4 file  [conteggio cumulativo degli overload]
    static bool isEqual(const std::string & key, const std::initializer_list<std::string> & values){

      return mpl::isEqual(lookup(key, "isEqual"), values);

    }

    // [USO] MPL: opt.hpp(3), configure.hpp(2), stdlib.hpp | COBBS: idra.cpp(35), tofu.cpp(20), kali.cpp(12), argo.cpp(8), temi.cpp(7), +4 file  [conteggio cumulativo degli overload]
    static bool isEqual(const std::string & key, const std::string & value){

      return isEqual(key, {value});

    }

    //****************************************************************************/
    // getParam
    //****************************************************************************/
    template <class T = std::string>
    // [USO] MPL: configure.hpp(5) | COBBS: temi.cpp(77), dynamicCicero.cpp(48), tofu.cpp(41), idra.cpp(12), argo.cpp(12), +1 file | LIBS: modules.hpp(30), algorithm.hpp(4)  [conteggio cumulativo degli overload]
    static T getParam(const std::string & key) {

      std::stringstream iss(lookup(key, "getParam"));
      T value;
      iss >> value;
      return value;

    }

    //****************************************************************************/
    // getter tipizzati - deleghe a getParam<T>
    //****************************************************************************/
    // [USO] COBBS: idra.cpp(27), talpa.cpp(17), argo.cpp(5), trajectoriesDebug.cpp(4), calibration.cpp(3), +9 file
    static int         getInt   (const std::string & key) { return getParam<int>(key); }
    // [USO] COBBS: idra.cpp(20), argo.cpp(17), kali.cpp(3), gathering.cpp(2), calibration.cpp, +4 file
    static double      getReal  (const std::string & key) { return getParam<double>(key); }
    // [USO] COBBS: argo.cpp(2), idra.cpp
    static std::string getString(const std::string & key) { return getParam<std::string>(key); }

    // definita dopo la specializzazione esplicita getParam<bool> (in fondo al file)
    static bool        getBool  (const std::string & key);

    //****************************************************************************/
    // getRange
    //****************************************************************************/
    // [USO] MPL: configure.hpp, opt.hpp | COBBS: gathering.cpp(2), undistort.cpp, talpa.cpp, dynamicDebug.cpp
    static std::pair<int,int> getRange(const std::string & key) {

      const std::string & value = lookup(key, "getRange");

      std::vector<std::string> tokens;

      mpl::parse(value, "-", tokens);

      if(tokens.size() != 2) {
        fprintf(stderr, "mpl::configure::getRange() error: cannot parse '%s'\n", value.c_str());
        abort();
      }

      return std::pair<int,int>(std::stoi(tokens[0]),std::stoi(tokens[1]));

    }

    //*****************************************************************************/
    // getList()
    //*****************************************************************************/
    // [USO] COBBS: calibration.cpp, trajectoriesCleaner.cpp, idra.cpp
    static std::vector<std::string> getList(const std::string & key) {

      std::vector<std::string> tokens;

      mpl::parse(lookup(key, "getList"), ",", tokens);

      return tokens;

    }

    //****************************************************************************/
    // addKey
    //****************************************************************************/
    // [USO] MPL: configure.hpp
    static void addKey(const std::string & key, const std::string & value) {

      params[key] = value;

    }

  private:

    configure() { };

    //****************************************************************************/
    // load
    //****************************************************************************/
    // [USO] MPL: configure.hpp(2), fits.hpp, ssh.hpp, testVision.cpp, tests.cpp, +1 file | COBBS: main.cpp(10), cells4xLineage.cpp(9), cells4x.cpp(7), trajectoriesDebug.cpp(4), dynamicCicero.cpp(3), +18 file | LIBS: handmatch.hpp(6), landmark.hpp(4), exparams.hpp(4), inparams.hpp(3), worker.hpp(3), +6 file  [nome comune: possibili falsi positivi]
    static void load(std::string filePath) {

      mpl::io::expandPath(filePath);

      params = dictionary_t();

      std::string tmpLine;

      std::ifstream infile;

      infile.open(filePath);

      if(infile.is_open()) {

        while(getline(infile, tmpLine))
          parseLine(tmpLine);

        infile.close();

      } else {
        fprintf(stderr, "mpl::configure::load() error: cannot open the configuration file \"%s\"\n", filePath.c_str());
        abort();
      }

      addKey("CONFIGURE_FILE_PATH", filePath);

    }

    //****************************************************************************/
    // trimSpace
    //****************************************************************************/
    // [USO] MPL: configure.hpp(2)
    static void trimSpace(const std::string & str, size_t & start, size_t & end){

      // restringe [start, end] (end incluso in ingresso, escluso in uscita)
      // alla porzione senza caratteri non stampabili ai bordi; se la porzione
      // e' tutta di spazi restituisce start == end (la vecchia versione
      // decrementava un size_t sotto zero: wraparound e lettura fuori dalla
      // stringa con chiavi/valori di soli spazi)
      size_t stop = (end < str.size()) ? end + 1 : str.size();

      while(stop > start && !isgraph((unsigned char)str[stop-1])) --stop;

      if(stop == start) { end = start; return; }

      end = stop;

      while(start < end && !isgraph((unsigned char)str[start])) ++start;

    }

    //****************************************************************************/
    // parseLine
    //****************************************************************************/
    // [USO] MPL: configure.hpp(2), profile.hpp(2)
    static void parseLine(std::string tmpLine) {

      if(tmpLine.empty()) return;

      if(tmpLine[0] == '#') return;

      if(tmpLine[0] == '@') return;

      size_t pos = tmpLine.find("=");

      if(pos == std::string::npos) return;

      size_t start_key = 0;
      size_t end_key = tmpLine.substr(0, pos - 1).length();

      trimSpace(tmpLine, start_key, end_key);

      size_t start_value = pos + 1;
      size_t end_value = tmpLine.length();

      trimSpace(tmpLine, start_value, end_value);

      params[tmpLine.substr(start_key, end_key - start_key)] = tmpLine.substr(start_value, end_value - start_value);

    }

  };

  inline dictionary_t configure::params = dictionary_t();

  //****************************************************************************/
  // specialization of the template function getParam()
  //****************************************************************************/
  template <>
  // [USO] MPL: configure.hpp(5) | COBBS: temi.cpp(77), dynamicCicero.cpp(48), tofu.cpp(41), idra.cpp(12), argo.cpp(12), +1 file | LIBS: modules.hpp(30), algorithm.hpp(4)  [conteggio cumulativo degli overload]
  inline bool configure::getParam(const std::string & key) {

    return (lookup(key, "getParam").compare("ON") == 0);

  }

  //****************************************************************************/
  // specialization of the template function getParam()
  //****************************************************************************/
  template <>
  // [USO] MPL: configure.hpp(5) | COBBS: temi.cpp(77), dynamicCicero.cpp(48), tofu.cpp(41), idra.cpp(12), argo.cpp(12), +1 file | LIBS: modules.hpp(30), algorithm.hpp(4)  [conteggio cumulativo degli overload]
  inline const char* configure::getParam(const std::string & key) {

    return lookup(key, "getParam").c_str();

  }

  //****************************************************************************/
  // specialization of the template function getParam()
  //****************************************************************************/
  template <>
  // [USO] MPL: configure.hpp(5) | COBBS: temi.cpp(77), dynamicCicero.cpp(48), tofu.cpp(41), idra.cpp(12), argo.cpp(12), +1 file | LIBS: modules.hpp(30), algorithm.hpp(4)  [conteggio cumulativo degli overload]
  inline cv::Point2d configure::getParam(const std::string & key) {

    std::vector<std::string> tokens;

    mpl::parse(lookup(key, "getParam"), ",", tokens);

    if(tokens.size() != 2) {
      fprintf(stderr, "mpl::configure::getParam() error: cannot parse point config entry\n");
      abort();
    }

    return cv::Point2d(atof(tokens[0].c_str()),atof(tokens[1].c_str()));

  }

  //****************************************************************************/
  // getBool - delega a getParam<bool> (definita qui, dopo la specializzazione)
  //****************************************************************************/
  // [USO] MPL: configure.hpp | COBBS: idra.cpp(15), argo.cpp(3), kali.cpp, dynamicCicero.cpp, temi.cpp
  inline bool configure::getBool(const std::string & key) { return getParam<bool>(key); }

} // namespace

#endif // _H_MPL_CORE_CONFIGURE_H_
