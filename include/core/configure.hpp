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
#include <type_traits>
#include <iostream>
#include <fstream>

#include <sys/types.h>

#include <mpl/core/opencv.hpp>
#include <mpl/core/stdlib.hpp>
#include <mpl/core/stdio.hpp>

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
    static void init(const std::string & filePath) { load(filePath); }

    //****************************************************************************/
    // update()
    //****************************************************************************/
    static void update(int argc, const char * argv[]) {

      std::string arg;

      // ciclo su i vari argomenti
      for(int i=2; i<argc; ++i){

        arg.assign(argv[i]);

        // se inizia con --configure="
        if(arg.rfind("--configure=\"", 0) == 0) {

          size_t inizio = arg.find('"');             // Trova il primo apice
          size_t fine   = arg.find('"', inizio + 1); // Trova il secondo apice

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
    static void print(FILE * output = stdout) {

      dictionary_t::const_iterator it_param;

      for(it_param=params.begin(); it_param!=params.end(); ++it_param)
        fprintf(output, "%s = %s\n", it_param->first.c_str(), it_param->second.c_str());

    }

    //****************************************************************************/
    // isDefined
    //****************************************************************************/
    static bool isDefined(const std::string & key) {

      dictionary_t::const_iterator itrKey = params.find(key);

      if(itrKey == params.end()) return false;

      return !itrKey->second.empty();

    }

    //****************************************************************************/
    // haveKey
    //****************************************************************************/
    static bool haveKey(const std::string & key) {

      return params.find(key) != params.end();

    }

    //****************************************************************************/
    // setParam
    //****************************************************************************/
    template <class T>
    static void setParam(const std::string & key, const T & value) {

      std::stringstream oss;
      oss << value;

      params[key] = oss.str();

    }

#ifdef MPL_HAS_OPENCV

    //****************************************************************************/
    // setParam
    //****************************************************************************/
    template <class T>
    static void setParam(const std::string & key, const cv::Point_<T> & value) {

      char str[64];

      snprintf(str, sizeof(str), "%e,%e", value.x, value.y);

      params[key] = std::string(str);

    }

#endif // MPL_HAS_OPENCV

    //****************************************************************************/
    // isEqual
    //****************************************************************************/
    static bool isEqual(const std::string & key, const std::initializer_list<std::string> & values){

      return mpl::isEqual(lookup(key, "isEqual"), values);

    }

    static bool isEqual(const std::string & key, const std::string & value){

      return isEqual(key, {value});

    }

    //****************************************************************************/
    // getParam
    //****************************************************************************/
    template <class T = std::string>
    static T getParam(const std::string & key) {

      const std::string & str = lookup(key, "getParam");

      std::stringstream iss(str);
      T value{};
      iss >> value;

      // un numero deve occupare tutto il valore: "abc", "12a" e "3.7" letto
      // come intero sono errori, e cosi' il parametro vuoto
      if constexpr (std::is_arithmetic_v<T>) {
        if(iss.fail() || !(iss >> std::ws).eof()) {
          if(str.empty()) fprintf(stderr, "mpl::configure::getParam() error: parameter '%s' has no value\n", key.c_str());
          else            fprintf(stderr, "mpl::configure::getParam() error: parameter '%s' has the malformed value '%s'\n", key.c_str(), str.c_str());
          abort();
        }
      }

      return value;

    }

    //****************************************************************************/
    // getter tipizzati - deleghe a getParam<T>
    //****************************************************************************/
    // falso positivo di cppcheck: confonde getParam<int> con la
    // specializzazione getParam<const char *> definita in fondo al file
    // cppcheck-suppress CastAddressToIntegerAtReturn
    static int         getInt   (const std::string & key) { return getParam<int>(key); }
    static double      getReal  (const std::string & key) { return getParam<double>(key); }
    static std::string getString(const std::string & key) { return getParam<std::string>(key); }

    // definita dopo la specializzazione esplicita getParam<bool> (in fondo al file)
    static bool        getBool  (const std::string & key);

    //****************************************************************************/
    // getRange
    //****************************************************************************/
    static std::pair<int,int> getRange(const std::string & key) {

      const std::string & value = lookup(key, "getRange");

      std::vector<std::string> tokens;

      mpl::parse(value, "-", tokens);

      int first = 0, second = 0;

      if(tokens.size() != 2 || !mpl::toInt(tokens[0], first) || !mpl::toInt(tokens[1], second)) {
        fprintf(stderr, "mpl::configure::getRange() error: cannot parse '%s'\n", value.c_str());
        abort();
      }

      return std::pair<int,int>(first, second);

    }

    //*****************************************************************************/
    // getList()
    //*****************************************************************************/
    static std::vector<std::string> getList(const std::string & key) {

      std::vector<std::string> tokens;

      mpl::parse(lookup(key, "getList"), ",", tokens);

      return tokens;

    }

    //****************************************************************************/
    // addKey
    //****************************************************************************/
    static void addKey(const std::string & key, const std::string & value) {

      params[key] = value;

    }

  private:

    configure() { };

    //****************************************************************************/
    // load
    //****************************************************************************/
    static void load(std::string filePath) {

      filePath = mpl::io::expandPath(filePath);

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
    static void parseLine(const std::string & tmpLine) {

      if(tmpLine.empty()) return;

      if(tmpLine[0] == '#') return;

      if(tmpLine[0] == '@') return;

      size_t pos = tmpLine.find('=');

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
  inline bool configure::getParam(const std::string & key) {

    return (lookup(key, "getParam").compare("ON") == 0);

  }

  //****************************************************************************/
  // specialization of the template function getParam()
  //****************************************************************************/
  template <>
  inline const char* configure::getParam(const std::string & key) {

    return lookup(key, "getParam").c_str();

  }

#ifdef MPL_HAS_OPENCV

  //****************************************************************************/
  // specialization of the template function getParam()
  //****************************************************************************/
  template <>
  inline cv::Point2d configure::getParam(const std::string & key) {

    std::vector<std::string> tokens;

    mpl::parse(lookup(key, "getParam"), ",", tokens);

    double x = 0.0, y = 0.0;

    if(tokens.size() != 2 || !mpl::toDouble(tokens[0], x) || !mpl::toDouble(tokens[1], y)) {
      fprintf(stderr, "mpl::configure::getParam() error: cannot parse the point '%s'\n", key.c_str());
      abort();
    }

    return cv::Point2d(x, y);

  }

#endif // MPL_HAS_OPENCV

  //****************************************************************************/
  // getBool - delega a getParam<bool> (definita qui, dopo la specializzazione)
  //****************************************************************************/
  inline bool configure::getBool(const std::string & key) { return getParam<bool>(key); }

} // namespace

#endif // _H_MPL_CORE_CONFIGURE_H_
