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

#ifndef _H_MPL_CORE_STDLIB_H_
#define _H_MPL_CORE_STDLIB_H_

#include <cstdlib>
#include <cstdio>

#include <cmath>

#include <climits>

#include <vector>
#include <string>
#include <set>

#include <algorithm>

//*****************************************************************************/
// std
//*****************************************************************************/
namespace mpl {

  //****************************************************************************/
  // normalize()
  //****************************************************************************/
  // [USO] COBBS: gui.hpp, main.cpp
  inline std::string normalize(const std::string & value) {
    
    std::string lowered;
    
    lowered.reserve(value.size());
    
    for(char ch : value) {
      lowered.push_back((char)(std::tolower((unsigned char)ch)));
    }
    
    return lowered;
    
  }

  //*****************************************************************************/
  // bool2str
  //*****************************************************************************/
  // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
  inline const char * bool2str(bool value) { return value ? "true" : "false"; }

  //*****************************************************************************/
  // itoa
  //*****************************************************************************/
  // [USO] MPL: stdlib.hpp  [conteggio cumulativo degli overload]
  inline char * itoa(int value, char * result, int base = 10) {
    
    // check that the base if valid
    if(base < 2 || base > 36) {
      *result = '\0';
      return result;
    }
    
    char* ptr = result, *ptr1 = result, tmp_char;
    int tmp_value;
    
    do {
      tmp_value = value;
      value /= base;
      *ptr++ = "zyxwvutsrqponmlkjihgfedcba9876543210123456789abcdefghijklmnopqrstuvwxyz" [35 + (tmp_value - value * base)];
    } while (value);
    
    // Apply negative sign
    if(tmp_value < 0) *ptr++ = '-';
    
    *ptr-- = '\0';
    
    while (ptr1 < ptr) {
      tmp_char = *ptr;
      *ptr-- = *ptr1;
      *ptr1++ = tmp_char;
    }
    
    return result;
    
  }

  //*****************************************************************************/
  // itoa
  //*****************************************************************************/
  // restituisce una std::string: la versione precedente usava un buffer
  // statico condiviso (non thread-safe e invalidato dalla chiamata successiva)
  // [USO] MPL: stdlib.hpp  [conteggio cumulativo degli overload]
  inline std::string itoa(int value, int base = 10) {

    char str[8 * sizeof(int) + 2];

    return std::string(itoa(value, str, base));

  }

  //*****************************************************************************/
  // decToHex():
  // function to convert decimal to hexadecimal
  //*****************************************************************************/
  // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
  inline std::string decToHex(int n) {

    // Two upper-case hexadecimal digits for a single byte (0-255).
    char buf[3];

    snprintf(buf, sizeof(buf), "%02X", n & 0xFF);

    return std::string(buf);

  }
  
  //*****************************************************************************/
  // ceilToSignificantFigures
  //*****************************************************************************/
  // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
  inline double ceilToSignificantFigures(double num, int n = 1) {
    
    if(num == 0) return 0;
    
    double d = ceil(log10(num < 0 ? -num: num));
    
    int power = n - (int) d;
    
    double magnitude = pow(10, power);
    
    long shifted = (long) ceil(num*magnitude);
    
    return shifted/magnitude;
    
  }
  
  //*****************************************************************************/
  // parse
  //*****************************************************************************/
  // [USO] MPL: opt.hpp(7), configure.hpp(4), stdlib.hpp | COBBS: cells4xLineage.cpp | LIBS: cells.hpp(3)  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
  inline void parse(const std::string & str, const std::string & delimiter, std::vector<std::string> & tokens) {
  
    tokens.clear();
    
    std::size_t last = 0;
    std::size_t next = 0;
    
    while((next = str.find(delimiter, last)) != std::string::npos) {
      
      tokens.push_back(str.substr(last, next-last));
      
      last = next + 1;
      
    }
    
    tokens.push_back(str.substr(last));
    
  }
  
  //*****************************************************************************/
  // parse
  //*****************************************************************************/
  // [USO] MPL: opt.hpp(7), configure.hpp(4), stdlib.hpp | COBBS: cells4xLineage.cpp | LIBS: cells.hpp(3)  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
  inline std::vector<std::string> parse(const std::string & str, const std::string & delimiter) {
    
    std::vector<std::string> tokens;
    
    parse(str, delimiter, tokens);
    
    return tokens;
    
  }
  
  //*****************************************************************************/
  // namespace util_set
  //*****************************************************************************/
  namespace util_set{
    
    struct counter_t {
      struct value_type { template<typename T> value_type(const T&) { } };
      void push_back(const value_type&) { ++count; }
      size_t count = 0;
    };
  
  }
  
  //*****************************************************************************/
  // intersection
  //*****************************************************************************/
  template<typename T1, typename T2>
  // [USO] MPL: stdlib.hpp | COBBS: clustering.cpp(4), CheckDynamicLinks.cpp, CheckStaticLinks.cpp, tofu.cpp | LIBS: pijk.hpp(2), handmatch.hpp  [conteggio cumulativo degli overload]
  size_t intersection(const T1 & s1, const T2 & s2) {
    util_set::counter_t c;
    std::set_intersection(s1.begin(), s1.end(), s2.begin(), s2.end(), std::back_inserter(c));
    return c.count;
  }

  //*****************************************************************************/
  // difference
  //*****************************************************************************/
  template<typename T1, typename T2>
  // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
  size_t difference(const T1 & s1, const T2 & s2) {
    util_set::counter_t c;
    std::set_difference(s1.begin(), s1.end(), s2.begin(), s2.end(), std::back_inserter(c));
    return c.count;
  }

  //*****************************************************************************/
  // equal
  //*****************************************************************************/
  template<typename T1, typename T2>
  // [USO] MPL: stdio.hpp  [nome comune: possibili falsi positivi]
  bool equal(const T1& s1, const T2& s2) {
    
    if(s1.size() != s2.size()) return false;
    
    size_t size = intersection(s1, s2);
    
    if(size == s1.size()) return true;
    else return false;
    
  }

  //*****************************************************************************/
  // intersection
  //*****************************************************************************/
//  template<class T>
//  void intersection(const std::vector<T> & s1, const std::vector<T> & s2, std::vector<T> & r) {
//    r.resize(s1.size()+s2.size());
//    auto it = std::set_intersection(s1.begin(), s1.end(), s2.begin(), s2.end(), r.begin());
//    r.resize(it-r.begin());
//   }

  template<class T>
  // [USO] MPL: stdlib.hpp | COBBS: clustering.cpp(4), CheckDynamicLinks.cpp, CheckStaticLinks.cpp, tofu.cpp | LIBS: pijk.hpp(2), handmatch.hpp  [conteggio cumulativo degli overload]
  void intersection(const T & s1, const T & s2, T & r) {
    r.clear();
    std::set_intersection(s1.begin(), s1.end(), s2.begin(), s2.end(), std::inserter(r, r.begin()));
   }

  template<class T>
  // [USO] MPL: stdlib.hpp | COBBS: clustering.cpp(4), CheckDynamicLinks.cpp, CheckStaticLinks.cpp, tofu.cpp | LIBS: pijk.hpp(2), handmatch.hpp  [conteggio cumulativo degli overload]
  T intersection(const T & s1, const T & s2) {
    T r;
    std::set_intersection(s1.begin(), s1.end(), s2.begin(), s2.end(), std::inserter(r, r.begin()));
    return r;
   }
  
  //*****************************************************************************/
  // difference
  //*****************************************************************************/
  template<typename T1, typename T2>
  // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)  [conteggio cumulativo degli overload]
  size_t difference(const T1& s1, const T2& s2, T1 & r) {
    r.resize(s1.size()+s2.size());
    auto it = std::set_difference(s1.begin(), s1.end(), s2.begin(), s2.end(), r.begin());
    r.resize(it-r.begin());
  }

  // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
  inline bool is_number(const std::string& s){
    return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c){ return std::isdigit(c); });
  }

  //****************************************************************************/
  // exec
  //****************************************************************************/
  // ATTENZIONE: il comando viene passato a system() senza alcun quoting:
  // usare SOLO con input fidato (una stringa costruita da input esterno
  // permette command injection)
  // [USO] COBBS: main.cpp(3), cayley.cpp  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
  inline void exec(const std::string & _command) {

    std::string command = "export PATH=$PATH:/usr/local/bin && " + _command;

    system(command.c_str());

  }

  //****************************************************************************/
  // exec
  //****************************************************************************/
  // ATTENZIONE: path e comando vengono passati a system() senza alcun
  // quoting: usare SOLO con input fidato (vedi sopra)
  // [USO] COBBS: main.cpp(3), cayley.cpp  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
  inline void exec(const std::string & path, const std::string & _command) {

    std::string command = "export PATH=$PATH:/usr/local/bin && cd " + path + " && " + _command;

    system(command.c_str());

  }

  //*****************************************************************************/
  // isEqual()
  //*****************************************************************************/
  // [USO] MPL: opt.hpp(3), configure.hpp(2), stdlib.hpp | COBBS: idra.cpp(35), tofu.cpp(20), kali.cpp(12), argo.cpp(8), temi.cpp(7), +4 file  [conteggio cumulativo degli overload]
  inline bool isEqual(const std::string & str, const std::initializer_list<std::string> & values) {
 
    for(auto const & value : values) {
      
      if(str.compare(value) == 0) return true;
        
    }
    
    return false;
    
  }

  //*****************************************************************************/
  // isEqual()
  //*****************************************************************************/
  // [USO] MPL: opt.hpp(3), configure.hpp(2), stdlib.hpp | COBBS: idra.cpp(35), tofu.cpp(20), kali.cpp(12), argo.cpp(8), temi.cpp(7), +4 file  [conteggio cumulativo degli overload]
  inline bool isEqual(const std::string & key, const std::string & value) {
    
    return isEqual(key, {value});
    
  }


} // namespace mpl


#endif // _H_MPL_CORE_STDLIB_H_
