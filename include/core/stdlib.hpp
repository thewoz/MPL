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
#include <cstdarg>
#include <cerrno>
#include <cctype>
#include <charconv>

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
  inline const char * bool2str(bool value) { return value ? "true" : "false"; }

  //*****************************************************************************/
  // itoa
  //*****************************************************************************/
  // Scrive un intero in base 2..36 (cifre minuscole); con una base non valida
  // restituisce la stringa vuota.
  inline std::string itoa(int value, int base = 10) {

    if(base < 2 || base > 36) return std::string();

    // un bit per cifra in base 2, piu' il segno
    char str[8 * sizeof(int) + 1];

    const std::to_chars_result result = std::to_chars(str, str + sizeof(str), value, base);

    return std::string(str, result.ptr);

  }

  //*****************************************************************************/
  // toDouble / toInt
  //*****************************************************************************/
  // Convertono una stringa in numero. Restituiscono false, senza eccezioni, se
  // la stringa non e' per intero un numero ("12a", "", "abc") o se il valore
  // non sta nel tipo; gli spazi attorno al numero sono ammessi.
  inline bool toDouble(const std::string & str, double & value) {

    const char * begin = str.c_str();

    char * end = nullptr;

    errno = 0;

    value = std::strtod(begin, &end);

    if(end == begin || errno == ERANGE) return false;

    while(std::isspace((unsigned char)*end)) ++end;

    return *end == '\0';

  }

  inline bool toInt(const std::string & str, int & value) {

    const char * begin = str.c_str();

    char * end = nullptr;

    errno = 0;

    const long number = std::strtol(begin, &end, 10);

    if(end == begin || errno == ERANGE || number < INT_MIN || number > INT_MAX) return false;

    while(std::isspace((unsigned char)*end)) ++end;

    if(*end != '\0') return false;

    value = (int)number;

    return true;

  }

  //*****************************************************************************/
  // vformat
  //*****************************************************************************/
  // Formatta in stile printf dentro una std::string, senza buffer di
  // dimensione fissa: la lunghezza viene calcolata prima.
  inline std::string vformat(const char * format, va_list ap) {

    va_list cp;
    va_copy(cp, ap);
    const int n = std::vsnprintf(nullptr, 0, format, cp);
    va_end(cp);

    if(n <= 0) return std::string();

    std::string str(static_cast<std::size_t>(n), '\0');

    // in C++17 str.data() e' scrivibile e str[n] e' il terminatore
    std::vsnprintf(str.data(), static_cast<std::size_t>(n) + 1, format, ap);

    return str;

  }

  //*****************************************************************************/
  // decToHex():
  // function to convert decimal to hexadecimal
  //*****************************************************************************/
  inline std::string decToHex(int n) {

    // Two upper-case hexadecimal digits for a single byte (0-255).
    char buf[3];

    snprintf(buf, sizeof(buf), "%02X", n & 0xFF);

    return std::string(buf);

  }
  
  //*****************************************************************************/
  // ceilToSignificantFigures
  //*****************************************************************************/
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
  // Numero di elementi comuni a due insiemi ordinati di tipo DIVERSO (per
  // esempio un std::set e un std::vector). Con due contenitori dello stesso
  // tipo viene scelta la forma piu' sotto, che restituisce l'intersezione:
  // il numero di elementi e' allora intersection(s1, s2).size().
  template<typename T1, typename T2>
  size_t intersection(const T1 & s1, const T2 & s2) {
    util_set::counter_t c;
    std::set_intersection(s1.begin(), s1.end(), s2.begin(), s2.end(), std::back_inserter(c));
    return c.count;
  }

  //*****************************************************************************/
  // difference
  //*****************************************************************************/
  template<typename T1, typename T2>
  size_t difference(const T1 & s1, const T2 & s2) {
    util_set::counter_t c;
    std::set_difference(s1.begin(), s1.end(), s2.begin(), s2.end(), std::back_inserter(c));
    return c.count;
  }

  //*****************************************************************************/
  // equal
  //*****************************************************************************/
  template<typename T1, typename T2>
  bool equal(const T1& s1, const T2& s2) {
    
    if(s1.size() != s2.size()) return false;
    
    // conto qui gli elementi comuni: chiamare intersection() non compilava con
    // due contenitori dello stesso tipo, perche' quella forma restituisce
    // l'insieme e non il numero
    util_set::counter_t common;

    std::set_intersection(s1.begin(), s1.end(), s2.begin(), s2.end(), std::back_inserter(common));

    return common.count == s1.size();
    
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
  void intersection(const T & s1, const T & s2, T & r) {
    r.clear();
    std::set_intersection(s1.begin(), s1.end(), s2.begin(), s2.end(), std::inserter(r, r.begin()));
   }

  template<class T>
  T intersection(const T & s1, const T & s2) {
    T r;
    std::set_intersection(s1.begin(), s1.end(), s2.begin(), s2.end(), std::inserter(r, r.begin()));
    return r;
   }
  
  //*****************************************************************************/
  // difference
  //*****************************************************************************/
  template<typename T1, typename T2>
  size_t difference(const T1& s1, const T2& s2, T1 & r) {
    r.resize(s1.size()+s2.size());
    auto it = std::set_difference(s1.begin(), s1.end(), s2.begin(), s2.end(), r.begin());
    r.resize(it-r.begin());
    return r.size();
  }

  inline bool is_number(const std::string& s){
    return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c){ return std::isdigit(c); });
  }

  //****************************************************************************/
  // exec
  //****************************************************************************/
  // ATTENZIONE: il comando viene passato a system() senza alcun quoting:
  // usare SOLO con input fidato (una stringa costruita da input esterno
  // permette command injection)
  inline void exec(const std::string & _command) {

    std::string command = "export PATH=$PATH:/usr/local/bin && " + _command;

    system(command.c_str());

  }

  //****************************************************************************/
  // exec
  //****************************************************************************/
  // ATTENZIONE: path e comando vengono passati a system() senza alcun
  // quoting: usare SOLO con input fidato (vedi sopra)
  inline void exec(const std::string & path, const std::string & _command) {

    std::string command = "export PATH=$PATH:/usr/local/bin && cd " + path + " && " + _command;

    system(command.c_str());

  }

  //*****************************************************************************/
  // isEqual()
  //*****************************************************************************/
  inline bool isEqual(const std::string & str, const std::initializer_list<std::string> & values) {
 
    for(auto const & value : values) {
      
      if(str.compare(value) == 0) return true;
        
    }
    
    return false;
    
  }

  //*****************************************************************************/
  // isEqual()
  //*****************************************************************************/
  inline bool isEqual(const std::string & key, const std::string & value) {
    
    return isEqual(key, {value});
    
  }


} // namespace mpl


#endif // _H_MPL_CORE_STDLIB_H_
