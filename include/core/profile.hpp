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

#ifndef _H_MPL_CORE_PROFILE_H_
#define _H_MPL_CORE_PROFILE_H_

#include <cstdio>
#include <cstdlib>
#include <cerrno>
#include <cstring>
#include <cstdarg>   // va_list ...

#include <string>
#include <vector>
#include <chrono>
#include <utility>

#include <sys/resource.h>   // getrusage (macOS + Linux)

//*****************************************************************************/
// namespace mpl
//*****************************************************************************/
namespace mpl {

  //*****************************************************************************/
  // timer_t - cronometro basato su std::chrono
  //*****************************************************************************/
  template <class DT = std::chrono::milliseconds, class ClockT = std::chrono::steady_clock>
  class timer_t {

    using timep_t = typename ClockT::time_point;

    timep_t _start = ClockT::now(), _end = { };

  public:

    void tick() {
      _end = timep_t{};
      _start = ClockT::now();
    }

    void tock() { _end = ClockT::now(); }

    template <class T = DT>
    auto duration() const {
      return std::chrono::duration_cast<T>(_end - _start);
    }

  };

  //*****************************************************************************/
  // profile - profiler a stack di timer etichettati + memoria di picco
  //*****************************************************************************/
  // Solo macOS e Linux. Il profiler mantiene uno stack: start() spinge un
  // timer etichettato, done() lo estrae stampando il tempo trascorso.
  //*****************************************************************************/
  class profile {

  private:

    struct entry_t {
      std::chrono::steady_clock::time_point start;
      std::string label;
    };

    inline static std::vector<entry_t> timers;
    inline static FILE * logTimeFile = nullptr;
    inline static bool   onScreen    = true;

    profile() = delete;

    //*************************************************************************/
    // vformat - formatta una stringa printf-style in una std::string
    //           (niente buffer fissi: la dimensione viene calcolata)
    //*************************************************************************/
    static std::string vformat(const char * format, va_list ap) {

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

  public:

    //*************************************************************************/
    // initTime - apre (o riapre) il file di log dei tempi
    //*************************************************************************/
    static void initTime(const char * format, ...) {

      va_list ap;
      va_start(ap, format);
      std::string filename = vformat(format, ap);
      va_end(ap);

      if(logTimeFile != nullptr) std::fclose(logTimeFile);

      logTimeFile = std::fopen(filename.c_str(), "w");

      if(logTimeFile == nullptr) {
        std::fprintf(stderr, "mpl::profile::initTime() error: cannot open '%s': %s\n", filename.c_str(), std::strerror(errno));
        abort();
      }

    }

    //*************************************************************************/
    // setOutputOnScreen - abilita/disabilita la stampa su stdout in done()
    //*************************************************************************/
    static void setOutputOnScreen(bool mode) { onScreen = mode; }

    //*************************************************************************/
    // start - spinge un nuovo timer etichettato sullo stack
    //*************************************************************************/
    static void start(const char * format, ...) {

      va_list ap;
      va_start(ap, format);
      std::string label = vformat(format, ap);
      va_end(ap);

      timers.push_back({ std::chrono::steady_clock::now(), std::move(label) });

    }

    //*************************************************************************/
    // elapsed - secondi trascorsi dal timer in cima, senza estrarlo
    //*************************************************************************/
    static double elapsed() {

      if(timers.empty()) {
        std::fprintf(stderr, "mpl::profile::elapsed() error: no active timer (call start() first)\n");
        abort();
      }

      std::chrono::duration<double> d = std::chrono::steady_clock::now() - timers.back().start;

      return d.count();

    }

    //*************************************************************************/
    // done - estrae il timer in cima, ne stampa il tempo e lo restituisce
    //*************************************************************************/
    static double done() {

      if(timers.empty()) {
        std::fprintf(stderr, "mpl::profile::done() error: no active timer (call start() first)\n");
        abort();
      }

      const entry_t & e = timers.back();

      std::chrono::duration<double> d = std::chrono::steady_clock::now() - e.start;
      const double sec = d.count();

      if(onScreen) {
        std::fprintf(stdout, "%s done in %.03f sec\n", e.label.c_str(), sec);
        std::fflush(stdout);
      }

      if(logTimeFile != nullptr) {
        std::fprintf(logTimeFile, "%s done in %.08f sec\n", e.label.c_str(), sec);
        std::fflush(logTimeFile);
      }

      timers.pop_back();

      return sec;

    }

    //*************************************************************************/
    // memoryPeakGB - picco di memoria residente (RSS) in GB
    //*************************************************************************/
    // getrusage e' portabile su macOS e Linux; cambia solo l'unita' di
    // ru_maxrss: byte su macOS, kilobyte su Linux.
    //*************************************************************************/
    static double memoryPeakGB() {

      rusage usage;
      getrusage(RUSAGE_SELF, &usage);

#if defined(__APPLE__)
      return usage.ru_maxrss / (1024.0 * 1024.0 * 1024.0);   // byte -> GB
#else
      return usage.ru_maxrss / (1024.0 * 1024.0);            // kByte -> GB
#endif

    }

    //*************************************************************************/
    // close - chiude il file di log dei tempi
    //*************************************************************************/
    static void close() {
      if(logTimeFile != nullptr) { std::fclose(logTimeFile); logTimeFile = nullptr; }
    }

  };

} // namespace mpl

#endif // _H_MPL_CORE_PROFILE_H_
