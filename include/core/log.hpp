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

#ifndef _H_MPL_CORE_LOG_H_
#define _H_MPL_CORE_LOG_H_

#include <cerrno>
#include <climits>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

//*****************************************************************************/
// namespace mpl
//*****************************************************************************/
namespace mpl {

  //***************************************************************************/
  // class log
  //***************************************************************************/
  // Logger statico: stampa su stdout/stderr e, opzionalmente, su un file di
  // log aperto con init(). Tutte le funzioni di stampa usano il formato
  // printf-style.
  //***************************************************************************/
  class log {

  private:

    inline static std::FILE * output   = nullptr;
    inline static bool        onScreen = true;

    log() = delete;

    //*************************************************************************/
    // emit() - stampa 'format' su 'primary' (se non nullptr) e sul file di
    //          log (se aperto). 'ap' resta valido per il chiamante grazie a
    //          va_copy.
    //*************************************************************************/
    // [USO] MPL: log.hpp(3)
    static void emit(std::FILE * primary, const char * format, va_list ap) {

      if(primary != nullptr) {
        va_list cp;
        va_copy(cp, ap);
        std::vfprintf(primary, format, cp);
        va_end(cp);
      }

      if(output != nullptr) {
        va_list cp;
        va_copy(cp, ap);
        std::vfprintf(output, format, cp);
        va_end(cp);
      }

      flush();

    }

  public:

    //*************************************************************************/
    // getOutput / setOutputOnScreen
    //*************************************************************************/
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    static std::FILE * getOutput() { return output; }

    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    static void setOutputOnScreen(bool mode) { onScreen = mode; }

    //*************************************************************************/
    // init() - apre (o riapre) il file di log.
    //*************************************************************************/
    // [USO] MPL: opt.hpp(4), algorithm.hpp, log.hpp, opt.cpp | COBBS: main.cpp(12), cells4xLineage.cpp(9), icaro.cpp(9), cells4x.cpp(8), cells.cpp(8), +30 file | LIBS: param.hpp(6), exparams.hpp(5), trajectory2d.hpp(3), rotary.hpp(3), histo2D.hpp(3), +7 file  [nome comune: possibili falsi positivi]
    static void init(const char * format, ...) {

      char filename[PATH_MAX];

      va_list ap;
      va_start(ap, format);
      std::vsnprintf(filename, PATH_MAX, format, ap);
      va_end(ap);

      if(output != nullptr) std::fclose(output);

      output = std::fopen(filename, "w");

      if(output == nullptr) {
        std::fprintf(stderr, "mpl::log::init() error: cannot open '%s': %s\n", filename, std::strerror(errno));
        abort();
      }

    }

    //*************************************************************************/
    // msn() - messaggio informativo (stdout se onScreen + file di log).
    //*************************************************************************/
    // [USO] COBBS: idra.cpp(3)
    static void msn(const char * format, ...) {

      va_list ap;
      va_start(ap, format);
      emit(onScreen ? stdout : nullptr, format, ap);
      va_end(ap);

    }

    //*************************************************************************/
    // warning() - messaggio non fatale (stderr + file di log).
    //*************************************************************************/
    // [USO] COBBS: idra.cpp(3), cells4x.cpp(2), argo.cpp(2), calibration.cpp, tofu.cpp, +3 file | LIBS: rotary.hpp(3), ellipse.hpp(3), candidates.hpp(2), pijk.hpp(2), io.hpp  [nome comune: possibili falsi positivi]
    static void warning(const char * format, ...) {

      va_list ap;
      va_start(ap, format);
      emit(stderr, format, ap);
      va_end(ap);

    }

    //*************************************************************************/
    // error() - messaggio fatale (stderr + file di log), poi termina.
    //*************************************************************************/
    // [USO] MPL: cameraSystem.hpp | COBBS: idra.cpp(14), maat.cpp(13), kali.cpp(4), idraV2.cpp(4), talpa.cpp(3), +11 file | LIBS: cells.hpp(15), param.hpp(6), points2d.hpp(5), point2d.hpp(4), trifocal.hpp(4), +17 file  [nome comune: possibili falsi positivi]
    static void error(const char * format, ...) {

      va_list ap;
      va_start(ap, format);
      emit(stderr, format, ap);
      va_end(ap);

      // abort() non svuota i buffer: senza questo le ultime righe scritte nei
      // file ancora aperti (log, output) andrebbero perse
      std::fflush(NULL);

      abort();

    }

    //*************************************************************************/
    // flush / close
    //*************************************************************************/
    // [USO] MPL: log.hpp | COBBS: main.cpp(2)
    static void flush() {

      std::fflush(stdout);
      std::fflush(stderr);

      if(output != nullptr) std::fflush(output);

    }

    // [USO] MPL: ssh.hpp(16), loader.hpp(3), utils.hpp(2), configure.hpp, gnuplot.hpp, +6 file | COBBS: clustering.cpp(13), main.cpp(9), cells4xLineage.cpp(8), temi.cpp(8), tofu.cpp(7), +23 file | LIBS: cells.hpp(9), points2d.hpp(8), trajectories2d.hpp(3), trajectory2d.hpp(3), trajectories3d.hpp(2), +6 file  [nome comune: possibili falsi positivi]
    static void close() { if(output != nullptr) { std::fclose(output); output = nullptr; } }

  };

} // namespace mpl

#endif // _H_MPL_CORE_LOG_H_
