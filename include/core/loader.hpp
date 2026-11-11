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


#ifndef _H_MPL_IO_LOADER_H_
#define _H_MPL_IO_LOADER_H_

#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <cctype>

#include <vector>
#include <string>
#include <sstream>
#include <limits>
#include <algorithm>
#include <functional>
#include <charconv>
#include <type_traits>

#include <mpl/core/stdio.hpp>

// lunghezza massima di una riga letta dal loader (macro propria: la vecchia
// ridefinizione di LINE_MAX ombreggiava quella POSIX di <limits.h>)
#define MPL_LINE_MAX 2048

//****************************************************************************/
// namespace mpl
//****************************************************************************/
namespace mpl {
  
  //****************************************************************************/
  // class loader
  //****************************************************************************/
  class loader {
    
  public:
    
    //****************************************************************************/
    // data
    //****************************************************************************/
    class data {
      
      private:
      
        // vettore dove vengono salvati i valori delle colonne lette
        std::vector<std::string> arguments;
      
      
      public:
      
        std::string line;

      
        //****************************************************************************/
        // add
        //****************************************************************************/
        // [USO] MPL: opt.cpp(7), opt.hpp(6), cplex.hpp(3), loader.hpp, histogram.hpp | COBBS: cells4xLineage.cpp(24), cells.cpp(21), trajectoriesCleaner.cpp(18), cells4x.cpp(18), talpa.cpp(15), +21 file | LIBS: modules.hpp(24), cells.hpp(19), param.hpp(5), rotary.hpp(4), trajectories2d.hpp(2), +7 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
        void add(const std::string & argument) { arguments.push_back(argument); }

        // aggiunge un argomento da [begin, begin+len) senza copie intermedie
        // [USO] MPL: opt.cpp(7), opt.hpp(6), cplex.hpp(3), loader.hpp, histogram.hpp | COBBS: cells4xLineage.cpp(24), cells.cpp(21), trajectoriesCleaner.cpp(18), cells4x.cpp(18), talpa.cpp(15), +21 file | LIBS: modules.hpp(24), cells.hpp(19), param.hpp(5), rotary.hpp(4), trajectories2d.hpp(2), +7 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
        void add(const char * begin, size_t len) { arguments.emplace_back(begin, len); }

        //****************************************************************************/
        // clear / reserve - per riusare lo stesso oggetto tra una riga e l'altra
        //****************************************************************************/
        void clear() { arguments.clear(); }
        void reserve(size_t n) { arguments.reserve(n); }

        //****************************************************************************/
        // get
        //****************************************************************************/
        template <typename T>
        // [USO] MPL: cameraSystem.hpp(12), opt.hpp(10), curl.hpp(8), params.hpp(7), opt.cpp(3), +6 file | COBBS: dynamicDebug.cpp(39), cells.cpp(36), undistort.cpp(33), main.cpp(29), cells4xLineage.cpp(24), +29 file | LIBS: points2d.hpp(38), points3d.hpp(20), track.hpp(14), handmatch.hpp(13), param.hpp(12), +10 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
        T get(size_t index) const {

          if(index >= arguments.size()){
            fprintf(stderr, "mpl::loader::get() error: the requested argument (%zu) does not exist\n", index);
            abort();
          }

          const std::string & str = arguments[index];

          T value{};

          // [USO] MPL: geometry.hpp(4), loader.hpp | LIBS: param.hpp(2), line.hpp
          if constexpr (std::is_integral_v<T>) {
            // veloce e senza allocazioni
            std::from_chars(str.data(), str.data() + str.size(), value);
          } else if constexpr (std::is_floating_point_v<T>) {
            // libc++ su macOS non supporta from_chars floating: uso strtod
            value = static_cast<T>(strtod(str.c_str(), nullptr));
          } else {
            // fallback per tipi non numerici
            std::stringstream iss(str);
            iss >> value;
          }

          return value;

        }
      
      }; // class data
    
  private:

    //****************************************************************************/
    // nextToken
    //
    // Estrae il prossimo token (separato da spazi) a partire da *cursor.
    // Ritorna false a fine riga; altrimenti [begin, end) delimita il token
    // e cursor viene avanzato. Non copia ne' alloca nulla.
    //****************************************************************************/
    // [USO] MPL: loader.hpp  [conteggio cumulativo degli overload]
    static inline bool nextToken(char *& cursor, char *& begin, char *& end) {

      // salto gli spazi prima del token
      while(*cursor != '\0' && std::isspace((unsigned char)*cursor)) ++cursor;

      // fine riga
      if(*cursor == '\0') return false;

      begin = cursor;

      // avanzo fino al prossimo spazio
      while(*cursor != '\0' && !std::isspace((unsigned char)*cursor)) ++cursor;

      end = cursor;

      return true;

    }

    //****************************************************************************/
    // getColsToRead
    //****************************************************************************/
    // [USO] MPL: loader.hpp
    void getColsToRead(const std::string & colsFormat, std::vector<size_t> & columns){
      
      std::stringstream iss(colsFormat);

      std::size_t value;

      // "iss >> value" come condizione del ciclo: spazi in coda o token non
      // numerici non generano piu' una colonna fantasma SIZE_MAX
      // (prima: while(iss.good()) leggeva un valore stantio dopo l'ultimo)
      while(iss >> value){

        columns.push_back(value-1);

      }

      if(columns.empty()){
        fprintf(stderr, "mpl::loader::getColsToRead() error: no valid column in \"%s\"\n", colsFormat.c_str());
        abort();
      }

    }
 
  public:
    
    //****************************************************************************/
    // loader
    //****************************************************************************/
    loader(){};

    // distruttore virtuale: la classe ha funzioni virtuali e puo' essere
    // distrutta tramite puntatore alla base; copia e spostamento restano
    // quelli impliciti
    virtual ~loader() = default;
    loader(const loader &) = default;
    loader(loader &&) = default;
    loader & operator=(const loader &) = default;
    loader & operator=(loader &&) = default;
    
    //****************************************************************************/
    // loader
    //****************************************************************************/
    // [USO] MPL: loader.hpp(4) | COBBS: gui.hpp(7) | LIBS: worker.hpp(3)
    loader(const std::string & inputFile, const std::string & columnsToRead, std::function<void(const loader::data & arguments)> fillerFun = nullptr) {
      
      (*this)(inputFile, columnsToRead, fillerFun);
      
    }
    
    //****************************************************************************/
    // load
    //****************************************************************************/
    // [USO] MPL: configure.hpp(2), fits.hpp, ssh.hpp, testVision.cpp, tests.cpp, +1 file | COBBS: main.cpp(10), cells4xLineage.cpp(9), cells4x.cpp(7), trajectoriesDebug.cpp(4), dynamicCicero.cpp(3), +18 file | LIBS: handmatch.hpp(6), landmark.hpp(4), exparams.hpp(4), inparams.hpp(3), worker.hpp(3), +6 file  [nome comune: possibili falsi positivi]
    void load(const std::string & inputFile, const std::string & columnsToRead, std::function<void(const loader::data & arguments)> fillerFun = nullptr) {
      
      (*this)(inputFile, columnsToRead, fillerFun);
      
    }
    
    //****************************************************************************/
    // operator ()
    //****************************************************************************/
    void operator () (const std::string & inputFile, const std::string & columnsToRead, std::function<void(const loader::data & arguments)> fillerFun = nullptr) {

      // se non viene passato un filler uso quello virtuale chiamandolo
      // direttamente nel loop (niente std::function/std::bind di mezzo)
      const bool useVirtual = !fillerFun;

      // apro il file in lettura
      FILE * input = io::open(inputFile, "r");
      
      // vettore che contiene i numeri delle colonne da leggere
      std::vector<size_t> columns;
            
      // riempio il vettore delle colonne da leggere
      getColsToRead(columnsToRead, columns);
      
      // variabile di appoggio di lettura di una linea del file
      char line[MPL_LINE_MAX];

      // oggetto riusato tra una riga e l'altra per evitare riallocazioni
      loader::data arguments;
      arguments.reserve(columns.size());

      // ciclo su tutte le linee del file
      // [USO] COBBS: cells4xLineage.cpp(3), FromDynamicLinksLabelToDynamicLinksId.cpp, FromPijkLabelToPijkId.cpp, FromPijkToTrajectories.cpp, zero.cpp, +2 file | LIBS: cells.hpp(4), exparams.hpp, points2d.hpp  [conteggio cumulativo degli overload]
      while(fgets(line, MPL_LINE_MAX, input)){

        // se la linea e vuota o va saltata la salto
        if(mpl::io::isToSkip(line)) continue;

        // ripulisco gli argomenti della riga precedente (mantenendo la capacita')
        arguments.clear();

        arguments.line = line;

        // variabile che segna il numero di argomenti letti sulla singola linea
        size_t read = 0;

        // variabile per scorrere le colonne da salvare
        size_t colIndex = 0;

        char * cursor = line;
        char * begin  = nullptr;
        char * end    = nullptr;

        // ciclo su tutte le colonne della riga
        // [USO] MPL: loader.hpp  [conteggio cumulativo degli overload]
        while(nextToken(cursor, begin, end)){

          // se la colonna non va salvata
          if(read != columns[colIndex]) { ++read; continue; }

          // salvo l'argomento letto (senza copie intermedie)
          arguments.add(begin, (size_t)(end - begin));

          // se ho letto tutte le colonne che mi interessavano
          if(read == columns.back()) break;

          // incremento il contatore delle colonne da salvare lette
          ++colIndex;

          // incremento il contatore delle colonne lette
          ++read;

        } // ciclo su tutte le colonne del file

        // se non ho letto tutte le colonne che mi aspettavo
        if(read != columns.back()) { fprintf(stderr, "mpl::loader::operator() error: bad number of columns in \"%s\"\n", inputFile.c_str()); abort(); }

        // fillo i dati
        if(useVirtual) filler(arguments); else fillerFun(arguments);

      } // ciclo su tutte le righe del file
      
      io::close(input);

    }
    
    //****************************************************************************/
    // operator ()
    //****************************************************************************/
    template <typename T>
    inline void operator () (const std::string & inputFile, const std::string & columnsToRead, T & container, void(T::*fillerFun)(const loader::data & arguments)) {
      (*this)(inputFile, columnsToRead, [&container, fillerFun](const loader::data & a){ (container.*fillerFun)(a); });
    }
    
    //****************************************************************************/
    // operator ()
    //****************************************************************************/
    template <typename T>
    inline void operator () (const std::string & inputFile, const std::string & columnsToRead, T * container, void(T::*fillerFun)(const loader::data & arguments)){
      (*this)(inputFile, columnsToRead, [container, fillerFun](const loader::data & a){ (container->*fillerFun)(a); });
    }
    
    //****************************************************************************/
    // minmax
    //****************************************************************************/
    template <typename T>
    // [USO] MPL: loader.hpp(3), loader.cpp(2), testVision.cpp, tests.cpp
    void minmax(const std::string & inputFile, size_t column, T & min, T & max){
      
      // apro il file in lettura
      FILE * input = io::open(inputFile, "r");
      
      // variabile di appoggio di lettura di una linea del file
      char line[PATH_MAX];
      
      // variabile di appoggio per un singolo argomento letto
      T value;
      
      min = std::numeric_limits<T>::max();
      max = std::numeric_limits<T>::lowest();
      
      column -= 1;

      // ciclo su tutte le linee del file
      // [USO] COBBS: cells4xLineage.cpp(3), FromDynamicLinksLabelToDynamicLinksId.cpp, FromPijkLabelToPijkId.cpp, FromPijkToTrajectories.cpp, zero.cpp, +2 file | LIBS: cells.hpp(4), exparams.hpp, points2d.hpp  [conteggio cumulativo degli overload]
      while(fgets(line, PATH_MAX, input)){

        // se la linea e vuota o va saltata la salto
        if(mpl::io::isToSkip(line)) continue;

        // variabile che segna il numero di argomenti letti sulla singola linea
        size_t read = 0;

        char * cursor = line;
        char * begin  = nullptr;
        char * end    = nullptr;

        bool found = false;

        // ciclo su tutte le colonne della riga
        // [USO] MPL: loader.hpp  [conteggio cumulativo degli overload]
        while(nextToken(cursor, begin, end)){

          // se la colonna non va salvata
          if(read++ != column) continue;

          // begin e' delimitato da spazi: strtod si ferma da solo
          value = static_cast<T>(strtod(begin, nullptr));

          if(min > value) min = value;
          if(max < value) max = value;

          found = true;

          break;

        } // ciclo su tutte le colonne del file

        // se non ho letto la colonna che mi aspettavo
        if(!found) { fprintf(stderr, "mpl::loader::minmax() error: column not found\n"); abort(); }

      } // ciclo su tutte le righe del file
      
      io::close(input);

    }
    
    //****************************************************************************/
    // max
    //****************************************************************************/
    template <typename T>
    // [USO] MPL: orientation.hpp(12), reconstruction.hpp(9), range.hpp(3), loader.hpp(2), math.hpp(2), +4 file | COBBS: gui.hpp(21), dynamicDebug.cpp(10), main.cpp(10), cells.cpp(4), icaro.cpp(3), +5 file | LIBS: trajectory2d.hpp(5), cells.hpp, trifocal.hpp, ellipse.hpp, worker.hpp, +1 file  [nome comune: possibili falsi positivi]
    void max(const std::string & inputFile, size_t column, T & max){ T min; minmax(inputFile, column, min, max); }
    
    //****************************************************************************/
    // min
    //****************************************************************************/
    template <typename T>
    // [USO] MPL: orientation.hpp(4), params.hpp, range.hpp, multifit.hpp | COBBS: gui.hpp(9), main.cpp(5), histo.cpp, icaro.cpp, temi.cpp, +1 file | LIBS: trajectory2d.hpp(5), candidates.hpp(2), ellipse.hpp(2), worker.hpp  [nome comune: possibili falsi positivi]
    void min(const std::string & inputFile, size_t column, T & min){ T max; minmax(inputFile, column, min, max); }
    
    //****************************************************************************/
    // tune
    //****************************************************************************/
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    int tune(const std::string & inputFile) {
      
      FILE * input = io::open(inputFile, "r");

      // variabile di appoggio di lettura di una linea del file
      char line[PATH_MAX];
      
      int column = 0;
      
      // ciclo su tutte le linee del file
      // [USO] COBBS: cells4xLineage.cpp(3), FromDynamicLinksLabelToDynamicLinksId.cpp, FromPijkLabelToPijkId.cpp, FromPijkToTrajectories.cpp, zero.cpp, +2 file | LIBS: cells.hpp(4), exparams.hpp, points2d.hpp  [conteggio cumulativo degli overload]
      while(fgets(line, PATH_MAX, input)){
                
        // se la linea e vuota o va saltata la salto
        if(mpl::io::isToSkip(line)) continue;

        char * cursor = line;
        char * begin  = nullptr;
        char * end    = nullptr;

        // conto le colonne della riga
        while(nextToken(cursor, begin, end)) column++;

      }
      
      io::close(input);

      return column;
      
    }
    
  protected:
    
    //****************************************************************************/
    // loader
    //****************************************************************************/
    // [USO] MPL: loader.hpp, testVision.cpp, tests.cpp, loader.cpp | COBBS: CheckDynamicLinks.cpp(2), From3DTrajectoriesToPointsAndLinks.cpp, CheckStaticLinks.cpp, calibration.cpp | LIBS: inparams.hpp, landmark.hpp, rotary.hpp, pijk.hpp  [nome comune: possibili falsi positivi]
    virtual void filler(const loader::data & /*arguments*/) { };
    
  }; // class load
  
  //****************************************************************************/
  // get
  //****************************************************************************/
  template <>
  // [USO] MPL: cameraSystem.hpp(12), opt.hpp(10), curl.hpp(8), params.hpp(7), opt.cpp(3), +6 file | COBBS: dynamicDebug.cpp(39), cells.cpp(36), undistort.cpp(33), main.cpp(29), cells4xLineage.cpp(24), +29 file | LIBS: points2d.hpp(38), points3d.hpp(20), track.hpp(14), handmatch.hpp(13), param.hpp(12), +10 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
  inline const std::string & loader::data::get(size_t index) const {

    if(index >= arguments.size()){
      fprintf(stderr, "mpl::loader::get() error: the requested argument (%zu) does not exist\n", index);
      abort();
    }
    
    return arguments[index];
    
  }
  
} // namespace mpl

#endif // _H_MPL_IO_LOADER_H_
