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

#ifndef _H_MPL_MATH_HISTOGRAM_H_
#define _H_MPL_MATH_HISTOGRAM_H_

#include <cstdio>
#include <cstdlib>
#include <climits>
#include <cstdarg>

#include <vector>
#include <map>

#include <iostream>
#include <iomanip>

#include <mpl/core/stdio.hpp>

//****************************************************************************/
// namespace mpl::statistic
//****************************************************************************/
namespace mpl::statistic {

  //****************************************************************************/
  // histoInt_t
  //****************************************************************************/
  class histoInt_t {
    
  private:
    
    struct data_t {
      
      int rangeMin;
      int rangeMax;
      double rangePer;
      
      int counter;
      double counterPer;

      // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
      data_t() : rangeMin(INT_MAX), rangeMax(INT_MIN), counter(0) { }
      
    };
    
    
  public:
    
    std::map<int, int> data;
    
    std::vector<data_t> histo;

    histoInt_t() { }
    
    // [USO] MPL: opt.cpp(7), opt.hpp(6), cplex.hpp(3), loader.hpp, histogram.hpp | COBBS: cells4xLineage.cpp(24), cells.cpp(21), trajectoriesCleaner.cpp(18), cells4x.cpp(18), talpa.cpp(15), +21 file | LIBS: modules.hpp(24), cells.hpp(19), param.hpp(5), rotary.hpp(4), trajectories2d.hpp(2), +7 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    void add(int value) { data[value]++; }
    
    void clear() { data.clear(); }
    
    size_t size() const { return data.size(); }
    
    //****************************************************************************/
    // binning
    //****************************************************************************/
    // [USO] MPL: histogram.hpp
    void binning(size_t binNum, size_t norm) {
      
      if(data.size() == 0) {
        fprintf(stderr, "mpl::statistic::histoInt_t::binning() error: no data in histogram\n");
        abort();
      }
      
      if(data.size() < binNum) {
        binNum = data.size();
      }
            
      std::size_t bins = data.size() / binNum;

      //printf("%zu %zu %zu\n", bins, data.size(), binNum);

      histo.resize(binNum);

      std::size_t counter = 0;

      std::size_t index = 0;

      int totalConter = 0;

      for(auto iter=data.begin(); iter!=data.end(); iter++) {

        // mi segno da dove inzia il bin
        if(counter == 0) histo[index].rangeMin = iter->first;

        // mi segno
        histo[index].counter += iter->second;

        totalConter += iter->second;

        if(++counter >= bins) {

          histo[index].rangeMax = iter->first;

          if(index+1 < histo.size()) {
            ++index;
            counter = 0;
          }

        }

      }

      for(std::size_t i=0; i<histo.size(); ++i) {
        histo[i].counterPer = histo[i].counter / (double)totalConter;
        histo[i].rangePer   = ((histo[i].rangeMin + histo[i].rangeMax) * 0.5) / (double) norm;
      }

    }
    
    //****************************************************************************/
    // print
    //****************************************************************************/
    // [USO] MPL: tests.cpp(3), matrix.hpp(2), testVision.cpp(2), loader.cpp(2), histogram.hpp | COBBS: histo.cpp(2), trajectoriesCleaner.cpp, main.cpp | LIBS: trajectories2d.hpp(4), trajectories3d.hpp(3), trajectory2d.hpp(3), inparams.hpp(2), handmatch.hpp(2), +7 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    void print(const char * format, ...) {
      
      char filename[PATH_MAX];
      
      va_list arg;
      
      va_start (arg, format);
      vsnprintf (filename, PATH_MAX, format, arg);
      va_end (arg);
            
      mpl::io::expandPath(filename);
      
      FILE * output = mpl::io::open(filename, "w");
      
      print(output);
      
      mpl::io::close(output);
      
    }
    
    //****************************************************************************/
    // print
    //****************************************************************************/
    // [USO] MPL: tests.cpp(3), matrix.hpp(2), testVision.cpp(2), loader.cpp(2), histogram.hpp | COBBS: histo.cpp(2), trajectoriesCleaner.cpp, main.cpp | LIBS: trajectories2d.hpp(4), trajectories3d.hpp(3), trajectory2d.hpp(3), inparams.hpp(2), handmatch.hpp(2), +7 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    void print(FILE * output = stdout) {
      
      for(std::size_t i=0; i<histo.size(); ++i) {
        fprintf(output, "%d %d (%.2f) - %d (%.2f) \n", histo[i].rangeMin, histo[i].rangeMax,  histo[i].rangePer*100, histo[i].counter, histo[i].counterPer*100);
      }
      
    }
    
  };
  
  
  //****************************************************************************/
  // histo_t
  //****************************************************************************/
  class histo_t {
    
  public:
    
    std::vector<int> histo;
    
    histo_t() { histo.resize(11, 0); }
    
    // [USO] MPL: opt.cpp(7), opt.hpp(6), cplex.hpp(3), loader.hpp, histogram.hpp | COBBS: cells4xLineage.cpp(24), cells.cpp(21), trajectoriesCleaner.cpp(18), cells4x.cpp(18), talpa.cpp(15), +21 file | LIBS: modules.hpp(24), cells.hpp(19), param.hpp(5), rotary.hpp(4), trajectories2d.hpp(2), +7 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    void add(double value) {
      
      if(value == 1.0) { histo[0]++;
      } else if(value < 1.0 && value > 0.9) { histo[1]++;
      } else if(value <= 0.9 && value > 0.8) { histo[2]++;
      } else if(value <= 0.8 && value > 0.7) { histo[3]++;
      } else if(value <= 0.7 && value > 0.6) { histo[4]++;
      } else if(value <= 0.6 && value > 0.5) { histo[5]++;
      } else if(value <= 0.5 && value > 0.4) { histo[6]++;
      } else if(value <= 0.4 && value > 0.3) { histo[7]++;
      } else if(value <= 0.3 && value > 0.2) { histo[8]++;
      } else if(value <= 0.2 && value > 0.1) { histo[9]++;
      } else if(value <= 0.1 && value >= 0.0) { histo[10]++;
      } else { fprintf(stderr, "mpl::statistic::histo_t::add() error: invalid histogram bin\n"); }
      
    }
    
    void clear() { histo.clear(); histo.resize(11, 0); }
    
    // [USO] MPL: tests.cpp(3), matrix.hpp(2), testVision.cpp(2), loader.cpp(2), histogram.hpp | COBBS: histo.cpp(2), trajectoriesCleaner.cpp, main.cpp | LIBS: trajectories2d.hpp(4), trajectories3d.hpp(3), trajectory2d.hpp(3), inparams.hpp(2), handmatch.hpp(2), +7 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    void print(double normVal, std::ostream & out = std::cout) {
      
      out << std::setw(8) << std::right << "100%"
      << std::setw(8) << std::right << "90%"
      << std::setw(8) << std::right << "80%"
      << std::setw(8) << std::right << "70%"
      << std::setw(8) << std::right << "60%"
      << std::setw(8) << std::right << "50%"
      << std::setw(8) << std::right << "40%"
      << std::setw(8) << std::right << "30%"
      << std::setw(8) << std::right << "20%"
      << std::setw(8) << std::right << "10%"
      << std::setw(8) << std::right << "0%" << std::endl;
      
      out << std::setw(8) << std::right << std::fixed << std::setprecision(1) << histo[0]  / normVal
      << std::setw(8) << std::right << std::fixed << std::setprecision(1) << histo[1]  / normVal
      << std::setw(8) << std::right << std::fixed << std::setprecision(1) << histo[2]  / normVal
      << std::setw(8) << std::right << std::fixed << std::setprecision(1) << histo[3]  / normVal
      << std::setw(8) << std::right << std::fixed << std::setprecision(1) << histo[4]  / normVal
      << std::setw(8) << std::right << std::fixed << std::setprecision(1) << histo[5]  / normVal
      << std::setw(8) << std::right << std::fixed << std::setprecision(1) << histo[6]  / normVal
      << std::setw(8) << std::right << std::fixed << std::setprecision(1) << histo[7]  / normVal
      << std::setw(8) << std::right << std::fixed << std::setprecision(1) << histo[8]  / normVal
      << std::setw(8) << std::right << std::fixed << std::setprecision(1) << histo[9]  / normVal
      << std::setw(8) << std::right << std::fixed << std::setprecision(1) << histo[10] / normVal << std::endl;
      
    }
    
  };
  
} // namespace mpl::statistic
  
#endif // _H_MPL_MATH_HISTOGRAM_H_
