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

#ifndef _H_MPL_EXTERNAL_GNUPLOT_H_
#define _H_MPL_EXTERNAL_GNUPLOT_H_

#include <cstdlib>
#include <cstdio>

#include <string>
#include <vector>

#include <iostream>

#include <mpl/core/stdlib.hpp>
#include <mpl/core/stdio.hpp>

//*****************************************************************************/
// namespace mpl
//*****************************************************************************/
namespace mpl {

  //*****************************************************************************/
  // class gnuplot
  //*****************************************************************************/
  class gnuplot {
    
  private:
    
    // Uccido copia e assegnamento: la classe possiede la pipe (pclose nel
    // distruttore), una copia produrrebbe una doppia chiusura
    gnuplot(gnuplot const &) = delete;
    void operator = (gnuplot const & ) = delete;
    
    // pipe per comunicare con gnuplot
    FILE * pipe = nullptr;
    
  public:
    
    //*****************************************************************************/
    // gnuplot
    //*****************************************************************************/
    gnuplot() { }
    
    //*****************************************************************************/
    // ~gnuplot
    //*****************************************************************************/
    ~gnuplot(){
      if(pipe) pclose(pipe);
    }
    
    //*****************************************************************************/
    // sendLine() -
    //*****************************************************************************/
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    void sendLine(const std::string & text) {
      
      if(!pipe) return;
  
      fputs((text + "\n").c_str(), pipe);
      
    }
    
    // [USO] MPL: gnuplot.cpp | COBBS: cells.cpp(7), talpa.cpp
    void setTitle(const std::string & title) { if(!pipe) return; fputs(("set title \"" + title + "\"\n").c_str(), pipe); }

    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    void setGrid() { if(!pipe) return; fputs("set grid\n", pipe); }

    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    void setXLabel(const std::string & label) { if(!pipe) return; fputs(("set xlabel \"" + label + "\"\n").c_str(), pipe); }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    void setYLabel(const std::string & label) { if(!pipe) return; fputs(("set ylabel \"" + label + "\"\n").c_str(), pipe); }

    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    void setLogX() { if(!pipe) return; fputs("set log x\n", pipe); }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    void setLogY() { if(!pipe) return; fputs("set log y\n", pipe); }

    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    void unsetLogX() { if(!pipe) return; fputs("unset log x\n", pipe); }
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    void unsetLogY() { if(!pipe) return; fputs("unset log y\n", pipe); }

    template <class T>
    // [USO] MPL: gnuplot.cpp | COBBS: icaro.cpp(2)
    void plot(const std::vector<T> & points) {

      if(!pipe) return;

      open();

      for(const auto & point : points)
        fprintf(pipe, "%e %e\n", point.x, point.y);

      close();

    }

    template <class T>
    // [USO] MPL: opt.cpp(7), opt.hpp(6), cplex.hpp(3), loader.hpp, histogram.hpp | COBBS: cells4xLineage.cpp(24), cells.cpp(21), trajectoriesCleaner.cpp(18), cells4x.cpp(18), talpa.cpp(15), +21 file | LIBS: modules.hpp(24), cells.hpp(19), param.hpp(5), rotary.hpp(4), trajectories2d.hpp(2), +7 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    inline void add(const T & point) { if(!pipe) return; fprintf(pipe, "%e %e\n", point.x, point.y); }

    // [USO] MPL: opt.cpp(7), opt.hpp(6), cplex.hpp(3), loader.hpp, histogram.hpp | COBBS: cells4xLineage.cpp(24), cells.cpp(21), trajectoriesCleaner.cpp(18), cells4x.cpp(18), talpa.cpp(15), +21 file | LIBS: modules.hpp(24), cells.hpp(19), param.hpp(5), rotary.hpp(4), trajectories2d.hpp(2), +7 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    inline void add(double x, double y) { if(!pipe) return; fprintf(pipe, "%e %e\n", x, y); }

    // [USO] MPL: opt.hpp(4), algorithm.hpp, log.hpp, opt.cpp | COBBS: main.cpp(12), cells4xLineage.cpp(9), icaro.cpp(9), cells4x.cpp(8), cells.cpp(8), +30 file | LIBS: param.hpp(6), exparams.hpp(5), trajectory2d.hpp(3), rotary.hpp(3), histo2D.hpp(3), +7 file  [nome comune: possibili falsi positivi]
    inline void init(bool persist = true) {
        
        pipe = popen(persist ? "gnuplot -persist" : "gnuplot", "w");
        
        if(!pipe) {
          fprintf(stderr, "error: cannot open the pipe in mpl::gnuplot()\n");
          abort();
        }
              
    }
    
    
    // [USO] MPL: loader.hpp(3), stdio.hpp(2), utils.hpp(2), configure.hpp, gnuplot.hpp, +4 file | COBBS: clustering.cpp(13), main.cpp(13), cells4xLineage.cpp(9), tofu.cpp(8), idra.cpp(8), +25 file | LIBS: cells.hpp(9), points2d.hpp(8), trajectories2d.hpp(3), trajectory2d.hpp(3), trajectories3d.hpp(2), +7 file  [nome comune: possibili falsi positivi]
    inline void open() { if(!pipe) return; fputs("plot '-' w p\n", pipe); }
    
    // [USO] MPL: ssh.hpp(16), loader.hpp(3), utils.hpp(2), configure.hpp, gnuplot.hpp, +6 file | COBBS: clustering.cpp(13), main.cpp(9), cells4xLineage.cpp(8), temi.cpp(8), tofu.cpp(7), +23 file | LIBS: cells.hpp(9), points2d.hpp(8), trajectories2d.hpp(3), trajectory2d.hpp(3), trajectories3d.hpp(2), +6 file  [nome comune: possibili falsi positivi]
    inline void close() { if(!pipe) return; fputs("e\n", pipe); }
    
    // [USO] MPL: graph.hpp(3) | COBBS: cells4xLineage.cpp(10), main.cpp(10), idra.cpp(9), cells4x.cpp(6), cells.cpp(4), +6 file | LIBS: graph.hpp(2), cells.hpp  [nome comune: possibili falsi positivi]
    inline void save(std::string name) {

      if(!pipe) return;

      mpl::io::expandPath(name);
      
      fputs("set term png\n", pipe);
      fprintf(pipe, "set output \"%s\"\n", name.c_str());
      fputs("rep\n", pipe);
      fputs("set output\n", pipe);

      
    }

    
    
  };
  
} // namespace mpl


#endif // _H_MPL_EXTERNAL_GNUPLOT_H_
