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

#ifndef _H_MPL_CORE_OPT_H_
#define _H_MPL_CORE_OPT_H_

#include <cstdlib>
#include <cstdio>
#include <cstring>

#include <iomanip>
#include <iostream>

#include <vector>
#include <string>
#include <sstream>

#include <opencv2/opencv.hpp>

#include <mpl/core/stdlib.hpp>

//*****************************************************************************/
// namespace mpl
//*****************************************************************************/
namespace mpl {

  //*****************************************************************************/
  // class opt
  //
  // Convenzione sugli errori: gli errori di programmazione (opzione definita
  // due volte, richiesta di un'opzione inesistente, ...) chiamano abort();
  // gli errori d'uso da riga di comando (opzione sconosciuta, argomento
  // mancante, ...) stampano l'usage e chiamano exit(EXIT_FAILURE).
  //*****************************************************************************/
  class opt {
    
  private:
    
    //*****************************************************************************/
    // struct param_t
    //*****************************************************************************/
    struct param_t {
      
      std::string key;
      
      std::string longKey;
      
      std::string description;
      
      std::string longDescription;
      
      std::string value;
      
      int haveArgument;
      
      bool isMandatory;
      
      bool isInArgv = false;
      
      param_t() { }
      
      //*****************************************************************************/
      // printHeader
      //*****************************************************************************/
      // [USO] MPL: opt.hpp(3)
      void printHeader(FILE * output = stderr, bool mode = false) {
        
        if(!key.empty()) fprintf(output, "-%s ", key.c_str());
        
        if((!longKey.empty() && mode) || (!longKey.empty() && key.empty())) fprintf(output, "--%s ", longKey.c_str());
        
        if(haveArgument) fprintf(output, "{%s}", description.c_str());
                
        fprintf(output, " ");
        
      }
      
      //*****************************************************************************/
      // printInfo
      //*****************************************************************************/
      // [USO] MPL: opt.hpp(2)
      void printInfo(FILE * output = stderr) {
        
        std::cout << std::setw(10);
        
        fprintf(output, "\t");

        printHeader(stderr, true);
        
        if(!value.empty()) fprintf(output, "| default %s", value.c_str());
                
        if(!longDescription.empty()) fprintf(output, "\n\n\t\t%s", longDescription.c_str());
        
        fprintf(output, "\n\n");
        
      }
      
      //*****************************************************************************/
      // isDefined
      //*****************************************************************************/
      // [USO] MPL: opt.hpp(5) | COBBS: talpa.cpp(19), dynamicDebug.cpp(9), trajectoriesCleaner.cpp(5), trajectoriesDebug.cpp(5), clustering.cpp(4), +12 file  [conteggio cumulativo degli overload]
      inline bool isDefined() const { return isInArgv; }
      
      //*****************************************************************************/
      // operator ==
      //*****************************************************************************/
      inline bool operator == (const std::string & str) {
        
        if(key == str || longKey == str) return true;
        
        return false;
        
      }
      
    }; // struct
    
    //*****************************************************************************/
    // class opt
    //*****************************************************************************/
    opt() { add("h help", "print this usage", NONE_ARGUMENT, NO_MANDATORY); }
    
    static std::string name;
    
    static std::string shortDescription;
    
    static std::string description;
    
    static std::string version;
    
    static std::string credits;
    
    static std::string license;
    
    static std::vector<param_t> opts;
    
    static std::string args;
    
  public:
    
    enum { NO_MANDATORY, IS_MANDATORY };
    enum { NONE_ARGUMENT, HAVE_ARGUMENT };
    
    // [USO] COBBS: main.cpp(3), cells.cpp(2), corners.cpp, calibration.cpp, kali.cpp, +19 file
    static void addProgram(const std::string & _name, const std::string & _shortDescription = "", const std::string & _description = "") { name = _name;  shortDescription = _shortDescription; description = _description; }
    
    // [USO] MPL: opt.cpp
    static void addProgramName(const std::string & _name) { name = _name; }
    // [USO] MPL: opt.cpp | COBBS: main.cpp(3), cells.cpp(2), corners.cpp, calibration.cpp, kali.cpp, +18 file
    static void addShortDescription(const std::string & _shortDescription) { shortDescription = _shortDescription; }
    // [USO] MPL: opt.cpp | COBBS: talpa.cpp, main.cpp
    static void addDescription(const std::string & _description) { description = _description; }
    
    // [USO] COBBS: cayley.cpp(2)
    static void addInfo(const std::string & _version, const std::string & _credits, const std::string & _license) { version = _version; credits = _credits; license = _license; }
    // [USO] MPL: opt.cpp | COBBS: main.cpp(3), cells.cpp(2), corners.cpp, calibration.cpp, kali.cpp, +19 file
    static void addVersion(const std::string & _version) { version = _version; }
    // [USO] MPL: opt.cpp | COBBS: main.cpp(3), cells.cpp(2), corners.cpp, calibration.cpp, kali.cpp, +19 file
    static void addCredits(const std::string & _credits) { credits = _credits; }
    // [USO] MPL: opt.cpp | COBBS: main.cpp(3), cells.cpp(2), corners.cpp, calibration.cpp, kali.cpp, +19 file
    static void addLicense(const std::string & _license) { license = _license; }
    
    //*****************************************************************************/
    // add
    //*****************************************************************************/
    // [USO] MPL: opt.cpp(7), opt.hpp(6), cplex.hpp(3), loader.hpp, histogram.hpp | COBBS: cells4xLineage.cpp(24), cells.cpp(21), trajectoriesCleaner.cpp(18), cells4x.cpp(18), talpa.cpp(15), +21 file | LIBS: modules.hpp(24), cells.hpp(19), param.hpp(5), rotary.hpp(4), trajectories2d.hpp(2), +7 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    static void add(const std::string & key, const std::string & _description, int haveArgument, bool isMandatory, const std::string & value = "") {

      add(key, _description, "", haveArgument, isMandatory, value);

    }
    
    //*****************************************************************************/
    // add
    //*****************************************************************************/
    // [USO] MPL: opt.cpp(7), opt.hpp(6), cplex.hpp(3), loader.hpp, histogram.hpp | COBBS: cells4xLineage.cpp(24), cells.cpp(21), trajectoriesCleaner.cpp(18), cells4x.cpp(18), talpa.cpp(15), +21 file | LIBS: modules.hpp(24), cells.hpp(19), param.hpp(5), rotary.hpp(4), trajectories2d.hpp(2), +7 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    static bool add(const std::string & key, const std::string & _description, const std::string & longDescription, int haveArgument, bool isMandatory, const std::string & value = "") {
      
      opt::param_t opt;
      
      std::vector<std::string> keys;
      
      mpl::parse(key, " ", keys);
      
      if(keys.size() > 2) {
        fprintf(stderr, "mpl::opt::add() error: an option can be have only one long and one short descriptor\n");
        abort();
      }
      
      for(std::size_t i=0; i<keys.size(); ++i) {
        if(keys[i].length() == 1) opt.key = keys[i];
        else opt.longKey = keys[i];
      }
      
      // [USO] MPL: opt.hpp(9), configure.hpp(6), bimap.hpp(4), ssh.hpp(4), alphaShape.hpp(4), +1 file | COBBS: cells4xLineage.cpp(13), maat.cpp(9), cells4x.cpp(7), trajectoriesDebug.cpp(6), main.cpp(6), +4 file | LIBS: pijk.hpp(6), trajectory2d.hpp(5), point2d.hpp(3), trajectories3d.hpp(2), cells.hpp, +4 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
      if(find(opt.key) || find(opt.longKey)) {
        fprintf(stderr, "mpl::opt::add() error: option \"%s\" already defined\n", key.c_str());
        abort();
      }
      
      if(isMandatory && value.length() != 0) {
        fprintf(stderr, "mpl::opt::add() error: a mandatory option \"%s\" can not have a default value \"%s\"\n", key.c_str(), value.c_str());
        abort();
      }
      
      if(!haveArgument && value.length() != 0) {
        fprintf(stderr, "mpl::opt::add() error: option \"%s\" without argument can not have a default value \"%s\"\n", key.c_str(), value.c_str());
        abort();
      }
      
      opt.description     = _description;
      opt.longDescription = longDescription;
      opt.haveArgument    = haveArgument;
      opt.isMandatory     = isMandatory;
      
      opt.value = value;
      
      opts.push_back(opt);
      
      return true;
      
    }
    
  private:
    
    //*****************************************************************************/
    // extractOption()
    //*****************************************************************************/
    // [USO] MPL: opt.hpp(2)
    static std::string extractOption(const std::string & arg) {
      
      size_t pos = 0;
      
      // Trova la posizione del primo carattere che non è '-'
      while(pos < arg.size() && arg[pos] == '-') {
        ++pos;
      }
      
      // Restituisce la sottostringa da quella posizione in poi
      return arg.substr(pos);
      
    }
    
    //*****************************************************************************/
    // get()
    //*****************************************************************************/
    template <class T>
    // [USO] MPL: cameraSystem.hpp(12), opt.hpp(10), curl.hpp(8), params.hpp(7), opt.cpp(3), +6 file | COBBS: dynamicDebug.cpp(39), cells.cpp(36), undistort.cpp(33), main.cpp(29), cells4xLineage.cpp(24), +29 file | LIBS: points2d.hpp(38), points3d.hpp(20), track.hpp(14), handmatch.hpp(13), param.hpp(12), +10 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    static T get(const std::string & key) {
      
      std::string tmp = get(key);
      
      std::stringstream iss(tmp);
      
      T value;
      
      iss >> value;
      
      return value;
      
    }
    
  public:
    
    //*****************************************************************************/
    // dump()
    //*****************************************************************************/
    // [USO] COBBS: clustering.cpp(9), handmatch.cpp, trajectoriesCleaner.cpp, trajectoriesDebug.cpp, simulaZ.cpp, +1 file | LIBS: inparams.hpp, trajectories3d.hpp, handmatch.hpp, pijk.hpp
    static void dump(FILE * output) { fprintf(output, "%s\n", args.c_str()); fflush(output); }
    
    //*****************************************************************************/
    // getArgs()
    //*****************************************************************************/
    // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
    static void getArgs(std::string & str) { str = args; }
    
    //*****************************************************************************/
    // init()
    //*****************************************************************************/
    // [USO] MPL: opt.hpp(4), algorithm.hpp, log.hpp, opt.cpp | COBBS: main.cpp(12), cells4xLineage.cpp(9), icaro.cpp(9), cells4x.cpp(8), cells.cpp(8), +30 file | LIBS: param.hpp(6), exparams.hpp(5), trajectory2d.hpp(3), rotary.hpp(3), histo2D.hpp(3), +7 file  [nome comune: possibili falsi positivi]
    static void init(int argc, const char * argv[]) {
      
      if(argc == 1) { usage(); exit(EXIT_FAILURE); }
      
      // argomento corrente
      opt::param_t * currentOpt = NULL;

      // mi dice se mi devo aspettare un parametro
      bool waitForArgument = false;
      
      std::string option;
      
      // ciclo su tutti gli argomenti saltando il primo
      for(int i=1; i<argc; ++i) {
        
        // concateno gli argomenti per poi farne il dump
        args.append(argv[i]); args.append(" ");
        
        if(waitForArgument) {
          // se trovo che il prossimo argomento è un opzione mi incacchio
          // [USO] MPL: opt.hpp(9), configure.hpp(6), bimap.hpp(4), ssh.hpp(4), alphaShape.hpp(4), +1 file | COBBS: cells4xLineage.cpp(13), maat.cpp(9), cells4x.cpp(7), trajectoriesDebug.cpp(6), main.cpp(6), +4 file | LIBS: pijk.hpp(6), trajectory2d.hpp(5), point2d.hpp(3), trajectories3d.hpp(2), cells.hpp, +4 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
          if(opt::find(extractOption(argv[i]))) {
            fprintf(stderr, "mpl::opt::init() error: the '%s' option needs an argument\n", option.c_str());
            exit(EXIT_FAILURE);
          }
          currentOpt->value = argv[i];
          waitForArgument = false;
          continue;
        }
        
        // prendo lo opzione
        option = extractOption(argv[i]);
              
        // cerco l'opzione
        currentOpt = opt::find(option);
        
        // se la trovo
        if(currentOpt != NULL) {
          
          // significa che l'avevo già definito
          if(currentOpt->isInArgv){
            fprintf(stderr, "mpl::opt::init() error: the '%s' option has been set more than once\n", option.c_str());
            exit(EXIT_FAILURE);
          }
          
          // mi segno che stava tra gli argomenti passati
          currentOpt->isInArgv = true;
          
          // se l'opzione non ha argomenti
          if(currentOpt->haveArgument == NONE_ARGUMENT) {
            currentOpt->value = "true";
            waitForArgument = false;
          }
            // se l'opzione ha argomenti
          if(currentOpt->haveArgument == HAVE_ARGUMENT) {
            waitForArgument = true;
          }
            
          if(currentOpt->key == "h") { usage(); exit(EXIT_SUCCESS); }
          
          // se non la trovo
        } else {
          fprintf(stderr, "mpl::opt::init() error: the '%s' option was not recognized\n", option.c_str());
          exit(EXIT_FAILURE);
        }
        
      } // for
      
      if(waitForArgument) {
        fprintf(stderr, "mpl::opt::init() error: missing value for option '%s'\n", option.c_str());
        exit(EXIT_FAILURE);
      }
      
      check();
      
    }
    
    //*****************************************************************************/
    // set()
    //*****************************************************************************/
    // [USO] MPL: opt.cpp(3), opt.hpp(2) | COBBS: clustering.cpp(8), main.cpp(6), From3DTrajectoriesToPointsAndLinks.cpp(5), tofu.cpp(3), CheckDynamicLinks.cpp(2), +6 file | LIBS: candidates.hpp(3), point2d.hpp, pijk.hpp  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    static bool set(const std::string & key, const std::string & value) {
      
      opt::param_t * optPtr = NULL;
      
      if((optPtr = find(key)) != NULL){
        optPtr->value = value;
        return true;
      } else {
        fprintf(stderr, "mpl::opt::set() error: parameter '%s' not found\n", key.c_str());
        exit(EXIT_FAILURE);
      }
      
      return false;
      
    }
    
    //*****************************************************************************/
    // set()
    //*****************************************************************************/
    template <class T>
    // [USO] MPL: opt.cpp(3), opt.hpp(2) | COBBS: clustering.cpp(8), main.cpp(6), From3DTrajectoriesToPointsAndLinks.cpp(5), tofu.cpp(3), CheckDynamicLinks.cpp(2), +6 file | LIBS: candidates.hpp(3), point2d.hpp, pijk.hpp  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    static bool set(const std::string &  key, const T & value) {
      
      opt::param_t * optPtr = NULL;
      
      if((optPtr = find(key)) != NULL){
        
        std::stringstream iss;
        
        iss << value;
        
        optPtr->value = iss.str();
        
        return true;
        
      } else {
        fprintf(stderr, "mpl::opt::set() error: parameter '%s' not found\n", key.c_str());
        exit(EXIT_FAILURE);
      }
      
      exit(EXIT_FAILURE);

    }
    
    //*****************************************************************************/
    // get()
    //*****************************************************************************/
    // [USO] MPL: cameraSystem.hpp(12), opt.hpp(10), curl.hpp(8), params.hpp(7), opt.cpp(3), +6 file | COBBS: dynamicDebug.cpp(39), cells.cpp(36), undistort.cpp(33), main.cpp(29), cells4xLineage.cpp(24), +29 file | LIBS: points2d.hpp(38), points3d.hpp(20), track.hpp(14), handmatch.hpp(13), param.hpp(12), +10 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    static std::string get(const std::string & key) {
      
      opt::param_t * optPtr = NULL;
      
      if((optPtr = find(key)) != NULL) {
        
        if(optPtr->haveArgument == NONE_ARGUMENT) {
          fprintf(stderr, "mpl::opt::get() error: parameter '%s' has no argument\n", key.c_str());
          exit(EXIT_FAILURE);
        }
  
        return optPtr->value;
        
      } else {
        fprintf(stderr, "mpl::opt::get() error: parameter '%s' not found\n", key.c_str());
        exit(EXIT_FAILURE);
      }
      
      exit(EXIT_FAILURE);

    }
 
    //*****************************************************************************/
    // getList()
    //*****************************************************************************/
    // [USO] COBBS: calibration.cpp, trajectoriesCleaner.cpp, idra.cpp
    static std::vector<std::string> getList(const std::string & key) {
      
      std::vector<std::string> tokens;
      
      mpl::parse(mpl::opt::get(key), ",", tokens);
      
      return tokens;
      
    }
    
    //*****************************************************************************/
    // getInt()
    //*****************************************************************************/
    // [USO] COBBS: idra.cpp(27), talpa.cpp(17), argo.cpp(5), trajectoriesDebug.cpp(4), calibration.cpp(3), +9 file
    static int getInt(const std::string & key) { return get<int>(key); }
    
    //*****************************************************************************/
    // getReal()
    //*****************************************************************************/
    // [USO] COBBS: idra.cpp(20), argo.cpp(17), kali.cpp(3), gathering.cpp(2), calibration.cpp, +4 file
    static double getReal(const std::string & key) { return get<double>(key); }
    
    //*****************************************************************************/
    // getListPairs()
    //*****************************************************************************/
    template <class T>
    // [USO] COBBS: talpa.cpp
    static std::vector<T> getListPairs(const std::string & key) {
      
      std::vector<T> output;
      
      std::vector<std::string> tokens;
      
      mpl::parse(mpl::opt::get(key), " ", tokens);
      
      std::vector<std::string> coords;
      
      for(size_t i=0; i<tokens.size(); ++i) {
        
        if(tokens[i].empty()) continue;
        
        mpl::parse(tokens[i], ",", coords);
        
        output.push_back(T(atof(coords[0].c_str()),atof(coords[1].c_str())));
        
      }
      
      return output;
      
    }
    
    //****************************************************************************/
    // getRange()
    //****************************************************************************/
    // [USO] MPL: configure.hpp, opt.hpp | COBBS: gathering.cpp(2), undistort.cpp, talpa.cpp, dynamicDebug.cpp
    static cv::Range getRange(const std::string & key) {
      
      std::vector<std::string> tokens;
      
      mpl::parse(mpl::opt::get(key), "-", tokens);
      
      if(tokens.size() != 2) {
        fprintf(stderr, "mpl::opt::getRange() error: cannot parse '%s'\n", key.c_str());
        exit(EXIT_FAILURE);
      }
      
      return cv::Range(std::stoi(tokens[0]),std::stoi(tokens[1]));
      
    }
    
    //****************************************************************************/
    // getPoint()
    //****************************************************************************/
    // [USO] MPL: opt.hpp | COBBS: FromPijkLabelToPijkId.cpp(4), FromPijkToTrajectories.cpp(4), FromDynamicLinksLabelToDynamicLinksId.cpp(3)
    static cv::Point2d getPoint(const std::string & key) {
      
      std::vector<std::string> tokens;
      
      mpl::parse(mpl::opt::get(key), ",", tokens);
      
      if(tokens.size() != 2) {
        fprintf(stderr, "mpl::opt::getPoint() error: cannot parse '%s'\n", key.c_str());
        exit(EXIT_FAILURE);
      }
      
      return cv::Point2d(std::stod(tokens[0]),std::stod(tokens[1]));
      
    }
        
    //****************************************************************************/
    // getSize
    //****************************************************************************/
    // [USO] MPL: cplex.hpp(2), opt.hpp | COBBS: corners.cpp(3), zero.cpp(2), calibration.cpp
    static cv::Size getSize(const std::string & key) {
      
      std::vector<std::string> tokens;
      
      mpl::parse(mpl::opt::get(key), "x", tokens);
      
      if(tokens.size() != 2) {
        fprintf(stderr, "mpl::opt::getSize() error: cannot parse '%s'\n", key.c_str());
        exit(EXIT_FAILURE);
      }
      
      return cv::Size(std::stoi(tokens[0]),std::stoi(tokens[1]));
      
    }
    
    //*****************************************************************************/
    // isDefined()
    //*****************************************************************************/
    // [USO] MPL: opt.hpp(5) | COBBS: talpa.cpp(19), dynamicDebug.cpp(9), trajectoriesCleaner.cpp(5), trajectoriesDebug.cpp(5), clustering.cpp(4), +12 file  [conteggio cumulativo degli overload]
    static bool isDefined(const std::string & key) {
      
      const opt::param_t * optPtr = NULL;
      
      if((optPtr = find(key)) != NULL) {
        
        return optPtr->isDefined();
        
      } else { fprintf(stderr, "mpl::opt::isDefined() error: parameter '%s' not found\n", key.c_str()); exit(EXIT_FAILURE); }
      
    }
        
    //*****************************************************************************/
    // isDefined()
    //*****************************************************************************/
    // [USO] MPL: opt.hpp(5) | COBBS: talpa.cpp(19), dynamicDebug.cpp(9), trajectoriesCleaner.cpp(5), trajectoriesDebug.cpp(5), clustering.cpp(4), +12 file  [conteggio cumulativo degli overload]
    static bool isDefined(const std::initializer_list<std::string> & values) {
      
      for(auto const & key : values) {
        
        const opt::param_t * optPtr = NULL;
        
        if((optPtr = find(key)) != NULL) {
          
          if(optPtr->isDefined()) return true;
          
        } else { fprintf(stderr, "mpl::opt::isDefined() error: parameter '%s' not found\n", key.c_str()); }
        
      }
      
      return false;
      
    }
        
    
    //*****************************************************************************/
    // isEqual()
    //*****************************************************************************/
    // [USO] MPL: opt.hpp(3), configure.hpp(2), stdlib.hpp | COBBS: idra.cpp(35), tofu.cpp(20), kali.cpp(12), argo.cpp(8), temi.cpp(7), +4 file  [conteggio cumulativo degli overload]
    static bool isEqual(const std::string & key, const std::initializer_list<std::string> & values) {

      const opt::param_t * optPtr = NULL;

      if((optPtr = find(key)) != NULL) {

        return mpl::isEqual(optPtr->value, values);

      }

      fprintf(stderr, "mpl::opt::isEqual() error: parameter '%s' not found\n", key.c_str());
      abort();

    }
    
    //*****************************************************************************/
    // isEqual()
    //*****************************************************************************/
    // [USO] MPL: opt.hpp(3), configure.hpp(2), stdlib.hpp | COBBS: idra.cpp(35), tofu.cpp(20), kali.cpp(12), argo.cpp(8), temi.cpp(7), +4 file  [conteggio cumulativo degli overload]
    static bool isEqual(const std::string & key, const std::string & value) {
      
      return isEqual(key, {value});
      
    }

    //*****************************************************************************/
    // usage()
    //*****************************************************************************/
    // [USO] MPL: opt.hpp(2), opt.cpp | COBBS: CreateDiff.cpp(3), histo.cpp(3)
    static void usage(FILE * output = stderr) {
            
      fprintf(output, "\nUSAGE: %s", name.c_str());
      
      if(!shortDescription.empty()) fprintf(output, " - %s", shortDescription.c_str());
      
      fprintf(output, "\n\n");
      
      if(!description.empty()) fprintf(output, "DESCRIPTION:\n\n\t%s\n\n", description.c_str());
      
      fprintf(output, "SYNOPSIS:\n\n\t%s ", name.c_str());
      
      for(std::size_t i=0; i<opts.size(); ++i)
        if(opts[i].isMandatory) opts[i].printHeader(output);
      
      fprintf(output, "\n\n");
      
      fprintf(output, "OPTIONS:\n\n");
            
      for(std::size_t i=0; i<opts.size(); ++i)
        opts[i].printInfo(output);
      
      fprintf(output, "\n");
      
      if(!version.empty()) fprintf(output, "Version: %s ", version.c_str());
      if(!credits.empty()) fprintf(output, "Credits: %s ", credits.c_str());
      if(!license.empty()) fprintf(output, "- %s ", license.c_str());
      
      fprintf(output, "\n\n");
            
    }
    
    //*****************************************************************************/
    // getInfo() - print the information about an option
    //*****************************************************************************/
    // [USO] MPL: opt.cpp
    static bool getInfo(const std::string & key, FILE * output = stderr) {
      
      opt::param_t * optPtr = NULL;
      
      if((optPtr = find(key)) != NULL){
        optPtr->printInfo(output);
        return true;
      } else {
        fprintf(output, "error parameter '%s' not found\n", key.c_str());
        abort();
      }
      
      exit(EXIT_FAILURE);
      
    }
   
  private:
    
    //*****************************************************************************/
    // find()
    //*****************************************************************************/
    // [USO] MPL: opt.hpp(9), configure.hpp(6), bimap.hpp(4), ssh.hpp(4), alphaShape.hpp(4), +1 file | COBBS: cells4xLineage.cpp(13), maat.cpp(9), cells4x.cpp(7), trajectoriesDebug.cpp(6), main.cpp(6), +4 file | LIBS: pijk.hpp(6), trajectory2d.hpp(5), point2d.hpp(3), trajectories3d.hpp(2), cells.hpp, +4 file  [nome comune: possibili falsi positivi; conteggio cumulativo degli overload]
    static inline opt::param_t * find(const std::string & key) {
      
      if(key.empty()) return NULL;
      
      for(std::size_t i=0; i<opts.size(); ++i){
        if(opts[i] == key) {
          return &opts[i];
        }
      }
      
      return NULL;
      
    }
    
    //*****************************************************************************/
    // check()
    //*****************************************************************************/
    // [USO] MPL: opt.hpp(2), params.hpp, tests.cpp  [nome comune: possibili falsi positivi]
    static bool check() {
      
      std::vector<std::size_t> isNotOk;
      
      for(std::size_t i=0; i<opts.size(); ++i){
        
        if(opts[i].isMandatory && !opts[i].isDefined()){
          isNotOk.push_back(i);
        }
        
      }
      
      if(isNotOk.size() > 0){
        
        fprintf(stderr, "mpl::opt::check() error: the following mandatory options were not specified:\n");
        
        for(std::size_t i=0; i<isNotOk.size(); ++i){
          fprintf(stderr, "\t");
          opts[isNotOk[i]].printHeader(stderr);
          fprintf(stderr, "\n");
        }
        
        fprintf(stderr, "\n");
        
        exit(EXIT_FAILURE);
        
      }
      
      return true;
      
    }
    
  }; // class opt


  inline std::vector<opt::param_t> opt::opts             = std::vector<opt::param_t>();
  inline std::string               opt::name             = "";
  inline std::string               opt::shortDescription = "";
  inline std::string               opt::description      = "";
  inline std::string               opt::version          = "";
  inline std::string               opt::credits          = "";
  inline std::string               opt::license          = "";
  inline std::string               opt::args             = "";


  //****************************************************************************/
  // const char * opt::get() - specialization
  //****************************************************************************/
  //  template <>
  //  const char * opt::get(const std::string & key) {
  //
  //    return get(key).c_str();
  //
  //  }
 

} // namespace mpl

#endif // _H_MPL_CORE_OPT_H_
