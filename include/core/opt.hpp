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
#include <type_traits>

#include <mpl/core/opencv.hpp>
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
      
      int haveArgument = 0;
      
      bool isMandatory = false;
      
      bool isInArgv = false;
      
      param_t() { }
      
      //*****************************************************************************/
      // printHeader
      //*****************************************************************************/
      void printHeader(FILE * output = stderr, bool mode = false) {
        
        if(!key.empty()) fprintf(output, "-%s ", key.c_str());
        
        if((!longKey.empty() && mode) || (!longKey.empty() && key.empty())) fprintf(output, "--%s ", longKey.c_str());
        
        if(haveArgument) fprintf(output, "{%s}", description.c_str());
                
        fprintf(output, " ");
        
      }
      
      //*****************************************************************************/
      // printInfo
      //*****************************************************************************/
      void printInfo(FILE * output = stderr) {
        
        std::cout << std::setw(10);
        
        fprintf(output, "\t");

        printHeader(output, true);

        // un'opzione senza argomento non ha il segnaposto {descrizione}: la
        // descrizione va stampata qui; il suo valore e' solo "true" se presente
        if(!haveArgument && !description.empty()) fprintf(output, "%s ", description.c_str());

        if(haveArgument && !value.empty()) fprintf(output, "| default %s", value.c_str());
                
        if(!longDescription.empty()) fprintf(output, "\n\n\t\t%s", longDescription.c_str());
        
        fprintf(output, "\n\n");
        
      }
      
      //*****************************************************************************/
      // isDefined
      //*****************************************************************************/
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
    opt() { addHelp(); }

    //*****************************************************************************/
    // addHelp() - registra l'opzione "-h --help"
    //*****************************************************************************/
    // La classe e' tutta statica e il costruttore non viene mai chiamato: sono
    // init() e usage() a registrare l'opzione. Se il programma ha gia' definito
    // "h" o "help" per conto suo, resta la sua.
    static void addHelp() {

      if(find("h") == nullptr && find("help") == nullptr)
        add("h help", "print this usage", NONE_ARGUMENT, NO_MANDATORY);

    }
    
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
    
    static void addProgram(const std::string & _name, const std::string & _shortDescription = "", const std::string & _description = "") { name = _name;  shortDescription = _shortDescription; description = _description; }
    
    static void addProgramName(const std::string & _name) { name = _name; }
    static void addShortDescription(const std::string & _shortDescription) { shortDescription = _shortDescription; }
    static void addDescription(const std::string & _description) { description = _description; }
    
    static void addInfo(const std::string & _version, const std::string & _credits, const std::string & _license) { version = _version; credits = _credits; license = _license; }
    static void addVersion(const std::string & _version) { version = _version; }
    static void addCredits(const std::string & _credits) { credits = _credits; }
    static void addLicense(const std::string & _license) { license = _license; }
    
    //*****************************************************************************/
    // add
    //*****************************************************************************/
    static void add(const std::string & key, const std::string & _description, int haveArgument, bool isMandatory, const std::string & value = "") {

      add(key, _description, "", haveArgument, isMandatory, value);

    }
    
    //*****************************************************************************/
    // add
    //*****************************************************************************/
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
    static T get(const std::string & key) {
      
      std::string tmp = get(key);

      std::stringstream iss(tmp);

      T value{};

      iss >> value;

      // un numero deve occupare tutto il valore: "abc", "12a" e "3.7" letto
      // come intero sono errori, e cosi' l'opzione lasciata senza valore
      if constexpr (std::is_arithmetic_v<T>) {
        if(iss.fail() || !(iss >> std::ws).eof()) {
          if(tmp.empty()) fprintf(stderr, "mpl::opt::get() error: parameter '%s' has no value\n", key.c_str());
          else            fprintf(stderr, "mpl::opt::get() error: parameter '%s' has the malformed value '%s'\n", key.c_str(), tmp.c_str());
          exit(EXIT_FAILURE);
        }
      }

      return value;
      
    }
    
  public:
    
    //*****************************************************************************/
    // dump()
    //*****************************************************************************/
    // Scrive gli argomenti passati e, dopo, le opzioni lasciate al valore di
    // default come se fossero state passate: la riga e' il comando completo
    // con cui rifare il run anche se poi cambiano i default
    static void dump(FILE * output) {

      std::string line = args;

      for(std::size_t i=0; i<opts.size(); ++i) {

        const param_t & opt = opts[i];

        // solo le opzioni con argomento, non passate e con un default
        if(opt.isInArgv || opt.haveArgument != HAVE_ARGUMENT || opt.value.empty()) continue;

        line.append(!opt.key.empty() ? "-" + opt.key : "--" + opt.longKey);
        line.append(" ");

        // un valore con spazi (es. "k1 k2") va tra virgolette
        if(opt.value.find(' ') != std::string::npos) line.append("\"" + opt.value + "\"");
        else line.append(opt.value);

        line.append(" ");

      }

      // commentata con # e con il nome del programma davanti, poi una riga vuota
      if(name.empty()) fprintf(output, "# %s\n\n", line.c_str());
      else             fprintf(output, "# %s %s\n\n", name.c_str(), line.c_str());

      fflush(output);

    }
    
    //*****************************************************************************/
    // getArgs()
    //*****************************************************************************/
    static void getArgs(std::string & str) { str = args; }
    
    //*****************************************************************************/
    // init()
    //*****************************************************************************/
    static void init(int argc, const char * argv[]) {
      
      addHelp();

      // senza argomenti: se c'e' almeno un'opzione obbligatoria stampo l'uso ed
      // esco, altrimenti il programma parte con i valori di default
      if(argc == 1) {

        for(std::size_t i=0; i<opts.size(); ++i)
          if(opts[i].isMandatory) { usage(); exit(EXIT_FAILURE); }

      }
      
      // argomento corrente
      opt::param_t * currentOpt = nullptr;

      // mi dice se mi devo aspettare un parametro
      bool waitForArgument = false;
      
      std::string option;
      
      // ciclo su tutti gli argomenti saltando il primo
      for(int i=1; i<argc; ++i) {
        
        // concateno gli argomenti per poi farne il dump (tra virgolette se
        // sono vuoti o hanno spazi, cosi' la riga si puo' rilanciare)
        if(argv[i][0] == '\0' || std::string(argv[i]).find(' ') != std::string::npos) { args.append("\""); args.append(argv[i]); args.append("\""); }
        else args.append(argv[i]);
        args.append(" ");
        
        if(waitForArgument) {
          // se trovo che il prossimo argomento è un'opzione è un errore. Conta solo
          // se ha il trattino: un valore può essere uguale al nome di un'opzione
          // (es. "-f points" quando esiste anche "--points")
          if(argv[i][0] == '-' && opt::find(extractOption(argv[i]))) {
            fprintf(stderr, "mpl::opt::init() error: the '%s' option needs an argument\n", option.c_str());
            exit(EXIT_FAILURE);
          }
          currentOpt->value = argv[i];
          waitForArgument = false;
          continue;
        }
        
        // prendo l'opzione
        option = extractOption(argv[i]);
              
        // cerco l'opzione
        currentOpt = opt::find(option);
        
        // se la trovo
        if(currentOpt != nullptr) {
          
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
    static bool set(const std::string & key, const std::string & value) {
      
      opt::param_t * optPtr = nullptr;
      
      if((optPtr = find(key)) != nullptr){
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
    static bool set(const std::string &  key, const T & value) {
      
      opt::param_t * optPtr = nullptr;
      
      if((optPtr = find(key)) != nullptr){
        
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
    static std::string get(const std::string & key) {
      
      opt::param_t * optPtr = nullptr;
      
      if((optPtr = find(key)) != nullptr) {
        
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
    static std::vector<std::string> getList(const std::string & key) {
      
      std::vector<std::string> tokens;
      
      mpl::parse(mpl::opt::get(key), ",", tokens);
      
      return tokens;
      
    }
    
    //*****************************************************************************/
    // getInt()
    //*****************************************************************************/
    static int getInt(const std::string & key) { return get<int>(key); }
    
    //*****************************************************************************/
    // getReal()
    //*****************************************************************************/
    static double getReal(const std::string & key) { return get<double>(key); }
    
    //*****************************************************************************/
    // getListPairs()
    //*****************************************************************************/
    template <class T>
    static std::vector<T> getListPairs(const std::string & key) {
      
      std::vector<T> output;
      
      std::vector<std::string> tokens;
      
      mpl::parse(mpl::opt::get(key), " ", tokens);
      
      std::vector<std::string> coords;
      
      for(size_t i=0; i<tokens.size(); ++i) {
        
        if(tokens[i].empty()) continue;
        
        mpl::parse(tokens[i], ",", coords);

        double x = 0.0, y = 0.0;

        if(coords.size() != 2 || !mpl::toDouble(coords[0], x) || !mpl::toDouble(coords[1], y)) {
          fprintf(stderr, "mpl::opt::getListPairs() error: cannot parse '%s'\n", tokens[i].c_str());
          exit(EXIT_FAILURE);
        }

        output.push_back(T(x, y));
        
      }
      
      return output;
      
    }
    
#ifdef MPL_HAS_OPENCV

    //****************************************************************************/
    // getRange()
    //****************************************************************************/
    static cv::Range getRange(const std::string & key) {
      
      std::vector<std::string> tokens;
      
      mpl::parse(mpl::opt::get(key), "-", tokens);
      
      int start = 0, end = 0;

      if(tokens.size() != 2 || !mpl::toInt(tokens[0], start) || !mpl::toInt(tokens[1], end)) {
        fprintf(stderr, "mpl::opt::getRange() error: cannot parse '%s'\n", key.c_str());
        exit(EXIT_FAILURE);
      }

      return cv::Range(start, end);
      
    }
    
    //****************************************************************************/
    // getPoint()
    //****************************************************************************/
    static cv::Point2d getPoint(const std::string & key) {
      
      std::vector<std::string> tokens;
      
      mpl::parse(mpl::opt::get(key), ",", tokens);
      
      double x = 0.0, y = 0.0;

      if(tokens.size() != 2 || !mpl::toDouble(tokens[0], x) || !mpl::toDouble(tokens[1], y)) {
        fprintf(stderr, "mpl::opt::getPoint() error: cannot parse '%s'\n", key.c_str());
        exit(EXIT_FAILURE);
      }

      return cv::Point2d(x, y);
      
    }
        
    //****************************************************************************/
    // getSize
    //****************************************************************************/
    static cv::Size getSize(const std::string & key) {
      
      std::vector<std::string> tokens;
      
      mpl::parse(mpl::opt::get(key), "x", tokens);
      
      int width = 0, height = 0;

      if(tokens.size() != 2 || !mpl::toInt(tokens[0], width) || !mpl::toInt(tokens[1], height)) {
        fprintf(stderr, "mpl::opt::getSize() error: cannot parse '%s'\n", key.c_str());
        exit(EXIT_FAILURE);
      }

      return cv::Size(width, height);
      
    }

#endif // MPL_HAS_OPENCV
    
    //*****************************************************************************/
    // isDefined()
    //*****************************************************************************/
    static bool isDefined(const std::string & key) {
      
      const opt::param_t * optPtr = nullptr;
      
      if((optPtr = find(key)) != nullptr) {
        
        return optPtr->isDefined();
        
      } else { fprintf(stderr, "mpl::opt::isDefined() error: parameter '%s' not found\n", key.c_str()); exit(EXIT_FAILURE); }
      
    }
        
    //*****************************************************************************/
    // isDefined()
    //*****************************************************************************/
    static bool isDefined(const std::initializer_list<std::string> & values) {
      
      for(auto const & key : values) {
        
        const opt::param_t * optPtr = nullptr;
        
        if((optPtr = find(key)) != nullptr) {
          
          if(optPtr->isDefined()) return true;
          
        } else { fprintf(stderr, "mpl::opt::isDefined() error: parameter '%s' not found\n", key.c_str()); }
        
      }
      
      return false;
      
    }
        
    
    //*****************************************************************************/
    // isEqual()
    //*****************************************************************************/
    static bool isEqual(const std::string & key, const std::initializer_list<std::string> & values) {

      const opt::param_t * optPtr = nullptr;

      if((optPtr = find(key)) != nullptr) {

        return mpl::isEqual(optPtr->value, values);

      }

      fprintf(stderr, "mpl::opt::isEqual() error: parameter '%s' not found\n", key.c_str());
      abort();

    }
    
    //*****************************************************************************/
    // isEqual()
    //*****************************************************************************/
    static bool isEqual(const std::string & key, const std::string & value) {
      
      return isEqual(key, {value});
      
    }

    //*****************************************************************************/
    // usage()
    //*****************************************************************************/
    static void usage(FILE * output = stderr) {

      addHelp();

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
    static bool getInfo(const std::string & key, FILE * output = stderr) {
      
      opt::param_t * optPtr = nullptr;
      
      if((optPtr = find(key)) != nullptr){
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
    static inline opt::param_t * find(const std::string & key) {
      
      if(key.empty()) return nullptr;
      
      for(std::size_t i=0; i<opts.size(); ++i){
        if(opts[i] == key) {
          return &opts[i];
        }
      }
      
      return nullptr;
      
    }
    
    //*****************************************************************************/
    // check()
    //*****************************************************************************/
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
