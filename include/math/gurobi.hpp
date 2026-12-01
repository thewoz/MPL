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

#ifndef _H_MPL_SOLVER_GUROBI_H_
#define _H_MPL_SOLVER_GUROBI_H_

#include <cstdlib>
#include <cstdio>

#include <map>
#include <string>
#include <vector>

#include <gurobi_c.h>

//*****************************************************************************/
// namespace mpl::gurobi
//*****************************************************************************/
// Minimizzazione di un costo lineare su variabili binarie con Gurobi.
// Stesse funzioni e stessi argomenti di math/cplex.hpp: per passare da un
// risolutore all'altro basta cambiare l'include e il namespace.
// Usa l'API C di Gurobi: si collega la sola libreria libgurobi.
namespace mpl::gurobi {

  //*****************************************************************************/
  // namespace detail
  //*****************************************************************************/
  namespace detail {

    //*****************************************************************************/
    // environment_t
    //*****************************************************************************/
    // Ambiente di Gurobi: aprirlo richiede la verifica della licenza, quindi
    // ce n'e' uno solo per thread, creato alla prima chiamata e riusato.
    struct environment_t {

      GRBenv * env = nullptr;

      environment_t() {

        // OutputFlag va spento prima di avviare l'ambiente, altrimenti
        // Gurobi stampa l'intestazione della licenza
        if(GRBemptyenv(&env) != 0 || GRBsetintparam(env, GRB_INT_PAR_OUTPUTFLAG, 0) != 0 || GRBstartenv(env) != 0) {
          fprintf(stderr, "mpl::gurobi error: cannot start the Gurobi environment: %s\n", (env != nullptr) ? GRBgeterrormsg(env) : "no environment");
          abort();
        }

      }

      ~environment_t() { GRBfreeenv(env); }

      environment_t(const environment_t &) = delete;
      environment_t & operator = (const environment_t &) = delete;

    };

    inline GRBenv * environment() {

      thread_local environment_t instance;

      return instance.env;

    }

    //*****************************************************************************/
    // data_t
    //*****************************************************************************/
    struct data_t {

    private:

      data_t() = delete;

      GRBmodel * model = nullptr;

      std::size_t size;

      // esce con il messaggio di Gurobi se la chiamata e' fallita
      void check(int error, const char * what) const {

        if(error != 0) {
          fprintf(stderr, "mpl::gurobi error: %s: %s\n", what, GRBgeterrormsg(environment()));
          abort();
        }

      }

    public:

      // modello con i coefficienti del costo, uno per variabile binaria
      explicit data_t(const std::vector<double> & coefficient) {

        size = coefficient.size();

        std::vector<double> costs(coefficient);

        std::vector<char> types(size, GRB_BINARY);

        // il verso di default di un modello Gurobi e' la minimizzazione
        check(GRBnewmodel(environment(), &model, "mpl", (int)size, costs.data(), nullptr, nullptr, types.data(), nullptr), "cannot create the model");

      }

      ~data_t() { GRBfreemodel(model); }

      data_t(const data_t &) = delete;
      data_t & operator = (const data_t &) = delete;

      inline GRBmodel * getModel() { return model; }

      inline std::size_t getSize() const { return size; }

      // vincolo: somma di coefficiente * variabile >= value
      // (una variabile ripetuta compare una volta sola, con i coefficienti sommati)
      void addConstrain(const std::map<std::size_t, double> & expression, double value) {

        std::vector<int>    indices;
        std::vector<double> values;

        for(const auto & [index, weight] : expression) {

          if(index >= size) {
            fprintf(stderr, "mpl::gurobi error: the constraint uses the variable %zu but the variables are %zu\n", index, size);
            abort();
          }

          indices.push_back((int)index);
          values.push_back(weight);

        }

        check(GRBaddconstr(model, (int)indices.size(), indices.data(), values.data(), GRB_GREATER_EQUAL, value, nullptr), "cannot add the constraint");

      }

    };

    //*****************************************************************************/
    // minimize
    //*****************************************************************************/
    // Risolve il modello e scrive in solution le variabili che valgono 1.
    // Restituisce false se la soluzione ottima non viene trovata.
    //
    //    output_file_name:
    //          file in cui salvare il log di Gurobi; se vuoto il log non
    //          viene salvato
    //
    //    NOTA: time limit e tolleranze di ottimalita' non sono (volutamente)
    //          esposti come parametri; per impostarli vedere le chiamate
    //          commentate nel corpo della funzione
    //
    inline bool minimize(data_t & data, std::vector<bool> & solution, const std::string & output_file_name = "") {

      GRBenv * env = GRBgetenv(data.getModel());

      // per impostare time limit, thread e tolleranze di ottimalita':
      //GRBsetdblparam(env, GRB_DBL_PAR_TIMELIMIT, time_limit_in_secondi);   // es. 60.0
      //GRBsetintparam(env, GRB_INT_PAR_THREADS,   4);
      //GRBsetdblparam(env, GRB_DBL_PAR_MIPGAP,    tolleranza_relativa);     // es. 1.0e-04
      //GRBsetdblparam(env, GRB_DBL_PAR_MIPGAPABS, tolleranza_assoluta);     // es. 1.0e-06

      // il log va solo nel file, mai a video
      if(!output_file_name.empty()) {

        // come cplex.hpp il file viene riscritto, non accodato
        FILE * logFile = fopen(output_file_name.c_str(), "w");
        if(logFile != nullptr) fclose(logFile);

        GRBsetintparam(env, GRB_INT_PAR_LOGTOCONSOLE, 0);
        GRBsetintparam(env, GRB_INT_PAR_OUTPUTFLAG,   1);
        GRBsetstrparam(env, GRB_STR_PAR_LOGFILE, output_file_name.c_str());

      }

      if(GRBoptimize(data.getModel()) != 0) {
        fprintf(stderr, "mpl::gurobi::minimize() error: solve failed: %s\n", GRBgeterrormsg(env));
        return false;
      }

      int status = 0;

      if(GRBgetintattr(data.getModel(), GRB_INT_ATTR_STATUS, &status) != 0 || status != GRB_OPTIMAL) {
        fprintf(stderr, "mpl::gurobi::minimize() error: optimal solution not found\n");
        return false;
      }

      std::vector<double> values(data.getSize());

      if(GRBgetdblattrarray(data.getModel(), GRB_DBL_ATTR_X, 0, (int)values.size(), values.data()) != 0) {
        fprintf(stderr, "mpl::gurobi::minimize() error: cannot read the solution: %s\n", GRBgeterrormsg(env));
        return false;
      }

      solution.resize(data.getSize(), false);

      for(std::size_t i=0; i<data.getSize(); ++i) {
        // le binarie tornano come double: uno zero puo' arrivare come 1e-9
        if(values[i] > 0.5) solution[i] = true;
      }

      return true;

    }

  } // namespace detail

  //*****************************************************************************/
  // minimizeSoft
  //*****************************************************************************/
  // Per ogni vincolo: la somma delle variabili, tranne l'ultima, deve essere
  // almeno pari all'ultima.
  inline bool minimizeSoft(std::vector<double> & coefficient, std::vector< std::vector<std::size_t> > & constrains, std::vector<bool> & solution, const std::string & output_file_name = "") {

    gurobi::detail::data_t data(coefficient);

    for(std::size_t i=0; i<constrains.size(); ++i){

      std::map<std::size_t, double> expression;

      if(constrains[i].size() != 0) {

        for(std::size_t j=0; j<constrains[i].size()-1; ++j)
          expression[constrains[i][j]] += 1.0;

        expression[constrains[i][constrains[i].size()-1]] -= 1.0;

      } else { fprintf(stderr, "mpl::gurobi::minimizeSoft() error: point without constraints\n"); abort(); }

      data.addConstrain(expression, 0);

    }

    return gurobi::detail::minimize(data, solution, output_file_name);

  }

  //*****************************************************************************/
  // minimizeHard
  //*****************************************************************************/
  // Per ogni vincolo: almeno una delle variabili deve valere 1.
  inline bool minimizeHard(std::vector<double> & coefficient, std::vector< std::vector<std::size_t> > & constrains, std::vector<bool> & solution, const std::string & output_file_name = "") {

    gurobi::detail::data_t data(coefficient);

    for(std::size_t i=0; i<constrains.size(); ++i){

      std::map<std::size_t, double> expression;

      for(std::size_t j=0; j<constrains[i].size(); ++j)
        expression[constrains[i][j]] += 1.0;

      data.addConstrain(expression, 1);

    }

    return gurobi::detail::minimize(data, solution, output_file_name);

  }

} // namespace gurobi

#endif // _H_MPL_SOLVER_GUROBI_H_
