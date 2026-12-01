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

#ifndef _H_MPL_SOLVER_CPLEX_H_
#define _H_MPL_SOLVER_CPLEX_H_

#include <cstdlib>
#include <cstdio>

#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include <ilcplex/ilocplex.h>

//*****************************************************************************/
// namespace mpl::cplex
//*****************************************************************************/
// Minimizzazione di un costo lineare su variabili binarie con IBM CPLEX.
// math/gurobi.hpp offre le stesse funzioni con Gurobi.
namespace mpl::cplex {
  
  //*****************************************************************************/
  // namespace detail
  //*****************************************************************************/
  namespace detail {
    
    //*****************************************************************************/
    // data_t
    //*****************************************************************************/
    struct data_t {
      
    private:
      
      data_t() = delete;
      
      IloModel model;
      
      IloEnv environment;
      
      IloNumVarArray variables;
      IloNumArray coefficients;
      IloRangeArray constrains;
      
      IloObjective objective;
      
      std::size_t size;
      
    public:
      
      data_t(std::size_t _size) {
        
        size = _size;
        
        model        = IloModel(environment);
        
        variables    = IloNumVarArray(environment, (IloInt)size, 0, 1, IloNumVar::Bool);

        coefficients = IloNumArray(environment, (IloInt)size);
        
        constrains   = IloRangeArray(environment);
        
      }
      
      ~data_t() { environment.end(); }
      
      inline IloNumVarArray & getVariables()    { return variables;    }
      inline IloEnv         & getEnvironment()  { return environment;  }
      inline IloModel       & getModel()        { return model;        }

      inline std::ostream & getNullStream() { return environment.getNullStream(); }
      
      inline std::size_t getSize() { return size; }
      
      // vincolo: expression >= value
      inline void addConstrain(IloExpr & expression, double value){ constrains.add(IloRange(environment, value, expression)); }
      
      inline void setCoefficient(std::size_t index, double value) { coefficients[(IloInt)index] = value; }
      
      inline void setCoefficients(double value, std::size_t from = 0, std::size_t to = std::numeric_limits<std::size_t>::max()) {
        
        if(to == std::numeric_limits<std::size_t>::max()) to = size;
        
        for(std::size_t i=from; i<to; ++i) coefficients[(IloInt)i] = value;
        
      }
      
      inline IloNumVar getVariable(std::size_t index) { return variables[(IloInt)index]; }
      
      void setupModel() {
        
        // create objective
        objective = IloObjective(environment, 0.0, IloObjective::Minimize);
        
        objective.setLinearCoefs(variables, coefficients);
  
        // add objective
        model.add(objective);
        
        // add constraints
        model.add(constrains);
        
      }
      
    };
  
    
    //*****************************************************************************/
    // minimize
    //*****************************************************************************/
    // Risolve il modello e scrive in solution le variabili che valgono 1.
    // Restituisce false se la soluzione ottima non viene trovata.
    //
    //    output_file_name:
    //          file in cui salvare il log di CPLEX; se vuoto il log non
    //          viene salvato
    //
    //    NOTA: time limit e tolleranze di ottimalita' non sono (volutamente)
    //          esposti come parametri; per impostarli vedere le setParam
    //          commentate nel corpo della funzione
    //
    inline bool minimize(data_t & data, std::vector<bool> & solution, const std::string & output_file_name = "") {
      
      data.setupModel();
      
      // Setup cplex solver
      IloCplex cplex(data.getModel());

      // per impostare time limit, thread e tolleranze di ottimalita':
      //cplex.setParam(IloCplex::TiLim,   time_limit_in_secondi);        // es. 60.0
      //cplex.setParam(IloCplex::Threads, 4);
      //cplex.setParam(IloCplex::EpGap,   tolleranza_relativa);          // es. 1.0e-04
      //cplex.setParam(IloCplex::EpAGap,  tolleranza_assoluta);          // es. 1.0e-06
      
      std::ofstream logFile;
      
      if(!output_file_name.empty()) { logFile.open(output_file_name, std::ofstream::out); cplex.setOut(logFile); }
      else cplex.setOut(data.getNullStream());
      
      if(!cplex.solve()) {
        fprintf(stderr, "mpl::cplex::minimize() error: solve failed\n");
        return false;
      }
      
      if(cplex.getStatus() != IloAlgorithm::Optimal){
        fprintf(stderr, "mpl::cplex::minimize() error: optimal solution not found\n");
        return false;
      }
      
      if(!output_file_name.empty()) logFile.close();
      
      IloNumArray values(data.getEnvironment());
      
      cplex.getValues(values, data.getVariables());
     
      solution.resize(data.getSize(), false);
      
      for(std::size_t i=0; i<data.getSize(); ++i){
        // le binarie tornano come double: uno zero puo' arrivare come 1e-9
        if(values[(IloInt)i] > 0.5) solution[i] = true;
      }
      
      values.end();
      
      return true;
      
    }
    
  } // namespace detail
  
  //*****************************************************************************/
  // minimizeSoft
  //*****************************************************************************/
  inline bool minimizeSoft(std::vector<double> & coefficient, std::vector< std::vector<std::size_t> > & constrains, std::vector<bool> & solution, const std::string & output_file_name = "") {
    
    cplex::detail::data_t data(coefficient.size());
    
    for(std::size_t i=0; i<coefficient.size(); ++i)
      data.setCoefficient(i, coefficient[i]);
    
    for(std::size_t i=0; i<constrains.size(); ++i){
      
      IloExpr expression(data.getEnvironment());
      
      if(constrains[i].size() != 0) {
        
        for(std::size_t j=0; j<constrains[i].size()-1; ++j)
          expression += data.getVariable(constrains[i][j]);
        
        expression -= data.getVariable(constrains[i][constrains[i].size()-1]);
        
      } else { fprintf(stderr, "mpl::cplex::minimizeSoft() error: point without constraints\n"); abort(); }
      
      data.addConstrain(expression, 0);
      
      expression.end();
      
    }
    
    return cplex::detail::minimize(data, solution, output_file_name);
    
  }
  
  //*****************************************************************************/
  // minimizeHard
  //*****************************************************************************/
  inline bool minimizeHard(std::vector<double> & coefficient, std::vector< std::vector<std::size_t> > & constrains, std::vector<bool> & solution, const std::string & output_file_name = "") {
        
    cplex::detail::data_t data(coefficient.size());
    
    for(std::size_t i=0; i<coefficient.size(); ++i)
      data.setCoefficient(i, coefficient[i]);
    
    for(std::size_t i=0; i<constrains.size(); ++i){
      
      IloExpr expression(data.getEnvironment());
      
      for(std::size_t j=0; j<constrains[i].size(); ++j)
        expression += data.getVariable(constrains[i][j]);
      
      data.addConstrain(expression, 1);
      
      expression.end();
      
    }

    return cplex::detail::minimize(data, solution, output_file_name);
    
  }
  
} // namespace cplex


#endif // _H_MPL_SOLVER_CPLEX_H_


