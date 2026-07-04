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

#include <sys/time.h>

#include <ilcplex/ilocplex.h>

//*****************************************************************************/
// namespace mpl::cplex
//*****************************************************************************/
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
        
        variables    = IloNumVarArray(environment, size, 0, 1, IloNumVar::Bool);
        
        coefficients = IloNumArray(environment, size);
        
        constrains   = IloRangeArray(environment);
        
      }
      
      ~data_t() { environment.end(); }
      
      // [USO] MPL: cplex.hpp
      inline IloNumVarArray & getVariables()    { return variables;    }
      // [USO] MPL: cplex.hpp(3)
      inline IloEnv         & getEnvironment()  { return environment;  }
     // inline IloNumArray    & getCoefficients() { return coefficients; }
     // inline IloRangeArray  & getConstrains()   { return constrains;   }
     // inline IloObjective   & getObjective()    { return objective;    }
      // [USO] MPL: cplex.hpp
      inline IloModel       & getModel()        { return model;        }

      inline std::ostream & getNullStream() { return environment.getNullStream(); }
      
      // [USO] MPL: cplex.hpp(2), opt.hpp | COBBS: corners.cpp(3), zero.cpp(2), calibration.cpp
      inline std::size_t getSize() { return size; }
      
      // [USO] MPL: cplex.hpp(2)
      inline void addConstrain(IloExpr & expression, double value){ constrains.add(IloRange(environment, value, expression)); }
      
      // [USO] MPL: cplex.hpp(2)
      inline void setCoefficient(std::size_t index, double value) { coefficients[index] = value; }
      
      // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
      inline void setCoefficients(double value, std::size_t from = 0, std::size_t to = std::numeric_limits<std::size_t>::max()) {
        
        if(to == std::numeric_limits<std::size_t>::max()) to = size;
        
        for(std::size_t i=from; i<to; ++i) coefficients[i] = value;
        
      }
      
      // [USO] MPL: cplex.hpp(3)
      inline IloNumVar getVariable(std::size_t index) { return variables[index]; }
      
//      inline void setLinearCoefs() {
//        
//        // Create object function
//        objective = IloObjective(environment, 0.0, IloObjective::Minimize);
//        
//        objective.setLinearCoefs(variables, coefficients);
//        
//      }
      
      // [USO] MPL: cplex.hpp
      void setupModel() {
        
        // create objective
        objective = IloObjective(environment, 0.0, IloObjective::Minimize);
        
        objective.setLinearCoefs(variables, coefficients);
  
        // add objective
        model.add(objective);
        
        // add constrains
        model.add(constrains);
        
      }
      
    };
  
    
    //*******************************************************************************************************************************************/
    // Minimize cover set
    //*******************************************************************************************************************************************/
    //
    //    output_file_name:
    //          The file name output if NULL the log of cplex will be not saved
    //
    //    time_limit:
    //          The maximum time, in seconds, for computations before termination
    //
    //    relative_optimality_tolerance:
    //          Relative optimality tolerance guarantees that a solution lies within a certain percentage of the optimal solution
    //
    //    absolute_optimality_tolerance:
    //          Absolute optimality tolerance guarantees that a solution lies within a certain absolute range of the optimal solution
    //
    //*******************************************************************************************************************************************/
    // [USO] MPL: cplex.hpp(4)
    inline bool minimize(data_t & data, std::vector<bool> & solution, const char * output_file_name = NULL, double time_limit = 1.0e+75, double relative_optimality_tolerance = 1.0e-04, double absolute_optimality_tolerance = 1.0e-06) {
      
      
      if(0) {
        IloEnv env;
        IloObjective obj;
        IloNumVarArray var(env);
        IloRangeArray rng(env);
        IloCplex cplex;
        IloModel model;
        cplex.importModel(model, "model.lp" , obj, var, rng);
        cplex.extract(model);
        cplex.solve();
        IloNumArray vals(env);
        cplex.getValues(vals, var);
        env.out() << "Solution status = " << cplex.getStatus() << std::endl;
        env.out() << "Solution value = " << cplex.getObjValue() << std::endl;
        env.out() << "Values = " << vals << std::endl;
      }
      
      static int counter = 0;
      
//      // Create object function
//      IloObjective objective(data.getEnvironment(), 0.0, IloObjective::Minimize);
//      
//      objective.setLinearCoefs(data.getVariables(), data.getCoefficients());
//      
//      // Create cplex model
//      IloModel model(data.getEnvironment());
//      
//      model.add(data.getObjective());
//      model.add(data.getConstrains());
      
      data.setupModel();
      
      // Setup clex solver
      IloCplex cplex(data.getModel());

      //cplex.setParam(IloCplex::TiLim,   time_limit); // tolto da me ora
      // cplex.setParam(IloCplex::Threads, 4);
      //cplex.setParam(IloCplex::EpGap,   relative_optimality_tolerance); // tolto da me ora
      //cplex.setParam(IloCplex::EpAGap,  absolute_optimality_tolerance); // tolto da me ora
      
      
      std::ofstream logFile;
      
      if(output_file_name!=NULL) { logFile.open(output_file_name, std::ofstream::out); cplex.setOut(logFile); }
      else cplex.setOut(data.getNullStream());
            
      //if(counter == 11881 || counter == 11882) cplex.setOut(std::cout);
      
      // timeval tv1; gettimeofday(&tv1, NULL);
      
      IloBool statusSolve = cplex.solve();
      
      if(!statusSolve) {
        //static int errorNum = 0;
        //std::string path = "/Users/thewoz/Desktop/model" + std::to_string(errorNum) + ".lp";
        //cplex.exportModel(path.c_str());
        fprintf(stderr, "mpl::cplex::minimize() error: solve failed\n");
        return false;
      }
      
//      if(!statusSolve) {
//        
//        fprintf(stderr, "error: cplex il modello non è stato risolto correttamente.\n");
//        
//        IloCplex::CplexStatus cplexStatus = cplex.getCplexStatus();
//
//        IloAlgorithm::Status status = cplex.getStatus();
//        
//        printf("%d) CplexStatus: %d Status: %d \n", counter, cplexStatus, status);
//        
//        try {
//          
//          IloNumArray values(data.getEnvironment());
//          cplex.getValues(values, data.getVariables());
//        
//        } catch (const IloException & e) {
//          
//          std::cerr << "error retrieving values: " << e.getMessage();
//          std::cout << "declared variables: " << data.getVariables().getSize() << std::endl;
//          std::cout << "variables active in the model: " << cplex.getNcols() << std::endl;
//          
//          auto vars = data.getVariables();
//          
//          for (int i=0; i<vars.getSize(); ++i) {
//            try {
//              double value = cplex.getValue(vars[i]); // Ottieni il valore della variabile
//            } catch (const IloException & e) {
//              std::cout << e.getMessage();
//            }
//          }
//          
//        }
//        
//        counter++;
//        
//        return false;
//        
//      }
//      
//      counter++;
      
      //timeval tv2; gettimeofday(&tv2, NULL);

      //double solve_time = (((double)(tv2.tv_usec - tv1.tv_usec) / 1000000.0L) + ((double) (tv2.tv_sec - tv1.tv_sec)));
      
      //fprintf(stderr, "%lu %f\n", data.getSize(), solve_time); fflush(stderr);
      
      // non so se serve vistoil controllo di sopra
      if(cplex.getStatus() != IloAlgorithm::Optimal){
        fprintf(stderr, "mpl::cplex::minimize() error: optimal solution not found\n");
        return false;
      }
      
      if(output_file_name!=NULL) logFile.close();
      
      
      
      IloNumArray values(data.getEnvironment());
      
      cplex.getValues(values, data.getVariables());
     
      solution.resize(data.getSize(), false);
      
      for(std::size_t i=0; i<data.getSize(); ++i){
        if(values[i] > 0) solution[i] = true;
      }
      
      values.end();
      
      return true;
      
    }
    
  } // namespace detail
  
  
  //*****************************************************************************/
  // minimizeSoft
  //*****************************************************************************/
  // [USO] MPL: cplex.hpp
  inline bool minimizeSoft(std::vector<double> & coefficient, std::vector< std::vector<std::size_t> > & constrains, std::vector<bool> & solution, const char * output_file_name = NULL, double time_limit = 1.0e+75, double relative_optimality_tolerance = 1.0e-04, double absolute_optimality_tolerance = 1.0e-06) {
    
    cplex::detail::data_t data(coefficient.size());
    
    for(std::size_t i=0; i<coefficient.size(); ++i)
      data.setCoefficient(i, coefficient[i]);
    
    //data.setLinearCoefs();
    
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
  // [USO] COBBS: kali.cpp(2) | LIBS: candidates.hpp(2)
  inline bool minimizeHard(std::vector<double> & coefficient, std::vector< std::vector<std::size_t> > & constrains, std::vector<bool> & solution, const char * output_file_name = NULL, double time_limit = 1.0e+75, double relative_optimality_tolerance = 1.0e-04, double absolute_optimality_tolerance = 1.0e-06) {
        
    cplex::detail::data_t data(coefficient.size());
    
    for(std::size_t i=0; i<coefficient.size(); ++i)
      data.setCoefficient(i, coefficient[i]);
    
    //data.setLinearCoefs();
    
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


