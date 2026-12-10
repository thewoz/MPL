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

#ifndef _H_MPL_SOLVER_H_
#define _H_MPL_SOLVER_H_

//*****************************************************************************/
// namespace mpl::solver
//*****************************************************************************/
// Il risolutore scelto a compilazione: le stesse funzioni di math/cplex.hpp e
// math/gurobi.hpp, sotto un nome solo, cosi' il codice che le chiama non cambia
// passando da un risolutore all'altro.
//
//   -DMPL_WITH_CPLEX    usa IBM CPLEX
//   -DMPL_WITH_GUROBI   usa Gurobi
//
// Se sono definite tutte e due vale CPLEX.
#if defined(MPL_WITH_CPLEX)

#include <mpl/math/cplex.hpp>

namespace mpl::solver {

  using mpl::cplex::minimizeSoft;
  using mpl::cplex::minimizeHard;

  // nome del risolutore in uso
  inline const char * name() { return "cplex"; }

} // namespace solver

#elif defined(MPL_WITH_GUROBI)

#include <mpl/math/gurobi.hpp>

namespace mpl::solver {

  using mpl::gurobi::minimizeSoft;
  using mpl::gurobi::minimizeHard;

  // nome del risolutore in uso
  inline const char * name() { return "gurobi"; }

} // namespace solver

#else

#error "mpl/math/solver.hpp: define MPL_WITH_CPLEX or MPL_WITH_GUROBI to choose the solver"

#endif

#endif // _H_MPL_SOLVER_H_
