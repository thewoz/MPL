/*
 * Confronto fra i due risolutori (make check-solvers): math/cplex.hpp e
 * math/gurobi.hpp devono dare lo stesso risultato sugli stessi problemi.
 * Richiede IBM CPLEX e Gurobi installati, con le rispettive licenze.
 */

#include <cstdio>
#include <cmath>

#include <random>
#include <string>
#include <vector>

// tutti e due i risolutori abilitati: mpl::solver deve scegliere CPLEX
#define MPL_WITH_CPLEX
#define MPL_WITH_GUROBI
#include <mpl/math/cplex.hpp>
#include <mpl/math/gurobi.hpp>
#include <mpl/math/solver.hpp>
#include <mpl/core/stdio.hpp>

static int g_failed = 0;
static int g_checks = 0;

#define CHECK(cond) do { ++g_checks; if(!(cond)) { ++g_failed; fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); } } while(0)

typedef std::vector<double>                     costs_t;
typedef std::vector< std::vector<std::size_t> > constrains_t;
typedef std::vector<bool>                       solution_t;

// costo di una soluzione
static double cost(const costs_t & costs, const solution_t & solution) {
  double sum = 0;
  for(std::size_t i=0; i<costs.size(); ++i) if(solution[i]) sum += costs[i];
  return sum;
}

// la soluzione rispetta i vincoli "almeno una variabile a 1"?
static bool coversAll(const constrains_t & constrains, const solution_t & solution) {
  for(const auto & constrain : constrains) {
    bool covered = false;
    for(std::size_t index : constrain) if(solution[index]) covered = true;
    if(!covered) return false;
  }
  return true;
}

int main() {

  // --- minimizeHard: copertura con ottimo unico ---
  // tre elementi; l'insieme 3 li copre tutti a costo 2.5, meno di ogni altra scelta
  {
    costs_t costs = { 1.0, 1.0, 1.0, 2.5 };
    constrains_t constrains = { {0, 3}, {1, 3}, {2, 3} };
    const solution_t expected = { false, false, false, true };

    solution_t fromCplex, fromGurobi;

    CHECK(mpl::cplex::minimizeHard(costs, constrains, fromCplex));
    CHECK(mpl::gurobi::minimizeHard(costs, constrains, fromGurobi));

    CHECK(fromCplex == expected);
    CHECK(fromGurobi == expected);
  }

  // --- minimizeSoft: l'ultima variabile di ogni vincolo chiede una delle altre ---
  // costi negativi sulle "ultime" (2 e 5): conviene accenderle, ma ognuna
  // obbliga ad accendere la meno cara delle sue (1 per la 2; 4 per la 5).
  // La 5 costa -1 e la sua piu' economica 2: non conviene, resta spenta
  {
    costs_t costs = { 3.0, 1.0, -5.0, 4.0, 2.0, -1.0 };
    constrains_t constrains = { {0, 1, 2}, {3, 4, 5} };
    const solution_t expected = { false, true, true, false, false, false };

    solution_t fromCplex, fromGurobi;

    CHECK(mpl::cplex::minimizeSoft(costs, constrains, fromCplex));
    CHECK(mpl::gurobi::minimizeSoft(costs, constrains, fromGurobi));

    CHECK(fromCplex == expected);
    CHECK(fromGurobi == expected);
  }

  // --- problema senza soluzione: un vincolo vuoto non si puo' soddisfare ---
  // (i due messaggi "error" che seguono sono attesi)
  {
    costs_t costs = { 1.0, 1.0 };
    constrains_t constrains = { {0}, {} };

    solution_t fromCplex, fromGurobi;

    CHECK(!mpl::cplex::minimizeHard(costs, constrains, fromCplex));
    CHECK(!mpl::gurobi::minimizeHard(costs, constrains, fromGurobi));
  }

  // --- file di log: viene scritto solo se richiesto ---
  {
    costs_t costs = { 1.0, 2.0 };
    constrains_t constrains = { {0, 1} };

    solution_t solution;

    std::string logPath;
    FILE * tmp = mpl::io::openTempFile(logPath);
    fclose(tmp);

    CHECK(mpl::gurobi::minimizeHard(costs, constrains, solution, logPath));
    CHECK(solution == solution_t({ true, false }));

    FILE * log = fopen(logPath.c_str(), "r");
    CHECK(log != nullptr);
    if(log != nullptr) { CHECK(fgetc(log) != EOF); fclose(log); }

    mpl::io::remove(logPath);
  }

  // --- problemi casuali: stesso costo ottimo (la soluzione puo' non essere unica) ---
  {
    // seme fisso apposta: i problemi devono essere gli stessi a ogni esecuzione
    std::mt19937 rng(12345); // NOLINT(bugprone-random-generator-seed)
    std::uniform_real_distribution<double> costDist(0.1, 10.0);

    int same = 0;
    const int problems = 50;

    for(int p=0; p<problems; ++p) {

      const std::size_t variables = 20 + rng() % 40;
      const std::size_t elements  = 10 + rng() % 30;

      costs_t costs(variables);
      for(double & c : costs) c = costDist(rng);

      constrains_t constrains(elements);
      for(auto & constrain : constrains) {
        const std::size_t n = 1 + rng() % 5;
        for(std::size_t k=0; k<n; ++k) constrain.push_back(rng() % variables);  // anche ripetute
      }

      solution_t fromCplex, fromGurobi;

      bool ok = mpl::cplex::minimizeHard(costs, constrains, fromCplex) && mpl::gurobi::minimizeHard(costs, constrains, fromGurobi);

      if(ok && coversAll(constrains, fromCplex) && coversAll(constrains, fromGurobi) && std::fabs(cost(costs, fromCplex) - cost(costs, fromGurobi)) < 1.0e-6) ++same;

    }

    CHECK(same == problems);
  }

  // mpl::solver: il risolutore scelto a compilazione (con tutti e due, CPLEX)
  {
    std::vector<double> costs = { 1.0, 2.0, 3.0 };
    std::vector< std::vector<std::size_t> > constrains = { { 0, 1 }, { 1, 2 } };

    std::vector<bool> fromSolver, fromCplex;

    CHECK(std::string(mpl::solver::name()) == "cplex");
    CHECK(mpl::solver::minimizeHard(costs, constrains, fromSolver));
    CHECK(mpl::cplex::minimizeHard(costs, constrains, fromCplex));
    CHECK(fromSolver == fromCplex);
  }

  if(g_failed > 0) { fprintf(stderr, "%d of %d CHECKS FAILED\n", g_failed, g_checks); return 1; }

  printf("cplex e gurobi: ALL %d CHECKS PASSED\n", g_checks);

  return 0;

}
