/*
 * Verifica che i moduli indipendenti da OpenCV compilino e funzionino senza
 * gli header di OpenCV nel percorso di include (make check-no-opencv).
 */

#include <mpl/core/algorithm.hpp>
#include <mpl/core/bimap.hpp>
#include <mpl/core/configure.hpp>
#include <mpl/core/gnuplot.hpp>
#include <mpl/core/graph.hpp>
#include <mpl/core/loader.hpp>
#include <mpl/core/log.hpp>
#include <mpl/core/neighbors.hpp>
#include <mpl/core/opt.hpp>
#include <mpl/core/params.hpp>
#include <mpl/core/profile.hpp>
#include <mpl/core/range.hpp>
#include <mpl/core/stdio.hpp>
#include <mpl/core/stdlib.hpp>

#include <mpl/math/angles.hpp>
#include <mpl/math/histogram.hpp>
#include <mpl/math/hull.hpp>
#include <mpl/math/lagrange.hpp>
#include <mpl/math/quaternion.hpp>
#include <mpl/math/rk4.hpp>

#include <mpl/vision/point4d.hpp>

#ifdef MPL_HAS_OPENCV
#error "OpenCV e' stato rilevato: questo test va compilato senza i suoi header"
#endif

// punto 2D minimale: quanto basta a hull() e a neighbors
struct point_t {
  double x, y;
  point_t operator - (const point_t & o) const { return {x-o.x, y-o.y}; }
  double ddot(const point_t & o) const { return x*o.x + y*o.y; }
  bool operator == (const point_t & o) const { return x == o.x && y == o.y; }
  bool operator != (const point_t & o) const { return !(*this == o); }
};

static int g_failed = 0;
static int g_checks = 0;

#define CHECK(cond) do { ++g_checks; if(!(cond)) { ++g_failed; fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); } } while(0)

int main() {

  // quadrato con un punto interno: l'inviluppo convesso ha i 4 vertici
  std::vector<point_t> points = { {0,0}, {2,0}, {2,2}, {0,2}, {1,1} };

  CHECK(mpl::geometry::hull(points).size() == 4);

  // i 4 vertici distano sqrt(2) dal centro
  CHECK(mpl::neighbors::metric(points[4], points, 1.5).size() == 4);
  CHECK(mpl::neighbors::metric(points[4], points, 1.0).empty());
  CHECK(mpl::neighbors::topological(points[4], points, 2).size() == 2);

  CHECK(mpl::isInside(0, 10, 5));
  CHECK(!mpl::isInside(0, 10, 11));

  mpl::range_t<int> range(0, 10);

  CHECK(range.in(3));

  if(g_failed > 0) { fprintf(stderr, "%d of %d CHECKS FAILED\n", g_failed, g_checks); return 1; }

  printf("senza OpenCV: ALL %d CHECKS PASSED\n", g_checks);

  return 0;

}
