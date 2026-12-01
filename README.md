# MPL

**MPL** is a header-only C++17 **M**ulti-**P**urpose **L**ibrary for macOS and
Linux. Its general-purpose part has no dependencies; the math and vision
modules are built on top of OpenCV 4.

It collects the general-purpose tools that scientific and image-analysis
programs keep rewriting:

- command-line options, configuration files, logging, time and memory profiling
- path and file helpers, a column loader for text data files
- small containers: bidirectional map, graph of tracks, ranges, typed parameters
- statistics, histograms, curve fitting, interpolation, a Runge-Kutta step
- distances, rotations, quaternions, line intersections, convex hull, alpha shape
- Kabsch rigid alignment, minimum volume enclosing ellipsoid, shape orientation
- clustering (connected components, k-means, GMM, DBSCAN), nearest neighbors
- a Kalman filter and a non-linear least-squares solver
- multi-view geometry: camera model, triangulation, reprojection, undistortion,
  fundamental and essential matrices
- optional wrappers around libcurl, libssh, cfitsio / Astrometry.net, gnuplot
  IBM CPLEX and Gurobi

Everything lives in the `mpl` namespace. A module can be included on its own,
`<mpl/math/geometry.hpp>`, or the whole library through one header,
`<mpl/mpl.hpp>`.

Errors are fail-fast: on a wrong argument or an unreadable file the library
prints a message to `stderr` and calls `abort()`. It does not throw exceptions.
The only exceptions to the rule are `mpl::opt`, where a command-line *usage*
error prints the usage and calls `exit(EXIT_FAILURE)`, and `mpl::ssh_t`, whose
methods return `false`.

---

## Install

```bash
git clone https://github.com/thewoz/MPL.git
cd MPL
make install
```

`make install` links `include/` to `/usr/local/include/mpl`, so that the headers
can be included as `<mpl/...>`. Nothing is compiled: MPL is header-only. The
link is required, because the headers include each other as `<mpl/...>`. It
needs write access to `/usr/local/include` (use `sudo` if required) and
replaces any existing `/usr/local/include/mpl`.

### Dependencies

| Library | Needed by |
|:--------|:----------|
| none | `core/` (everything but `fits`), and `angles`, `histogram`, `hull`, `lagrange`, `quaternion`, `rk4`, `point4d` |
| [OpenCV 4](https://opencv.org) | the rest of `math/` and `vision/`, and `<mpl/mpl.hpp>` |
| libcurl, libssh, cfitsio, IBM CPLEX, Gurobi | the optional backends, see below |

OpenCV is installed with `brew install opencv` / `sudo apt install
libopencv-dev`. To use the modules that need it, add its flags to your build:

```bash
c++ -std=c++17 my_program.cpp -o my_program $(pkg-config --cflags --libs opencv4)
```

Each header includes only the OpenCV module it uses (`core`, plus `imgproc`,
`calib3d`, `ml`, `flann` or `video` where needed), not the whole
`<opencv2/opencv.hpp>`: a program that calls other OpenCV functions, such as
`cv::imread` or `cv::imshow`, must include OpenCV itself.

A few `core/` modules have conveniences that return OpenCV types:
`opt::getPoint/getSize/getRange`, the point getter and setter of `configure`,
the image, point and size types of `params`, and `isInside(cv::Range, ...)`.
They are enabled automatically when the OpenCV headers are found, and the
modules work without them otherwise. Define `MPL_WITHOUT_OPENCV` before
including MPL to leave them out even when OpenCV is installed.

### Optional backends

`<mpl/mpl.hpp>` leaves out the modules that wrap a third-party library, so that
it works when those libraries are not installed. Define the macro before the
include to enable a module, and link the library yourself:

| Macro | Header | Needs |
|:------|:-------|:------|
| `MPL_WITH_CURL` | `core/curl.hpp` | [libcurl](https://curl.se/libcurl/) |
| `MPL_WITH_SSH` | `core/ssh.hpp` | [libssh](https://www.libssh.org) |
| `MPL_WITH_FITS` | `core/fits.hpp` | [cfitsio](https://heasarc.gsfc.nasa.gov/fitsio/), and the `solve-field` program of [Astrometry.net](https://astrometry.net) at runtime |
| `MPL_WITH_CPLEX` | `math/cplex.hpp` | IBM CPLEX |
| `MPL_WITH_GUROBI` | `math/gurobi.hpp` | [Gurobi](https://www.gurobi.com) (C API: link `libgurobi` only) |

`math/cplex.hpp` and `math/gurobi.hpp` solve the same problem with the same
functions, `minimizeSoft()` and `minimizeHard()`, in the namespaces
`mpl::cplex` and `mpl::gurobi`: to change solver, change the include and the
namespace.

`core/gnuplot.hpp` is always included and needs no library, only the `gnuplot`
program at runtime.

---

## Build and test

| Command | What it does |
|:--------|:-------------|
| `make install` / `make uninstall` | create / remove the `/usr/local/include/mpl` link |
| `make example` | build the example to `~/bin/mpl` |
| `make test` | build and run the test suite |
| `make test_asan` | the same suite under AddressSanitizer + UBSan |
| `make check-backends` | compile (no link, no run) the curl, ssh and fits backends |
| `make check-solvers` | build and run the comparison of the CPLEX and Gurobi modules (needs both installed) |
| `make check-no-opencv` | build and run the OpenCV-free modules without the OpenCV headers |
| `make lint` | static analysis with `cppcheck` and `clang-tidy` (`brew install cppcheck llvm`) |

The test suite ([tests/test_mpl.cpp](tests/test_mpl.cpp)) builds against the
working-tree headers, so it needs no `make install`, and prints
`ALL <n> CHECKS PASSED` on success. What each check covers, and what is not
tested, is described in [tests/README.md](tests/README.md) (in Italian).

`make example` and the checks build against the working-tree headers, so they
need no `make install`. `make check-backends` and `make lint` need the libcurl, libssh and cfitsio
headers. The library is developed and tested on macOS; Linux is expected to
work but is currently untested.

---

## Example

A line fit, the statistics of a set of values and a rigid alignment:

```cpp
#include <mpl/math/fit.hpp>
#include <mpl/math/stat.hpp>
#include <mpl/math/geometry.hpp>
#include <mpl/math/kabsch.hpp>

int main() {

  // Least-squares line through four points: f(x) = c[0]*x + c[1].
  std::vector<cv::Point2d> points = { {0, 1.1}, {1, 2.9}, {2, 5.2}, {3, 6.8} };

  cv::Vec2d c;
  mpl::fit::linear(points, c);

  printf("line: y = %.3f x + %.3f\n", c[0], c[1]);

  // Mean and standard deviation of a set of values.
  std::vector<double> values = { 2.0, 4.0, 4.0, 4.0, 5.0, 5.0, 7.0, 9.0 };

  double stddev;
  double mean = mpl::statistic::avg(values, &stddev);

  printf("mean: %.3f stddev: %.3f\n", mean, stddev);

  // Kabsch: recover the rotation that maps a 3D point set P onto Q.
  // Points are the columns of a 3xN CV_64F matrix.
  cv::Mat P = cv::Mat_<double>({3,4}, { 0, 1, 0, 0,
                                        0, 0, 1, 0,
                                        0, 0, 0, 1 });

  cv::Mat Rz = mpl::geometry::computeRotationalMatrixInZ(CV_PI / 6);  // 30 degrees
  cv::Mat Q  = Rz * P;

  cv::Mat R, T;
  mpl::kabsch::solve(P, Q, R, T);

  printf("rotation recovered with error %.1e\n", cv::norm(R - Rz));

  return 0;

}
```

It prints:

```
line: y = 1.940 x + 1.090
mean: 5.000 stddev: 2.138
rotation recovered with error 3.3e-16
```

The full example, [`src/main.cpp`](src/main.cpp), needs no input data: two
cameras observe a rigid object in an unknown pose, with noise on the image
points. The program triangulates the object, recovers its pose with Kabsch and
prints the error and its distribution. It uses the three modules: options and
timing, cameras and triangulation, rotations and statistics.

```bash
make example
```

```bash
~/bin/mpl -n 500 -s 0.5
```

```
object of 500 points, image noise 0.50 pixels

rotation error:  0.0142 degrees
position error:  mean 0.231 mm, median 0.235 mm, stddev 0.069 mm

distribution of the position error (largest: 0.414 mm)
    0% -  10%     0
   10% -  20%     3
   20% -  30%    36  ####
   30% -  40%    56  #######
   40% -  50%    84  ##########
   50% -  60%   113  ##############
   60% -  70%   104  ############
   70% -  80%    71  #########
   80% -  90%    28  ###
   90% - 100%     5  #
```

---

## Modules

The headers are grouped by theme under `include/`, and the include path mirrors
the folders: `<mpl/core/...>`, `<mpl/math/...>`, `<mpl/vision/...>`.

### core

| Header | Namespace / class | Purpose |
|:-------|:------------------|:--------|
| `stdlib` | `mpl` | String and utility helpers (`parse`, `itoa`, set operations, `exec`, …) |
| `log` | `mpl::log` | Logging to screen and file |
| `opt` | `mpl::opt` | Command-line option parsing |
| `configure` | `mpl::configure` | Configuration files (`key = value`) |
| `profile` | `mpl::profile`, `mpl::timer_t` | Time and peak-memory profiling |
| `stdio` | `mpl::io` | Path, file and directory helpers |
| `loader` | `mpl::loader` | Column loader for text data files |
| `bimap` | `mpl::bimap` | Bidirectional map |
| `graph` | `mpl::graph_t`, `mpl::graph::node_t` | Graph of nodes, and the tracks through it |
| `range` | `mpl::range_t` | Numeric range |
| `neighbors` | `mpl::neighbors` | Neighbors by distance (metric) or by rank (topological), for any point type |
| `params` | `mpl::params_t` | Typed parameters |
| `algorithm` | `mpl::algorithm_t` | Abstract base class for an algorithm with inputs and outputs |
| `gnuplot` | `mpl::gnuplot` | Driver of the `gnuplot` program |
| `curl` | `mpl::curl` | File download (libcurl, optional) |
| `ssh` | `mpl::ssh_t` | Persistent SSH shell (libssh, optional) |
| `fits` | `mpl::fits`, `mpl::cvFits` | FITS images and plate solving (cfitsio + Astrometry.net + OpenCV, optional) |
| `opencv` | | Internal: detects OpenCV and defines `MPL_HAS_OPENCV` |

### math

| Header | Namespace / class | Purpose |
|:-------|:------------------|:--------|
| `math` | `mpl::math` | `combinations()`, `polySolve()`, `solveCubic()`, `svd()`, `eigen()` |
| `matrix` | `mpl::Mat`, `Vec`, `Mat3`, `Mat4` | `cv::Mat` wrappers with direct element access |
| `stat` | `mpl::statistic` | `avg()`, `median()`, running statistics (`stat_t`), Gaussian PDFs |
| `histogram` | `mpl::statistic` | Histograms (`histoInt_t`, `histo_t`) |
| `fit` | `mpl::fit` | Curve fitting: `linear`, `parabola`, `orear` |
| `multifit` | `mpl::multifit` | Non-linear least squares |
| `cubicspline` | `mpl::cubicspline` | Global cubic polynomial fit |
| `lagrange` | `mpl::lagrange` | Lagrange interpolation |
| `rk4` | `mpl::integration` | Runge-Kutta integration step |
| `angles` | `mpl::angles` | Degree / radian conversions |
| `distance` | `mpl::distance` | Distances between points, sets, lines and planes |
| `geometry` | `mpl::geometry` | Barycenter, rotations, rigid transforms, line intersections |
| `quaternion` | `mpl::geometry` | `quaternion_t` |
| `orientation` | `mpl::geometry` | Orientation and axes of a 2D shape |
| `hull` | `mpl::geometry` | 2D convex hull (Andrew's monotone chain), for any point type with `x` and `y` |
| `alphaShape` | `mpl::geometry` | 2D alpha shape |
| `kabsch` | `mpl::kabsch` | Best rigid transform between two point sets, with optional scale |
| `mvee` | `mpl::mvee` | Minimum volume enclosing ellipsoid |
| `clustering` | `mpl::clustering` | `connectedComponents`, `kmeans`, `gmm`, `dbscan`, … |
| `kalman` | `mpl::kalman_t` | 2D constant-velocity Kalman filter |
| `cplex` | `mpl::cplex` | Set-cover minimization (IBM CPLEX, optional) |
| `gurobi` | `mpl::gurobi` | The same set-cover minimization with Gurobi (optional) |

### vision

| Header | Namespace / class | Purpose |
|:-------|:------------------|:--------|
| `camera` | `mpl::vision::camera_t` | Camera model: intrinsics, pose, projection and OpenGL matrices |
| `cameraSystem` | `mpl::vision::cameraSystem_t` | System of N cameras |
| `reconstruction` | `mpl::vision` | Triangulation from two or three views, reconstruction error |
| `reprojection` | `mpl::vision` | Projection of 3D points onto the image |
| `undistort` | `mpl::vision` | Undistortion of points and images |
| `normalization` | `mpl::vision::normalization` | Isotropic normalization of point sets |
| `convert` | `mpl::vision::convert` | Homogeneous coordinates |
| `point4d` | `mpl::vision` | Homogeneous 4D point |
| `utils` | `mpl::vision` | Fundamental and essential matrices, epipolar lines, optimal triangulation, loaders |

---

## TODO, changelog and license

Open work and documented limitations are in [TODO.md](TODO.md) (in Italian); the
changes of each release are in [CHANGELOG.md](CHANGELOG.md).

MPL is licensed under the **GNU General Public License v3.0**, see
[LICENSE](LICENSE).
