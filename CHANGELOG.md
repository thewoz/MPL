# Changelog

## v1.0 — 2026-12-23

First tagged release. The changes are relative to the flat layout the library
had until June 2026 (headers directly under `include/`, no tests): the headers
have been reorganized, part of the public API has been renamed, and the
library now comes with a test suite, static analysis and an example. See
**Breaking changes** before upgrading.

### New

- **Three modules.** The headers are grouped in `core/`, `math/` and
  `vision/`, and `<mpl/mpl.hpp>` includes the whole library.
- **`MPL_LIB_VERSION`**, defined by `<mpl/mpl.hpp>`: the version as a string.
- **`math/solver.hpp`**: `mpl::solver::minimizeSoft()`, `minimizeHard()` and
  `name()`, the solver chosen at compile time with `MPL_WITH_CPLEX` or
  `MPL_WITH_GUROBI` (CPLEX if both are defined).
- **`math/gurobi.hpp`**: `mpl::gurobi::minimizeSoft()` and `minimizeHard()`,
  the same functions of `math/cplex.hpp` solved with Gurobi (C API). Enabled
  in `<mpl/mpl.hpp>` by `MPL_WITH_GUROBI`. `make check-solvers` runs the two
  solvers on the same problems and compares the results.
- **Optional backends.** The modules that wrap a third-party library (libcurl,
  libssh, cfitsio, IBM CPLEX, Gurobi) are left out of `<mpl/mpl.hpp>` unless
  `MPL_WITH_CURL`, `MPL_WITH_SSH`, `MPL_WITH_FITS`, `MPL_WITH_CPLEX` or `MPL_WITH_GUROBI` is
  defined.
- **`core/` works without OpenCV** (all of it but `fits`), and so do `angles`,
  `histogram`, `hull`, `lagrange`, `quaternion`, `rk4` and `point4d`. The
  conveniences of `opt`, `configure`, `params` and `range` that use OpenCV
  types are enabled when the OpenCV headers are found; `MPL_WITHOUT_OPENCV`
  leaves them out.
- **Generic point types**: `geometry::hull()` takes any point with `x` and
  `y`; `neighbors` takes any point with a difference, `ddot()` and `==`.
- **`isInside(start, end, value)`**, next to the version that takes a
  `cv::Range`.
- **`mpl::fit`** (`linear`, `parabola`, `orear`) and **`mpl::distance`** are
  modules of their own.
- **`io::readLine()`** reads a line of any length; the loaders no longer cut
  lines longer than a fixed buffer.
- **`toInt()`, `toDouble()`** convert a string to a number and report a string
  that is not a number, without exceptions; **`vformat()`** formats
  printf-style into a `std::string`.
- **OpenCV 5** is supported and is the default of the Makefile; OpenCV 4 still
  works (`make OPENCV_PKG=opencv4`).
- **`log::setFilePrefix()`** sets a text written before every message in the
  log file (`"# "` makes gnuplot skip them).
- **Example**: `src/main.cpp`, built with `make example`. It needs no input
  data.
- **Tooling**: `make test` and `make test_asan` (249 checks on synthetic
  inputs), `make check-backends`, `make check-no-opencv`, and `make lint`
  (`cppcheck` + `clang-tidy`).

### Changed

- Every free function is `inline` and `mpl::opt` is header-only: the headers
  can be included in more than one translation unit, and nothing has to be
  compiled or linked for the library itself.
- **Error handling is uniform**: an error prints
  `mpl::<module>::<function>() error: ...` to `stderr` and calls `abort()`.
  The exceptions are `mpl::opt`, where a wrong command line prints the usage
  and calls `exit(EXIT_FAILURE)`, and `mpl::ssh_t`, whose methods return
  `false`.
- **Input validation**: empty sets, mismatched sizes, singular systems (in
  `fit`, `kabsch`) and unknown keys are reported instead of dividing by zero or
  reading out of bounds.
- **`camera_t`**: `setCameraMatrix()`, `setProjectionMatrix()` and
  `setRotationalMatrix()` stop with an error on a matrix of the wrong size or
  type (it must be `CV_64F`), on a sensor size, pixel size or focal length that
  is not positive, and on a matrix that is not a rotation (tolerance `1e-6`).
- **`vision::pseudoInverse()`** uses the SVD: it works for a matrix of any shape
  and rank, before only when the rows were independent.
- Each header includes only the OpenCV module it uses (`core`, plus `imgproc`,
  `calib3d`, `ml`, `flann` or `video`), not `<opencv2/opencv.hpp>`.
- **`mpl::io` is built on `std::filesystem`**: `expandPath`, `cp`, `name`,
  `subdirName`, `exists`, `openTempFile` and `dirmk` no longer use fixed-size
  buffers or the C string functions, and there is no limit on the length of a
  path. Paths are `std::string` everywhere, one form per function.
- `opt::getRange/getPoint/getSize/getListPairs` and
  `configure::getRange/getParam<cv::Point2d>` report a value that is not a
  number; before, some read it as 0 and some threw an exception.
- **`opt::dump()`** writes the complete command that repeats the run: the
  program name, the arguments (in quotes when empty or with spaces) and the
  options left at their default value. The line starts with `# ` and is
  followed by an empty one.
- **`io::open()`** on a folder stops with an error; in reading mode it was
  opened as an empty file.
- `NULL` is `nullptr` throughout.
- The library builds without warnings with `-Wall -Wextra`, also as C++20 and
  C++23.
- `graph_t`, `loader` and `multifit::data_t` have a virtual destructor.

### Fixed

- `math::eigen()` returned the absolute values of the eigenvalues, because it
  was computed with an SVD: it now uses `cv::eigen()` and returns them with
  their sign. The matrix must be symmetric: a non-symmetric one is an error
  (it gave a wrong result without a message).
- `distance::fromPlane()` divided by zero for a degenerate plane
  (`a = b = c = 0`): it now stops with an error. A point at infinity
  (`w == 0`) is at infinite distance; it returned 0.
- `neighbors::topological()` read out of bounds when more neighbors were asked
  for than there are points, and left empty slots when the query point belongs
  to the set; `metric()` and `topological()` did not compile.
- `configure`: a key or a value made only of spaces made the parser read out
  of bounds.
- `io` (stdio): a long path overflowed a fixed-size buffer.
- `difference(s1, s2, r)` did not return the size of the result.
- `equal(s1, s2)` did not compile with two containers of the same type.
- `loader`: a trailing space in the list of columns added a phantom column.
- `math::solveCubic()` dropped a root equal to zero.
- `geometry::computeRotationalMatrix()` built a wrong matrix for the rotation
  around y.
- `statistic::multivariate_normal_pdf()` threw with a `CV_64F` covariance.
- `gnuplot`: calling a method before `init()` dereferenced a null pipe.
- `kabsch::solve()` leaked its work buffers when OpenCV threw, and divided by
  zero when all the source points coincide.
- `quaternion_t`: the default constructor left the members uninitialized; it
  now builds the identity.
- `orientation::get()` on a contour gave wrong axis lengths for a shape far
  from the origin: they were measured from the wrong center.
- `vision::fundamentalMatrixFromEightPoints()` returned a wrong matrix: the
  normalization of the points was undone with the inverse transforms.
- `vision::optimalTriangulation()` returned a wrong point even on exact data
  (errors in the polynomial of the analytic solution). It now uses
  `cv::correctMatches` followed by a linear triangulation.
- `kalman_t::drawPrediction()` swapped rows and columns on a non-square image.
- `io::dirmk(path)` used the path as a printf format: a `%` in a folder name
  gave a wrong name or undefined behavior.
- `io::open()` could write one byte past its path buffer.
- `io::exists()` could throw.
- `io::openTempFile()` ignored its `mode` argument and always used `/tmp`.
- `histo_t::print()`, `log::init()`: the file name was cut at `PATH_MAX`.
- `mpl::opt`: a value equal to the name of an option (`-f points` with a
  `--points` option) was rejected as a missing argument.
- `mpl::opt`: `-h` / `--help` was never registered, so it was rejected as an
  unknown option unless the program added it itself; `init()` now adds it.
- `mpl::opt::init()` without arguments printed the usage and exited even when
  no option is mandatory; the program now runs with the default values.

### Breaking changes

- **Include paths.** Every header has moved: `<mpl/opt.hpp>` is
  `<mpl/core/opt.hpp>`, `<mpl/geometry/kabsch.hpp>` is `<mpl/math/kabsch.hpp>`,
  and so on. Renamed on the way: `mat.hpp` → `math/matrix.hpp`,
  `histo.hpp` → `math/histogram.hpp`, `web/curl.hpp` → `core/curl.hpp`,
  `solver/multifit.hpp` → `math/multifit.hpp`,
  `integration/RK4.hpp` → `math/rk4.hpp`,
  `vision/cameraSystemV2.hpp` → `vision/cameraSystem.hpp`. `timer.hpp` is part
  of `core/profile.hpp`.
- **Headers removed**: `debug.hpp`, `gap.hpp`, `utils.hpp` (its functions are
  in `math/distance.hpp`) and the bundled `munkres/`.
- **Namespaces**:
  - `mpl::utils` is `mpl::distance`;
  - `mpl::geometry::kabsch` is `mpl::kabsch`, `mpl::solver::multifit` is
    `mpl::multifit`, `mpl::web::curl` is `mpl::curl`;
  - `mpl::interpolation::lagrange` and `mpl::interpolation::cubicspline` are
    `mpl::lagrange` and `mpl::cubicspline`;
  - `mpl::math::fit` is `mpl::fit`;
  - `mvee` and `vision` are now inside `mpl`: `mpl::mvee`, `mpl::vision`;
  - statistics and histograms are in `mpl::statistic`;
  - the helpers of `stdlib.hpp` and `bimap` are in `mpl`, no longer in `std`.
- **`opt::finalize()` is removed**: no source file has to define the static
  members of `mpl::opt` any more.
- **`mvee::fit()`**: `eps` is now the tolerance of the ellipsoid (the
  iterations stop when no point is outside it by more than `1 + eps`, the
  criterion of Todd and Yildirim), no longer the size of the last step, and the
  returned value is the excess reached. The default of `maxIterations` is
  10000 (it was 1000), enough to reach the default `eps`.
- **`is_number()`** is removed: use `toInt()` or `toDouble()`.
- **`itoa(value, base)`** returns a `std::string` (it returned a pointer to a
  static buffer); the form that writes into a `char *` buffer is removed.
- The global macro `CAM(num)` of `vision/cameraSystem.hpp` is removed.
- **`io::expandPath()` has one form**: it takes the path and returns the
  result. The form that worked in place and the one with a destination
  argument are removed: write `path = mpl::io::expandPath(path);`. A call
  left in the old in-place style now compiles with an unused-result warning.
- **`opt::get<T>()` and `configure::getParam<T>()`** (so `getInt()` and
  `getReal()`) stop with an error when the value is not entirely a number
  (`"abc"`, `"12a"`, `"3.7"` read as an integer): they returned 0 or the
  leading digits without a message. An empty value is an error too.
- **`mpl::io` takes `std::string` only.** Removed: the forms of `expandPath()`
  that write into a `char *` buffer, `isToSkip(const char *)` and
  `open(const char *, const char *)` (a C string still converts by itself),
  `openTempFile(mode)` without the output path, and `_cp()` (use `cp()`).
- `core/stdio.hpp` no longer includes `<sys/stat.h>`, `<sys/dir.h>`,
  `<libgen.h>` and `<wordexp.h>`: a program that used `mkdir()`, `stat()` or
  `basename()` through MPL must include the system header itself.
- **`io::expandPath()`** resolves the symbolic links of the part of the path
  that exists, also when the file does not exist yet (on macOS `/tmp/new`
  becomes `/private/tmp/new`), and uses `$HOME` for `~`. `"~name"` is no
  longer expanded to the home directory.
- **`io::name(".bashrc")`** is `".bashrc"` (it was empty): a leading dot is
  not an extension, as in `std::filesystem::path::stem()`.
- **`io::dirmk(format, ...)`** needs at least one argument after the format;
  a ready-made path is passed as it is.
- **`cplex::minimizeSoft/minimizeHard`** take the log file name as a
  `std::string` (empty for none) instead of a `const char *`.
- **`math::solveCubic()`** takes its coefficients in ascending order
  (`c0 + c1 x + c2 x² + c3 x³`), like `polySolve()`.
- **`mpl::Vec(length)` and `Vec::resize(length)`** take an `int`.
- **OpenCV is no longer included as a whole.** A program that calls
  `cv::imread`, `cv::imshow` or other functions outside the modules MPL uses
  must include `<opencv2/opencv.hpp>` itself.
- **`neighbors`** computes distances in double precision and no longer uses
  `cv::norm`: with `float` points the last digits can differ.
- The demo programs under `src/` are gone; what they checked is now in the
  test suite.

### Known limitations

See [TODO.md](TODO.md) (in Italian). In short: developed and tested on macOS
only, the error paths are not tested because they end in `abort()`,
`cameraSystem`, `params_t`, `graph_t`, `multifit` and the curl, ssh and fits backends have
no tests.
