/*
 * MPL – smoke test suite
 *
 * Self-contained regression tests for the header-only MPL library.
 * Built and run via `make test` from the repository root.
 *
 * Each block exercises one module against known inputs (mathematical
 * oracles: known input -> known output, round-trips, invariants, or a
 * cross-check against an OpenCV reference) and asserts on the result.
 * A failed CHECK prints file:line and the condition, then exits non-zero,
 * so `make test` fails loudly on a regression.
 *
 * NOTE: MPL reports errors with fprintf(stderr) + abort(), so the
 * intentional-error paths (empty inputs, wrong sizes, ...) cannot be
 * exercised in-process and are not covered here. Optional backends
 * (cplex, fits, ssh, curl) are opt-in and excluded. See README.md for the
 * per-function coverage map.
 */

#include <mpl/mpl.hpp>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

static int checks = 0;

#define CHECK(cond) do { \
    if(!(cond)) { fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); exit(1); } \
    ++checks; \
  } while(0)

// confronto approssimato per i double
static bool near(double a, double b, double eps = 1e-9) { return std::abs(a - b) <= eps; }

//****************************************************************************/
// helper: temp dir per i loader su file
//****************************************************************************/
static std::string g_tmpDir;
static std::string tmpPath(const char * name) { return g_tmpDir + "/" + name; }

//############################################################################
// core
//############################################################################

static void test_stdlib() {
  // parse: split noto
  auto tok = mpl::parse("a,bb,ccc", ",");
  CHECK(tok.size() == 3 && tok[0] == "a" && tok[1] == "bb" && tok[2] == "ccc");
  // itoa: ora ritorna std::string
  CHECK(mpl::itoa(255, 16) == "ff");
  CHECK(mpl::itoa(-42) == "-42");
  // isEqual / is_number
  CHECK(mpl::isEqual(std::string("ON"), {"OFF", "ON", "AUTO"}));
  CHECK(mpl::is_number("12345"));
  CHECK(!mpl::is_number("12a45"));
  // normalize (minuscolo)
  CHECK(mpl::normalize("HeLLo") == "hello");
}

static void test_stdio() {
  CHECK(mpl::io::basename("/a/b/file.txt") == "file.txt");
  CHECK(mpl::io::dirname("/a/b/file.txt") == "/a/b");
  CHECK(mpl::io::extension("/a/b/file.txt") == "txt");
  CHECK(mpl::io::name("/a/b/file.txt") == "file");
  CHECK(mpl::io::isToSkip(std::string("   # commento")));
  CHECK(mpl::io::isToSkip(std::string("")));
  CHECK(!mpl::io::isToSkip(std::string("  1 2 3")));
  // open/close su un file scritto
  std::string p = tmpPath("io.txt");
  FILE * f = mpl::io::open(p, "w"); fprintf(f, "hello\n"); mpl::io::close(f);
  CHECK(mpl::io::exists(p));
  CHECK(mpl::io::isFile(p));
}

// loader di prova che conta le righe e somma la prima colonna
struct probe_loader_t : public mpl::loader {
  int rows = 0;
  double sumCol1 = 0.0;
  void filler(const mpl::loader::data & a) override { ++rows; sumCol1 += a.get<double>(0); }
};

static void test_loader() {
  std::string p = tmpPath("data.txt");
  FILE * f = mpl::io::open(p, "w");
  fprintf(f, "# header\n1 2 3\n4 5 6\n7 8 9\n");
  mpl::io::close(f);

  probe_loader_t pr;
  pr.load(p, "1 2 3");
  CHECK(pr.rows == 3);
  CHECK(near(pr.sumCol1, 1 + 4 + 7));

  // B7: uno spazio in coda alla lista colonne NON deve creare una colonna fantasma
  probe_loader_t pr2;
  pr2.load(p, "1 2 3 ");
  CHECK(pr2.rows == 3);

  // minmax sulla prima colonna
  double mn, mx;
  mpl::loader ld;
  ld.minmax<double>(p, 1, mn, mx);
  CHECK(near(mn, 1.0) && near(mx, 7.0));
}

static void test_configure() {
  mpl::configure::addKey("A", "42");
  mpl::configure::addKey("B", "3.5");
  mpl::configure::addKey("C", "ON");
  mpl::configure::addKey("R", "10-20");
  mpl::configure::addKey("L", "x,y,z");
  CHECK(mpl::configure::getInt("A") == 42);
  CHECK(mpl::configure::getParam<int>("A") == 42);
  CHECK(near(mpl::configure::getReal("B"), 3.5));
  CHECK(mpl::configure::getBool("C"));
  CHECK(mpl::configure::getString("A") == "42");
  CHECK(mpl::configure::getRange("R").first == 10 && mpl::configure::getRange("R").second == 20);
  CHECK(mpl::configure::getList("L").size() == 3);
  CHECK(mpl::configure::isDefined("A") && !mpl::configure::isDefined("nope"));
  CHECK(mpl::configure::isEqual("C", "ON"));
  CHECK(mpl::configure::haveKey("A") && !mpl::configure::haveKey("nope"));
}

static void test_opt() {
  // add + get del valore di default (senza init/argv: nessuno stato globale sporcato)
  mpl::opt::add("z zeta", "un intero", mpl::opt::HAVE_ARGUMENT, mpl::opt::NO_MANDATORY, "7");
  CHECK(mpl::opt::getInt("z") == 7);
  mpl::opt::set("z", 99);
  CHECK(mpl::opt::getInt("z") == 99);
  CHECK(mpl::opt::get("zeta") == "99");   // accessibile anche col long key
}

static void test_bimap() {
  mpl::bimap<int, std::string> bm;
  bm.insert(1, "uno");
  bm.insert(2, "due");
  CHECK(bm.size() == 2);
  CHECK(bm.find_right(1).value() == "uno");
  CHECK(bm.find_left("due").value() == 2);
  CHECK(bm.contains_left(1) && !bm.contains_left(9));
  bm.erase_left(1);
  CHECK(bm.size() == 1 && !bm.contains_left(1));
}

static void test_range() {
  mpl::range_t<double> r(2.0, 5.0);
  CHECK(r.in(3.0) && !r.in(6.0));
  CHECK(near(r.length(), 5.0 - 2.0 + 1.0));   // semantica intervallo chiuso: end-start+1
}

static void test_neighbors() {
  std::vector<cv::Point3d> pts = { {0,0,0}, {1,0,0}, {5,0,0} };
  auto nn = mpl::neighbors::byDistance(pts, pts, 1.5, 10);
  CHECK(nn.size() == 3);
  CHECK(nn[0].size() == 1);   // solo (1,0,0) e' entro 1.5 da (0,0,0) (escluso se stesso)
  // A3: metric/topological ora compilano e girano
  auto m = mpl::neighbors::metric(cv::Point3d(0,0,0), pts, 2.0);
  CHECK(m.size() == 1);
  auto t = mpl::neighbors::topological(cv::Point3d(0,0,0), pts, 2);
  CHECK(t.size() == 2);
}

static void test_profile() {
  mpl::timer_t clock;
  clock.tick();
  clock.tock();
  CHECK(clock.duration().count() >= 0);
  mpl::profile::setOutputOnScreen(false);
  mpl::profile::start("blocco");
  double e = mpl::profile::elapsed();
  double d = mpl::profile::done();
  CHECK(e >= 0.0 && d >= 0.0);
  CHECK(mpl::profile::memoryPeakGB() > 0.0);
}

//############################################################################
// math
//############################################################################

static void test_math() {
  // combinazioni 3 su 2 -> 3 combinazioni
  std::vector<std::vector<size_t>> comb;
  mpl::math::combinations(3, 2, comb);
  CHECK(comb.size() == 3);
  // polySolve: x^2 - 3x + 2 = (x-1)(x-2) -> radici 1, 2 (coeff ascendenti)
  std::vector<double> sol;
  mpl::math::polySolve({2, -3, 1}, sol);
  std::sort(sol.begin(), sol.end());
  CHECK(sol.size() == 2 && near(sol[0], 1.0, 1e-6) && near(sol[1], 2.0, 1e-6));
  // solveCubic con una radice nulla: x^3 - x = x(x-1)(x+1)
  // ordine ASCENDENTE, coerente con polySolve: c0 + c1 x + c2 x^2 + c3 x^3
  std::vector<double> sol3;
  mpl::math::solveCubic({0, -1, 0, 1}, sol3);
  CHECK(sol3.size() == 3);   // include la radice 0 (prima veniva scartata)
  std::sort(sol3.begin(), sol3.end());
  CHECK(near(sol3[0], -1.0, 1e-6) && near(sol3[1], 0.0, 1e-6) && near(sol3[2], 1.0, 1e-6));
  // eigen su matrice PSD diag(1,4): autovalori |.| crescenti 1,4
  mpl::Mat A(2,2); A(0,0) = 4; A(1,1) = 1;
  mpl::Vec ev; mpl::Mat evec;
  mpl::math::eigen(A, ev, evec);
  CHECK(near(ev(0), 1.0, 1e-9) && near(ev(1), 4.0, 1e-9));
}

static void test_matrix() {
  mpl::Mat3 m; m(0,0) = 1; m(1,1) = 2; m(2,2) = 3;
  CHECK(near(m(0,0), 1) && near(m(2,2), 3));
  CHECK(near(cv::determinant(m), 6.0));
  mpl::Vec v(3); v(0) = 1; v(1) = 2; v(2) = 3;
  CHECK(near(v(1), 2.0));
}

static void test_stat() {
  std::vector<double> s = {2, 4, 4, 4, 5, 5, 7, 9};
  double sd = 0;
  double m = mpl::statistic::avg(s, &sd);
  CHECK(near(m, 5.0));
  CHECK(near(sd, std::sqrt(32.0/7.0), 1e-9));   // deviazione campionaria
  double med = mpl::statistic::median(std::vector<double>{3, 1, 2});
  CHECK(near(med, 2.0));
  mpl::statistic::stat_t st;
  st.add(1); st.add(2); st.add(3);
  CHECK(near(st.mean(), 2.0) && near(st.variance(), 1.0));
  CHECK(mpl::statistic::normal_pdf(0, 0, 1) > 0.39 && mpl::statistic::normal_pdf(0,0,1) < 0.40);
}

static void test_histogram() {
  mpl::statistic::histo_t h;
  h.add(1.0); h.add(0.95); h.add(0.05);
  CHECK(h.histo[0] == 1);    // bin 100%
  CHECK(h.histo[1] == 1);    // bin (0.9,1.0)
  CHECK(h.histo[10] == 1);   // bin [0,0.1]
}

static void test_distance() {
  // distanceAvg del triangolo 3-4-5 -> media delle 3 coppie = (3+4+5)/3 = 4
  std::vector<cv::Point2d> tri = { {0,0}, {3,0}, {3,4} };
  CHECK(near(mpl::distance::distanceAvg(tri), 4.0));
  // fromLine: retta x=0 (1,0,0), punto (5,2) -> distanza 5
  CHECK(near(mpl::distance::fromLine(cv::Point2d(5,2), cv::Vec3d(1,0,0)), 5.0));
  // minDist tra due contorni
  std::vector<cv::Point2d> cA = {{0,0}}, cB = {{3,4}};
  cv::Point2d pa, pb;
  CHECK(near(mpl::distance::minDist(cA, cB, pa, pb), 5.0));
}

static void test_fit() {
  // linear: y = 2x + 1
  std::vector<cv::Point2d> pts = { {0,1}, {1,3}, {2,5}, {3,7} };
  cv::Vec2d c;
  mpl::fit::linear(pts, c);
  CHECK(near(c[0], 2.0, 1e-9) && near(c[1], 1.0, 1e-9));
  // parabola: y = x^2
  std::vector<cv::Point2d> par = { {-2,4}, {-1,1}, {0,0}, {1,1}, {2,4} };
  cv::Vec3d cp;
  mpl::fit::parabola(par, cp);
  CHECK(near(cp[0], 1.0, 1e-6) && near(cp[1], 0.0, 1e-6) && near(cp[2], 0.0, 1e-6));
}

static void test_angles() {
  CHECK(near(mpl::angles::radians(180.0), M_PI, 1e-12));
  CHECK(near(mpl::angles::degrees(M_PI), 180.0, 1e-12));
}

static void test_lagrange() {
  // interpola y = x^2 sui nodi 0,1,2 -> valuta in 3 = 9
  auto co = mpl::lagrange::findCoefficients<double>({0,1,2}, {0,1,4});
  CHECK(near(mpl::lagrange::interpolate(3.0, co), 9.0, 1e-9));
}

static void test_cubicspline() {
  // fit di y = x^3 su 5 punti -> valuta in 1.5 = 3.375
  auto co = mpl::cubicspline::fit<double>({0,1,2,3,4}, {0,1,8,27,64});
  CHECK(near(mpl::cubicspline::interpolate(1.5, co), 3.375, 1e-6));
}

static void test_rk4() {
  // oscillatore armonico: x''=-x, stato [x, x']. Un passo piccolo da [1,0].
  double u0[2] = {1.0, 0.0}, ut[2];
  mpl::integration::rk4<2>(u0, 0.01, ut, [](const double i[2], double o[2]){ o[0]=i[1]; o[1]=-i[0]; });
  // dopo dt=0.01: x ~ cos(0.01) ~ 0.99995
  CHECK(near(ut[0], std::cos(0.01), 1e-6));
}

static void test_geometry() {
  // RY corretta: det=1 e ortogonale (era il bug della matrice template)
  cv::Mat R = mpl::geometry::computeRotationalMatrix(0.0, 0.3, 0.0);
  CHECK(near(cv::determinant(R), 1.0, 1e-9));
  CHECK(cv::norm(R * R.t() - cv::Mat::eye(3,3,CV_64F)) < 1e-9);
  // rotazioni per asse
  CHECK(near(cv::determinant(mpl::geometry::computeRotationalMatrixInX(0.5)), 1.0, 1e-9));
  CHECK(near(cv::determinant(mpl::geometry::computeRotationalMatrixInY(0.5)), 1.0, 1e-9));
  CHECK(near(cv::determinant(mpl::geometry::computeRotationalMatrixInZ(0.5)), 1.0, 1e-9));
  // barycenter
  std::vector<cv::Point2d> pts = { {0,0}, {2,0}, {2,2}, {0,2} };
  cv::Point2d b = mpl::geometry::barycenter(pts);
  CHECK(near(b.x, 1.0) && near(b.y, 1.0));
  // intersection tra x=1 e y=2  -> (1,2)
  cv::Point2d ip;
  CHECK(mpl::geometry::intersection(cv::Vec3d(1,0,-1), cv::Vec3d(0,1,-2), ip));
  CHECK(near(ip.x, 1.0) && near(ip.y, 2.0));
  // isInside
  CHECK(mpl::geometry::isInside(cv::Rect(0,0,10,10), cv::Point(5,5)));
  CHECK(!mpl::geometry::isInside(cv::Rect(0,0,10,10), cv::Point(15,5)));
  // minDistLines: due rette che si incrociano in (1,2,3) (passo gli endpoint)
  std::vector<cv::Point3d> Aa = { {0,2,3}, {1,0,3} };
  std::vector<cv::Point3d> Bb = { {2,2,3}, {1,4,3} };
  cv::Point3d X;
  mpl::geometry::minDistLines(Aa, Bb, X);
  CHECK(cv::norm(X - cv::Point3d(1,2,3)) < 1e-9);
}

static void test_kabsch() {
  // due nuvole legate da una rotazione nota di 30 deg attorno a z
  cv::RNG rng(1);
  int n = 20;
  cv::Mat P(3, n, CV_64F), Q(3, n, CV_64F);
  cv::Mat Rz = mpl::geometry::computeRotationalMatrixInZ(CV_PI/6);
  for(int i=0;i<n;i++){
    cv::Mat p = cv::Mat_<double>({3,1}, {rng.uniform(-1.0,1.0), rng.uniform(-1.0,1.0), rng.uniform(-1.0,1.0)});
    cv::Mat q = Rz * p;
    for(int d=0;d<3;d++){ P.at<double>(d,i)=p.at<double>(d); Q.at<double>(d,i)=q.at<double>(d); }
  }
  cv::Mat R, T;
  mpl::kabsch::solve(P, Q, R, T);
  CHECK(near(cv::determinant(R), 1.0, 1e-9));
  CHECK(cv::norm(R - Rz) < 1e-9);   // recupera la rotazione esatta
}

static void test_quaternion() {
  // quaternione identita' -> matrice identita'
  mpl::geometry::quaternion_t q(1.0, 0.0, 0.0, 0.0);   // (w,x,y,z)
  double m[3][3];
  q.getRotationMatrix(m);
  CHECK(near(m[0][0],1) && near(m[1][1],1) && near(m[2][2],1));
  CHECK(near(m[0][1],0) && near(m[1][0],0));
}

static void test_hull() {
  // 4 vertici del quadrato + 1 punto interno -> hull = 4 vertici
  std::vector<cv::Point2f> pts = { {0,0}, {2,0}, {2,2}, {0,2}, {1,1} };
  auto h = mpl::geometry::hull(pts);
  CHECK(h.size() == 4);
}

static void test_alphaShape() {
  // griglia 5x5 di punti: il bordo di alpha shape con alpha grande e' un anello
  std::vector<cv::Point2f> pts;
  for(int y=0;y<5;y++) for(int x=0;x<5;x++) pts.emplace_back((float)x, (float)y);
  auto boundary = mpl::geometry::alphaShape(pts, 2.0);
  CHECK(boundary.size() >= 4);   // esiste un contorno chiuso
}

static void test_mvee() {
  // punti sul cerchio unitario -> MVEE ~ cerchio raggio 1, centro ~0
  cv::Mat pts(2, 16, CV_64F);
  for(int i=0;i<16;i++){ double a = 2*CV_PI*i/16; pts.at<double>(0,i)=std::cos(a); pts.at<double>(1,i)=std::sin(a); }
  cv::Mat center, rot, rad;
  mpl::mvee::fit(pts, center, rot, rad);
  CHECK(std::abs(center.at<double>(0)) < 1e-3 && std::abs(center.at<double>(1)) < 1e-3);
  CHECK(near(rad.at<double>(0), 1.0, 1e-2) && near(rad.at<double>(1), 1.0, 1e-2));
}

static void test_clustering() {
  // due gruppi ben separati
  std::vector<cv::Point2d> data = { {0,0},{0.1,0},{0,0.1}, {10,10},{10.1,10},{10,10.1} };
  std::vector<std::vector<std::size_t>> clusters;
  mpl::clustering::connectedComponents(data, 0.5, clusters);
  CHECK(clusters.size() == 2);
  CHECK(clusters[0].size() == 3 && clusters[1].size() == 3);
}

static void test_orientation() {
  // B8: rettangolo 60x10 orizzontale in offset -> maggiore~60, minore~10, angolo~0
  std::vector<cv::Point> contour = { {200,150},{260,150},{260,160},{200,160},{200,150} };
  auto o = mpl::geometry::orientation::get(contour, mpl::geometry::orientation::computationMethod::MOMENTS);
  CHECK(near(o.center.x, 230.0, 2.0) && near(o.center.y, 155.0, 2.0));
  CHECK(o.majorLength > o.minorLength * 2.0);
  CHECK(near(o.majorLength, 60.0, 12.0));
}

static void test_kalman() {
  // B9: disegno su immagine NON quadrata, picco vicino alla predizione (col~x, row~y)
  cv::Mat img = cv::Mat::zeros(100, 300, CV_8UC1);
  mpl::kalman_t kf;
  kf.init(cv::Point2d(280, 50));
  kf.predict(); kf.correct(cv::Point2d(280, 50));
  cv::Point2d pr = kf.predict();
  kf.drawPrediction(img, 15);
  double maxv; cv::Point maxLoc;
  cv::minMaxLoc(img, nullptr, &maxv, nullptr, &maxLoc);
  CHECK(maxv > 0);
  CHECK(std::abs(maxLoc.x - pr.x) < 20 && std::abs(maxLoc.y - pr.y) < 20);
}

//############################################################################
// vision
//############################################################################

// costruisce una coppia stereo nota e i punti proiettati
struct stereo_t {
  cv::Mat K, P1, P2, F;
  std::vector<cv::Point2d> x1, x2;
  std::vector<cv::Point3d> X;
};

static stereo_t makeStereo() {
  stereo_t s;
  s.K = cv::Mat_<double>({3,3}, {800,0,320, 0,800,240, 0,0,1});
  cv::Mat R = mpl::geometry::computeRotationalMatrixInY(0.3);
  cv::Mat t = cv::Mat_<double>({3,1}, {-0.8, 0.05, 0.1});
  s.P1 = cv::Mat::zeros(3,4,CV_64F); s.K.copyTo(s.P1(cv::Rect(0,0,3,3)));
  s.P2 = cv::Mat(3,4,CV_64F); R.copyTo(s.P2(cv::Rect(0,0,3,3))); t.copyTo(s.P2(cv::Rect(3,0,1,3))); s.P2 = s.K * s.P2;
  cv::RNG rng(3);
  for(int i=0;i<30;i++){
    cv::Point3d X(rng.uniform(-1.0,1.0), rng.uniform(-1.0,1.0), rng.uniform(3.0,6.0));
    s.X.push_back(X);
    s.x1.push_back(mpl::vision::reproject<double>(X, s.P1));
    s.x2.push_back(mpl::vision::reproject<double>(X, s.P2));
  }
  mpl::vision::fundamentalFromProjections(s.P1, s.P2, s.F);
  return s;
}

static double epiResidual(const cv::Mat & F, const std::vector<cv::Point2d> & x1, const std::vector<cv::Point2d> & x2) {
  double e = 0;
  for(size_t i=0;i<x1.size();++i){
    cv::Mat a = cv::Mat_<double>({3,1}, {x1[i].x, x1[i].y, 1});
    cv::Mat b = cv::Mat_<double>({1,3}, {x2[i].x, x2[i].y, 1});
    e = std::max(e, std::abs(cv::Mat(b * F * a).at<double>(0)));
  }
  return e;
}

static void test_convert() {
  std::vector<cv::Point2d> p2 = { {1,2}, {3,4} };
  std::vector<cv::Point3d> p3;
  mpl::vision::convert::homogeneous(p2, p3);
  CHECK(p3.size() == 2 && near(p3[0].x,1) && near(p3[0].y,2) && near(p3[0].z,1));
}

static void test_reproject_reconstruct() {
  stereo_t s = makeStereo();
  // reproject e' gia' usato in makeStereo; qui verifico reconstruct (round-trip)
  cv::Point3d Xr;
  mpl::vision::reconstruct(s.x1[0], s.P1, s.x2[0], s.P2, Xr);
  CHECK(cv::norm(Xr - s.X[0]) < 1e-6);   // triangolazione senza rumore = punto esatto
}

static void test_undistort() {
  // distorsione nulla -> undistort = identita' (a meno di errori numerici)
  cv::Mat K = cv::Mat_<double>({3,3}, {800,0,320, 0,800,240, 0,0,1});
  std::vector<double> dist(8, 0.0);
  std::vector<cv::Point2d> src = { {100,120}, {400,300} }, dst;
  mpl::vision::undistort(src, dst, K, dist);
  CHECK(cv::norm(cv::Vec2d(dst[0].x-src[0].x, dst[0].y-src[0].y)) < 1e-6);
}

static void test_normalization() {
  // isotropic: dopo la normalizzazione la distanza media dall'origine = sqrt(2)
  cv::RNG rng(7);
  std::vector<cv::Point2d> pts(50);
  for(auto & p : pts){ p.x = rng.uniform(-3.0, 8.0); p.y = rng.uniform(2.0, 9.0); }
  mpl::vision::normalization::isotropic(pts);
  double avg = 0; for(const auto & p : pts) avg += std::hypot(p.x, p.y);
  avg /= pts.size();
  CHECK(near(avg, std::sqrt(2.0), 1e-9));
}

static void test_utils() {
  stereo_t s = makeStereo();
  // fundamentalFromProjections: F esatta -> residuo epipolare ~0
  CHECK(epiResidual(s.F, s.x1, s.x2) < 1e-6);
  // A1: eightPoints deve dare una F col residuo ~0
  cv::Mat F8; mpl::vision::fundamentalMatrixFromEightPoints(s.x1, s.x2, F8);
  F8 /= cv::norm(F8);
  CHECK(epiResidual(F8, s.x1, s.x2) < 1e-6);
  // A2: optimalTriangulation su dati esatti -> reproj tramite [I|0] = x1
  cv::Mat Fl = s.F.clone();
  cv::Point3d X3;
  mpl::vision::optimalTriangulation(s.x1[0], s.x2[0], Fl, X3);
  double u = X3.x / X3.z, v = X3.y / X3.z;
  CHECK(std::hypot(u - s.x1[0].x, v - s.x1[0].y) < 1e-6);
  // getCameraCenter: centro di P1=K[I|0] e' l'origine
  cv::Point3d c;
  mpl::vision::getCameraCenter(s.P1, c);
  CHECK(cv::norm(c) < 1e-6);
  // epipolarLine: x2 corrispondente deve giacere sulla epipolare di x1
  cv::Vec3d line = mpl::vision::epipolarLine(s.x1[0], s.F);
  double onLine = line[0]*s.x2[0].x + line[1]*s.x2[0].y + line[2];
  CHECK(std::abs(onLine) < 1e-6);
}

static void test_camera() {
  // round-trip: K,R,T -> P -> decompose -> stessi K,R,T
  mpl::vision::camera_t cam;
  cam.setSensor(1000, 800, 1e-5, true);
  cam.setFocalLength(0.05);
  cam.setRotationAngle(0.1, -0.2, 0.3);
  cam.setTranslation(0.5, -1.0, 10.0);
  mpl::vision::camera_t cam2;
  cam2.setProjectionMatrix(cam.getProjectionMatrix(), 1000, 800, 1e-5);
  CHECK(cv::norm(cam.T - cam2.T) < 1e-8);
  CHECK(cv::norm(cam.R - cam2.R) < 1e-8);
  CHECK(cv::norm(cam.K, cam2.K, cv::NORM_INF) < 1e-6);
}

//############################################################################
// copertura estesa (esercita piu' codice, anche sotto sanitizer)
//############################################################################

static void test_extra_math() {
  // svd: A = diag(2,3) -> valori singolari 3,2 e ricomposizione
  cv::Mat A = cv::Mat_<double>({2,2}, {2,0, 0,3});
  cv::Mat W, U, V;
  mpl::math::svd(A, W, U, V, cv::SVD::FULL_UV);
  CHECK(near(W.at<double>(0), 3.0, 1e-9) && near(W.at<double>(1), 2.0, 1e-9));
  cv::Mat D = cv::Mat::zeros(2,2,CV_64F); D.at<double>(0,0)=W.at<double>(0); D.at<double>(1,1)=W.at<double>(1);
  CHECK(cv::norm(U * D * V - A) < 1e-9);
  // multivariate_normal_pdf: covarianza identita' (CV_32F), pdf(mean,mean)=1/(2pi)
  cv::Mat cov = cv::Mat::eye(2,2,CV_32F);
  double pdf = mpl::statistic::multivariate_normal_pdf(cv::Point2d(1,1), cv::Point2d(1,1), cov);
  CHECK(near(pdf, 1.0/(2*M_PI), 1e-6));
  // histoInt_t: 6 valori, 3 bin
  mpl::statistic::histoInt_t h;
  for(int v : {1,2,3,4,5,6}) h.add(v);
  h.binning(3, 1);
  CHECK(h.histo.size() == 3);
}

static void test_extra_distance() {
  // fromPlane: punto (0,0,2) omogeneo, piano z=0 (coeff 0,0,1,0) -> distanza 2
  mpl::vision::point4d_t p{0,0,2,1};
  double coeff[4] = {0,0,1,0};
  CHECK(near(mpl::distance::fromPlane<mpl::vision::point4d_t,double>(p, coeff), 2.0));
  // distanceMin del set {(0,0),(3,0),(3,4)} -> 3
  std::vector<cv::Point2d> s = { {0,0}, {3,0}, {3,4} };
  CHECK(near(mpl::distance::distanceMin(s), 3.0));
  // medianFirstNNDistance: punti a distanza 1 su una riga -> mediana NN = 1
  std::vector<cv::Point2d> row = { {0,0},{1,0},{2,0},{3,0} };
  CHECK(near(mpl::distance::medianFirstNNDistance(row), 1.0));
}

static void test_extra_geometry() {
  // dotAngle: ortogonali -> ~0, paralleli -> 1
  CHECK(std::abs(mpl::geometry::dotAngle(cv::Point3f(1,0,0), cv::Point3f(0,1,0))) < 1e-6);
  CHECK(near(mpl::geometry::dotAngle(cv::Point3f(2,0,0), cv::Point3f(3,0,0)), 1.0, 1e-6));
  // getTranslationFromSphericalAngle(d=1, delta=0, eps=0) -> (1,0,0)
  cv::Mat T = mpl::geometry::getTranslationFromSphericalAngle(1.0, 0.0, 0.0);
  CHECK(near(T.at<double>(0),1.0,1e-9) && near(T.at<double>(1),0.0,1e-9) && near(T.at<double>(2),0.0,1e-9));
  // getAxes: rotazione attorno a z -> asse ~ (0,0,1)
  cv::Mat Rz = mpl::geometry::computeRotationalMatrixInZ(0.5);
  cv::Mat axes;
  mpl::geometry::getAxes(Rz, axes);
  CHECK(near(std::abs(axes.at<double>(2)), 1.0, 1e-6));
  // applyRTS3D: traslazione pura (R=I, T=(1,2,3), S=1) su un punto
  std::vector<cv::Point3d> pts = { {0,0,0} };
  cv::Mat R = cv::Mat::eye(3,3,CV_64F), Tt = cv::Mat_<double>({3,1}, {1,2,3});
  mpl::geometry::applyRTS3D(pts, cv::Point3d(0,0,0), R, Tt, 1.0);
  CHECK(near(pts[0].x,1) && near(pts[0].y,2) && near(pts[0].z,3));
}

static void test_extra_clustering() {
  // dbscan: due gruppi separati
  std::vector<cv::Point2d> data = { {0,0},{0.1,0},{0,0.1}, {10,10},{10.1,10},{10,10.1} };
  std::vector<std::vector<std::size_t>> clusters;
  auto noise = mpl::clustering::dbscan(data, 0.5, 2, clusters);
  CHECK(clusters.size() == 2 && noise.empty());
  // kmeans: due gruppi (Mat CV_32F, una riga per punto)
  cv::Mat pk(6, 2, CV_32F);
  float vals[6][2] = {{0,0},{0.1f,0},{0,0.1f},{10,10},{10.1f,10},{10,10.1f}};
  for(int i=0;i<6;i++){ pk.at<float>(i,0)=vals[i][0]; pk.at<float>(i,1)=vals[i][1]; }
  std::vector<std::vector<std::size_t>> ck;
  mpl::clustering::kmeans(pk, 2, ck);
  CHECK(ck.size() == 2 && (ck[0].size()+ck[1].size()) == 6);
}

static void test_extra_io() {
  CHECK(mpl::io::subdirName("/a/b/c/file.txt") == "c");
  // ls e subdir su una tmpdir popolata
  std::string sub = tmpPath("sd");
  mpl::io::dirmk(sub);
  FILE * f = mpl::io::open(sub + "/a.dat", "w"); fprintf(f, "x"); mpl::io::close(f);
  std::vector<std::string> files;
  mpl::io::ls(sub, files, "dat");
  CHECK(files.size() == 1);
  std::vector<std::string> dirs;
  mpl::io::subdir(g_tmpDir, dirs);
  CHECK(std::find(dirs.begin(), dirs.end(), "sd") != dirs.end());
}

static void test_extra_vision() {
  // alignment: 3 punti collineari -> ~0
  CHECK(mpl::vision::alignment(cv::Point2d(0,0), cv::Point2d(1,1), cv::Point2d(2,2)) < 1e-9);
  CHECK(mpl::vision::alignment(cv::Point2d(0,0), cv::Point2d(1,0), cv::Point2d(0,1)) > 0.1);
  // isOnConic: 6 punti sul cerchio unitario -> valore singolare minimo ~0
  std::vector<cv::Point2d> conic;
  for(int i=0;i<6;i++){ double a = 2*CV_PI*i/6; conic.emplace_back(std::cos(a), std::sin(a)); }
  CHECK(mpl::vision::isOnConic(conic) < 1e-6);
  // pseudoInverse: M (2x3) rango pieno -> M * pinv(M) = I(2x2)
  cv::Mat M = cv::Mat_<double>({2,3}, {1,0,1, 0,1,1});
  cv::Mat pinv = mpl::vision::pseudoInverse(M);
  CHECK(cv::norm(M * pinv - cv::Mat::eye(2,2,CV_64F)) < 1e-9);
}

//############################################################################
// regressioni (revisione lug 2026) e smoke migrati da src/
//############################################################################

static void test_neighbors_topological_bounds() {
  // FIX-001: con neighborsSize > points.size() leggeva fuori dal vettore
  // delle distanze; ora il numero di vicini viene limitato ai punti reali
  std::vector<cv::Point2d> pts = { {0,0}, {1,0}, {2,0} };
  auto nb = mpl::neighbors::topological(cv::Point2d(0.1,0), pts, 10);
  CHECK(nb.size() == 3);
  CHECK(near(nb[0].x, 0.0) && near(nb[1].x, 1.0) && near(nb[2].x, 2.0));
  // punto appartenente all'insieme: escluso senza lasciare slot vuoti
  auto nb2 = mpl::neighbors::topological(pts[0], pts, 2);
  CHECK(nb2.size() == 2);
  CHECK(near(nb2[0].x, 1.0) && near(nb2[1].x, 2.0));
}

static void test_configure_trim_regression() {
  // FIX-009: trimSpace decrementava un size_t sotto zero (wraparound e
  // lettura OOB) su chiavi/valori di soli spazi
  std::string p = tmpPath("conf.cfg");
  FILE * f = mpl::io::open(p, "w");
  fprintf(f, "  K1  =  v1  \n");
  fprintf(f, "   = x\n");
  fprintf(f, "K2=   \n");
  fprintf(f, "K3=v3\n");
  mpl::io::close(f);
  mpl::configure::init(p);
  CHECK(mpl::configure::getString("K1") == "v1");
  CHECK(mpl::configure::getString("K2") == "");
  CHECK(mpl::configure::getString("K3") == "v3");
}

static void test_quaternion_identity() {
  // FIX-011: il costruttore di default ora inizializza al quaternione
  // identita' (prima i membri restavano indeterminati)
  mpl::geometry::quaternion_t q;
  CHECK(near(q.w, 1.0) && near(q.x, 0.0) && near(q.y, 0.0) && near(q.z, 0.0));
  CHECK(!q.check());   // check() e' true se NON normalizzato
}

static void test_mvn_pdf() {
  // FIX-003: oracolo pdf al centro = 1/(2*pi*sqrt(det)); e la funzione ora
  // accetta covarianze CV_64F (prima lanciava una cv::Exception) e CV_32F
  cv::Mat cov64 = cv::Mat_<double>({2,2}, {2.0, 0.3, 0.3, 1.0});
  double expected = 1.0 / (2.0 * M_PI * std::sqrt(cv::determinant(cov64)));
  cv::Point2d mu(1.0, -2.0);
  CHECK(near(mpl::statistic::multivariate_normal_pdf(mu, mu, cov64), expected, 1e-12));
  cv::Mat cov32; cov64.convertTo(cov32, CV_32F);
  CHECK(near(mpl::statistic::multivariate_normal_pdf(mu, mu, cov32), expected, 1e-6));
  CHECK(mpl::statistic::multivariate_normal_pdf(cv::Point2d(2.0,-2.0), mu, cov64) < expected);
}

static void test_subdirName() {
  // FIX-024: semantica esplicita sugli edge case
  CHECK(mpl::io::subdirName("/a/b/c.txt") == "b");
  CHECK(mpl::io::subdirName("a/b/c") == "b");
  CHECK(mpl::io::subdirName("file.txt") == "");
  CHECK(mpl::io::subdirName("/file.txt") == "");
  CHECK(mpl::io::subdirName("") == "");
}

static void test_gnuplot_guard() {
  // FIX-005: i metodi su un gnuplot non inizializzato non devono
  // dereferenziare una pipe nulla (arrivare in fondo e' il test)
  mpl::gnuplot g;
  g.setTitle("titolo");
  g.setGrid();
  g.add(1.0, 2.0);
  g.open();
  g.close();
  g.save(tmpPath("mai_scritto.png"));
  CHECK(true);
}

static void test_orear() {
  // FIX-002: caso valido con oracolo; retta esatta y = 2x + 1 con sigma
  // costanti -> il fit pesato la recupera esattamente
  std::vector<cv::Point2d> pts, sg;
  for(int i=0; i<10; ++i){
    pts.push_back(cv::Point2d(i, 2.0*i + 1.0));
    sg.push_back(cv::Point2d(0.1, 0.1));
  }
  cv::Vec2d coeff(0.0, 0.0);
  double energy = 0;
  double err = mpl::fit::orear(pts, sg, coeff, energy);
  CHECK(near(coeff[0], 2.0, 1e-9) && near(coeff[1], 1.0, 1e-9));
  CHECK(err >= 0.0 && err < 1e-12);
}

static void test_kabsch_scale_smoke() {
  // smoke migrato da src/kabsch.cpp (ridotto): recupero di R e S noti su
  // una nuvola casuale con seed fisso; esercita anche la guardia FIX-004 e
  // la gestione RAII FIX-012
  cv::RNG rng(42);
  const int n = 2000;
  cv::Mat P(3, n, CV_64F), Q(3, n, CV_64F);
  cv::Mat Rz = mpl::geometry::computeRotationalMatrixInZ(CV_PI/5);
  const double s = 2.0;
  cv::Vec3d t(0.5, -1.0, 3.0);
  for(int i=0; i<n; i++){
    cv::Mat p = cv::Mat_<double>({3,1}, {rng.uniform(-10.0,10.0), rng.uniform(-10.0,10.0), rng.uniform(-10.0,10.0)});
    cv::Mat q = s * (Rz * p);
    for(int d=0; d<3; d++){
      P.at<double>(d,i) = p.at<double>(d);
      Q.at<double>(d,i) = q.at<double>(d) + t[d];
    }
  }
  cv::Mat R, T;
  double S = 0.0;
  mpl::kabsch::solve(P, Q, R, T, &S);
  CHECK(near(cv::determinant(R), 1.0, 1e-9));
  CHECK(cv::norm(R - Rz) < 1e-9);
  CHECK(near(S, s, 1e-9));
}

static void test_mvee_smoke() {
  // smoke migrato da src/mvee.cpp (ridotto e deterministico): punti sul
  // bordo di un'ellisse 3x1 ruotata -> il fit recupera i semiassi
  const int n = 100;
  const double phi = CV_PI/6;
  cv::Mat pts(2, n, CV_64F);
  for(int i=0; i<n; i++){
    double a = 2*CV_PI*i/n;
    double ex = 3.0*std::cos(a), ey = 1.0*std::sin(a);
    pts.at<double>(0,i) = ex*std::cos(phi) - ey*std::sin(phi);
    pts.at<double>(1,i) = ex*std::sin(phi) + ey*std::cos(phi);
  }
  cv::Mat center, rot, rad;
  mpl::mvee::fit(pts, center, rot, rad);
  CHECK(std::abs(center.at<double>(0)) < 1e-2 && std::abs(center.at<double>(1)) < 1e-2);
  double r0 = rad.at<double>(0), r1 = rad.at<double>(1);
  if(r0 < r1) std::swap(r0, r1);
  CHECK(near(r0, 3.0, 5e-2) && near(r1, 1.0, 5e-2));
}

static void test_opt_init_smoke() {
  // smoke migrato da src/opt.cpp: parsing di un argv sintetico
  // (l'opzione "z zeta" e' stata registrata in test_opt)
  const char * argv[] = { "test_mpl", "-z", "5" };
  mpl::opt::init(3, argv);
  CHECK(mpl::opt::getInt("z") == 5);
}

static void test_gnuplot_smoke() {
  // smoke migrato da src/gnuplot.cpp: pipe reale verso gnuplot (headless
  // con "set term dumb"); saltato se il binario non e' installato
  if(system("which gnuplot >/dev/null 2>&1") != 0) return;
  mpl::gnuplot g;
  g.init(false);
  g.sendLine("set term dumb");
  g.sendLine("set output '/dev/null'");
  g.setTitle("smoke");
  std::vector<cv::Point2d> pts;
  for(int i=0; i<32; ++i) pts.push_back(cv::Point2d(i*0.2, std::sin(i*0.2)));
  g.plot(pts);
  CHECK(true);
}

//############################################################################
// main
//############################################################################

int main() {

  char tmpl[] = "/tmp/mpl_test_XXXXXX";
  char * dir = mkdtemp(tmpl);
  if(dir == nullptr) { fprintf(stderr, "cannot create temp dir\n"); return 1; }
  g_tmpDir = dir;

  // core
  test_stdlib();
  test_stdio();
  test_loader();
  test_configure();
  test_opt();
  test_bimap();
  test_range();
  test_neighbors();
  test_profile();

  // math
  test_math();
  test_matrix();
  test_stat();
  test_histogram();
  test_distance();
  test_fit();
  test_angles();
  test_lagrange();
  test_cubicspline();
  test_rk4();
  test_geometry();
  test_kabsch();
  test_quaternion();
  test_hull();
  test_alphaShape();
  test_mvee();
  test_clustering();
  test_orientation();
  test_kalman();

  // vision
  test_convert();
  test_reproject_reconstruct();
  test_undistort();
  test_normalization();
  test_utils();
  test_camera();

  // copertura estesa
  test_extra_math();
  test_extra_distance();
  test_extra_geometry();
  test_extra_clustering();
  test_extra_io();
  test_extra_vision();

  // regressioni (revisione lug 2026) e smoke migrati da src/
  test_neighbors_topological_bounds();
  test_configure_trim_regression();
  test_quaternion_identity();
  test_mvn_pdf();
  test_subdirName();
  test_gnuplot_guard();
  test_orear();
  test_kabsch_scale_smoke();
  test_mvee_smoke();
  test_opt_init_smoke();
  test_gnuplot_smoke();

  std::string rm = "rm -rf " + g_tmpDir;
  if(system(rm.c_str()) != 0) fprintf(stderr, "warning: could not remove %s\n", g_tmpDir.c_str());

  printf("ALL %d CHECKS PASSED\n", checks);
  return 0;
}
