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

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <set>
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
  // itoa
  CHECK(mpl::itoa(255, 16) == "ff");
  CHECK(mpl::itoa(-42) == "-42");
  // isEqual
  CHECK(mpl::isEqual(std::string("ON"), {"OFF", "ON", "AUTO"}));
  CHECK(!mpl::isEqual(std::string("MAYBE"), {"OFF", "ON", "AUTO"}));
  CHECK(mpl::itoa(-5, 2) == "-101" && mpl::itoa(0) == "0" && mpl::itoa(7, 99).empty());
  // normalize (minuscolo)
  CHECK(mpl::normalize("HeLLo") == "hello");
  // toInt / toDouble: tutta la stringa deve essere un numero
  int i = 0; double d = 0.0;
  CHECK(mpl::toInt(" -42 ", i) && i == -42);
  CHECK(!mpl::toInt("12a", i) && !mpl::toInt("", i) && !mpl::toInt("99999999999", i));
  CHECK(mpl::toDouble("1.5e2", d) && near(d, 150.0));
  CHECK(!mpl::toDouble("abc", d) && !mpl::toDouble("1.5x", d));
  // operazioni su insiemi ordinati: {1,2,3,4} e {3,4,5}
  std::set<int>    sa = {1, 2, 3, 4};
  std::vector<int> vb = {3, 4, 5};
  CHECK(mpl::intersection(sa, vb) == 2);   // {3,4}
  CHECK(mpl::difference(sa, vb) == 2);     // {1,2}
  CHECK(mpl::equal(sa, std::vector<int>{1, 2, 3, 4}));
  CHECK(!mpl::equal(sa, vb));
  // due contenitori dello stesso tipo
  CHECK(mpl::equal(sa, sa) && !mpl::equal(sa, std::set<int>{1, 2, 3, 5}));
  std::set<int> sb = {3, 4, 5};
  std::set<int> common = mpl::intersection(sa, sb);
  CHECK(common == (std::set<int>{3, 4}));
  std::vector<int> va = {1, 2, 3, 4}, diff;
  CHECK(mpl::difference(va, vb, diff) == 2);
  CHECK(diff == (std::vector<int>{1, 2}));
}

static void test_stdio() {
  CHECK(mpl::io::basename("/a/b/file.txt") == "file.txt");
  CHECK(mpl::io::dirname("/a/b/file.txt") == "/a/b");
  CHECK(mpl::io::extension("/a/b/file.txt") == "txt");
  CHECK(mpl::io::name("/a/b/file.txt") == "file");
  CHECK(mpl::io::isToSkip("   # commento"));
  CHECK(mpl::io::isToSkip(""));
  CHECK(!mpl::io::isToSkip("  1 2 3"));
  CHECK(mpl::io::isToSkip("   \n") && !mpl::io::isToSkip(" x # y"));
  // name: senza cartella e senza l'ultima estensione
  CHECK(mpl::io::name("/a/b/archive.tar.gz") == "archive.tar");
  CHECK(mpl::io::name("file") == "file");
  // subdirName: la cartella che contiene il file, "" se non c'e'
  CHECK(mpl::io::subdirName("/a/b/c/file.txt") == "c");
  CHECK(mpl::io::subdirName("a/b/c") == "b");
  CHECK(mpl::io::subdirName("file.txt") == "");
  CHECK(mpl::io::subdirName("/file.txt") == "");
  CHECK(mpl::io::subdirName("") == "");
  // open/close su un file scritto
  std::string p = tmpPath("io.txt");
  FILE * f = mpl::io::open(p, "w"); fprintf(f, "hello\n"); mpl::io::close(f);
  CHECK(mpl::io::exists(p));
  CHECK(mpl::io::isFile(p));
  CHECK(!mpl::io::exists(tmpPath("non_esiste.txt")));
  // expandPath: toglie "." ".." e le barre in piu', anche se il file non esiste
  const std::string root = mpl::io::expandPath(g_tmpDir);
  CHECK(mpl::io::expandPath(g_tmpDir + "/a/./b/../c//") == root + "/a/c");
  CHECK(mpl::io::expandPath(g_tmpDir + "/io.txt") == root + "/io.txt");
  CHECK(mpl::io::expandPath("relativo") == mpl::io::expandPath(".") + "/relativo");
  const char * home = getenv("HOME");
  if(home != nullptr) CHECK(mpl::io::expandPath("~") == mpl::io::expandPath(home));
  CHECK(mpl::io::expandPath("~/x") == mpl::io::expandPath("~") + "/x");
  CHECK(mpl::io::expandPath(g_tmpDir + "/q/..") == root);
  // readLine: righe piu' lunghe del blocco di lettura, ultima senza a capo
  f = mpl::io::open(tmpPath("lines.txt"), "w");
  const std::string longLine(5000, 'x');
  fprintf(f, "%s\nseconda\nultima", longLine.c_str());
  mpl::io::close(f);
  f = mpl::io::open(tmpPath("lines.txt"), "r");
  std::string line;
  CHECK(mpl::io::readLine(f, line) && line == longLine + "\n");
  CHECK(mpl::io::readLine(f, line) && line == "seconda\n");
  CHECK(mpl::io::readLine(f, line) && line == "ultima");
  CHECK(!mpl::io::readLine(f, line));
  mpl::io::close(f);
  // cp: copia identica, con lo stesso nome o con un altro; sovrascrive
  mpl::io::dirmk(tmpPath("copie"));
  mpl::io::cp(tmpPath("lines.txt"), tmpPath("copie"));
  mpl::io::cp(tmpPath("io.txt"), tmpPath("copie"), "altro.txt");
  CHECK(mpl::io::areFilesEqual(tmpPath("lines.txt"), tmpPath("copie/lines.txt")));
  CHECK(mpl::io::areFilesEqual(tmpPath("io.txt"), tmpPath("copie/altro.txt")));
  mpl::io::cp(tmpPath("lines.txt"), tmpPath("copie"), "altro.txt");
  CHECK(mpl::io::areFilesEqual(tmpPath("lines.txt"), tmpPath("copie/altro.txt")));
  CHECK(!mpl::io::areFilesEqual(tmpPath("io.txt"), tmpPath("copie/altro.txt")));
  // dirmk: un '%' nel nome resta tale; la forma printf compone il percorso
  CHECK(mpl::io::dirmk(tmpPath("copie") + "/run_50%done") == 0);
  CHECK(mpl::io::isDirectory(tmpPath("copie/run_50%done")));
  CHECK(mpl::io::dirmk("%s/a/b/run_%03d", tmpPath("copie").c_str(), 7) == 0);
  CHECK(mpl::io::isDirectory(tmpPath("copie/a/b/run_007")));
  // openTempFile: crea un file nuovo e ne restituisce il percorso
  std::string tmpFile;
  f = mpl::io::openTempFile(tmpFile);
  CHECK(f != nullptr && mpl::io::isFile(tmpFile));
  mpl::io::close(f);
  CHECK(mpl::io::remove(tmpFile) && !mpl::io::exists(tmpFile));
  CHECK(mpl::io::remove(tmpPath("copie")) && !mpl::io::exists(tmpPath("copie")));
  // ls e subdir su una cartella popolata: un file .dat e uno .txt
  std::string sub = tmpPath("sd");
  mpl::io::dirmk(sub);
  f = mpl::io::open(sub + "/a.dat", "w"); fprintf(f, "x"); mpl::io::close(f);
  f = mpl::io::open(sub + "/b.txt", "w"); fprintf(f, "x"); mpl::io::close(f);
  std::vector<std::string> files;
  mpl::io::ls(sub, files, "dat");
  CHECK(files.size() == 1);
  std::vector<std::string> dirs;
  mpl::io::subdir(g_tmpDir, dirs);
  CHECK(dirs.size() == 1 && dirs[0] == "sd");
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

  // uno spazio in coda alla lista colonne NON deve creare una colonna fantasma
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
  // spazi attorno al numero ammessi
  mpl::configure::addKey("SP", " 42 ");
  CHECK(mpl::configure::getInt("SP") == 42);
  CHECK(near(mpl::configure::getReal("B"), 3.5));
  CHECK(mpl::configure::getBool("C"));
  CHECK(mpl::configure::getString("A") == "42");
  CHECK(mpl::configure::getRange("R").first == 10 && mpl::configure::getRange("R").second == 20);
  auto list = mpl::configure::getList("L");
  CHECK(list.size() == 3 && list[0] == "x" && list[2] == "z");
  CHECK(mpl::configure::isDefined("A") && !mpl::configure::isDefined("nope"));
  CHECK(mpl::configure::isEqual("C", "ON"));
  CHECK(mpl::configure::haveKey("A") && !mpl::configure::haveKey("nope"));
  // lettura da file: spazi attorno a chiave e valore, chiave vuota, valore vuoto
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

static void test_opt() {
  // valore di default, poi set
  mpl::opt::add("z zeta", "un intero", mpl::opt::HAVE_ARGUMENT, mpl::opt::NO_MANDATORY, "7");
  CHECK(mpl::opt::getInt("z") == 7);
  mpl::opt::set("z", 99);
  CHECK(mpl::opt::getInt("z") == 99);
  CHECK(mpl::opt::get("zeta") == "99");   // accessibile anche col long key
  // senza argomenti e senza opzioni obbligatorie restano i valori correnti
  const char * noArgs[] = { "test_mpl" };
  mpl::opt::init(1, noArgs);
  CHECK(mpl::opt::getInt("z") == 99);
  // init() registra da sola l'opzione di aiuto (isDefined esce se non esiste)
  CHECK(!mpl::opt::isDefined("help") && !mpl::opt::isDefined("h"));
  // parsing di una riga di comando
  const char * argv[] = { "test_mpl", "-z", "5" };
  mpl::opt::init(3, argv);
  CHECK(mpl::opt::getInt("z") == 5);
  // un valore uguale al nome di un'altra opzione resta un valore
  mpl::opt::add("y yota", "una stringa", mpl::opt::HAVE_ARGUMENT, mpl::opt::NO_MANDATORY);
  const char * argvName[] = { "test_mpl", "-y", "zeta" };
  mpl::opt::init(3, argvName);
  CHECK(mpl::opt::get("yota") == "zeta");
  // dump: un argomento vuoto o con spazi resta tra virgolette
  mpl::opt::add("e empty", "una stringa", mpl::opt::HAVE_ARGUMENT, mpl::opt::NO_MANDATORY);
  mpl::opt::add("s spaces", "una stringa", mpl::opt::HAVE_ARGUMENT, mpl::opt::NO_MANDATORY);
  mpl::opt::add("d default", "un intero", mpl::opt::HAVE_ARGUMENT, mpl::opt::NO_MANDATORY, "3");
  const char * argvDump[] = { "test_mpl", "-e", "", "-s", "a b" };
  mpl::opt::init(5, argvDump);
  FILE * f = mpl::io::open(tmpPath("dump.txt"), "w");
  mpl::opt::dump(f);
  mpl::io::close(f);
  std::string line;
  f = mpl::io::open(tmpPath("dump.txt"), "r");
  CHECK(mpl::io::readLine(f, line));
  mpl::io::close(f);
  CHECK(line.find("-e \"\" -s \"a b\" ") != std::string::npos);
  CHECK(line.compare(0, 2, "# ") == 0 && line.find("-d 3 ") != std::string::npos);
}

static void test_bimap() {
  mpl::bimap<int, std::string> bm;
  bm.insert(1, "uno");
  bm.insert(2, "due");
  CHECK(bm.size() == 2);
  CHECK(bm.find_right(1).value_or("") == "uno");
  CHECK(bm.find_left("due").value_or(0) == 2);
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
  // byDistance: solo (1,0,0) e' entro 1.5 da (0,0,0) (il punto stesso e' escluso)
  auto nn = mpl::neighbors::byDistance(pts, pts, 1.5, 10);
  CHECK(nn.size() == 3);
  CHECK(nn[0].size() == 1 && nn[1].size() == 1 && nn[2].empty());
  // metric: vicini entro un raggio
  auto m = mpl::neighbors::metric(cv::Point3d(0,0,0), pts, 2.0);
  CHECK(m.size() == 1 && near(m[0].x, 1.0));
  // topological: i primi N per distanza, in ordine
  auto t = mpl::neighbors::topological(cv::Point3d(0,0,0), pts, 2);
  CHECK(t.size() == 2 && near(t[0].x, 1.0) && near(t[1].x, 5.0));
  // N maggiore dei punti disponibili: restituisce quelli che ci sono
  auto all = mpl::neighbors::topological(cv::Point3d(0.1,0,0), pts, 10);
  CHECK(all.size() == 3 && near(all[0].x, 0.0) && near(all[1].x, 1.0) && near(all[2].x, 5.0));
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

// gnuplot non ha un risultato da confrontare: il test e' arrivare in fondo
static void test_gnuplot() {
  // i metodi su un oggetto non inizializzato non devono fare nulla
  mpl::gnuplot g0;
  g0.setTitle("titolo");
  g0.setGrid();
  g0.add(1.0, 2.0);
  g0.open();
  g0.close();
  g0.save(tmpPath("mai_scritto.png"));
  CHECK(!mpl::io::exists(tmpPath("mai_scritto.png")));
  // pipe reale verso gnuplot, senza finestra; saltato se il programma manca
  if(system("which gnuplot >/dev/null 2>&1") != 0) return;
  mpl::gnuplot g;
  g.init(false);
  g.sendLine("set term dumb");
  g.sendLine("set output '/dev/null'");
  g.setTitle("smoke");
  std::vector<cv::Point2d> pts;
  pts.reserve(32);
  for(int i=0; i<32; ++i) pts.push_back(cv::Point2d(i*0.2, std::sin(i*0.2)));
  g.plot(pts);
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
  // solveCubic con una radice nulla: x^3 - x = x(x-1)(x+1), coeff ascendenti
  std::vector<double> sol3;
  mpl::math::solveCubic({0, -1, 0, 1}, sol3);
  CHECK(sol3.size() == 3);
  std::sort(sol3.begin(), sol3.end());
  CHECK(near(sol3[0], -1.0, 1e-6) && near(sol3[1], 0.0, 1e-6) && near(sol3[2], 1.0, 1e-6));
  // eigen su matrice PSD diag(4,1): autovalori crescenti 1,4
  mpl::Mat A(2,2); A(0,0) = 4; A(0,1) = 0; A(1,0) = 0; A(1,1) = 1;
  mpl::Vec ev; mpl::Mat evec;
  mpl::math::eigen(A, ev, evec);
  CHECK(near(ev(0), 1.0, 1e-9) && near(ev(1), 4.0, 1e-9));
  // matrice simmetrica con un autovalore negativo: [[1,2],[2,1]] -> -1 e 3,
  // con il segno; ogni riga di evec e' un autovettore (A*v = lambda*v)
  mpl::Mat Asym(2,2); Asym(0,0) = 1; Asym(0,1) = 2; Asym(1,0) = 2; Asym(1,1) = 1;
  mpl::math::eigen(Asym, ev, evec);
  CHECK(near(ev(0), -1.0, 1e-9) && near(ev(1), 3.0, 1e-9));
  for(int i=0; i<2; ++i) {
    cv::Mat v = cv::Mat(evec.row(i)).t();
    CHECK(cv::norm(cv::Mat(Asym) * v - ev(i) * v) < 1e-9);
    CHECK(near(cv::norm(v), 1.0, 1e-9));
  }
  // svd: diag(2,3) -> valori singolari 3,2 e ricomposizione U*D*V = A
  cv::Mat B = cv::Mat_<double>({2,2}, {2,0, 0,3});
  cv::Mat W, U, V;
  mpl::math::svd(B, W, U, V, cv::SVD::FULL_UV);
  CHECK(near(W.at<double>(0), 3.0, 1e-9) && near(W.at<double>(1), 2.0, 1e-9));
  cv::Mat D = cv::Mat::zeros(2,2,CV_64F); D.at<double>(0,0)=W.at<double>(0); D.at<double>(1,1)=W.at<double>(1);
  CHECK(cv::norm(U * D * V - B) < 1e-9);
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
  // gaussiana standard in 0: 1/sqrt(2 pi)
  CHECK(near(mpl::statistic::normal_pdf(0, 0, 1), 1.0/std::sqrt(2*M_PI), 1e-9));
  // gaussiana 2D: al centro vale 1/(2 pi sqrt(det)), con covarianza CV_64F e CV_32F
  cv::Mat cov64 = cv::Mat_<double>({2,2}, {2.0, 0.3, 0.3, 1.0});
  double expected = 1.0 / (2.0 * M_PI * std::sqrt(cv::determinant(cov64)));
  cv::Point2d mu(1.0, -2.0);
  CHECK(near(mpl::statistic::multivariate_normal_pdf(mu, mu, cov64), expected, 1e-12));
  cv::Mat cov32; cov64.convertTo(cov32, CV_32F);
  CHECK(near(mpl::statistic::multivariate_normal_pdf(mu, mu, cov32), expected, 1e-6));
  // a un passo dal centro lungo x: exp(-0.5 * inv(cov)(0,0)) volte il massimo
  double ratio = std::exp(-0.5 * 1.0 / cv::determinant(cov64));
  CHECK(near(mpl::statistic::multivariate_normal_pdf(cv::Point2d(2.0,-2.0), mu, cov64), expected * ratio, 1e-12));
}

static void test_histogram() {
  // histo_t: 11 bin su [0,1]
  mpl::statistic::histo_t h;
  h.add(1.0); h.add(0.95); h.add(0.05);
  CHECK(h.histo[0] == 1);    // bin 100%
  CHECK(h.histo[1] == 1);    // bin (0.9,1.0)
  CHECK(h.histo[10] == 1);   // bin [0,0.1]
  // histoInt_t: valori 1..6 (il 6 due volte) in 3 bin da due valori ciascuno
  mpl::statistic::histoInt_t hi;
  for(int v : {1,2,3,4,5,6,6}) hi.add(v);
  hi.binning(3, 1);
  CHECK(hi.histo.size() == 3);
  CHECK(hi.histo[0].rangeMin == 1 && hi.histo[0].rangeMax == 2 && hi.histo[0].counter == 2);
  CHECK(hi.histo[2].rangeMin == 5 && hi.histo[2].rangeMax == 6 && hi.histo[2].counter == 3);
  CHECK(near(hi.histo[2].counterPer, 3.0/7.0) && near(hi.histo[2].rangePer, 5.5));
}

static void test_distance() {
  // triangolo 3-4-5: media delle 3 distanze = 4, minima = 3
  std::vector<cv::Point2d> tri = { {0,0}, {3,0}, {3,4} };
  CHECK(near(mpl::distance::distanceAvg(tri), 4.0));
  CHECK(near(mpl::distance::distanceMin(tri), 3.0));
  // fromLine: retta x=0 (1,0,0), punto (5,2) -> distanza 5
  CHECK(near(mpl::distance::fromLine(cv::Point2d(5,2), cv::Vec3d(1,0,0)), 5.0));
  // minDist tra due contorni: la coppia piu' vicina e' (1,0)-(4,4)
  std::vector<cv::Point2d> cA = {{0,0}, {1,0}}, cB = {{9,9}, {4,4}};
  cv::Point2d pa, pb;
  CHECK(near(mpl::distance::minDist(cA, cB, pa, pb), 5.0));
  CHECK(near(pa.x, 1.0) && near(pb.x, 4.0));
  // fromPlane: punto omogeneo (0,0,2), piano z=0 -> distanza 2
  mpl::vision::point4d_t p{0,0,2,1};
  double coeff[4] = {0,0,1,0};
  CHECK(near(mpl::distance::fromPlane<mpl::vision::point4d_t,double>(p, coeff), 2.0));
  // piano non normalizzato e w != 1: (0,0,4,2) e' il punto (0,0,2), piano 3z - 3 = 0 -> distanza 1
  mpl::vision::point4d_t pw{0,0,4,2};
  double scaled[4] = {0,0,3,-3};
  CHECK(near(mpl::distance::fromPlane<mpl::vision::point4d_t,double>(pw, scaled), 1.0));
  // punto all'infinito (w == 0): distanza infinita
  mpl::vision::point4d_t pInf{1,0,0,0};
  CHECK(std::isinf(mpl::distance::fromPlane<mpl::vision::point4d_t,double>(pInf, coeff)));
  // medianFirstNNDistance: punti a passo 1 su una riga -> 1
  std::vector<cv::Point2d> row = { {0,0},{1,0},{2,0},{3,0} };
  CHECK(near(mpl::distance::medianFirstNNDistance(row), 1.0));
}

static void test_fit() {
  // linear: y = 2x + 1, errore nullo
  std::vector<cv::Point2d> pts = { {0,1}, {1,3}, {2,5}, {3,7} };
  cv::Vec2d c;
  CHECK(mpl::fit::linear(pts, c) < 1e-12);
  CHECK(near(c[0], 2.0, 1e-9) && near(c[1], 1.0, 1e-9));
  // linear su due vettori x, y
  cv::Vec2d c2;
  mpl::fit::linear(std::vector<double>{0,1,2,3}, std::vector<double>{1,3,5,7}, c2);
  CHECK(near(c2[0], 2.0, 1e-9) && near(c2[1], 1.0, 1e-9));
  // parabola: y = x^2
  std::vector<cv::Point2d> par = { {-2,4}, {-1,1}, {0,0}, {1,1}, {2,4} };
  cv::Vec3d cp;
  mpl::fit::parabola(par, cp);
  CHECK(near(cp[0], 1.0, 1e-6) && near(cp[1], 0.0, 1e-6) && near(cp[2], 0.0, 1e-6));
  // orear (errori su x e y): retta esatta y = 2x + 1 con sigma costanti
  std::vector<cv::Point2d> line, sg;
  for(int i=0; i<10; ++i){
    line.push_back(cv::Point2d(i, 2.0*i + 1.0));
    sg.push_back(cv::Point2d(0.1, 0.1));
  }
  cv::Vec2d co(0.0, 0.0);
  double energy = 0;
  double err = mpl::fit::orear(line, sg, co, energy);
  CHECK(near(co[0], 2.0, 1e-9) && near(co[1], 1.0, 1e-9));
  CHECK(err >= 0.0 && err < 1e-12);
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

// applica una matrice 3x3 a un vettore
static cv::Point3d apply(const cv::Mat & R, const cv::Point3d & v) {
  cv::Mat r = R * cv::Mat_<double>({3,1}, {v.x, v.y, v.z});
  return cv::Point3d(r.at<double>(0), r.at<double>(1), r.at<double>(2));
}

static void test_geometry() {
  // rotazioni di 90 gradi attorno a un asse: x->y attorno a z, y->z attorno a x, z->x attorno a y
  CHECK(cv::norm(apply(mpl::geometry::computeRotationalMatrixInZ(CV_PI/2), {1,0,0}) - cv::Point3d(0,1,0)) < 1e-12);
  CHECK(cv::norm(apply(mpl::geometry::computeRotationalMatrixInX(CV_PI/2), {0,1,0}) - cv::Point3d(0,0,1)) < 1e-12);
  CHECK(cv::norm(apply(mpl::geometry::computeRotationalMatrixInY(CV_PI/2), {0,0,1}) - cv::Point3d(1,0,0)) < 1e-12);
  // rotazione da tre angoli: con un solo angolo coincide con quella per asse, ed e' ortogonale
  cv::Mat R = mpl::geometry::computeRotationalMatrix(0.0, 0.3, 0.0);
  CHECK(cv::norm(R - mpl::geometry::computeRotationalMatrixInY(0.3)) < 1e-12);
  cv::Mat R3 = mpl::geometry::computeRotationalMatrix(0.1, 0.3, -0.2);
  CHECK(near(cv::determinant(R3), 1.0, 1e-9));
  CHECK(cv::norm(R3 * R3.t() - cv::Mat::eye(3,3,CV_64F)) < 1e-9);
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
  // dotAngle (coseno dell'angolo): ortogonali -> 0, paralleli -> 1
  CHECK(std::abs(mpl::geometry::dotAngle(cv::Point3f(1,0,0), cv::Point3f(0,1,0))) < 1e-6);
  CHECK(near(mpl::geometry::dotAngle(cv::Point3f(2,0,0), cv::Point3f(3,0,0)), 1.0, 1e-6));
  // getTranslationFromSphericalAngle(d=1, delta=0, eps=0) -> (1,0,0)
  cv::Mat T = mpl::geometry::getTranslationFromSphericalAngle(1.0, 0.0, 0.0);
  CHECK(near(T.at<double>(0),1.0,1e-9) && near(T.at<double>(1),0.0,1e-9) && near(T.at<double>(2),0.0,1e-9));
  // getAxes: rotazione attorno a z -> asse (0,0,1) a meno del segno
  cv::Mat axes;
  mpl::geometry::getAxes(mpl::geometry::computeRotationalMatrixInZ(0.5), axes);
  CHECK(near(std::abs(axes.at<double>(2)), 1.0, 1e-6));
  // applyRTS3D: traslazione pura (R=I, T=(1,2,3), S=1) su un punto
  std::vector<cv::Point3d> moved = { {0,0,0} };
  cv::Mat I = cv::Mat::eye(3,3,CV_64F), Tt = cv::Mat_<double>({3,1}, {1,2,3});
  mpl::geometry::applyRTS3D(moved, cv::Point3d(0,0,0), I, Tt, 1.0);
  CHECK(near(moved[0].x,1) && near(moved[0].y,2) && near(moved[0].z,3));
}

static void test_kabsch() {
  // Q = s * Rz * P + t con rotazione, scala e traslazione note
  cv::RNG rng(42);
  const int n = 50;
  cv::Mat P(3, n, CV_64F);
  for(int i=0; i<n; i++) for(int d=0; d<3; d++) P.at<double>(d,i) = rng.uniform(-10.0, 10.0);
  cv::Mat Rz = mpl::geometry::computeRotationalMatrixInZ(CV_PI/5);
  const double s = 2.0;
  cv::Mat t = cv::Mat_<double>({3,1}, {0.5, -1.0, 3.0});
  cv::Mat Q = s * (Rz * P) + cv::repeat(t, 1, n);
  // con la scala
  cv::Mat R, T;
  double S = 0.0;
  mpl::kabsch::solve(P, Q, R, T, &S);
  CHECK(cv::norm(R - Rz) < 1e-9);
  CHECK(near(S, s, 1e-9));
  // T e' lo spostamento del baricentro: Q = S * R * (P - p0) + p0 + T
  cv::Mat p0; cv::reduce(P, p0, 1, cv::REDUCE_AVG);
  cv::Mat back = S * (R * (P - cv::repeat(p0, 1, n))) + cv::repeat(p0 + T, 1, n);
  CHECK(cv::norm(back - Q) < 1e-9);
  // senza la scala: sola rotazione e traslazione
  cv::Mat Q1 = Rz * P + cv::repeat(t, 1, n);
  cv::Mat R1, T1;
  mpl::kabsch::solve(P, Q1, R1, T1);
  CHECK(cv::norm(R1 - Rz) < 1e-9);
  cv::Mat back1 = R1 * (P - cv::repeat(p0, 1, n)) + cv::repeat(p0 + T1, 1, n);
  CHECK(cv::norm(back1 - Q1) < 1e-9);
}

static void test_quaternion() {
  // il costruttore di default e' il quaternione identita', che e' normalizzato
  mpl::geometry::quaternion_t q0;
  CHECK(near(q0.w, 1.0) && near(q0.x, 0.0) && near(q0.y, 0.0) && near(q0.z, 0.0));
  CHECK(!q0.check());   // check() e' true se NON normalizzato
  CHECK(mpl::geometry::quaternion_t(2.0, 0.0, 0.0, 0.0).check());
  // quaternione identita' -> matrice identita'
  double m[3][3];
  q0.getRotationMatrix(m);
  for(int i=0; i<3; ++i) for(int j=0; j<3; ++j) CHECK(near(m[i][j], i == j ? 1.0 : 0.0));
  // 90 gradi attorno a z: (w,x,y,z) = (cos 45, 0, 0, sin 45). La matrice e'
  // nella convenzione "cambio di riferimento", cioe' la trasposta della
  // rotazione del vettore: m[0][1] = +1, m[1][0] = -1
  const double h = std::sqrt(0.5);
  mpl::geometry::quaternion_t qz(h, 0.0, 0.0, h);
  qz.getRotationMatrix(m);
  CHECK(near(m[0][0], 0.0) && near(m[1][1], 0.0) && near(m[2][2], 1.0));
  CHECK(near(m[0][1], 1.0) && near(m[1][0], -1.0));
  CHECK(near(m[0][2], 0.0) && near(m[2][0], 0.0) && near(m[1][2], 0.0) && near(m[2][1], 0.0));
}

static void test_hull() {
  // 4 vertici del quadrato + 1 punto interno -> i 4 vertici, in senso antiorario
  std::vector<cv::Point2f> pts = { {2,2}, {1,1}, {0,0}, {0,2}, {2,0} };
  auto h = mpl::geometry::hull(pts);
  CHECK(h.size() == 4);
  CHECK(h[0] == cv::Point2f(0,0) && h[1] == cv::Point2f(2,0) && h[2] == cv::Point2f(2,2) && h[3] == cv::Point2f(0,2));
}

static void test_alphaShape() {
  // griglia 5x5 a cui manca il quadrato in alto a destra: una "L" con
  // l'angolo rientrante in (2,2). Il contorno e' chiuso: il primo punto e'
  // ripetuto in fondo.
  std::vector<cv::Point2f> pts;
  for(int y=0;y<5;y++) for(int x=0;x<5;x++) if(x < 3 || y < 3) pts.emplace_back((float)x, (float)y);
  auto has = [](const std::vector<cv::Point2f> & c, float x, float y) { return std::find(c.begin(), c.end(), cv::Point2f(x,y)) != c.end(); };
  // alpha = 1 tiene solo i triangoli piccoli: il contorno segue la L passando
  // per (2,3) e (3,2); 15 punti di bordo, (2,2) e (1,1) sono interni
  auto tight = mpl::geometry::alphaShape(pts, 1.0);
  CHECK(tight.size() == 16 && tight.front() == tight.back());
  CHECK(has(tight, 2, 3) && has(tight, 3, 2));
  CHECK(!has(tight, 2, 2) && !has(tight, 1, 1));
  // alpha grande: inviluppo convesso, il lato (4,2)-(2,4) salta la rientranza
  auto loose = mpl::geometry::alphaShape(pts, 50.0);
  CHECK(loose.size() == 14 && loose.front() == loose.back());
  CHECK(!has(loose, 2, 3) && !has(loose, 3, 2));
}

static void test_mvee() {
  // punti sul bordo di un'ellisse 3x1 ruotata di 30 gradi e centrata in (5,-2)
  const int n = 100;
  const double phi = CV_PI/6;
  cv::Mat pts(2, n, CV_64F);
  for(int i=0; i<n; i++){
    double a = 2*CV_PI*i/n;
    double ex = 3.0*std::cos(a), ey = 1.0*std::sin(a);
    pts.at<double>(0,i) = 5.0 + ex*std::cos(phi) - ey*std::sin(phi);
    pts.at<double>(1,i) = -2.0 + ex*std::sin(phi) + ey*std::cos(phi);
  }
  cv::Mat center, rot, rad;
  const double excess = mpl::mvee::fit(pts, center, rot, rad);
  // lo scarto restituito rispetta la tolleranza di default
  CHECK(excess <= 1.0e-3);
  CHECK(near(center.at<double>(0), 5.0, 1e-2) && near(center.at<double>(1), -2.0, 1e-2));
  double r0 = rad.at<double>(0), r1 = rad.at<double>(1);
  if(r0 < r1) std::swap(r0, r1);
  CHECK(near(r0, 3.0, 5e-2) && near(r1, 1.0, 5e-2));
  // tutti i punti stanno nell'ellissoide, a meno della tolleranza: nel
  // riferimento degli assi (x/r0)^2 + (y/r1)^2 <= 1 + eps
  bool inside = true;
  for(int i=0; i<n; i++){
    cv::Mat local = rot.t() * (pts.col(i) - center);
    double sum = 0;
    for(int k=0; k<2; ++k) { double c = local.at<double>(k) / rad.at<double>(k); sum += c*c; }
    if(sum > 1.0 + 2.0e-3) inside = false;
  }
  CHECK(inside);
}

// vero se i due cluster sono {0,1,2} e {3,4,5}, in qualunque ordine
static bool twoGroups(std::vector<std::vector<std::size_t>> c) {
  if(c.size() != 2) return false;
  for(auto & g : c) std::sort(g.begin(), g.end());
  std::sort(c.begin(), c.end());
  return c[0] == std::vector<std::size_t>{0,1,2} && c[1] == std::vector<std::size_t>{3,4,5};
}

static void test_clustering() {
  // due gruppi ben separati di tre punti
  std::vector<cv::Point2d> data = { {0,0},{0.1,0},{0,0.1}, {10,10},{10.1,10},{10,10.1} };
  std::vector<std::vector<std::size_t>> clusters;
  mpl::clustering::connectedComponents(data, 0.5, clusters);
  CHECK(twoGroups(clusters));
  // dbscan: gli stessi due gruppi, nessun punto di rumore
  auto noise = mpl::clustering::dbscan(data, 0.5, 2, clusters);
  CHECK(twoGroups(clusters) && noise.empty());
  // kmeans (Mat CV_32F, una riga per punto)
  cv::Mat pk(6, 2, CV_32F);
  for(int i=0;i<6;i++){ pk.at<float>(i,0)=(float)data[(size_t)i].x; pk.at<float>(i,1)=(float)data[(size_t)i].y; }
  mpl::clustering::kmeans(pk, 2, clusters);
  CHECK(twoGroups(clusters));
}

static void test_orientation() {
  using mpl::geometry::orientation::computationMethod;
  // rettangolo 60x10 orizzontale, lontano dall'origine: centro, assi e angolo 0
  std::vector<cv::Point> contour = { {200,150},{260,150},{260,160},{200,160},{200,150} };
  auto o = mpl::geometry::orientation::get(contour, computationMethod::MOMENTS);
  CHECK(near(o.center.x, 230.0, 2.0) && near(o.center.y, 155.0, 2.0));
  CHECK(near(o.majorLength, 60.0, 1e-6) && near(o.minorLength, 10.0, 1e-6));
  CHECK(std::min(o.angleDeg, 180.0 - o.angleDeg) < 1.0);
  // lo stesso rettangolo in verticale: angolo 90
  std::vector<cv::Point> vertical = { {200,150},{210,150},{210,210},{200,210},{200,150} };
  auto v = mpl::geometry::orientation::get(vertical, computationMethod::MOMENTS);
  CHECK(near(v.angleDeg, 90.0, 1.0));
  CHECK(near(v.majorLength, o.majorLength, 1e-6));
  // metodo PCA: lavora sui punti dati, quindi i 4 vertici senza ripetizioni
  std::vector<cv::Point> corners(vertical.begin(), vertical.begin() + 4);
  auto vp = mpl::geometry::orientation::get(corners, computationMethod::PCA);
  CHECK(near(vp.center.x, 205.0, 1e-6) && near(vp.center.y, 180.0, 1e-6));
  CHECK(near(vp.angleDeg, 90.0, 1e-6));
  CHECK(near(vp.majorLength, 60.0, 1e-6) && near(vp.minorLength, 10.0, 1e-6));
  // da un'immagine binaria: rettangolo pieno verticale, con i due metodi
  cv::Mat mask = cv::Mat::zeros(300, 400, CV_8UC1);
  mask(cv::Rect(200, 150, 10, 60)) = 255;
  for(auto method : {computationMethod::MOMENTS, computationMethod::PCA}) {
    auto om = mpl::geometry::orientation::get(mask, method);
    CHECK(near(om.center.x, 204.5, 1e-6) && near(om.center.y, 179.5, 1e-6));
    CHECK(near(om.angleDeg, 90.0, 1.0));
    CHECK(om.majorLength > om.minorLength * 2.0);
  }
}

static void test_kalman() {
  // disegno su immagine NON quadrata, picco vicino alla predizione (col~x, row~y)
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
  cv::Mat K = cv::Mat_<double>({3,3}, {800,0,320, 0,800,240, 0,0,1});
  // distorsione nulla -> identita'
  std::vector<double> none(8, 0.0);
  std::vector<cv::Point2d> src = { {100,120}, {400,300} }, dst;
  mpl::vision::undistort(src, dst, K, none);
  CHECK(dst.size() == 2);
  for(size_t i=0; i<2; ++i) CHECK(std::hypot(dst[i].x-src[i].x, dst[i].y-src[i].y) < 1e-6);
  // distorsione radiale k1: distorco a mano due punti noti (xd = x (1 + k1 r^2))
  // e undistort deve restituire quelli di partenza
  std::vector<double> dist(8, 0.0);
  dist[0] = -0.1;
  std::vector<cv::Point2d> ideal = { {-0.2, 0.1}, {0.15, 0.25} }, distorted, undist;
  for(const auto & p : ideal) {
    double f = 1.0 + dist[0] * (p.x*p.x + p.y*p.y);
    distorted.push_back(cv::Point2d(800*p.x*f + 320, 800*p.y*f + 240));
  }
  mpl::vision::undistort(distorted, undist, K, dist);
  for(size_t i=0; i<2; ++i) {
    CHECK(std::hypot(undist[i].x - (800*ideal[i].x + 320), undist[i].y - (800*ideal[i].y + 240)) < 1e-3);
    CHECK(std::hypot(undist[i].x - distorted[i].x, undist[i].y - distorted[i].y) > 0.1);   // la correzione c'e'
  }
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
  // fundamentalMatrixFromEightPoints: F stimata dai punti -> residuo ~0
  cv::Mat F8; mpl::vision::fundamentalMatrixFromEightPoints(s.x1, s.x2, F8);
  F8 /= cv::norm(F8);
  CHECK(epiResidual(F8, s.x1, s.x2) < 1e-6);
  // optimalTriangulation su dati esatti -> la riproiezione con [I|0] da' x1
  cv::Mat Fl = s.F.clone();
  cv::Point3d X3;
  mpl::vision::optimalTriangulation(s.x1[0], s.x2[0], Fl, X3);
  double u = X3.x / X3.z, v = X3.y / X3.z;
  CHECK(std::hypot(u - s.x1[0].x, v - s.x1[0].y) < 1e-6);
  // getCameraCenter: il centro di P1=K[I|0] e' l'origine
  cv::Point3d c;
  mpl::vision::getCameraCenter(s.P1, c);
  CHECK(cv::norm(c) < 1e-6);
  // epipolarLine: x2 corrispondente giace sulla epipolare di x1
  cv::Vec3d line = mpl::vision::epipolarLine(s.x1[0], s.F);
  double onLine = line[0]*s.x2[0].x + line[1]*s.x2[0].y + line[2];
  CHECK(std::abs(onLine) < 1e-6);
  // alignment: 3 punti allineati -> 0
  CHECK(mpl::vision::alignment(cv::Point2d(0,0), cv::Point2d(1,1), cv::Point2d(2,2)) < 1e-9);
  CHECK(mpl::vision::alignment(cv::Point2d(0,0), cv::Point2d(1,0), cv::Point2d(0,1)) > 0.1);
  // isOnConic: 6 punti sul cerchio unitario -> ~0; spostandone uno no
  std::vector<cv::Point2d> conic;
  for(int i=0;i<6;i++){ double a = 2*CV_PI*i/6 + 0.3*i*i; conic.emplace_back(std::cos(a), std::sin(a)); }
  CHECK(mpl::vision::isOnConic(conic) < 1e-6);
  conic[0] *= 1.5;
  CHECK(mpl::vision::isOnConic(conic) > 1e-3);
  // pseudoInverse: M (2x3) rango pieno -> M * pinv(M) = I(2x2)
  cv::Mat M = cv::Mat_<double>({2,3}, {1,0,1, 0,1,1});
  cv::Mat pinv = mpl::vision::pseudoInverse(M);
  CHECK(cv::norm(M * pinv - cv::Mat::eye(2,2,CV_64F)) < 1e-9);
  // piu' righe che colonne -> pinv(M) * M = I(2x2)
  cv::Mat tall = M.t();
  CHECK(cv::norm(mpl::vision::pseudoInverse(tall) * tall - cv::Mat::eye(2,2,CV_64F)) < 1e-9);
  // righe dipendenti -> M * pinv(M) * M = M
  cv::Mat dep = cv::Mat_<double>({2,3}, {1,2,3, 2,4,6});
  CHECK(cv::norm(dep * mpl::vision::pseudoInverse(dep) * dep - dep) < 1e-9);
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
  // K e R da matrice; K e' un ritaglio di una matrice piu' grande
  cv::Mat big = cv::Mat::zeros(5, 6, CV_64F);
  cam.K.copyTo(big(cv::Rect(1, 1, 3, 3)));
  mpl::vision::camera_t cam3;
  cam3.setCameraMatrix(big(cv::Rect(1, 1, 3, 3)), 1000, 800, 1e-5);
  cam3.setRotationalMatrix(cam.getRotationalMatrix());
  cam3.setTranslation(0.5, -1.0, 10.0);
  CHECK(near(cam3.focalLength.x, 0.05, 1e-12) && near(cam3.focalLength.y, 0.05, 1e-12));
  CHECK(cv::norm(cam.R - cam3.R) < 1e-9);
  CHECK(cv::norm(cam.P, cam3.P, cv::NORM_INF) < 1e-6);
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
  test_gnuplot();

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

  std::string rm = "rm -rf " + g_tmpDir;
  if(system(rm.c_str()) != 0) fprintf(stderr, "warning: could not remove %s\n", g_tmpDir.c_str());

  printf("ALL %d CHECKS PASSED\n", checks);
  return 0;

}
