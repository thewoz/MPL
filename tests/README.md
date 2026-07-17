# MPL – test suite

Smoke-test di regressione per la libreria header-only MPL.

## Come si esegue

Dalla root del repository:

```sh
make test
```

Il target compila `tests/test_mpl.cpp` contro gli header del **working-tree**
(senza bisogno di `make install`) e lancia il binario. Ogni `CHECK` fallito
stampa `file:riga` e la condizione, poi esce con codice ≠ 0: `make test`
fallisce in modo rumoroso su qualunque regressione.

`make clean` rimuove il binario e la dir di build.

I backend opzionali (curl, ssh, fits) hanno una verifica di **sola
compilazione** separata (nessun link, nessuna esecuzione):

```sh
make check-backends
```

### Nota sulla risoluzione degli include

MPL usa include annidati `<mpl/core/...>`, `<mpl/math/...>`, `<mpl/vision/...>`
anche fra un header e l'altro. A differenza di CVL (che è flat), qui lo switch
`_DEBUG_*_LIBS_` avrebbe richiesto di wrappare ~60 include in 21 header. Per
ottenere lo stesso risultato (compilare sul working-tree senza install e senza
toccare gli header) il target `test` crea `tests/.inc/mpl → include` e compila
con `-Itests/.inc`. È l'equivalente pulito della tecnica di CVL per una
struttura annidata.

## Filosofia dei test

Ogni test usa un **oracolo matematico**, cioè un input di cui è noto il
risultato:

- **input → output noto**: `distanceAvg` del triangolo 3-4-5 = 4; `radians(180)` = π.
- **round-trip / inversione**: `camera_t` K,R,T → P → decompose → stessi K,R,T;
  proietto un 3D noto e poi triangolo → ritrovo il punto.
- **confronto con riferimento**: `fundamentalMatrixFromEightPoints` vs la F
  esatta ricavata dalle matrici di proiezione.
- **invarianti/proprietà**: una matrice di rotazione ha det=1 e R·Rᵀ=I; la
  MVEE del cerchio unitario ha centro ≈0 e raggi ≈1; una F soddisfa x2ᵀ F x1 ≈ 0.

Poiché MPL segnala gli errori con `fprintf(stderr) + abort()`, i **cammini di
errore intenzionale** (input vuoti, dimensioni sbagliate, ...) non sono
testabili in-process e non sono coperti.

## Copertura per modulo

### core
| funzione | come è testata |
|---|---|
| `parse`, `itoa`, `isEqual`, `is_number`, `normalize` (stdlib) | output noto |
| `io::basename/dirname/extension/name/isToSkip` | output noto su path fissi |
| `io::open/close/exists/isFile` | scrittura+lettura su file temporaneo |
| `loader::load/minmax` + `getColsToRead` | conta righe/somma colonna; **B7** (spazio in coda) |
| `configure` (getInt/Real/Bool/String/Range/List/isDefined/isEqual/haveKey/getParam/addKey) | chiave→valore noto |
| `opt::add/set/getInt/get/init` | valore di default, set/get, parsing di argv sintetico |
| `bimap` (insert/find/contains/erase/size) | inserimenti noti |
| `range_t` (in/length) | intervallo noto |
| `neighbors::byDistance/metric/topological` | vicini noti; **A3** (compilazione) |
| `profile` (start/done/elapsed/memoryPeakGB) + `timer_t` | durate ≥0, memoria >0 |

### math
| funzione | come è testata |
|---|---|
| `math::combinations/polySolve/solveCubic/eigen` | conteggi e radici note (eigen su PSD) |
| `Mat/Vec/Mat3` (matrix) | accesso elementi, determinante |
| `statistic::avg/median/stat_t/normal_pdf/multivariate_normal_pdf` | media/deviazione/PDF note (oracolo `1/(2π√det)`) |
| `histo_t` (histogram) | binning noto su [0,1] |
| `distance::distanceAvg/fromLine/minDist` | distanze note |
| `fit::linear/parabola` | rette/parabole esatte |
| `angles::radians/degrees` | conversioni note |
| `lagrange`, `cubicspline` | interpolano x² / x³ esatti |
| `integration::rk4` | un passo dell'oscillatore armonico vs cos |
| `geometry`: `computeRotationalMatrix(+InX/Y/Z)`, `barycenter`, `intersection`, `isInside`, `minDistLines` | det=1/ortogonalità, incroci noti |
| `kabsch::solve` | recupera rotazione e scala note |
| `quaternion_t::getRotationMatrix` | quaternione identità → I |
| `hull`, `alphaShape` | numero di vertici/contorno noto |
| `mvee::fit` | cerchio unitario → centro 0, raggi 1 |
| `clustering::connectedComponents` | due gruppi separati |
| `orientation::get` | **B8** (rettangolo 60×10) |
| `kalman_t::drawPrediction` | **B9** (immagine non quadrata) |

### vision
| funzione | come è testata |
|---|---|
| `convert::homogeneous` | 2D→3D noto |
| `reproject` + `reconstruct` | round-trip proiezione/triangolazione |
| `undistort` | distorsione nulla = identità |
| `normalization::isotropic` | distanza media = √2 |
| `fundamentalFromProjections` | residuo epipolare ≈0 |
| `fundamentalMatrixFromEightPoints` | **A1** (residuo ≈0) |
| `optimalTriangulation` | **A2** (reproj tramite [I\|0] = x1) |
| `getCameraCenter`, `epipolarLine` | centro/epipolare noti |
| `camera_t` (setFocalLength/setSensor/set{Rotation,Translation}/setProjectionMatrix) | round-trip K,R,T ↔ P |

### regressioni (revisione lug 2026) e smoke migrati da src/
| test | cosa verifica |
|---|---|
| `test_neighbors_topological_bounds` | FIX-001: `topological` con `neighborsSize > N` (prima leggeva OOB) e con punto appartenente all'insieme (prima lasciava slot vuoti) |
| `test_configure_trim_regression` | FIX-009: righe di config con chiave/valore di soli spazi (prima wraparound + lettura OOB in `trimSpace`) |
| `test_quaternion_identity` | FIX-011: il ctor di default inizializza al quaternione identità (prima membri indeterminati) |
| `test_mvn_pdf` | FIX-003: oracolo `1/(2π√det)` al centro; covarianze CV_64F (prima lanciava) e CV_32F |
| `test_subdirName` | FIX-024: edge case (nessuna `/`, una sola `/`, stringa vuota) |
| `test_gnuplot_guard` | FIX-005: metodi su gnuplot non inizializzato non dereferenziano una pipe nulla |
| `test_orear` | FIX-002: retta esatta y=2x+1 con sigma costanti → coefficienti esatti |
| `test_kabsch_scale_smoke` | smoke da src/kabsch.cpp: recupero R e S noti su 2000 punti (seed fisso) |
| `test_mvee_smoke` | smoke da src/mvee.cpp: ellisse 3×1 ruotata → semiassi recuperati |
| `test_opt_init_smoke` | smoke da src/opt.cpp: `opt::init` su argv sintetico |
| `test_gnuplot_smoke` | smoke da src/gnuplot.cpp: pipe reale verso gnuplot headless (`set term dumb`); saltato se il binario manca |

## Funzioni NON testate

- **Backend opzionali** (`math/cplex.hpp`, `core/fits.hpp`, `core/ssh.hpp`,
  `core/curl.hpp`): sono opt-in (`MPL_WITH_*`) e non vengono eseguiti;
  curl/ssh/fits hanno però la verifica di sola compilazione
  `make check-backends` (cplex si compila con CPLEX Studio installato).
- **Serve I/O o processo esterno**: `gnuplot::save` (il resto della classe ha
  uno smoke reale headless), `ssh_t` (serve un server SSH — il fix B5 è
  verificato a lettura), `fits::solveField` (serve astrometry.net + un FITS
  reale), `curl::get` (serve rete — il fix B4 è verificato a lettura).
- **Serve struttura/derivazione**: `graph_t` (funziona solo per derivazione),
  `log` (output su stdout/file, non asseribile numericamente),
  `algorithm_t` (classe base astratta), `multifit` (richiede callback f/df).
- **Solo cammini di errore**: qualunque funzione i cui unici comportamenti
  osservabili siano gli `abort()` su input invalido.

Tutto ciò che è incluso da `<mpl/mpl.hpp>` viene comunque **compilato** dal
test, quindi errori di sintassi/istanziazione dei template vengono comunque
intercettati anche per le funzioni non coperte da un `CHECK` numerico.

## Note

- `math::solveCubic`, `math::polySolve` e `math::polySolveAll` usano tutte i
  coefficienti in ordine **ascendente** (`c0 + c1 x + c2 x^2 + ...`).
