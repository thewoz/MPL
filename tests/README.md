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
| `opt::add/set/getInt/get` | valore di default e set/get (senza `init`) |
| `bimap` (insert/find/contains/erase/size) | inserimenti noti |
| `range_t` (in/length) | intervallo noto |
| `neighbors::byDistance/metric/topological` | vicini noti; **A3** (compilazione) |
| `profile` (start/done/elapsed/memoryPeakGB) + `timer_t` | durate ≥0, memoria >0 |

### math
| funzione | come è testata |
|---|---|
| `math::combinations/polySolve/solveCubic/eigen` | conteggi e radici note (eigen su PSD) |
| `Mat/Vec/Mat3` (matrix) | accesso elementi, determinante |
| `statistic::avg/median/stat_t/normal_pdf` | media/deviazione/PDF note |
| `histo_t` (histogram) | binning noto su [0,1] |
| `distance::distanceAvg/fromLine/minDist` | distanze note |
| `fit::linear/parabola` | rette/parabole esatte |
| `angles::radians/degrees` | conversioni note |
| `lagrange`, `cubicspline` | interpolano x² / x³ esatti |
| `integration::rk4` | un passo dell'oscillatore armonico vs cos |
| `geometry`: `computeRotationalMatrix(+InX/Y/Z)`, `barycenter`, `intersection`, `isInside`, `minDistLines` | det=1/ortogonalità, incroci noti |
| `kabsch::solve` | recupera una rotazione nota |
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

## Funzioni NON testate

- **Backend opzionali** (`math/cplex.hpp`, `core/fits.hpp`, `core/ssh.hpp`,
  `core/curl.hpp`): sono opt-in (`MPL_WITH_*`), richiedono librerie esterne
  non installate e sono esclusi dal test.
- **Serve I/O o processo esterno**: `gnuplot` (lancia gnuplot), `ssh_t`
  (serve un server SSH — il fix B5 è verificato a lettura),
  `fits::solveField` (serve astrometry.net + un FITS reale),
  `curl::get` (serve rete — il fix B4 è verificato a lettura).
- **Serve struttura/derivazione**: `graph_t` (funziona solo per derivazione),
  `log` (output su stdout/file, non asseribile numericamente),
  `algorithm_t` (classe base astratta), `multifit` (richiede callback f/df).
- **Solo cammini di errore**: qualunque funzione i cui unici comportamenti
  osservabili siano gli `abort()` su input invalido.

Tutto ciò che è incluso da `<mpl/mpl.hpp>` viene comunque **compilato** dal
test, quindi errori di sintassi/istanziazione dei template vengono comunque
intercettati anche per le funzioni non coperte da un `CHECK` numerico.

## Trap noti (non bug, ma attenzione)

- `math::solveCubic` usa i coefficienti in ordine **discendente**
  (convenzione `cv::solveCubic`), mentre `math::polySolve`/`polySolveAll` li
  usano in ordine **ascendente** (convenzione `cv::solvePoly`).
