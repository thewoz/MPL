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

`make clean` rimuove i binari e la dir di build.

Gli altri controlli:

| comando | cosa fa |
|---|---|
| `make test_asan` | la stessa suite sotto AddressSanitizer + UBSan (`detect_leaks=0`: su macOS LeakSanitizer non è supportato) |
| `make check-backends` | **sola compilazione** (nessun link, nessuna esecuzione) dei backend opzionali curl, ssh, fits |
| `make check-solvers` | confronto fra `math/cplex.hpp` e `math/gurobi.hpp` sugli stessi problemi (servono CPLEX e Gurobi) |
| `make check-no-opencv` | compila ed esegue `tests/test_no_opencv.cpp` **senza** gli header di OpenCV: verifica che i moduli indipendenti (tutto `core/` tranne `fits`, più `angles`, `histogram`, `hull`, `lagrange`, `quaternion`, `rk4`, `point4d`) restino tali |
| `make lint` | analisi statica: `cppcheck` su ogni header e `clang-tidy` (controlli in `.clang-tidy`) attraverso il programma di test e l'esempio `src/main.cpp`, con i backend curl, ssh, fits attivi; qualunque segnalazione è un errore |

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
  MVEE di un'ellisse nota ne ritrova centro e semiassi; una F soddisfa x2ᵀ F x1 ≈ 0.

Poiché MPL segnala gli errori con `fprintf(stderr) + abort()`, i **cammini di
errore intenzionale** (input vuoti, dimensioni sbagliate, ...) non sono
testabili in-process e non sono coperti.

## Copertura per modulo

C'è un test per modulo (`test_<modulo>()`), che ne prova le funzioni una per
una. Non ci sono test legati a una singola correzione: un caso limite che in
passato ha dato un bug sta nel test della funzione a cui appartiene.

### core
| funzione | come è testata |
|---|---|
| `parse`, `itoa`, `isEqual`, `normalize`, `toInt`, `toDouble` (stdlib) | output noto, stringhe che non sono numeri |
| `intersection`, `difference`, `equal` (stdlib) | insiemi {1,2,3,4} e {3,4,5}: conteggi e contenuto |
| `io::basename/dirname/extension/name/isToSkip/subdirName` | output noto su path fissi, compresi path senza cartella e stringa vuota |
| `io::open/close/exists/isFile/isDirectory/dirmk/ls/subdir/remove/openTempFile` | file e cartelle temporanei; `%` nel nome di una cartella |
| `io::expandPath` | `.` `..` e barre in più, percorso relativo, `~` |
| `io::readLine` | righe più lunghe del blocco di lettura, ultima riga senza a capo |
| `io::cp`, `io::areFilesEqual` | copia identica, con altro nome, sovrascrittura |
| `loader::load/minmax` | conta righe e somma una colonna; lista di colonne con spazio in coda |
| `configure` (getInt/Real/Bool/String/Range/List/isDefined/isEqual/haveKey/getParam/addKey/init) | chiave→valore noto; file con spazi, chiave vuota e valore vuoto |
| `opt::add/set/getInt/get/init` | valore di default, set/get, riga di comando vuota e con argomenti, opzione di aiuto registrata da `init`, valore uguale al nome di un'opzione |
| `opt::dump` | argomenti vuoti e con spazi tra virgolette, opzioni lasciate al default |
| `bimap` (insert/find/contains/erase/size) | inserimenti noti |
| `range_t` (in/length) | intervallo noto |
| `neighbors::byDistance/metric/topological` | vicini noti e in ordine; numero richiesto maggiore dei punti disponibili |
| `profile` (start/done/elapsed/memoryPeakGB) + `timer_t` | solo esecuzione: durate ≥0, memoria >0 |
| `gnuplot` | solo esecuzione: oggetto non inizializzato, poi pipe reale senza finestra (saltato se `gnuplot` manca) |

### math
| funzione | come è testata |
|---|---|
| `math::combinations/polySolve/solveCubic/eigen/svd` | conteggi, radici e valori singolari noti; ricomposizione U·D·V |
| `Mat/Vec/Mat3` (matrix) | accesso agli elementi, determinante |
| `statistic::avg/median/stat_t/normal_pdf/multivariate_normal_pdf` | media, deviazione e PDF note (al centro `1/(2π√det)`, e a un passo dal centro), covarianza CV_64F e CV_32F |
| `histo_t`, `histoInt_t` (histogram) | bin, estremi, conteggi e percentuali noti |
| `distance::distanceAvg/distanceMin/fromLine/fromPlane/minDist/medianFirstNNDistance` | distanze note; per `minDist` anche la coppia di punti |
| `fit::linear` (due forme) `/parabola/orear` | rette e parabole esatte |
| `angles::radians/degrees` | conversioni note |
| `lagrange`, `cubicspline` | interpolano x² / x³ esatti |
| `integration::rk4` | un passo dell'oscillatore armonico vs cos |
| `geometry`: `computeRotationalMatrixInX/Y/Z` | rotazione di 90° di un asse sull'altro (verso compreso) |
| `geometry`: `computeRotationalMatrix`, `barycenter`, `intersection`, `isInside`, `minDistLines`, `dotAngle`, `getTranslationFromSphericalAngle`, `getAxes`, `applyRTS3D` | confronto con la rotazione per asse, ortogonalità, risultati noti |
| `kabsch::solve` | recupera rotazione, scala e traslazione note: ricostruisce Q da P |
| `quaternion_t` | costruttore di default, `check()`, matrice dell'identità e di una rotazione di 90° attorno a z |
| `hull` | i 4 vertici del quadrato, in ordine antiorario |
| `alphaShape` | griglia a "L": contorno stretto (alpha piccolo) e inviluppo convesso (alpha grande) |
| `mvee::fit` | ellisse 3×1 ruotata e spostata → centro e semiassi |
| `clustering::connectedComponents/dbscan/kmeans` | due gruppi separati: composizione esatta dei cluster |
| `orientation::get` | rettangolo 60×10 orizzontale e verticale, da contorno e da immagine, metodi MOMENTS e PCA: centro, assi, angolo |
| `kalman_t::drawPrediction` | immagine non quadrata: il picco è vicino alla predizione |

### vision
| funzione | come è testata |
|---|---|
| `convert::homogeneous` | 2D→3D noto |
| `reproject` + `reconstruct` | round-trip proiezione/triangolazione |
| `undistort` | distorsione nulla = identità; distorsione radiale applicata a mano e poi rimossa |
| `normalization::isotropic` | distanza media = √2 |
| `fundamentalFromProjections`, `fundamentalMatrixFromEightPoints` | residuo epipolare ≈0 |
| `optimalTriangulation` | la riproiezione con [I\|0] dà x1 |
| `getCameraCenter`, `epipolarLine` | centro/epipolare noti |
| `alignment`, `isOnConic`, `pseudoInverse` | punti allineati e non, punti su una conica e non, M·M⁺ = I; anche con più righe che colonne e con righe dipendenti |
| `camera_t` (setFocalLength/setSensor/set{Rotation,Translation}/setProjectionMatrix/setCameraMatrix/setRotationalMatrix) | round-trip K,R,T ↔ P; K e R da matrice, con K ritaglio di una matrice più grande |

### Quanto sono sensibili i test

La suite è stata provata introducendo di proposito un errore alla volta negli
header (verso di una rotazione, segno della traslazione di Kabsch, coefficienti
di distorsione ignorati, criterio alpha, angolo di `orientation`, etichette di
kmeans, bin di `histoInt_t`, `difference()`, matrice del quaternione): ognuno
fa fallire almeno un `CHECK`.

## Funzioni NON testate

- **Backend opzionali** (`math/cplex.hpp`, `math/gurobi.hpp`, `core/fits.hpp`, `core/ssh.hpp`,
  `core/curl.hpp`): sono opt-in (`MPL_WITH_*`) e non vengono eseguiti;
  curl/ssh/fits hanno però la verifica di sola compilazione
  `make check-backends`. Fanno eccezione `math/cplex.hpp` e
  `math/gurobi.hpp`: `make check-solvers` li esegue sugli stessi problemi
  (copertura con ottimo unico, vincoli "soft", problema senza soluzione, file
  di log, 50 problemi casuali) e ne confronta i risultati; servono CPLEX e
  Gurobi installati.
- **Serve I/O o processo esterno**: `gnuplot::save` (il resto della classe ha
  uno smoke reale headless), `ssh_t` (serve un server SSH), `fits::solveField` (serve astrometry.net + un FITS
  reale), `curl::get` (serve rete).
- **Serve struttura/derivazione**: `graph_t` (funziona solo per derivazione),
  `log` (output su stdout/file, non asseribile numericamente),
  `algorithm_t` (classe base astratta), `multifit` (richiede callback f/df).
- **Senza test, per ora**: `cameraSystem_t`, `params_t`, `clustering::gmm`,
  `Mat4`.
- **Solo cammini di errore**: qualunque funzione i cui unici comportamenti
  osservabili siano gli `abort()` su input invalido.

Tutto ciò che è incluso da `<mpl/mpl.hpp>` viene comunque **compilato** dal
test, quindi errori di sintassi/istanziazione dei template vengono comunque
intercettati anche per le funzioni non coperte da un `CHECK` numerico.

## Note

- `math::solveCubic`, `math::polySolve` e `math::polySolveAll` usano tutte i
  coefficienti in ordine **ascendente** (`c0 + c1 x + c2 x^2 + ...`).
