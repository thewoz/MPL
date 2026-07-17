# MPL – TODO & Known Issues

Elenco dei lavori aperti e dei limiti noti della libreria.
Gli ID FIX-xxx si riferiscono alla revisione di luglio 2026.

## Known issues

- **`math::eigen()` perde il segno degli autovalori.** È basata su SVD: restituisce i
  **valori assoluti** degli autovalori (ordinati in modo crescente) e controlla solo
  che la matrice sia quadrata. È corretta **solo per matrici simmetriche semidefinite
  positive** (es. covarianza, AᵀA); per matrici simmetriche con autovalori negativi il
  segno viene perso in silenzio. Usare `cv::eigen()` se servono autovalori con segno.
- **`mpl::Mat::resize()` / `mpl::Vec::resize()` interpolano i valori.** Su una matrice
  non vuota usano `cv::resize` (resize di *immagine*): i valori vengono interpolati,
  non riallocati. Comportamento potenzialmente voluto dai chiamanti storici
  (COBBS/LIBS): da chiarire prima di cambiarlo.
- **`quaternion_t`** usa una union con struct anonime (estensione GNU, 2 warning
  `-Wgnu-anonymous-struct` con `-Wpedantic`): accettata e documentata nell'header.
- **`stdlib exec()`** passa il comando a `system()` senza quoting: solo input fidato
  (documentato nell'header; l'utente ha scelto di non aggiungere il quoting).

## In pausa (decisione da prendere)

- **FIX-017 — Test per `vision/cameraSystem.hpp`** (priorità Media). Copertura zero.
  Verificato che nessun progetto attivo lo usa: l'unico riferimento esterno è
  `COBBS/src/old/iside.cpp` con l'include commentato e un'API vecchia incompatibile.
  Decidere se scrivere i test (round-trip reproject/reconstruct 2-3 viste,
  `loadProjectionMatrices`, `epipolarLine`) o deprecare il modulo.
- **FIX-022 — Macro globale `CAM(num)`** in `cameraSystem.hpp:44` (priorità Bassa).
  Inquina lo scope globale. Verificato: usata una sola volta, dentro lo stesso header
  (`findMatches`, funzione mai chiamata); zero usi negli altri progetti. Convertirla
  in funzione `constexpr` sarebbe sicuro.

## TODO

### Media
- **FIX-020 — `math/cplex.hpp`: rimuovere il dead code** (blocchi commentati con path
  assoluti hardcoded, `static int counter` inutilizzato — genera l'unico warning
  residuo del backend: `-Wunused-variable` a cplex.hpp:173). Rimandato su richiesta.
- **FIX-026 (nuovo, non ancora autorizzato) — `math/distance.hpp` `fromPlane()`**:
  divisione con denominatore non guardato (`sqrt(a²+b²+c²)`, zero se il piano è
  degenere) e semantica dubbia `w==0 → distanza 0`. Funzione mai chiamata: valutare
  guardia o rimozione.
- **`core/ssh.hpp` — audit di concorrenza**: thread keepalive + mutex gestiti a mano,
  membri tutti pubblici. Servirebbero ThreadSanitizer e un server SSH di test; non
  verificabile in locale.
- **`math/cplex.hpp`**: sostituire CPLEX con GUROBI.

### Bassa
- **`core/graph.hpp` / `core/params.hpp`**: valutare `std::unique_ptr` per i puntatori
  posseduti dal chiamante (oggi solo documentato come contratto: cambio di API).
- **`math/mvee.hpp` — licenza**: il codice deriva da un'implementazione di Bojan
  Nikolic; verificare la compatibilità di licenza prima di ridistribuire.
- **`MPL.xcodeproj`**: contiene ancora riferimenti ai file di `src/` eliminata
  (luglio 2026, demo migrati in `tests/test_mpl.cpp`); ripulire il progetto Xcode.
- **Storia git**: `src/curl.cpp` (eliminato) conteneva un login space-track.org con
  password mascherata; se la credenziale è reale va ruotata (resta nella storia).
- **Analisi statica**: clang-tidy e cppcheck non sono installati; la verifica attuale
  usa i warning del compilatore (-Wall -Wextra -Wpedantic -Wshadow -Wconversion:
  puliti) e ASan/UBSan sulla suite. Installarli per un secondo passaggio.
- **`stdlib is_number()`**: riconosce solo cifre (niente segno/decimali); estendere o
  documentare.
