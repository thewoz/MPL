# TODO e limiti noti

Solo il lavoro ancora da fare e i limiti documentati di MPL, ordinati per
priorità (Alta / Media / Bassa); le voci risolte vengono tolte. Gli ID FIX-xxx
si riferiscono alla revisione di luglio 2026.

## Limiti noti

- **`math::eigen()` perde il segno degli autovalori.** È basata su SVD:
  restituisce i **valori assoluti** degli autovalori, in ordine crescente, e
  controlla solo che la matrice sia quadrata. È corretta **solo per matrici
  simmetriche semidefinite positive** (covarianze, AᵀA); con autovalori
  negativi il segno si perde in silenzio. Se servono gli autovalori con segno
  usare `cv::eigen()`.
- **`mpl::Mat::resize()` e `mpl::Vec::resize()` interpolano i valori.** Su una
  matrice non vuota chiamano `cv::resize`, che è il ridimensionamento di
  un'*immagine*: i valori vengono interpolati, non conservati. Potrebbe essere
  il comportamento voluto dai programmi che le usano: da chiarire prima di
  cambiarlo.
- **`quaternion_t` usa struct anonime dentro una union.** È un'estensione GNU
  supportata da clang, gcc e msvc; con `-Wpedantic` produce due warning
  `-Wgnu-anonymous-struct`. Scelta accettata e documentata nell'header.
- **`mpl::exec()` passa il comando a `system()` senza quoting.** Va usata solo
  con stringhe fidate: un comando costruito da input esterno permette command
  injection. È documentato nell'header.
- **Un'opzione numerica lasciata vuota vale 0.** `opt::getInt()` e
  `configure::getInt()` segnalano i valori malformati, ma su un valore vuoto
  (opzione senza default e non passata) restituiscono ancora 0 senza errore:
  i programmi ci contano.
- **`is_number()` riconosce solo sequenze di cifre**: niente segno, decimali o
  esponente.
- **Gli errori non sono testabili nel processo.** La libreria termina con
  `abort()`: la suite copre i risultati corretti, non i cammini di errore
  (vedi `tests/README.md`).

## Media

- **FIX-026 — `distance::fromPlane()` divide senza controllo.** Il denominatore
  `sqrt(a² + b² + c²)` è zero per un piano degenere, e il caso `w == 0`
  restituisce distanza 0, che è dubbio. La funzione non è usata: aggiungere il
  controllo oppure toglierla.
- **`core/ssh.hpp`: verifica della concorrenza.** Il thread di keepalive e il
  mutex sono gestiti a mano. Servono ThreadSanitizer e un server SSH di prova:
  in locale non è verificabile.
- **Linux.** La libreria è sviluppata e provata solo su macOS: rieseguire
  `make test`, `make test_asan` (con `detect_leaks=1`) e `make lint` su Linux,
  e compilare con GCC.

## Bassa

- **`core/graph.hpp` e `core/params.hpp`: proprietà dei puntatori.** I nodi e i
  parametri sono puntatori che restano del chiamante; oggi è solo un contratto
  scritto nei commenti. Valutare `std::unique_ptr` (cambia l'API).
- **`math/mvee.hpp`: licenza.** Il codice deriva da un'implementazione di Bojan
  Nikolic: verificare che la sua licenza sia compatibile con la GPL v3 di MPL.
- **`MPL.xcodeproj`** contiene ancora i riferimenti ai file `.cpp` della
  cartella `src/`, eliminata a luglio 2026 (i demo sono diventati test in
  `tests/test_mpl.cpp`): ripulire il progetto Xcode.
- **Storia git.** Il file `src/curl.cpp`, eliminato, conteneva un login di
  space-track.org con la password mascherata. Se la credenziale è reale va
  cambiata, perché resta nella storia del repository.
- **Tag di versione.** Il `CHANGELOG.md` descrive la `v1.0`, ma nel repository
  il tag non c'è ancora: va creato al momento del commit.
