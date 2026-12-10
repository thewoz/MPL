# TODO e limiti noti

Solo il lavoro ancora da fare e i limiti documentati di MPL, ordinati per
priorità (Alta / Media / Bassa); le voci risolte vengono tolte. Gli ID FIX-xxx
si riferiscono alla revisione di luglio 2026.

## Limiti noti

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
- **Gli errori non sono testabili nel processo.** La libreria termina con
  `abort()`: la suite copre i risultati corretti, non i cammini di errore
  (vedi `tests/README.md`).

## Media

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
- **Storia git.** Il file `src/curl.cpp`, eliminato, conteneva un login di
  space-track.org con la password mascherata. Se la credenziale è reale va
  cambiata, perché resta nella storia del repository.
- **Tag di versione.** Il `CHANGELOG.md` descrive la `v1.0`, ma nel repository
  il tag non c'è ancora: va creato al momento del commit.
