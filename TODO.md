# MPL – TODO & Known Issues

Elenco dei lavori aperti e dei limiti noti della libreria.

## Known issues

- **`math::eigen()` perde il segno degli autovalori.** È basata su SVD: restituisce i
  **valori assoluti** degli autovalori (ordinati in modo crescente) e controlla solo
  che la matrice sia quadrata. È corretta **solo per matrici simmetriche semidefinite
  positive** (es. covarianza, AᵀA); per matrici simmetriche con autovalori negativi il
  segno viene perso in silenzio. Usare `cv::eigen()` se servono autovalori con segno.

## TODO

- **`math/cplex.hpp`**: sostituire CPLEX con GUROBI.
