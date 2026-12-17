# search_planners: room ordering

Puts the rooms chosen for a search into a visit order. Which rooms are
chosen is decided before, by `rank_candidates.select_candidates`
(`--prob_mass`, `--min_prob`); every algorithm gets that same list and the
same distance function, and only the order differs.

| File | What |
|---|---|
| `held_karp.py` | `optimal_visit_order`: shortest open tour from the start room (Held-Karp, exact up to `max_exact=18` rooms, greedy nearest neighbour above). Moved unchanged from `rank_candidates.py`, which re-exports it. **Default.** |
| `blr.py` | `blr_visit_order`, `blr_next_room`: BestLocalRatio. |
| `rrf.py` | `rrf_visit_order`, `rrf_step`: Reciprocal Rank Fusion of the probability and distance rankings. |
| `selector.py` | `order_rooms(candidates, centroid_lookup, start_room, algorithm, distance, areas, rrf_k)`; `ALGORITHMS = ("held_karp", "blr", "rrf")`. |
| `common.py` | `euclidean` (default distance of all three). |

Choose with `--search_algorithm {held_karp, blr, rrf}` in `interactive_search.py`
(HTN and `--no-htn`); `--rrf_k` sets k for RRF (default 60).

## Held-Karp

Minimises d(s, r1) + d(r1, r2) + ... + d(r(n-1), rn) over all orders of the
n rooms (open path from the start s). C({j}, j) = d(s, j);
C(S, j) = min over i in S without j of C(S without j, i) + d(i, j); answer
min over j of C(all, j). Regression test against the pre-refactor outputs:
`tests/search_planners/test_held_karp_regression.py`.

## BLR (BestLocalRatio)

R. Izquierdo-Cordova, E. F. Morales, L. E. Sucar, R. Murrieta-Cid,
"Searching Objects in Known Environments: Empowering Simple Heuristic
Strategies", RoboCup 2016, Springer 2017, Sec. 3.1, Eq. (1), Algorithm 1.

    H(R_i) = P_i / (d_i * sqrt(A_i))

P_i probability of the room, A_i its area (`area_m2` from the BIM), d_i the
distance from the current planning location. Take the room with the highest
H, continue from that room, until all rooms are ordered. No weights, no
normalisation, probabilities not changed while ordering.

Conventions of this implementation (the paper leaves these open):
- d_i = 0 (the robot is in that room): taken first, before every d_i > 0;
  among several, higher P_i / sqrt(A_i) first; `blr_score` None,
  `blr_rule` "zero_distance_first".
- Equal H: the earlier candidate (candidates come sorted by probability).
- Unreachable from the current location (distance None or inf): not scored
  in that step; all remaining unreachable -> `BLRUnreachableError`.
- Missing room id, duplicate room, probability not in [0, 1], area missing
  / not finite / <= 0, distance NaN or negative -> `BLRInputError`. No
  epsilon, nothing invented.

Output: the candidate dicts plus `distance_from_previous_m` (as Held-Karp)
and `blr_score`.

## RRF (Reciprocal Rank Fusion)

G. V. Cormack, C. L. A. Clarke, S. Buettcher, "Reciprocal Rank Fusion
outperforms Condorcet and Individual Rank Learning Methods", SIGIR 2009.

    RRF(R_i) = 1 / (k + r_P(R_i)) + 1 / (k + r_d(R_i)),   k = 60 (--rrf_k)

r_P is the 1-based rank of room i by probability (descending), r_d its
1-based rank by distance from the current planning location (ascending).
Two rankings, equal weights, ranks only (the probability and distance
values themselves do not enter the score), as in the paper. Take the room
with the highest RRF, continue from that room, rank the rooms that are left
again (new distances, new ranks 1..m), until all rooms are ordered.

Conventions of this implementation (the paper fuses strictly ordered lists):
- Ties within one ranking share the best rank of their group and the next
  group skips ("competition" ranking, 1, 2, 2, 4); values within a relative
  1e-9 count as equal. Ranks depend only on the values.
- Equal RRF score: the earlier candidate (candidates come sorted by
  probability), as in BLR.
- d_i = 0 needs no rule: it is distance rank 1.
- Unreachable from the current location (distance None or inf): left out of
  both rankings in that step; all remaining unreachable ->
  `RRFUnreachableError`.
- Missing room id, duplicate room, probability not in [0, 1], distance NaN
  or negative, k not a finite number >= 0 -> `RRFInputError`.

Output: the candidate dicts plus `distance_from_previous_m`, `rrf_k`,
`rrf_score`, `rrf_probability_rank`, `rrf_distance_rank` (of the chosen room)
and `rrf_step` = {step, from, k, selected, scores, unreachable}, where
`scores` lists probability, distance, both ranks and the score of EVERY room
still in play at that step, best first.

Which rooms and how long: as for every algorithm, RRF ranks the rooms
chosen by `--prob_mass` / `--min_prob`, and the HTN stops when the unsearched
rooms hold less than `--residual_mass` (default 1 - prob_mass). For RRF over
ALL remaining rooms until the object is found or every room is searched, run
with `--prob_mass 1 --min_prob 0 --residual_mass 0`, and use the same flags
for every algorithm in a comparison so that all see the same rooms. The
program prints a NOTE when RRF runs with the filters on.

Logging (HTN): every iteration's `iter_<n>.json` has `ordering` =
{algorithm, from, order}, the full output above for the order the planner
used in that iteration (for every algorithm; for RRF with the per-step
tables). The executor also prints the selected room, its two ranks and its
score. Only the first room of each order is searched; then the executor
updates the probabilities and replans, so the logged step-1 tables of the
successive iterations are the RRF decisions from the robot's actual
positions.

## Where it is used

Every place that orders rooms follows `--search_algorithm`:

| Path | Ranked rooms | Rooms where the IFC records the target |
|---|---|---|
| HTN (default) | `methods.select_rooms` | `methods.search_recorded` |
| `--no-htn` | `SearchSession.rank_and_plan` | `SearchSession.plan_known_rooms` (also a named room and go_to: one room, nothing to order) |

Recorded rooms are searched before the ranking model is asked, so they have
no model probabilities: they count as equally likely (HTN 1/n each,
`--no-htn` 1.0 each as it always showed; the BLR and RRF orders are the same
for any equal value). BLR then orders them by 1 / (d * sqrt(A)), RRF by
distance only (all share probability rank 1); Held-Karp is unchanged.

Distances: the HTN passes `distance_function(state)` (`--distance`, navbim
by default) to both algorithms; `--no-htn` uses straight lines between room
centroids by default and navbim walking distances with `--distance navbim`
(same table; a pair without a walk falls back to the straight line).

Replanning: the HTN executor replans after every searched room with the
robot's new room and the updated probabilities (belief update in the
executor), so BLR and RRF are applied again to the new state. That repeated
use is an execution strategy around the published methods, not part of the
papers. `--no-htn` plans once, as before.

Note for comparisons: the paper evaluates orders by the expected distance
E(d) = sum_i (D_i + sqrt(A_i)) P_i (its Eq. 2); Held-Karp here minimises the
total walk, not E(d).
