"""Reciprocal Rank Fusion (RRF) room ordering.

Source: G. V. Cormack, C. L. A. Clarke, S. Buettcher, "Reciprocal Rank
Fusion outperforms Condorcet and Individual Rank Learning Methods",
SIGIR 2009, pp. 758-759:

    RRFscore(d) = sum over rankings r in R of  1 / (k + r(d)),   k = 60

r(d) is the 1-based rank of d in ranking r. The paper fixes k = 60; every
ranking counts equally (no weights) and only ranks are used, never the
underlying scores.

The two rankings fused here, over the remaining candidate rooms:
  * probability: descending room probability (from the LLM, after the
    belief update), rank 1 = most probable;
  * distance: ascending distance from the current planning location,
    rank 1 = nearest.

Ordering (sequential, like BLR's Algorithm 1): rank the remaining rooms in
both lists, take the room with the highest RRF score, make it the planning
location, drop it, rank the rooms that are left again (new distances, new
1-based ranks), until every room is ordered. Probabilities are not changed
while ordering. The HTN executor replans after every searched room with the
robot's new room and the updated probabilities, so in a run the scores are
recomputed from the robot's actual position after every unsuccessful
inspection; only the first room of each order is executed.

Conventions of THIS implementation (the paper fuses strictly ordered result
lists and leaves these cases open):
  * Ties within one ranking (equal probability, or equal distance) share the
    best rank of their group and the next group skips ranks ("competition"
    ranking: 0.5, 0.2, 0.2, 0.1 -> 1, 2, 2, 4). A value joins the current tie
    group when it is equal, within RANK_TIE_RTOL, to the FIRST value of that
    group (so near-equal values cannot chain into one long tie); rounding
    noise therefore does not split a tie. The ranks depend only on the
    values, not on the candidate order.
  * Equal RRF score: the room that comes first in the candidate list wins
    (deterministic). Callers pass candidates sorted by probability, so this
    is the more probable room (same rule as BLR).
  * d = 0 (the planning location is the room itself) needs no special rule:
    it is simply distance rank 1.
  * A room the distance provider cannot reach from the current planning
    location (distance None or +inf) is left out of BOTH rankings in that
    step, so the two lists always rank the same rooms. If every remaining
    room is unreachable, RRFUnreachableError is raised: distances are never
    invented.
  * No epsilon anywhere; invalid inputs raise RRFInputError. k must be a
    finite number >= 0 (the ranks start at 1, so every term is finite).
    Numbers may be any real type (int, float, numpy scalars; not bool).
    A very large k (beyond ~1e15) makes all scores equal in floating point,
    so the order then only follows the tie rule.
  * Which rooms are ranked and when a run stops is decided by the pipeline,
    the same for every algorithm: the HTN passes the rooms selected by
    --prob_mass / --min_prob and stops when the unsearched rooms hold less
    than --residual_mass. To rank ALL remaining rooms until the object is
    found or every room is searched, run with --prob_mass 1 --min_prob 0
    --residual_mass 0 (and use the same flags for the algorithms compared).
  * Each room is ranked at most once per order. In a run, a room drops out
    after it was searched only with max_visits_per_room = 1 (the default);
    with more visits per room it stays a candidate, as for every algorithm.
"""

import math
import numbers

from .common import euclidean

DEFAULT_K = 60            # Cormack et al. (2009)
RANK_TIE_RTOL = 1e-9      # relative tolerance for two values to share a rank


class RRFInputError(ValueError):
    """Missing or invalid input for RRF (room ids, probabilities, distances, k)."""


class RRFUnreachableError(ValueError):
    """No remaining candidate room can be reached from the planning location."""


def rrf_score(ranks, k=DEFAULT_K):
    """Cormack et al. (2009): sum of 1 / (k + r) over the 1-based ranks r of
    one item, one rank per fused ranking (equal weights)."""
    return sum(1.0 / (k + r) for r in ranks)


def competition_ranks(values, descending):
    """1-based ranks of `values` (a list); tied values share the best rank of
    their group and the next group skips ("1224"). Returns a list aligned
    with `values`."""
    order = sorted(range(len(values)), key=lambda i: values[i], reverse=descending)
    ranks = [0] * len(values)
    anchor = None                                  # first value of the current tie group
    for pos, i in enumerate(order):
        if anchor is not None and math.isclose(values[i], values[anchor], rel_tol=RANK_TIE_RTOL, abs_tol=0.0):
            ranks[i] = ranks[anchor]
        else:
            ranks[i], anchor = pos + 1, i
    return ranks


# --- input checks (kept apart from the formula) ----------------------------------

def _finite_number(x):
    return isinstance(x, numbers.Real) and not isinstance(x, bool) and math.isfinite(x)


def check_k(k):
    """k as a plain Python number (numpy scalars converted, so it can be
    written to JSON); RRFInputError unless it is a finite number >= 0."""
    if not _finite_number(k) or k < 0:
        raise RRFInputError(f"RRF constant k must be a finite number >= 0, got {k!r}")
    return k if type(k) in (int, float) else float(k)


def check_candidates(candidates):
    """Raise RRFInputError for missing/duplicate room ids and missing or
    invalid probabilities (must be finite and in [0, 1])."""
    seen, problems = set(), []
    for i, c in enumerate(candidates):
        room = c.get("room") if isinstance(c, dict) else None
        if room is None:
            problems.append(f"candidate #{i} has no 'room'")
            continue
        if room in seen:
            problems.append(f"room {room!r} is a candidate twice")
        seen.add(room)
        p = c.get("probability")
        if p is None:
            problems.append(f"room {room!r} has no probability")
        elif not _finite_number(p) or not 0.0 <= p <= 1.0:
            problems.append(f"room {room!r} has an invalid probability {p!r} (needs a number in [0, 1])")
    if problems:
        raise RRFInputError("RRF cannot order these rooms: " + "; ".join(problems) + ".")


def _checked_distance(distance, a, b):
    """The provider's distance a -> b; None when unreachable (None or +inf).
    Raises for NaN, negative or non-numeric values."""
    d = distance(a, b)
    if d is None or d == math.inf:
        return None
    if not isinstance(d, numbers.Real) or isinstance(d, bool) or math.isnan(d) or d < 0:
        raise RRFInputError(f"distance {a!r} -> {b!r} is invalid: {d!r}")
    return float(d)


# --- one step and the full order ---------------------------------------------------

def rrf_step(candidates, current, distance, k=DEFAULT_K):
    """One RRF step from the planning location `current`.

    Returns (chosen candidate, table, unreachable) or None when there are no
    candidates. `table` lists every scored room, best first: {room,
    probability, distance_m, probability_rank, distance_rank, rrf_score};
    `unreachable` lists the rooms that cannot be reached from `current`
    (left out of both rankings). Inputs are assumed checked
    (check_candidates, check_k)."""
    if not candidates:
        return None
    scored, unreachable = [], []
    for idx, c in enumerate(candidates):
        d = _checked_distance(distance, current, c["room"])
        if d is None:
            unreachable.append(c["room"])
        else:
            scored.append((idx, c, d))
    if not scored:
        raise RRFUnreachableError(f"no remaining candidate room is reachable from {current!r}: {unreachable}")
    p_ranks = competition_ranks([c["probability"] for _, c, _ in scored], descending=True)
    d_ranks = competition_ranks([d for _, _, d in scored], descending=False)
    rows = []
    for (idx, c, d), rp, rd in zip(scored, p_ranks, d_ranks):
        rows.append((rrf_score((rp, rd), k), idx, c, {
            "room": c["room"], "probability": float(c["probability"]), "distance_m": d,
            "probability_rank": rp, "distance_rank": rd, "rrf_score": rrf_score((rp, rd), k)}))
    rows.sort(key=lambda t: (-t[0], t[1]))         # equal score: earlier candidate first
    table = [row for _, _, _, row in rows]
    return rows[0][2], table, unreachable


def rrf_visit_order(candidates, centroid_lookup, start_room, distance=None, k=DEFAULT_K):
    """The full RRF order from start_room, in the output format of
    held_karp.optimal_visit_order: each candidate dict plus
    distance_from_previous_m (rounded to 2), and additionally

      rrf_k, rrf_score, rrf_probability_rank, rrf_distance_rank  (of the chosen room)
      rrf_step: {"step", "from", "k", "selected", "scores": table, "unreachable"}

    where `scores` has probability, distance, both ranks and the RRF score of
    EVERY room still in play at that step (for the evaluation).
    `distance(a, b) -> metres` defaults to the straight line between
    centroid_lookup centroids (as Held-Karp and BLR); with a distance
    function, centroid_lookup is not used. Candidate dicts are not changed."""
    k = check_k(k)
    if not candidates:
        return []
    if distance is None:                           # straight lines need the centroids
        if not centroid_lookup or centroid_lookup.get(start_room) is None:
            raise ValueError(f"start room '{start_room}' not found or has no centroid")

        def distance(a, b):
            return euclidean(centroid_lookup[a], centroid_lookup[b])
    check_candidates(candidates)

    remaining, ordered, current = list(candidates), [], start_room
    while remaining:
        c, table, unreachable = rrf_step(remaining, current, distance, k)
        best = table[0]
        ordered.append(dict(c, distance_from_previous_m=round(best["distance_m"], 2), rrf_k=k,
                            rrf_score=best["rrf_score"], rrf_probability_rank=best["probability_rank"],
                            rrf_distance_rank=best["distance_rank"],
                            rrf_step={"step": len(ordered) + 1, "from": current, "k": k,
                                      "selected": c["room"], "scores": table, "unreachable": unreachable}))
        remaining.remove(c)
        current = c["room"]                            # rank the rest from the chosen room
    return ordered
