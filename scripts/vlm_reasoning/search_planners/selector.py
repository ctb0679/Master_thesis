"""Choose the room-ordering algorithm: --search_algorithm {held_karp, blr, rrf}.

All receive the same candidate list (made beforehand by the existing
select_candidates) and the same distance provider; the selector only
forwards them. It does not change probabilities, filter rooms, navigate or
detect. Held-Karp and RRF ignore `areas`, so they work without room areas;
only RRF uses `rrf_k`."""

from .blr import blr_visit_order
from .held_karp import optimal_visit_order
from .rrf import DEFAULT_K as DEFAULT_RRF_K
from .rrf import rrf_visit_order

ALGORITHMS = ("held_karp", "blr", "rrf")
DEFAULT_ALGORITHM = "held_karp"


def check_algorithm(name):
    if name not in ALGORITHMS:
        raise ValueError(f"unknown search algorithm {name!r}; choose one of {', '.join(ALGORITHMS)}")
    return name


def order_rooms(candidates, centroid_lookup, start_room, algorithm=DEFAULT_ALGORITHM, distance=None, areas=None,
                rrf_k=None):
    """Visit order of `candidates` from `start_room` with the chosen algorithm,
    as a list of candidate dicts with distance_from_previous_m (BLR adds
    blr_score, RRF adds rrf_score, its ranks and the per-step table).
    `distance(a, b) -> metres` defaults to straight lines between centroids
    for every algorithm; `areas` (room -> m2) is used by BLR only, `rrf_k`
    by RRF only (None = DEFAULT_RRF_K, 60)."""
    check_algorithm(algorithm)
    if algorithm == "blr":
        return blr_visit_order(candidates, centroid_lookup, start_room, distance=distance, areas=areas)
    if algorithm == "rrf":
        return rrf_visit_order(candidates, centroid_lookup, start_room, distance=distance,
                               k=DEFAULT_RRF_K if rrf_k is None else rrf_k)
    return optimal_visit_order(candidates, centroid_lookup, start_room, distance=distance)
