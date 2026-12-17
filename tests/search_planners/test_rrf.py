"""RRF (search_planners.rrf): Cormack et al. (2009) score sum 1 / (k + rank)
over the probability ranking (descending) and the distance ranking
(ascending), k = 60 by default, sequential re-ranking from the chosen room,
tie conventions, input checks and the logged per-step tables."""

import math

import pytest

from search_planners.rrf import (DEFAULT_K, RRFInputError, RRFUnreachableError, check_k, competition_ranks,
                                 rrf_score, rrf_step, rrf_visit_order)


def matrix_distance(m):
    return lambda a, b: m[a][b]


def sym(pairs, rooms):
    """Symmetric distance matrix from {(a, b): d}; 0 on the diagonal."""
    m = {a: {b: 0.0 for b in rooms} for a in rooms}
    for (a, b), d in pairs.items():
        m[a][b] = m[b][a] = d
    return m


CENT = {r: (0.0, 0.0) for r in "SABCDE"}     # only the start's presence matters with a matrix


def order(cands, m, start="S", k=DEFAULT_K):
    return [c["room"] for c in rrf_visit_order(cands, CENT, start, matrix_distance(m), k)]


def cand(room, p):
    return {"room": room, "probability": p}


# --- the formula -----------------------------------------------------------------

def test_default_k_is_60():
    assert DEFAULT_K == 60


def test_score_is_sum_of_reciprocal_ranks():
    assert rrf_score((1, 1)) == 2 / 61
    assert rrf_score((1, 4), k=60) == 1 / 61 + 1 / 64
    assert rrf_score((2, 3), k=1) == 1 / 3 + 1 / 4
    assert rrf_score((1, 1), k=0) == 2.0


def test_competition_ranks():
    assert competition_ranks([0.5, 0.2, 0.2, 0.1], descending=True) == [1, 2, 2, 4]
    assert competition_ranks([3.0, 1.0, 2.0], descending=False) == [3, 1, 2]
    assert competition_ranks([2.0, 2.0, 2.0], descending=False) == [1, 1, 1]
    # rounding noise does not split a tie
    assert competition_ranks([0.1 + 0.2, 0.3], descending=True) == [1, 1]


def test_ranks_do_not_depend_on_candidate_order():
    m = sym({("S", "A"): 2.0, ("S", "B"): 2.0, ("S", "C"): 5.0, ("A", "B"): 1.0,
             ("A", "C"): 4.0, ("B", "C"): 4.0}, "SABC")
    a = [cand("A", 0.4), cand("B", 0.4), cand("C", 0.2)]
    b = [cand("B", 0.4), cand("A", 0.4), cand("C", 0.2)]
    ta = {r["room"]: r for r in rrf_step(a, "S", matrix_distance(m))[1]}
    tb = {r["room"]: r for r in rrf_step(b, "S", matrix_distance(m))[1]}
    assert ta == tb
    assert ta["A"]["probability_rank"] == ta["B"]["probability_rank"] == 1
    assert ta["A"]["distance_rank"] == ta["B"]["distance_rank"] == 1
    assert ta["C"]["probability_rank"] == ta["C"]["distance_rank"] == 3


# --- one step ----------------------------------------------------------------------

def test_step_scores_every_room_with_both_ranks():
    # the 4-room example: P 0.80/0.11/0.05/0.04, distances 16.3/5.3/11.0/3.5 from S
    m = sym({("S", "A"): 16.3, ("S", "B"): 5.3, ("S", "C"): 11.0, ("S", "D"): 3.5}, "SABCD")
    cands = [cand("A", 0.80), cand("B", 0.11), cand("C", 0.05), cand("D", 0.04)]
    chosen, table, unreachable = rrf_step(cands, "S", matrix_distance(m), k=60)
    rows = {r["room"]: r for r in table}
    assert (rows["A"]["probability_rank"], rows["A"]["distance_rank"]) == (1, 4)
    assert (rows["B"]["probability_rank"], rows["B"]["distance_rank"]) == (2, 2)
    assert (rows["C"]["probability_rank"], rows["C"]["distance_rank"]) == (3, 3)
    assert (rows["D"]["probability_rank"], rows["D"]["distance_rank"]) == (4, 1)
    for r in table:
        assert r["rrf_score"] == pytest.approx(1 / (60 + r["probability_rank"]) + 1 / (60 + r["distance_rank"]))
        assert r["distance_m"] == m["S"][r["room"]]
    # two equally weighted rankings, k = 60: B (2, 2) = 2/62 beats A and D (1, 4) = 1/61 + 1/64
    assert chosen["room"] == "B" and table[0]["rrf_score"] == pytest.approx(2 / 62)
    # A and D both have ranks {1, 4}: equal score, the earlier (more probable) candidate first
    assert rows["A"]["rrf_score"] == rows["D"]["rrf_score"]
    assert [r["room"] for r in table] == ["B", "A", "D", "C"]
    assert table == sorted(table, key=lambda r: -r["rrf_score"]) and unreachable == []


def test_equal_weights_symmetric_in_the_two_rankings():
    # B is best on probability, C best on distance, with mirrored ranks -> equal scores
    m = sym({("S", "B"): 9.0, ("S", "C"): 1.0, ("S", "D"): 5.0}, "SBCD")
    cands = [cand("B", 0.6), cand("D", 0.3), cand("C", 0.1)]
    table = {r["room"]: r for r in rrf_step(cands, "S", matrix_distance(m))[1]}
    assert table["B"]["rrf_score"] == table["C"]["rrf_score"]


def test_zero_distance_room_is_simply_distance_rank_1():
    m = sym({("S", "A"): 3.0, ("S", "B"): 4.0}, "SAB")
    cands = [cand("A", 0.5), cand("S", 0.3), cand("B", 0.2)]
    rows = {r["room"]: r for r in rrf_step(cands, "S", matrix_distance(m))[1]}
    assert rows["S"]["distance_rank"] == 1 and rows["S"]["distance_m"] == 0.0


def test_unreachable_rooms_are_left_out_of_both_rankings():
    m = sym({("S", "A"): 2.0, ("S", "B"): 3.0}, "SABC")
    m["S"]["C"] = m["C"]["S"] = None
    cands = [cand("C", 0.7), cand("A", 0.2), cand("B", 0.1)]
    chosen, table, unreachable = rrf_step(cands, "S", matrix_distance(m))
    assert unreachable == ["C"] and {r["room"] for r in table} == {"A", "B"}
    assert {r["room"]: r["probability_rank"] for r in table} == {"A": 1, "B": 2}
    m["S"]["A"] = m["S"]["B"] = math.inf
    with pytest.raises(RRFUnreachableError):
        rrf_step(cands, "S", matrix_distance(m))


# --- the sequential order -------------------------------------------------------------

def test_reranks_distances_from_the_chosen_room():
    # From S every room is 1 m away (all distance rank 1), so A (P rank 1) wins
    # and a one-shot sort from S would continue B, C, D. From A, distances
    # differ: C 1 m, D 2 m, B 4 m. Re-ranked over B, C, D:
    #   C (P 2, d 1) = 1/62 + 1/61 > B (P 1, d 3) = 1/61 + 1/63 > D (P 3, d 2)
    rooms = "SABCD"
    m = sym({("S", "A"): 1.0, ("S", "B"): 1.0, ("S", "C"): 1.0, ("S", "D"): 1.0,
             ("A", "B"): 4.0, ("A", "C"): 1.0, ("A", "D"): 2.0,
             ("B", "C"): 1.0, ("B", "D"): 1.0, ("C", "D"): 1.0}, rooms)
    cands = [cand("A", 0.5), cand("B", 0.25), cand("C", 0.15), cand("D", 0.1)]
    one_shot = [r["room"] for r in rrf_step(cands, "S", matrix_distance(m))[1]]
    out = rrf_visit_order(cands, CENT, "S", matrix_distance(m))
    assert one_shot == ["A", "B", "C", "D"]
    assert [c["room"] for c in out] == ["A", "C", "B", "D"]
    second = out[1]["rrf_step"]
    assert second["from"] == "A" and second["step"] == 2
    rows = {r["room"]: r for r in second["scores"]}
    assert set(rows) == {"B", "C", "D"}                    # A excluded, ranks re-assigned 1..3
    assert (rows["B"]["probability_rank"], rows["B"]["distance_rank"]) == (1, 3)
    assert (rows["C"]["probability_rank"], rows["C"]["distance_rank"]) == (2, 1)
    assert (rows["D"]["probability_rank"], rows["D"]["distance_rank"]) == (3, 2)
    assert rows["C"]["rrf_score"] == pytest.approx(1 / 62 + 1 / 61)
    assert out[2]["rrf_step"]["from"] == "C"
    assert [e["distance_from_previous_m"] for e in out] == [1.0, 1.0, 1.0, 1.0]


def test_output_format_and_logged_fields():
    m = sym({("S", "A"): 2.0, ("S", "B"): 3.0, ("A", "B"): 4.0}, "SAB")
    cands = [{"room": "A", "probability": 0.7, "likelihood": 0.9, "reasoning": "x"}, cand("B", 0.3)]
    before = [dict(c) for c in cands]
    out = rrf_visit_order(cands, CENT, "S", matrix_distance(m), k=10)
    assert cands == before                                    # inputs unchanged
    first = out[0]
    assert first["likelihood"] == 0.9 and first["reasoning"] == "x"
    assert first["rrf_k"] == 10 and first["rrf_step"]["k"] == 10
    assert first["rrf_step"]["selected"] == "A" and first["rrf_step"]["from"] == "S"
    assert first["rrf_score"] == first["rrf_step"]["scores"][0]["rrf_score"] == 2 / 11
    assert (first["rrf_probability_rank"], first["rrf_distance_rank"]) == (1, 1)
    assert set(first["rrf_step"]["scores"][0]) == {"room", "probability", "distance_m", "probability_rank",
                                                   "distance_rank", "rrf_score"}
    assert [e["rrf_step"]["step"] for e in out] == [1, 2]
    assert len(out[1]["rrf_step"]["scores"]) == 1


def test_k_changes_the_order():
    # ranks (probability, distance): A (1, 4), B (2, 2), C (3, 3), D (4, 1)
    # k = 0:  A 1 + 1/4 = 1.25 = D, B 1.0, C 0.67 -> A (tie with D, A is the earlier candidate)
    # k = 60: A 1/61 + 1/64 = 0.03202 = D, B 2/62 = 0.03226, C 2/63 -> B (the balanced room)
    m = sym({("S", "A"): 9.0, ("S", "B"): 3.0, ("S", "C"): 5.0, ("S", "D"): 1.0,
             ("A", "B"): 1.0, ("A", "C"): 1.0, ("A", "D"): 1.0, ("B", "C"): 1.0,
             ("B", "D"): 1.0, ("C", "D"): 1.0}, "SABCD")
    cands = [cand("A", 0.5), cand("B", 0.25), cand("C", 0.15), cand("D", 0.1)]
    assert order(cands, m, k=0)[0] == "A"
    assert order(cands, m, k=60)[0] == "B"
    assert order(cands, m)[0] == "B"                      # default k = 60


# --- input checks -------------------------------------------------------------------

@pytest.mark.parametrize("k", [-1, math.inf, math.nan, None, "60", True])
def test_invalid_k(k):
    with pytest.raises(RRFInputError):
        check_k(k)
    with pytest.raises(RRFInputError):
        rrf_visit_order([cand("A", 1.0)], CENT, "S", lambda a, b: 1.0, k=k)


@pytest.mark.parametrize("cands, msg", [
    ([{"probability": 0.5}], "has no 'room'"),
    ([cand("A", 0.5), cand("A", 0.5)], "twice"),
    ([{"room": "A"}], "no probability"),
    ([cand("A", 1.5)], "invalid probability"),
    ([cand("A", math.nan)], "invalid probability"),
])
def test_invalid_candidates(cands, msg):
    with pytest.raises(RRFInputError, match=msg):
        rrf_visit_order(cands, CENT, "S", lambda a, b: 1.0)


@pytest.mark.parametrize("d", [-1.0, math.nan, "3"])
def test_invalid_distance(d):
    with pytest.raises(RRFInputError, match="distance"):
        rrf_visit_order([cand("A", 1.0)], CENT, "S", lambda a, b: d)


def test_empty_and_unknown_start():
    assert rrf_visit_order([], CENT, "S") == []
    with pytest.raises(ValueError, match="start room"):
        rrf_visit_order([cand("A", 1.0)], CENT, "Z")


def test_default_distance_is_straight_line():
    cent = {"S": (0, 0), "A": (3, 4), "B": (1, 0)}
    out = rrf_visit_order([cand("A", 0.6), cand("B", 0.4)], cent, "S")
    assert out[0]["rrf_step"]["scores"][0]["distance_m"] in (5.0, 1.0)
    assert {r["room"]: r["distance_m"] for r in out[0]["rrf_step"]["scores"]} == {"A": 5.0, "B": 1.0}


# --- fixes from the review (2026-12-17) ----------------------------------------------

def test_near_equal_values_do_not_chain_into_one_tie():
    # neighbours are within 1e-9 of each other, but the last is 1.8e-9 from the first
    vals = [1.0, 1.0 - 0.6e-9, 1.0 - 1.2e-9, 1.0 - 1.8e-9]
    # 1 - 0.6e-9 is within 1e-9 of 1.0 (same group); 1 - 1.2e-9 is not, so it starts
    # a new group (rank 3) and 1 - 1.8e-9 joins that one. Chained grouping would give 1, 1, 1, 1.
    assert competition_ranks(vals, descending=True) == [1, 1, 3, 3]


def test_numpy_numbers_are_accepted_and_logged_as_python_numbers():
    import json
    np = pytest.importorskip("numpy")
    cands = [cand("A", np.float32(0.75)), cand("B", np.float32(0.25))]
    out = rrf_visit_order(cands, CENT, "S", lambda a, b: np.float32(2.0) if b == "A" else 1.0, k=np.int64(60))
    assert [c["room"] for c in out] == ["A", "B"] or [c["room"] for c in out] == ["B", "A"]
    assert type(out[0]["rrf_k"]) is float and out[0]["rrf_k"] == 60
    json.dumps([{k: v for k, v in e.items() if k != "probability"} for e in out])   # logged fields serialise


def test_distance_function_needs_no_centroids():
    out = rrf_visit_order([cand("A", 0.6), cand("B", 0.4)], {}, "S", lambda a, b: 1.0)
    assert [c["room"] for c in out] == ["A", "B"]
    out = rrf_visit_order([cand("A", 0.6)], None, "S", lambda a, b: 1.0)
    assert out[0]["room"] == "A"
