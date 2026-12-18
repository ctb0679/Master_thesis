#!/usr/bin/env python3
"""Offline evaluation of the LLM room ranking, without ROS or the robot.

For every object in a ground-truth file (task text + the room(s) where the
object really is), every model and every ranking prompt version, this asks
the model for its room scores once (the same call_ollama -> validate_rankings
-> softmax path the pipeline uses) and measures:

  rank_true   rank of the best true room in the probability order (1 = first;
              tied rooms share the better rank)
  p_true      probability given to the true room(s), summed
  in_default  whether a true room is among the rooms the pipeline would
              search with the default filters (select_candidates with
              prob_mass 0.9, min_prob 0.01)
  walk_<alg>  metres walked until the robot enters a true room, for
              held_karp, blr and rrf, averaged over the start rooms

The walk is simulated the way the HTN executor replans: from the current
room, order the remaining rooms with search_planners.order_rooms, drive to
the first one, and if it is not a true room, drop it and plan again from
there. Assumptions, stated so the numbers are read correctly:
  - every room is a candidate (prob_mass 1, min_prob 0, residual_mass 0),
    so every algorithm eventually finds the object;
  - perfect detection: the object is seen when its room is entered
    (miss_rate 0), so a searched room is never revisited;
  - distances are navbim walking distances from the pre-planned table
    (straight line for a pair the table has no walk for); the robot's door
    rules are not applied, unlike the HTN's distance function.
`walk_direct` is the shortest walk from the start room to a true room: the
lower bound no ordering can beat.

Results go to results/ranking_eval/<timestamp>/: rankings.json (every model
reply, so the distances can be recomputed without asking again), rows.csv
(one row per model x prompt x object x repeat) and summary.md.

Example:
  /usr/bin/python3 evaluate_ranking.py --models qwen3.6:27b qwen3.8:27b --prompts 1 2
"""

import argparse
import csv
import datetime
import json
import statistics
import sys
from pathlib import Path

from rank_candidates import (DEFAULT_OLLAMA_HOST, DEFAULT_SOFTMAX_TEMP, RANKING_PROMPTS,
                             build_ollama_options, build_room_summaries, call_ollama, load_building,
                             select_candidates, softmax_probabilities, validate_rankings)
from htn.domain.walking import default_table_path, table_distance
from search_planners.common import euclidean
from search_planners.selector import ALGORITHMS, order_rooms

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_TRUTH = ROOT / "data" / "eval" / "ranking_ground_truth.json"
DEFAULT_OUT = ROOT / "results" / "ranking_eval"


def rank_of_true(ranked, true_rooms):
    """1-based rank of the best true room in `ranked` (sorted by probability,
    descending); rooms with the same probability share the better rank."""
    best = max(r["probability"] for r in ranked if r["room"] in true_rooms)
    return 1 + sum(1 for r in ranked if r["probability"] > best + 1e-12)


def simulate_walk(probs, true_rooms, start, algorithm, centroids, areas, distance, rrf_k):
    """Metres walked from `start` until a true room is entered, replanning
    after every room as the HTN does (see the module docstring)."""
    remaining = dict(probs)
    here, walked = start, 0.0
    while remaining:
        mass = sum(remaining.values())
        cands = sorted(({"room": r, "probability": (p / mass if mass > 0 else 1 / len(remaining))}
                        for r, p in remaining.items()), key=lambda c: (-c["probability"], c["room"]))
        nxt = order_rooms(cands, centroids, here, algorithm, distance=distance,
                          areas=areas if algorithm == "blr" else None, rrf_k=rrf_k)[0]["room"]
        walked += distance(here, nxt)
        if nxt in true_rooms:
            return walked
        del remaining[nxt]
        here = nxt
    raise RuntimeError("no true room among the rooms")      # cannot happen: true rooms are checked


def mean(xs):
    xs = [x for x in xs if x is not None]
    return statistics.fmean(xs) if xs else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--truth", default=str(DEFAULT_TRUTH), help=f"ground-truth file (default {DEFAULT_TRUTH})")
    ap.add_argument("--models", nargs="+", required=True, help="Ollama models to compare")
    ap.add_argument("--prompts", nargs="+", type=int, default=sorted(RANKING_PROMPTS),
                    choices=sorted(RANKING_PROMPTS), help="ranking prompt versions (default: all)")
    ap.add_argument("--objects", nargs="+", help="only these object ids from the ground-truth file")
    ap.add_argument("--start_rooms", nargs="+",
                    help="start rooms for the walk (room keys, e.g. 5); default: every room")
    ap.add_argument("--softmax_temp", type=float, default=DEFAULT_SOFTMAX_TEMP)
    ap.add_argument("--rrf_k", type=float, default=60)
    ap.add_argument("--repeats", type=int, default=1,
                    help="ask each model this many times (only useful with --llm_temperature > 0)")
    ap.add_argument("--llm_temperature", type=float, default=0.0)
    ap.add_argument("--seed", type=int, default=42, help="seed of the first repeat; repeat i uses seed + i")
    ap.add_argument("--host", default=DEFAULT_OLLAMA_HOST)
    ap.add_argument("--out", default=str(DEFAULT_OUT))
    args = ap.parse_args()

    truth = json.loads(Path(args.truth).read_text(encoding="utf-8"))
    building_path = ROOT / truth["building"]
    building = load_building(building_path)
    room_keys = [s["name"] for s in building["spaces"]]
    label = {s["name"]: f"{s['name']} ({s['long_name']})" for s in building["spaces"]}
    centroids = {s["name"]: s["centroid_xy"] for s in building["spaces"]}
    areas = {s["name"]: s["area_m2"] for s in building["spaces"]}
    guid_of = {s["name"]: s["guid"] for s in building["spaces"]}
    table = default_table_path(building_path)
    distance = table_distance(table, guid_of, lambda a, b: euclidean(centroids[a], centroids[b]))
    summaries = build_room_summaries(building)

    objects = truth["objects"]
    if args.objects:
        objects = [o for o in objects if o["id"] in args.objects]
    for o in objects:
        bad = [r for r in o["true_rooms"] if r not in room_keys]
        if bad:
            sys.exit(f"ERROR: object {o['id']}: unknown room(s) {bad}; rooms are {room_keys}")
    starts = args.start_rooms or room_keys
    if any(s not in room_keys for s in starts):
        sys.exit(f"ERROR: unknown start room in {starts}; rooms are {room_keys}")

    out = Path(args.out) / datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    print(f"building {building_path.name}, distances {table.name}, {len(objects)} object(s), "
          f"{len(starts)} start room(s); results in {out}")

    replies, rows = [], []
    for model in args.models:
        for version in args.prompts:
            for o in objects:
                true = set(o["true_rooms"])
                for rep in range(args.repeats):
                    options = build_ollama_options(args.llm_temperature, args.seed + rep)
                    try:
                        raw = call_ollama(args.host, model, o["task"], summaries, options=options,
                                          system_prompt=RANKING_PROMPTS[version])
                    except Exception as e:                       # one failed call must not end the run
                        print(f"  {model} prompt {version} {o['id']}: FAILED ({type(e).__name__}: {e})")
                        rows.append({"model": model, "prompt": version, "object": o["id"], "repeat": rep,
                                     "error": f"{type(e).__name__}: {e}"})
                        continue
                    ranked = softmax_probabilities(validate_rankings(raw, building), args.softmax_temp)
                    replies.append({"model": model, "prompt": version, "object": o["id"], "repeat": rep,
                                    "task": o["task"], "true_rooms": sorted(true), "rankings": ranked})
                    probs = {r["room"]: r["probability"] for r in ranked}
                    row = {"model": model, "prompt": version, "object": o["id"], "repeat": rep,
                           "rank_true": rank_of_true(ranked, true),
                           "p_true": round(sum(probs[r] for r in true), 4),
                           "score_true": max(r["likelihood"] for r in ranked if r["room"] in true),
                           "top_room": label[ranked[0]["room"]],
                           "in_default": any(c["room"] in true for c in select_candidates(ranked)),
                           "walk_direct": round(mean(min(distance(s, t) for t in true) for s in starts), 2)}
                    for alg in ALGORITHMS:
                        row[f"walk_{alg}"] = round(mean(
                            simulate_walk(probs, true, s, alg, centroids, areas, distance, args.rrf_k)
                            for s in starts), 2)
                    rows.append(row)
                    print(f"  {model} prompt {version} {o['id']}: true room rank {row['rank_true']}, "
                          f"p {row['p_true']:.3f}, top {row['top_room']}, walk HK/BLR/RRF "
                          f"{row['walk_held_karp']}/{row['walk_blr']}/{row['walk_rrf']} m "
                          f"(direct {row['walk_direct']} m)")

    (out / "rankings.json").write_text(json.dumps({"settings": vars(args), "replies": replies}, indent=1),
                                       encoding="utf-8")
    fields = ["model", "prompt", "object", "repeat", "rank_true", "p_true", "score_true", "top_room",
              "in_default", "walk_direct"] + [f"walk_{a}" for a in ALGORITHMS] + ["error"]
    with open(out / "rows.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)

    lines = [f"# Ranking evaluation {out.name}", "",
             f"Building `{building_path.name}`, {len(objects)} object(s), {len(starts)} start room(s), "
             f"softmax T = {args.softmax_temp}, RRF k = {args.rrf_k}, LLM temperature {args.llm_temperature}, "
             f"{args.repeats} repeat(s). Walks: all rooms are candidates, perfect detection, "
             "mean over start rooms (m).", "",
             "| model | prompt | calls ok | mean rank of true room | mean p(true) | true room in default "
             "candidates | walk HK | walk BLR | walk RRF | walk direct |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for model in args.models:
        for version in args.prompts:
            ok = [r for r in rows if r["model"] == model and r["prompt"] == version and "error" not in r]
            n = sum(1 for r in rows if r["model"] == model and r["prompt"] == version)

            def m(key, nd=2):
                v = mean(r[key] for r in ok)
                return "–" if v is None else f"{v:.{nd}f}"
            share = f"{sum(r['in_default'] for r in ok)}/{len(ok)}" if ok else "–"
            lines.append(f"| {model} | {version} | {len(ok)}/{n} | {m('rank_true')} | {m('p_true', 3)} | {share} "
                         f"| {m('walk_held_karp', 1)} | {m('walk_blr', 1)} | {m('walk_rrf', 1)} "
                         f"| {m('walk_direct', 1)} |")
    lines += ["", "Per object: see rows.csv; every model reply with scores and reasoning: rankings.json."]
    (out / "summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n" + "\n".join(lines))


if __name__ == "__main__":
    main()
