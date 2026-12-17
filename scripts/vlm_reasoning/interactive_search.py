#!/usr/bin/env python3
"""
interactive_search.py — testing-convenience REPL for the full pipeline:
(a0) task interpretation, (a) semantic ranking with softmax probabilities,
(b) optimal path ordering, (c) image-based detection at each stop, in an
interpret -> plan -> navigate -> detect loop. Type a task, get a plan, walk
through it; type 'bye' to end the session.

Flow per input:
  1. The model classifies the text into one intent, using the last few
     exchanges as context so follow-ups like "go there" resolve:
       find_object     - physically search for something
       go_to_room      - navigate to a room (synonyms/typos tolerated)
       building_query  - a question about rooms/equipment, answered from the
                         building model without moving (from <name>_full.json
                         via building_query.py when available)
       none            - chit-chat, robot questions, gibberish, flags; gets a
                         short reply, never a search
  2. find_object: if the user restricted the search to one room, only that
     room is checked. Else if the building model records the target as
     equipment somewhere, the robot goes there first to verify. Only if it
     isn't recorded (or wasn't confirmed there) does it rank every room,
     convert the scores to a softmax probability distribution, and visit the
     most likely rooms until --prob_mass of the probability is covered.
  3. go_to_room: resolves the room and navigates, no detection.
  4. Detection stops the walk as soon as the target is found.

By default find_object and go_to_room are planned by the HTN layer (htn/,
docs/htn_design.md): explicit methods for the three search strategies,
routes through doors, a Bayesian belief update after each miss and a replan
after every searched room; one JSON log per plan in results/htn_runs/.
--no-htn keeps the SearchSession behaviour below as the evaluation baseline.

Status: this is a testing tool, not the final robot interface — but it's built
with an OOP skeleton (SearchSession, VisualDetector) on purpose, since it's
expected to grow into that interface later. The class boundaries here
shouldn't need to change when that happens, only gain real navigation/robot-
control internals in place of the manual prompts.

No robot integration yet: "arriving" at a location is simulated — the script
prompts you for an image file path standing in for what the robot's camera
would capture there. This is the one seam that will need to change first when
real camera integration exists; everything else (ranking, planning, detection
call shape) should carry over unchanged.

Reuses load_building / build_room_summaries / call_ollama / validate_rankings /
softmax_probabilities / interpret_task / optimal_visit_order / strip_json_fences
from rank_candidates.py rather than duplicating already-tested logic. rank_candidates.py must be in the same
directory (or on PYTHONPATH).

Usage:
    python3 interactive_search.py --cleaned_json ../../data/cleaned_ifc/synthetic_office_cleaned.json --no-htn
    python3 interactive_search.py --cleaned_json ../../data/cleaned_ifc/IDAC_Model_llm.json --miss_rate 0.2
        (building questions and the HTN then use IDAC_Model_full.json from the same folder;
        add --no-htn for the old SearchSession baseline)
"""

import argparse
import base64
import json
import math
import sys
import traceback
from pathlib import Path

from rank_candidates import (
    load_building, build_room_summaries, call_ollama, validate_rankings,
    softmax_probabilities, select_candidates, strip_json_fences,
    get_centroid_lookup, optimal_visit_order, resolve_start_room,
    interpret_task, validate_interpretation, build_ollama_options,
    add_ollama_args, DEFAULT_MODEL, DEFAULT_DETECTOR_MODEL, DEFAULT_OLLAMA_HOST, DEFAULT_SOFTMAX_TEMP,
    DEFAULT_PROB_MASS, DEFAULT_MIN_PROB, REQUEST_TIMEOUT, LLMError,
)
from building_query import BuildingQueryEngine, find_full_json
from htn.cli import HTNSearch, add_htn_args, check_htn_args
from search_planners import ALGORITHMS, DEFAULT_ALGORITHM, DEFAULT_RRF_K, order_rooms
from search_planners.blr import invalid_areas
from search_planners.common import euclidean
from htn.domain.walking import default_table_path, table_distance, table_problem
import urllib.request


class VisualDetector:
    """Stage (c): sends an image + task context to the VLM, asks whether the
    task's target is visible. Kept as its own class, separate from the
    ranking/planning logic, because it's a genuinely different kind of call
    (image payload, different response shape, different model role) — and
    this is exactly the boundary real camera-capture code will plug into
    later, replacing the manual file-path prompt in SearchSession below."""

    DETECTION_SYSTEM_PROMPT = (
        "You are a visual inspection module for a search robot. You will be "
        "given a photo taken at a specific room during a search task. "
        "Determine whether the task's target is visible in the image. "
        "Respond with ONLY a JSON object, no other text, no markdown fences: "
        '{"found": <true/false>, "confidence": <float 0.0-1.0>, '
        '"description": "<one short sentence on what you see relevant to the task>"}'
    )

    def __init__(self, host, model, options=None):
        self.host = host
        self.model = model
        self.options = options if options is not None else build_ollama_options()

    def detect(self, image_path, task_description, room_name):
        path = Path(image_path)
        if not path.exists():
            return {"error": f"image file not found: {image_path}"}

        try:
            image_b64 = base64.b64encode(path.read_bytes()).decode("utf-8")
        except OSError as e:
            return {"error": f"could not read image file: {e}"}

        user_prompt = (
            f"Task: {task_description}\n"
            f"Current location: {room_name}\n"
            f"Does this image show the target of the task?"
        )
        body = {
            "model": self.model,
            "messages": [
                {"role": "system", "content": self.DETECTION_SYSTEM_PROMPT},
                {"role": "user", "content": user_prompt, "images": [image_b64]},
            ],
            "stream": False,
            "think": False,
            "format": "json",
            "options": self.options,
        }
        req = urllib.request.Request(
            f"{self.host}/api/chat", data=json.dumps(body).encode("utf-8"),
            headers={"Content-Type": "application/json"}, method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=REQUEST_TIMEOUT) as resp:
                raw = json.loads(resp.read().decode("utf-8"))
            content = raw["message"]["content"]
        except Exception as e:
            return {"error": f"Ollama call failed: {e}"}

        try:
            cleaned = strip_json_fences(content)
            return json.loads(cleaned)
        except json.JSONDecodeError:
            return {"error": f"could not parse model response as JSON: {content[:200]}"}


class SearchSession:
    """Orchestrates one full task: interpret the input (a0), rank candidates
    (a), plan the route (b), then walk the route prompting for an image at
    each stop and running detection (c). Holds building data + model config
    as instance state rather than threading them through every call — this
    is the seam future robot-control code should extend (e.g. subclass or
    inject a real navigation/camera backend), not rebuild from scratch."""

    def __init__(self, cleaned_json_path, start_room, prob_mass, min_prob, softmax_temp, model, host,
                 ollama_options=None, full_json_path=None, search_algorithm=DEFAULT_ALGORITHM,
                 detector_model=None, rrf_k=DEFAULT_RRF_K):
        self.building = load_building(cleaned_json_path)
        # Don't assume a room name like "Reception" exists — that's true only
        # for the synthetic office model. Fall back to the first room in this
        # building's own JSON if the requested one isn't there (or none was
        # given), so a new IFC file never hard-fails over this.
        self.start_room = resolve_start_room(self.building, start_room)
        self.prob_mass = prob_mass
        self.min_prob = min_prob
        self.softmax_temp = softmax_temp
        self.history = []  # (user_text, outcome) pairs, fed back to the interpreter
        self.model = model
        self.host = host
        self.ollama_options = ollama_options if ollama_options is not None else build_ollama_options()
        self.centroid_lookup = get_centroid_lookup(self.building)
        # room ordering for the ranked rooms (--search_algorithm); BLR also needs the areas
        self.search_algorithm = search_algorithm
        self.rrf_k = rrf_k            # RRF constant k (--rrf_k), used by --search_algorithm rrf only
        self.areas = {s["name"]: s.get("area_m2") for s in self.building["spaces"]}
        # distance(a, b) for ordering; None = straight lines between centroids
        # (the default). main() sets navbim walking distances with --distance navbim.
        self.distance = None
        self.room_summaries = build_room_summaries(self.building)
        self.long_names = {s["name"]: s.get("long_name") or "" for s in self.building["spaces"]}
        # detection can use another model than interpretation/ranking (--detector_model)
        self.detector = VisualDetector(host, detector_model or model, self.ollama_options)
        # building_query answers come from <name>_full.json when there is one
        # (plan -> exact computation -> answer, see building_query.py);
        # otherwise the interpreter's answer from the room summary is used.
        self.htn = None   # HTNSearch when the HTN plans find_object / go_to_room (set in main)
        self.query_engine = None
        if full_json_path:
            self.query_engine = BuildingQueryEngine(full_json_path, host, model, self.ollama_options)
            print(f"NOTE: building questions are answered from {full_json_path}.", file=sys.stderr)

    # --- stage (a0): understand the input ---------------------------------

    def interpret(self, user_text):
        """Classify the raw input before doing anything else: is it a task at
        all, what kind, what is the target, and does the building model
        already record where that target is."""
        raw = interpret_task(self.host, self.model, user_text, self.room_summaries, self.history,
                             options=self.ollama_options)
        return validate_interpretation(raw, self.building)

    def _remember(self, user_text, outcome):
        self.history.append((user_text, outcome))
        self.history = self.history[-6:]

    # --- stages (a)+(b): rank + plan ---------------------------------------

    def rank_and_plan(self, task_description, exclude=()):
        """Semantic ranking -> softmax probabilities -> threshold -> optimal
        visit order. Split out from run_task so future callers (e.g. a real
        robot loop) can get the plan without the interactive prompts.

        `exclude` lists rooms already searched and ruled out. They are told
        to the model AND removed before the softmax, so the probability mass
        is redistributed over the rooms still in play — otherwise a room the
        IFC data strongly favours would keep ~all the mass even after the
        robot has physically checked it and found nothing."""
        exclude = set(exclude)
        note = None
        if exclude:
            note = ("The robot has ALREADY searched the following room(s) and the target "
                    "was NOT there, so give them 0.0: " + ", ".join(sorted(exclude)) + ".")
        rankings = call_ollama(self.host, self.model, task_description, self.room_summaries, note,
                               options=self.ollama_options)
        rankings = validate_rankings(rankings, self.building)
        rankings = [r for r in rankings if r["room"] not in exclude]
        rankings = softmax_probabilities(rankings, self.softmax_temp)

        candidates = select_candidates(rankings, self.prob_mass, self.min_prob)
        plan = order_rooms(candidates, self.centroid_lookup, self.start_room, self.search_algorithm,
                           distance=self.distance, areas=self.areas, rrf_k=self.rrf_k) if candidates else []
        return rankings, plan

    def plan_known_rooms(self, rooms, note):
        """Plan a route through rooms the building model already lists the
        target in — no ranking needed, the IFC data is the evidence. All
        rooms count as equally likely (probability 1.0 each, as before):
        Held-Karp ignores it, BLR then orders by 1 / (d * sqrt(A))."""
        entries = [{"room": r, "likelihood": 1.0, "probability": 1.0, "reasoning": note} for r in rooms]
        return order_rooms(entries, self.centroid_lookup, self.start_room, self.search_algorithm,
                           distance=self.distance, areas=self.areas, rrf_k=self.rrf_k)

    # --- stage (c): walk the plan -------------------------------------------

    def _label(self, room):
        ln = self.long_names.get(room)
        return f"{room} ({ln})" if ln and ln != room else room

    def _print_plan(self, plan, title):
        print(f"\n=== {title} (start = {self._label(self.start_room)}) ===")
        for i, stop in enumerate(plan, 1):
            rrf = (f"  rrf: p-rank {stop['rrf_probability_rank']}, d-rank {stop['rrf_distance_rank']}, "
                   f"score {stop['rrf_score']:.4f} (k={stop['rrf_k']:g}, {len(stop['rrf_step']['scores'])} "
                   f"room(s) ranked)" if "rrf_step" in stop else "")
            print(f"  {i}. {self._label(stop['room']):28s} p={stop['probability']:.3f}  "
                  f"+{stop['distance_from_previous_m']}m{rrf}")

    def walk(self, plan, task_description, detect=True):
        """Visit each stop in order. With detect=True, prompt for an image
        standing in for the camera capture and run detection; stop as soon
        as the target is found. Returns 'found', 'bye' (user ended the whole
        session), or None (walked everything without finding it)."""
        if detect:
            print("\nStarting inspection. At each stop, supply an image path standing "
                  "in for the robot's camera capture ('skip' to move on without one, "
                  "'bye' to end the whole session).")

        for i, stop in enumerate(plan, 1):
            room = stop["room"]
            print(f"\n[{i}/{len(plan)}] Arrived at {self._label(room)} "
                  f"(p={stop['probability']:.3f}: {stop['reasoning']})")
            if not detect:
                continue

            try:
                answer = input("  Image path (or 'skip'/'bye'): ").strip()
            except EOFError:
                answer = "bye"
            if answer.lower() == "bye":
                print("Ending session.")
                return "bye"
            if answer.lower() == "skip" or not answer:
                print(f"  Skipped {room} — no detection performed.")
                continue

            result = self.detector.detect(answer, task_description, self._label(room))
            if "error" in result:
                print(f"  DETECTION ERROR: {result['error']}")
                continue

            verdict = "FOUND" if result.get("found") else "not found"
            print(f"  Detection: {verdict} (confidence={result.get('confidence', '?')})")
            print(f"  {result.get('description', '')}")
            if result.get("found"):
                print(f"\nTarget found in {self._label(room)} after {i} stop(s).")
                return "found"

        print(f"\nPlan complete ({len(plan)} location(s) visited)"
              + (", target not found." if detect else "."))
        return None

    # --- full flow ------------------------------------------------------------

    def run_task(self, user_text):
        """Full interactive flow for one input. Returns 'bye' if the user
        ended the whole session mid-walk, else None."""
        print("\nInterpreting input...")
        interp = self.interpret(user_text)
        kind = interp["task_type"]

        if kind == "none":
            reply = interp["answer"] or ("I can find objects, go to rooms, or answer "
                                         "questions about the building.")
            print(reply)
            self._remember(user_text, f"not a task ({interp['reason']}); replied: {reply}")
            return None

        if kind == "building_query":
            if self.query_engine:
                answer, _, _ = self.query_engine.answer(user_text, self.history)
            else:
                answer = interp["answer"] or "The building model has no information on that."
            print(answer)
            self._remember(user_text, f"answered from building model: {answer}")
            return None

        if kind == "go_to_room":
            room = interp.get("resolved_room")
            if not room:
                print(f"Understood '{('go to ' + interp['target']) if interp['target'] else user_text}', "
                      f"but I can't pin that to a single "
                      f"room in this building ({interp['reason']}). Known rooms: "
                      + ", ".join(self._label(s["name"]) for s in self.building["spaces"]))
                self._remember(user_text, f"could not resolve room '{interp['target']}'")
                return None
            if self.htn is not None:
                return self.htn.run(self, interp, user_text)
            print(f"Task type: go_to_room -> {self._label(room)}")
            plan = self.plan_known_rooms([room], "navigation target")
            self._print_plan(plan, "Navigation plan")
            outcome = self.walk(plan, user_text, detect=False)
            self._remember(user_text, f"navigated to {self._label(room)}")
            return outcome

        # kind == "find_object"
        if self.htn is not None:
            return self.htn.run(self, interp, user_text)
        target = interp["target"] or user_text
        known = interp["rooms_with_target"]
        restricted = interp.get("resolved_room")
        print(f"Task type: find_object -> target = '{target}'"
              + (f", restricted to {self._label(restricted)}" if restricted else ""))

        if restricted:
            plan = self.plan_known_rooms([restricted], f"user asked to check this room for '{target}'")
            self._print_plan(plan, "Visit plan (room specified by user)")
            outcome = self.walk(plan, user_text, detect=True)
            self._remember(user_text, f"searched {self._label(restricted)} for '{target}': "
                           + ("found" if outcome == "found" else "not found"))
            return "bye" if outcome == "bye" else None

        if known:
            print(f"The building model records '{target}' in: "
                  + ", ".join(self._label(r) for r in known)
                  + ". Going there directly to verify.")
            plan = self.plan_known_rooms(known, f"'{target}' recorded here in the IFC model")
            self._print_plan(plan, "Visit plan (from building model)")
            outcome = self.walk(plan, user_text, detect=True)
            if outcome == "found":
                self._remember(user_text, f"found '{target}' at its recorded location")
                return None
            if outcome == "bye":
                return "bye"
            print(f"\n'{target}' was not confirmed at its recorded location(s); "
                  "falling back to semantic search over the remaining rooms.")

        print("\nQuerying VLM for room probabilities...")
        rankings, plan = self.rank_and_plan(user_text, exclude=known)

        print(f"\n=== Room probabilities (softmax, T={self.softmax_temp}) ===")
        for r in rankings:
            print(f"  p={r['probability']:.3f}  score={r['likelihood']:.2f}  "
                  f"{self._label(r['room']):28s} {r['reasoning']}")

        if not plan:
            print(f"\nNo room reached the minimum probability ({self.min_prob}).")
            self._remember(user_text, f"searched for '{target}': no plausible room")
            return None

        covered = sum(s["probability"] for s in plan)
        self._print_plan(plan, f"Visit plan ({len(plan)} room(s) covering {covered:.0%} of the probability)")
        outcome = self.walk(plan, user_text, detect=True)
        visited = ", ".join(self._label(s["room"]) for s in plan)
        self._remember(user_text, f"searched for '{target}' in {visited}: "
                       + ("found" if outcome == "found" else "not found"))
        return "bye" if outcome == "bye" else None


def main():
    parser = argparse.ArgumentParser(description="Interactive interpret->plan->navigate->detect loop.")
    parser.add_argument(
        "--cleaned_json", required=True,
        help="Building for ranking/planning: a v1 *_cleaned.json or a <name>_llm.json "
             "from clean_ifc.py.",
    )
    parser.add_argument(
        "--full_json", default=None,
        help="<name>_full.json used to answer building questions (sizes, colours, "
             "materials, counts). Defaults to the _full.json next to a given _llm.json; "
             "without one, questions are answered from the room summary only.",
    )
    parser.add_argument(
        "--start_room", default=None,
        help="Room the robot starts in. If omitted, or if the given name "
             "isn't in this building, falls back to the first room listed "
             "in the cleaned JSON (a warning/note is printed either way).",
    )
    parser.add_argument(
        "--prob_mass", type=float, default=DEFAULT_PROB_MASS,
        help=f"Visit the most likely rooms until they cover this much of the "
             f"probability mass (default {DEFAULT_PROB_MASS}). Scales with the "
             f"building: a sharp distribution gives 1-2 rooms, a flat one many.",
    )
    parser.add_argument(
        "--min_prob", "--threshold", dest="min_prob", type=float, default=DEFAULT_MIN_PROB,
        help=f"Never visit a room whose own probability is below this "
             f"(default {DEFAULT_MIN_PROB}). --threshold is accepted as an alias.",
    )
    parser.add_argument(
        "--softmax_temp", type=float, default=DEFAULT_SOFTMAX_TEMP,
        help=f"Softmax temperature applied to the model's 0-1 scores (default "
             f"{DEFAULT_SOFTMAX_TEMP}). Lower = sharper distribution.",
    )
    parser.add_argument("--model", default=DEFAULT_MODEL,
                        help=f"Model for interpreting tasks and ranking rooms (default {DEFAULT_MODEL}).")
    parser.add_argument(
        "--detector_model", default=DEFAULT_DETECTOR_MODEL,
        help=f"Vision model for the detect step (default {DEFAULT_DETECTOR_MODEL}). qwen3.5:9b, given "
             f"'Current location: Corridor', reported a fire extinguisher that was not in the image "
             f"(3 of 3 runs); {DEFAULT_DETECTOR_MODEL} did not (6 of 6), see navbim_setup_log.md D.",
    )
    parser.add_argument("--ollama_host", default=DEFAULT_OLLAMA_HOST)
    parser.add_argument(
        "--search_algorithm", choices=ALGORITHMS, default=DEFAULT_ALGORITHM,
        help="How the chosen rooms are ordered (default held_karp): held_karp = shortest tour, "
             "blr = BestLocalRatio, P / (d * sqrt(A)) (Izquierdo-Cordova et al., RoboCup 2016), "
             "needs room areas, rrf = Reciprocal Rank Fusion of the probability and distance ranks, "
             "sum of 1 / (k + rank) (Cormack et al., SIGIR 2009; k from --rrf_k). Rooms recorded in "
             "the IFC are still searched first; with blr and rrf they count as equally likely.",
    )
    parser.add_argument(
        "--rrf_k", type=float, default=DEFAULT_RRF_K,
        help=f"RRF constant k for --search_algorithm rrf (default {DEFAULT_RRF_K}, as in Cormack et al. "
             "2009); a finite number >= 0. Ignored by the other algorithms.",
    )
    add_ollama_args(parser)
    add_htn_args(parser)
    args = parser.parse_args()
    check_htn_args(parser, args)
    if not (math.isfinite(args.rrf_k) and args.rrf_k >= 0):
        parser.error(f"--rrf_k must be a finite number >= 0, got {args.rrf_k}")
    args.full_json = args.full_json or find_full_json(args.cleaned_json)

    session = SearchSession(args.cleaned_json, args.start_room, args.prob_mass,
                            args.min_prob, args.softmax_temp, args.model, args.ollama_host,
                            build_ollama_options(args.llm_temperature, args.seed),
                            full_json_path=args.full_json, search_algorithm=args.search_algorithm,
                            detector_model=args.detector_model, rrf_k=args.rrf_k)
    if args.no_htn and args.search_algorithm == "blr":
        bad = invalid_areas(list(session.areas), session.areas)
        if bad:
            print("ERROR: --search_algorithm blr needs a positive floor area (area_m2) for every room; "
                  + "; ".join(f"{r}: {why}" for r, why in bad.items())
                  + ". Use --search_algorithm held_karp or re-extract the IFC.", file=sys.stderr)
            sys.exit(2)
    if args.no_htn:
        if args.distance == "navbim":
            table = Path(args.distance_table) if args.distance_table else default_table_path(args.cleaned_json)
            guid_of = {s["name"]: s.get("guid") for s in session.building["spaces"]}
            problem = table_problem(table, [g for g in guid_of.values() if g])
            if problem:
                print(f"NOTE: {problem}. Visit order uses straight lines instead "
                      "(see README section 6 to make the table).", file=sys.stderr)
            else:
                lookup = session.centroid_lookup
                session.distance = table_distance(
                    table, guid_of, lambda a, b: euclidean(lookup[a], lookup[b]))
                print(f"NOTE: visit order uses navbim walking distances from {table}.", file=sys.stderr)
        if args.search_algorithm == "rrf" and (args.prob_mass < 1.0 or args.min_prob > 0.0):
            print(f"NOTE: RRF ranks only the rooms selected by --prob_mass {args.prob_mass:g} / --min_prob "
                  f"{args.min_prob:g}; use --prob_mass 1 --min_prob 0 to rank all rooms (same flags for every "
                  "algorithm you compare).", file=sys.stderr)
        print(f"NOTE: rooms are ordered with {args.search_algorithm}"
              + ("" if session.distance else " over straight lines") + ".", file=sys.stderr)
    if not args.no_htn:
        try:
            session.htn = HTNSearch.from_args(args, session)
        except Exception as e:
            print(f"ERROR: cannot set up HTN planning: {e}", file=sys.stderr)
            sys.exit(2)

    print("Interactive search session. Type a task, or 'bye' to exit "
          "(Ctrl-C cancels the current task).")
    while True:
        try:
            task = input("\nTask: ").strip()
        except (EOFError, KeyboardInterrupt):
            print("\nGoodbye.")
            break
        if task.lower() in ("bye", "exit", "quit"):
            print("Goodbye.")
            break
        if not task:
            continue
        # One input must never end the session: model failures and unexpected
        # errors are reported and the loop takes the next input.
        try:
            if session.run_task(task) == "bye":
                break
        except KeyboardInterrupt:
            print("\nTask cancelled.")
        except LLMError as e:
            print(f"Sorry, I could not complete that: {e}")
            session._remember(task, f"failed: {e}")
        except Exception as e:
            print(f"Sorry, something went wrong handling that input ({type(e).__name__}: {e}). "
                  f"Details are on stderr; please try again or rephrase.")
            traceback.print_exc()
            session._remember(task, f"failed with an internal error ({type(e).__name__})")


if __name__ == "__main__":
    main()
