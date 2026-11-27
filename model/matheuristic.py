#!/usr/bin/env python3
"""
matheuristic.py - improve an SA (or GR) solution by re-solving parts of it exactly with v2.

    python3 matheuristic.py --instance inst.csv --travel_time travel_time.csv --start SA_result.txt \
        --model ./model_v2 --out_dir mh_out [--time_budget 3600] [--part_vehicles 2] \
        [--max_part_requests 10] [--part_third 3] [--part_time 60] [--max_stops 5] [--threads 4] \
        [--fleet 4:30,8:10] [--audit_only] [--allow_infeasible]

Loop (MIP-based large neighbourhood search):
  1. Read the routes of the LAST run in the start file (odbrp-parallel.cpp appends to its output
     file). Vehicles that stay idle are not printed by the SA; they are added back (all vehicles
     0..N-1, N from the result line) with the capacity and depot the SA gave them.
  2. Price every route with v2 --fix_start: the same objective v2 optimises (ride time),
     with the best times for the fixed stop order. Third party costs 4 * direct_travel_time.
     The prices are written to audit.csv next to the SA's own cost of the route (from its
     arrival/departure times). A route that v2 cannot load stops the run (exit 2) unless
     --allow_infeasible is given; then it is frozen and counted with the SA cost.
  3. Pick a part: one vehicle, its nearest --part_vehicles - 1 vehicles (by travel time
     between their stops), one idle vehicle if there is one and up to --part_third nearby
     third-party requests.
  4. Re-solve the part with v2, started from the current routes (so never worse),
     for at most --part_time seconds. Keep the result when it is cheaper.
  5. Repeat with the next vehicle until --time_budget runs out or a full round over all
     vehicles gives no improvement.

--audit_only stops after step 2 (Phase A audit of model/heuristic consistency).
Only the standard library is used. Each part is an independent run of model_v2.

Writes to --out_dir:
  audit.csv            one row per vehicle: SA cost, model cost for the same stop order, status, warnings
  parts.csv            one row per part: which vehicles and requests, cost before/after, accepted
  solution.txt         the final routes (start-file format of model_v2)
  summary.txt          start cost, final cost, improvement, and the improvement per vehicle
  parts/               start, solution and log files of every part
"""

import argparse
import csv
import random
import re
import shlex
import subprocess
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path


# ---------------------------------------------------------------- input


def read_instance(path):
    """
    Requests file -> (row_of, records). records[row] has ed, ld, la, dtt, stops_o, stops_d.

    The SA indexes its passengers by the id in the first column and loops over 0..rows-1, so the
    ids must be 0..n-1 in file order; anything else makes SA results unusable here.
    """
    with open(path, encoding="utf-8", newline="") as f:
        rows = [r for r in csv.DictReader(f) if r and any(r.values())]
    id_column = next(iter(rows[0]))
    ids = [int(float(r[id_column])) for r in rows]
    if ids != list(range(len(rows))):
        raise SystemExit(f"{path}: the ids in column '{id_column}' are not 0..{len(rows) - 1} in file order; "
                         "the SA and this script both need that")
    records = [{
        "ed": int(float(r["earliest_departure"])), "ld": int(float(r["latest_departure"])),
        "la": int(float(r["latest_arrival"])), "dtt": int(float(r["direct_travel_time"])),
        "stops_o": [int(s) for s in re.findall(r"\d+", r["stops_orgn"])],
        "stops_d": [int(s) for s in re.findall(r"\d+", r["stops_dest"])],
    } for r in rows]
    return {i: i for i in ids}, records


def read_travel_time(path):
    with open(path, encoding="utf-8") as f:
        next(f)
        return [[int(float(c)) for c in line.rstrip("\n").split(",")[1:]] for line in f]


HEADER = re.compile(r"^(?P<path>.*?) (?P<served>\d+) (?P<third>\d+) (?P<total>\d+) (?:\S+ ){5}"
                    r"(?P<urt>\S+) (?P<best>\S+) avgurt: \S+ \S+ (?P<seed>\S+) (?P<nveh>\d+)(?: |$)")
STOP = re.compile(r"Stop (\d+): Station (\d+) \| Passengers: \d+ \[([^\]]*)\] \| Arrival: (-?\d+) \| Departure: (-?\d+)")


def read_heuristic_solution(path, row_of, fleet=None):
    """
    Routes of the last run in an odbrp-parallel.cpp result file.

    Returns a dict:
      vehicles  [(capacity, depot)] for ALL vehicles 0..N-1 (idle ones included)
      routes    [[("P"|"D", row, station)]], at a stop drop-offs come before pickups
      times     [[(arrival, departure)]] per route stop, same order as routes (for the audit)
      third     set of third-party rows
      ride      {row: ride time} as printed in the passenger section
      reported  best_total_user_ride_time of the result line (the objective), or None
      idle      set of vehicle ids the SA did not print
    fleet: optional [(capacity, count)] in the SA's vehicle-id order (type by type).
    """
    text = Path(path).read_text(encoding="utf-8", errors="replace")
    cut = text.rfind("=== VEHICLE ROUTES ===")
    if cut < 0:
        raise SystemExit(f"{path}: no '=== VEHICLE ROUTES ===' section")
    head_lines = [l for l in text[:cut].splitlines() if "avgurt:" in l]
    header = HEADER.match(head_lines[-1]) if head_lines else None
    reported = float(header.group("best")) if header else None
    n_vehicles = int(header.group("nveh")) if header else None
    tail = text[cut:]
    routes_part, _, passengers_part = tail.partition("=== PASSENGER ASSIGNMENTS ===")

    printed = {}
    for block in re.split(r"^Vehicle ", routes_part, flags=re.M)[1:]:
        m = re.match(r"(\d+) \(capacity: (\d+)\)", block)
        v, cap = int(m.group(1)), int(m.group(2))
        stops = [(int(s), int(st), pas, int(a), int(d)) for s, st, pas, a, d in STOP.findall(block)]
        depot = stops[0][1]
        on_board, route, times = set(), [], []
        for _, station, passengers, arrival, departure in stops[1:]:
            ids = [int(p) for p in re.findall(r"-?\d+", passengers)]
            drops = [p for p in ids if p in on_board]
            picks = [p for p in ids if p not in on_board]
            for p in drops:
                route.append(("D", row_of[p], station))
                times.append((arrival, departure))
                on_board.discard(p)
            for p in picks:
                route.append(("P", row_of[p], station))
                times.append((arrival, departure))
                on_board.add(p)
        printed[v] = (cap, depot, route, times)

    if n_vehicles is None:
        n_vehicles = max(printed) + 1
    idle = set(range(n_vehicles)) - set(printed)
    capacity_of = {}
    if fleet:
        expanded = [c for c, n in fleet for _ in range(n)]
        if len(expanded) != n_vehicles:
            raise SystemExit(f"--fleet describes {len(expanded)} vehicles, the SA had {n_vehicles}")
        capacity_of = dict(enumerate(expanded))
        for v, (cap, *_rest) in printed.items():
            if expanded[v] != cap:
                raise SystemExit(f"--fleet gives vehicle {v} capacity {expanded[v]}, the SA printed {cap}")
    depots = {v: p[1] for v, p in printed.items()}
    # depots are handed out round robin by vehicle id: find the smallest cycle that fits the printed ones
    cycle = next((d for d in range(1, n_vehicles + 1)
                  if all(depots[v] == depots[u] for v in depots for u in depots if v % d == u % d)), 1)
    depot_of_slot = {v % cycle: depots[v] for v in depots}

    vehicles, routes, times = [], [], []
    for v in range(n_vehicles):
        if v in printed:
            cap, depot, route, t = printed[v]
        else:
            lower = max((u for u in printed if u < v), default=None)
            upper = min((u for u in printed if u > v), default=None)
            cap = capacity_of.get(v)
            if cap is None and lower is not None and upper is not None and printed[lower][0] == printed[upper][0]:
                cap = printed[lower][0]
            if cap is None:
                raise SystemExit(f"idle vehicle {v}: its capacity is not known, give --fleet cap:count,... "
                                 "in the SA's vehicle order")
            depot = depot_of_slot.get(v % cycle, next(iter(depots.values())))
            route, t = [], []
        vehicles.append((cap, depot))
        routes.append(route)
        times.append(t)

    third = {row_of[int(p)] for p in re.findall(r"^Passenger (\d+): UNSERVED", passengers_part, flags=re.M)}
    ride = {row_of[int(p)]: int(r) for p, r in
            re.findall(r"^Passenger (\d+): Vehicle -?\d+ \| Ride time: (-?\d+)", passengers_part, flags=re.M)}
    return {"vehicles": vehicles, "routes": routes, "times": times, "third": third, "ride": ride,
            "reported": reported, "idle": idle, "total": int(header.group("total")) if header else None,
            "path": header.group("path") if header else None}


def sa_route_cost(route, times):
    """Ride time of a route from the SA's own times: arrival at the drop-off - departure at the pickup."""
    pick = {}
    cost = 0
    for (kind, row, _), (arrival, departure) in zip(route, times):
        if kind == "P":
            pick[row] = departure
        else:
            cost += arrival - pick[row]
    return cost


# ---------------------------------------------------------------- model_v2 runs


class Solver:
    def __init__(self, args):
        self.args = args
        self.dir = Path(args.out_dir) / "parts"
        self.dir.mkdir(parents=True, exist_ok=True)
        self.runs = 0
        self.warnings = {}
        self.lock = threading.Lock()

    def run(self, name, vehicles, routes, third, fix=False, threads=None):
        """
        One model_v2 run on these vehicles, their routes and the given third-party rows.
        Returns (routes, third, vehicle costs, status, bound, seconds) or None without a solution.
        The warnings of the model log are kept in self.warnings[name].
        """
        with self.lock:
            self.runs += 1
        rows = sorted({r for route in routes for _, r, _ in route} | set(third))
        if not rows:  # nothing to serve: empty routes cost 0
            return [[] for _ in vehicles], set(), [0.0] * len(vehicles), 2, 0.0, 0.0
        start = self.dir / f"{name}.start.txt"
        solution = self.dir / f"{name}.solution.txt"
        with open(start, "w", encoding="utf-8", newline="\n") as f:
            for k, route in enumerate(routes):
                f.write(f"ROUTE {k} " + " ".join(f"{kind}:{r}:{s}" for kind, r, s in route) + "\n")
            for r in sorted(third):
                f.write(f"THIRDPARTY {r}\n")
        if solution.exists():
            solution.unlink()
        command = shlex.split(self.args.model) + [
            "--filename_requests", self.args.instance,
            "--filename_travel_time", self.args.travel_time,
            "--output_file", str(self.dir / f"{name}.results.txt"),
            "--request_subset", ",".join(map(str, rows)),
            "--vehicles", ",".join(f"{c}:{d}" for c, d in vehicles),
            "--start_file", str(start), "--solution_file", str(solution),
            "--time_limit", str(self.args.part_time),
            "--threads", str(threads if threads else self.args.threads),
        ]
        command += ["--third_party_factor", "0", "--unserved_penalty", str(self.args.unserved_penalty)]
        if self.args.latest_arrival_shift:
            command += ["--latest_arrival_shift", str(self.args.latest_arrival_shift)]
        if self.args.max_stops and not fix:  # pricing keeps the start's stops anyway
            command += ["--max_stops", str(self.args.max_stops)]
        if fix:
            command.append("--fix_start")
            if self.args.same_station_gap != 1:
                command += ["--same_station_gap", str(self.args.same_station_gap)]
        began = time.time()
        log_path = self.dir / f"{name}.log"
        with open(log_path, "w", encoding="utf-8") as log:
            subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=False)
        seconds = time.time() - began
        lines = log_path.read_text(encoding="utf-8", errors="replace").splitlines()
        self.warnings[name] = [l for l in lines if l.startswith(("warning", "start file", "cannot", "no solution"))
                               or "INCOMPLETE" in l]
        if not solution.exists():
            return None
        new_routes = [[] for _ in vehicles]
        new_third, costs, status, bound = set(), [0.0] * len(vehicles), None, None
        for line in solution.read_text(encoding="utf-8").splitlines():
            words = line.split()
            if not words:
                continue
            if words[0] == "ROUTE":
                k = int(words[1])
                for stop in words[2:]:
                    kind, r, s = stop.split(":")
                    new_routes[k].append((kind, int(r), int(s)))
            elif words[0] == "VEHCOST":
                costs[int(words[1])] = float(words[2])
            elif words[0] == "THIRDPARTY":
                new_third.add(int(words[1]))
            elif words[0] == "OBJECTIVE":
                bound, status = float(words[3]), int(words[5])
        if fix and any("INCOMPLETE" in w for w in self.warnings[name]):
            return None  # the start was not fully loaded: the price is not the price of this route
        return new_routes, new_third, costs, status, bound, seconds


# ---------------------------------------------------------------- the loop


def route_stations(route, depot):
    return [s for _, _, s in route] or [depot]


def closeness(tt, a, b):
    """Mean travel time from each station of a to the nearest station of b, both ways."""
    one = sum(min(tt[x][y] for y in b) for x in a) / len(a)
    two = sum(min(tt[y][x] for x in a) for y in b) / len(b)
    return (one + two) / 2


def parse_fleet(text):
    if not text:
        return None
    return [(int(c), int(n)) for c, n in (item.split(":") for item in text.split(","))]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--instance", required=True)
    parser.add_argument("--travel_time", required=True)
    parser.add_argument("--start", required=True, help="odbrp-parallel.cpp result file (SA or GR)")
    parser.add_argument("--model", default="./model_v2")
    parser.add_argument("--out_dir", default="mh_out")
    parser.add_argument("--time_budget", type=float, default=3600, help="seconds for the whole loop")
    parser.add_argument("--part_vehicles", type=int, default=2)
    # v2 proves 5 requests optimal in seconds; 10 leave a 25% gap after 1 h
    parser.add_argument("--max_part_requests", type=int, default=10)
    parser.add_argument("--part_third", type=int, default=3, help="third-party requests added to a part")
    parser.add_argument("--part_time", type=float, default=60, help="Gurobi time limit per part")
    parser.add_argument("--max_stops", type=int, default=0, help="candidate stops per side in a part (0 = all)")
    parser.add_argument("--threads", type=int, default=4, help="cores of the job: Gurobi threads per part, "
                        "and parallel one-thread pricing runs")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--fleet", default="", help="capacity:count per vehicle type in the SA's vehicle order, "
                        "e.g. 4:30,8:10; needed only when the idle vehicles' capacity cannot be inferred")
    parser.add_argument("--latest_arrival_shift", type=int, default=0,
                        help="seconds added to every latest_arrival in the model. 0 = the CSV values (the SA "
                        "since 2026-11-10). SA builds from before that added 3600: use 3600 to price those.")
    parser.add_argument("--unserved_penalty", type=float, default=1e6,
                        help="seconds per unserved request, a lexicographic device (more served wins, then less ride "
                        "time); the objective itself is the sum of the ride times of served passengers")
    parser.add_argument("--same_station_gap", type=int, default=1,
                        help="seconds the model demands between two nodes at the same station; 0 is used only in "
                        "pricing (--fix_start), where the SA's 0 s stops at one station then load")
    parser.add_argument("--audit_sample", type=int, default=0,
                        help="with --audit_only: price only this many randomly chosen vehicles with a route "
                        "(0 = all). Each price is one model start that reads the whole matrix; 2000 vehicles are slow")
    parser.add_argument("--audit_only", action="store_true", help="price the start routes, write audit.csv, stop")
    parser.add_argument("--allow_infeasible", action="store_true",
                        help="keep going when v2 cannot load a start route (it is frozen, SA cost counted)")
    args = parser.parse_args()
    random.seed(args.seed)
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)

    row_of, records = read_instance(args.instance)
    dtt = [r["dtt"] for r in records]
    pickups = [r["stops_o"] for r in records]
    sol = read_heuristic_solution(args.start, row_of, parse_fleet(args.fleet))
    if sol["total"] is not None and sol["total"] != len(records):
        raise SystemExit(f"{args.start}: the last run has {sol['total']} passengers, the instance {len(records)} rows "
                         "(another run's output?)")
    if sol["path"] is not None and Path(sol["path"]).name != Path(args.instance).name:
        print(f"WARNING: the last run in {args.start} used {sol['path']}, not {args.instance}")
    vehicles, routes, third, reported = sol["vehicles"], sol["routes"], sol["third"], sol["reported"]
    solver = Solver(args)
    began = time.time()

    # price the start, one vehicle at a time, `threads` single-thread runs at once
    sa_cost = [sa_route_cost(routes[k], sol["times"][k]) for k in range(len(routes))]
    to_price = list(range(len(routes)))
    if args.audit_only and args.audit_sample:
        with_route = [k for k in to_price if routes[k]]
        to_price = sorted(random.sample(with_route, min(args.audit_sample, len(with_route))))
    priced = set(to_price)
    with ThreadPoolExecutor(max_workers=max(1, args.threads)) as pool:
        done = dict(zip(to_price, pool.map(lambda k: solver.run(f"price_v{k}", [vehicles[k]], [routes[k]], set(),
                                                                fix=True, threads=1), to_price)))
    results = [done.get(k, "skip") for k in range(len(routes))]
    cost, skip = [], set()
    with open(out / "audit.csv", "w", encoding="utf-8", newline="") as f:
        audit = csv.writer(f)
        audit.writerow(["vehicle", "capacity", "idle", "requests", "sa_cost", "model_cost", "difference", "status",
                        "warnings"])
        for k, result in enumerate(results):
            requests = len(routes[k]) // 2
            warning = " || ".join(solver.warnings.get(f"price_v{k}", []))
            if isinstance(result, str):  # not in the sample
                cost.append(float(sa_cost[k]))
                continue
            if result is None:
                skip.add(k)
                cost.append(float(sa_cost[k]))
                audit.writerow([k, vehicles[k][0], int(k in sol["idle"]), requests, sa_cost[k], "", "",
                                "NOT LOADABLE", warning])
            else:
                cost.append(result[2][0])
                audit.writerow([k, vehicles[k][0], int(k in sol["idle"]), requests, sa_cost[k], f"{result[2][0]:.0f}",
                                f"{result[2][0] - sa_cost[k]:.0f}", "ok", warning])
    third_cost = lambda rows: args.unserved_penalty * len(rows)  # not part of the objective, see --unserved_penalty
    total = lambda: sum(cost) + third_cost(third)
    start_total = total()
    start_unserved = len(third)
    # objective: sum of the ride times of served passengers; unserved requests only count through the penalty
    print(f"start: {len(routes)} vehicles ({len(sol['idle'])} idle), {len(third)} unserved, ride time {sum(cost):.0f}"
          f" (the start file reports {reported}); {len(skip)} routes not loadable in v2")
    if skip:
        print(f"vehicles not loadable: {sorted(skip)}; reasons in {out / 'audit.csv'}")
        if not args.allow_infeasible and not args.audit_only:
            raise SystemExit(2)
    if args.audit_only:
        return
    tt = read_travel_time(args.travel_time)  # only the loop needs it (a big matrix as Python lists)

    log = open(out / "parts.csv", "w", encoding="utf-8", newline="")
    writer = csv.writer(log)
    writer.writerow(["part", "vehicles", "requests", "third_party_in", "cost_before", "cost_after",
                     "improvement", "status", "bound", "seconds", "accepted"])
    gain_per_vehicle = [0.0] * len(routes)
    part, rounds_without_gain = 0, 0
    order = [k for k in range(len(routes)) if k not in skip]
    while time.time() - began < args.time_budget and rounds_without_gain < 1 and order:
        random.shuffle(order)
        improved_this_round = False
        for seed in order:
            if time.time() - began >= args.time_budget:
                break
            stations = {k: route_stations(routes[k], vehicles[k][1]) for k in order}
            nearest = sorted((k for k in order if k != seed), key=lambda k: closeness(tt, stations[seed], stations[k]))
            group = [seed] + nearest[: args.part_vehicles - 1]
            while len(group) > 1 and sum(len(routes[k]) for k in group) // 2 > args.max_part_requests:
                group.pop()
            if third and not any(not routes[k] for k in group):  # room to absorb a third-party request
                idle = [k for k in order if not routes[k] and k not in group]
                if idle:
                    group.append(max(idle, key=lambda k: vehicles[k][0]))
            part_stations = [s for k in group for s in stations[k]]
            room = max(0, args.max_part_requests - sum(len(routes[k]) for k in group) // 2)
            # third-party requests whose nearest pickup stop is closest to the part
            distance = lambda r: min((tt[s][p] for s in part_stations for p in pickups[r]), default=float("inf"))
            extra = sorted(third, key=distance)[: min(room, args.part_third)]

            part += 1
            before = sum(cost[k] for k in group) + third_cost(extra)
            result = solver.run(f"part{part:04d}", [vehicles[k] for k in group], [routes[k] for k in group], set(extra))
            if result is None:
                writer.writerow([part, " ".join(map(str, group)), sum(len(routes[k]) for k in group) // 2,
                                 len(extra), f"{before:.0f}", "", "", "no solution", "", "", 0])
                continue
            new_routes, new_third, new_costs, status, bound, seconds = result
            after = sum(new_costs) + third_cost(new_third)
            accepted = after < before - 0.5
            writer.writerow([part, " ".join(map(str, group)), sum(len(routes[k]) for k in group) // 2 + len(extra),
                             len(extra), f"{before:.0f}", f"{after:.0f}", f"{before - after:.0f}",
                             status, f"{bound:.0f}", f"{seconds:.1f}", int(accepted)])
            log.flush()
            if accepted:
                improved_this_round = True
                for i, k in enumerate(group):
                    gain_per_vehicle[k] += cost[k] - new_costs[i]
                    routes[k], cost[k] = new_routes[i], new_costs[i]
                third = (third - set(extra)) | new_third
                print(f"part {part}: vehicles {group} {before:.0f} -> {after:.0f}, total {total():.0f}")
        rounds_without_gain = 0 if improved_this_round else rounds_without_gain + 1
    log.close()

    with open(out / "solution.txt", "w", encoding="utf-8", newline="\n") as f:
        for k, route in enumerate(routes):
            f.write(f"ROUTE {k} " + " ".join(f"{kind}:{r}:{s}" for kind, r, s in route) + "\n")
        for r in sorted(third):
            f.write(f"THIRDPARTY {r}\n")
    end_total = total()
    with open(out / "summary.txt", "w", encoding="utf-8") as f:
        f.write(f"start cost {start_total:.0f} (start file reports {reported})\n")
        f.write(f"final cost {end_total:.0f}\n")
        f.write(f"improvement {start_total - end_total:.0f} ({100 * (start_total - end_total) / start_total:.2f}%)\n")
        f.write(f"parts solved {part}, model runs {solver.runs}, seconds {time.time() - began:.0f}\n")
        f.write(f"third party {len(third)}\n")
        f.write("improvement per vehicle (where SA left the most):\n")
        for k in sorted(range(len(routes)), key=lambda k: -gain_per_vehicle[k]):
            if gain_per_vehicle[k] > 0:
                f.write(f"  vehicle {k} (capacity {vehicles[k][0]}): {gain_per_vehicle[k]:.0f}\n")
    print((out / "summary.txt").read_text(encoding="utf-8"))


if __name__ == "__main__":
    main()
