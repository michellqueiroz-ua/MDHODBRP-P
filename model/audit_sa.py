#!/usr/bin/env python3
"""
audit_sa.py - replay an SA/GR result against the rules of model v2 (no Gurobi, standard library only).

    python3 audit_sa.py --instance inst.csv --travel_time travel_time.csv --start SA_result.txt [more result files of the SAME fleet] [--out_dir audit_rules]

Takes the stop times the SA printed (arrival at a drop-off, departure at a pickup) as the model's
times T and tests every constraint of MDHODBRP_model_v2.cpp that a route has to meet:

  window_pickup   arrival at a pickup stop <= max over drop stops of (latest_arrival - tt1); latest_departure is NOT
                  checked (author decision 2026-11-11: only latest_arrival is hard)
  window_drop     T(drop-off) in [min over pickup stops of ed + tt1, latest_arrival]
  stop_choice     pickup station is in stops_orgn, drop-off station in stops_dest
  pair            each served request has exactly one pickup before its one drop-off, on one vehicle
  spacing         T(next) >= T(previous) + tt1(previous station, next station), tt1 = max(1, travel time)
  spacing_same    the same, only where both stops are at the SAME station (the model's 1 s minimum
                  against the SA's 0 s: an artefact class, not a real infeasibility)
  capacity        load after a pickup <= capacity
  ride            T(drop) - T(pickup) >= tt1(pickup station, drop station)
  cost            the SA's printed ride time of a passenger equals T(drop) - T(pickup)
  total           the result line's objective equals the sum of the ride times of served passengers

It prints one line per rule with the number of violations and writes the first violations to --out.
Run it before the matheuristic: a rule with violations explains why v2 cannot load a start route.
"""

import argparse
import csv
from collections import Counter
from pathlib import Path

from matheuristic import read_heuristic_solution, read_instance, read_travel_time


def audit(records, tt, sol):
    tt1 = lambda a, b: max(1, tt[a][b])
    found = []  # (rule, vehicle, row, detail)
    pick_t, drop_t, owner, pick_station = {}, {}, {}, {}
    pickups, drops = Counter(), Counter()
    ride_total = 0
    for k, (route, times) in enumerate(zip(sol["routes"], sol["times"])):
        cap = sol["vehicles"][k][0]
        load, previous = 0, None  # previous: (station, T) of the node before on this vehicle
        for (kind, row, station), (arrival, departure) in zip(route, times):
            rec = records[row]
            if kind == "P":
                t = departure
                pickups[row] += 1
                owner[row] = k
                pick_t[row] = t
                pick_station[row] = station
                load += 1
                late = max(rec["la"] - tt1(station, d) for d in rec["stops_d"])  # latest_departure is not hard
                if arrival > late:  # the vehicle is at the stop too late: v2 cannot load this
                    found.append(("window_pickup", k, row, f"arrival {arrival} window [{rec['ed']},{late}]"))
                elif not rec["ed"] <= t <= late:
                    found.append(("window_pickup_wait", k, row, f"departure {t} window [{rec['ed']},{late}]"))
                if station not in rec["stops_o"]:
                    found.append(("stop_choice", k, row, f"pickup at {station}"))
                if load > cap:
                    found.append(("capacity", k, row, f"load {load} > {cap}"))
            else:
                t = arrival
                drops[row] += 1
                drop_t[row] = t
                load -= 1
                early = min(rec["ed"] + tt1(o, station) for o in rec["stops_o"])
                if not early <= t <= rec["la"]:
                    found.append(("window_drop", k, row, f"T={t} window [{early},{rec['la']}]"))
                if station not in rec["stops_d"]:
                    found.append(("stop_choice", k, row, f"drop-off at {station}"))
                if owner.get(row) != k:
                    found.append(("pair", k, row, "drop-off without pickup on this vehicle"))
                elif row in pick_t and t - pick_t[row] < tt1(pick_station[row], station):
                    found.append(("ride", k, row, f"ride {t - pick_t[row]}"))
            if previous is None:  # model: T(first node) >= tt1(depot, its station)
                depot = sol["vehicles"][k][1]
                if t < tt1(depot, station):
                    found.append(("spacing", k, row, f"T={t} first stop {station} from depot {depot}"))
            if previous is not None:
                gap = tt1(previous[0], station)
                if t < previous[1] + gap:
                    rule = "spacing_same" if previous[0] == station else "spacing"
                    found.append((rule, k, row, f"T={t} previous T={previous[1]} + {gap}"))
            previous = (station, t)
    served = set(pickups)
    for row in served | set(drops):
        if pickups[row] != 1 or drops[row] != 1:
            found.append(("pair", owner.get(row, -1), row, f"{pickups[row]} pickups, {drops[row]} drop-offs"))
    for row in served & set(sol["third"]):
        found.append(("pair", owner[row], row, "served and listed UNSERVED"))
    for row in served:
        if row in drop_t:
            ride_total += drop_t[row] - pick_t[row]
            printed = sol["ride"].get(row)
            if printed is not None and printed != drop_t[row] - pick_t[row]:
                found.append(("cost", owner[row], row, f"printed {printed}, from times {drop_t[row] - pick_t[row]}"))
    missing = set(range(len(records))) - served - set(sol["third"])
    for row in sorted(missing):
        found.append(("pair", -1, row, "neither served nor UNSERVED in the output"))
    recomputed = ride_total  # the objective is the ride time of served passengers only
    if sol["reported"] is not None and abs(recomputed - sol["reported"]) > 0.5:
        found.append(("total", -1, -1, f"reported {sol['reported']:.0f}, recomputed {recomputed}"))
    return found, recomputed


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--instance", required=True)
    parser.add_argument("--travel_time", required=True)
    parser.add_argument("--start", required=True, nargs="+", help="result files of one instance and one fleet")
    parser.add_argument("--fleet", default="")
    parser.add_argument("--latest_arrival_shift", type=int, default=0,
                        help="seconds added to every latest_arrival; odbrp-parallel.cpp adds 3600")
    parser.add_argument("--out_dir", default="audit_rules", help="one csv with the first violations per result file")
    args = parser.parse_args()
    row_of, records = read_instance(args.instance)
    for rec in records:
        rec["la"] += args.latest_arrival_shift
    tt = read_travel_time(args.travel_time)
    fleet = [(int(c), int(n)) for c, n in (i.split(":") for i in args.fleet.split(","))] if args.fleet else None
    Path(args.out_dir).mkdir(parents=True, exist_ok=True)
    for start in args.start:
        sol = read_heuristic_solution(start, row_of, fleet)
        found, recomputed = audit(records, tt, sol)
        counts = Counter(rule for rule, *_ in found)
        bad_vehicles = {k for rule, k, *_ in found if k >= 0 and rule not in ("spacing_same", "window_pickup_wait")}
        n = len(records)
        print(f"{Path(start).name}: {len(sol['vehicles'])} vehicles ({len(sol['idle'])} idle), "
              f"{len(sol['third'])} of {n} requests with the third party ({100 * len(sol['third']) / n:.1f}%), "
              f"reported {sol['reported']}, recomputed from times {recomputed}")
        print(f"  ride time of served {recomputed}; reported - ride time = {sol['reported'] - recomputed:.0f}")
        print(f"  latest_arrival shift {args.latest_arrival_shift}")
        for rule in ["window_pickup", "window_pickup_wait", "window_drop", "stop_choice", "pair", "spacing",
                     "spacing_same", "capacity", "ride", "cost", "total"]:
            print(f"  {rule:18s} {counts.get(rule, 0)}")
        print(f"  vehicles with a real violation (not spacing_same, window_pickup_wait): {len(bad_vehicles)}")
        with open(Path(args.out_dir) / (Path(start).stem + "_rules.csv"), "w", encoding="utf-8", newline="") as f:
            w = csv.writer(f)
            w.writerow(["rule", "vehicle", "request_row", "detail"])
            w.writerows(found[:2000])


if __name__ == "__main__":
    main()
