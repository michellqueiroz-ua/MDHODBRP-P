#!/usr/bin/env python3
"""Local tests (no Gurobi, no solver) of the parsing in matheuristic.py and of audit_sa.py.

    python3 -m unittest test_matheuristic -v
"""

import tempfile
import unittest
from pathlib import Path

import audit_sa
import matheuristic as mh

INSTANCE = """id,earliest_departure,latest_departure,latest_arrival,direct_travel_time,stops_orgn,stops_dest
0,0,1000,5000,100,"[1]","[2]"
1,0,1000,5000,100,"[1]","[3]"
2,0,1000,5000,100,"[2]","[3]"
"""


def travel_time():
    rows = [[0 if i == j else 100 for j in range(4)] for i in range(4)]
    return ",0,1,2,3\n" + "\n".join(f"{i}," + ",".join(map(str, r)) for i, r in enumerate(rows)) + "\n"


def stop(i, station, passengers, arr, dep):
    return (f"  Stop {i}: Station {station} | Passengers: {len(passengers)} [{','.join(map(str, passengers))}]"
            f" | Arrival: {arr} | Departure: {dep} | Slack: 0 | Free capacity: 4")


def sa_text(path, urt=200, extra_old_run=True):
    """Vehicles 0 and 2 serve requests 0 and 1, vehicle 1 is idle, request 2 is UNSERVED."""
    first = (f"{path} 2 1 3 0.1 0 1.0 0 0 {urt} {urt} avgurt: 50 10 7 3 0.5 0.5 0.5 0.5 4 4 4 4 0.1 0.2 1.5 2\n")
    old = "OLD RUN LINE avgurt: 1\n\n=== VEHICLE ROUTES ===\n\nVehicle 1 (capacity: 99):\n\n" if extra_old_run else ""
    v0 = ["Vehicle 0 (capacity: 4):", stop(0, 0, [], 0, 0), stop(1, 1, [0], 100, 100), stop(2, 2, [0], 200, 200),
          stop(3, 0, [], 300, 300)]
    v2 = ["Vehicle 2 (capacity: 4):", stop(0, 0, [], 0, 0), stop(1, 1, [1], 100, 100), stop(2, 3, [1], 200, 200),
          stop(3, 0, [], 300, 300)]
    return (old + first + "\n=== VEHICLE ROUTES ===\n\n" + "\n".join(v0) + "\n\n" + "\n".join(v2) +
            "\n\n=== PASSENGER ASSIGNMENTS ===\nPassenger 0: Vehicle 0 | Ride time: 100 | Departure from home: 0\n"
            "Passenger 1: Vehicle 2 | Ride time: 100 | Departure from home: 0\nPassenger 2: UNSERVED (3rd party)\n")


class Files(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        # a folder with a space, like the Capital Region path
        (self.dir / "Capital Region").mkdir()
        self.instance = self.dir / "Capital Region" / "inst.csv"
        self.instance.write_text(INSTANCE, encoding="utf-8")
        self.tt = self.dir / "tt.csv"
        self.tt.write_text(travel_time(), encoding="utf-8")
        self.sa = self.dir / "sa.txt"

    def tearDown(self):
        self.tmp.cleanup()

    def load(self, text, fleet=None):
        self.sa.write_text(text, encoding="utf-8")
        row_of, records = mh.read_instance(str(self.instance))
        return records, mh.read_heuristic_solution(str(self.sa), row_of, fleet)

    def test_path_with_spaces_and_last_run_only(self):
        _, sol = self.load(sa_text(str(self.instance)))
        self.assertEqual(sol["reported"], 200.0)
        self.assertEqual(len(sol["vehicles"]), 3)
        self.assertEqual(sol["idle"], {1})
        self.assertEqual(sol["third"], {2})

    def test_idle_vehicle_gets_capacity_and_depot(self):
        _, sol = self.load(sa_text(str(self.instance)))
        self.assertEqual(sol["vehicles"], [(4, 0), (4, 0), (4, 0)])
        self.assertEqual(sol["routes"][1], [])
        self.assertEqual(sol["routes"][0], [("P", 0, 1), ("D", 0, 2)])

    def test_idle_capacity_unknown_needs_fleet(self):
        text = sa_text(str(self.instance)).replace("Vehicle 2 (capacity: 4)", "Vehicle 2 (capacity: 8)")
        with self.assertRaises(SystemExit):
            self.load(text)
        _, sol = self.load(text, fleet=[(4, 2), (8, 1)])
        self.assertEqual(sol["vehicles"][1], (4, 0))

    def test_sa_cost_from_times(self):
        _, sol = self.load(sa_text(str(self.instance)))
        costs = [mh.sa_route_cost(r, t) for r, t in zip(sol["routes"], sol["times"])]
        self.assertEqual(costs, [100, 0, 100])

    def test_ids_must_be_contiguous(self):
        self.instance.write_text(INSTANCE.replace("\n2,0", "\n5,0"), encoding="utf-8")
        with self.assertRaises(SystemExit):
            mh.read_instance(str(self.instance))

    def test_audit_clean_solution(self):
        records, sol = self.load(sa_text(str(self.instance)))
        found, recomputed = audit_sa.audit(records, mh.read_travel_time(str(self.tt)), sol)
        self.assertEqual(found, [])
        self.assertEqual(recomputed, 200)

    def test_audit_flags_violations(self):
        records, sol = self.load(sa_text(str(self.instance), urt=555))
        sol["times"][0][1] = (150, 150)   # drop-off of request 0 late for the next stop? no: ride 50 < 100
        found, _ = audit_sa.audit(records, mh.read_travel_time(str(self.tt)), sol)
        rules = {rule for rule, *_ in found}
        self.assertIn("total", rules)
        self.assertIn("ride", rules)
        self.assertIn("cost", rules)


if __name__ == "__main__":
    unittest.main()
