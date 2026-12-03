#!/usr/bin/env python3
"""Automated regression tests for mdodbrp_static.cpp using audit_sa.py and matheuristic.py."""

import csv
import math
import os
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "model"))

import audit_sa  # noqa: E402
import csv
import matheuristic as mh  # noqa: E402

REAL_RULES = {
    "window_pickup",
    "window_pickup_wait",
    "window_drop",
    "stop_choice",
    "pair",
    "spacing",
    "capacity",
    "ride",
    "cost",
    "total",
}


def write_travel_time_csv(path: Path, n: int, base_tt: int = 100, asymmetric: bool = True) -> None:
    lines = ["," + ",".join(str(j) for j in range(n))]
    for i in range(n):
        row = []
        for j in range(n):
            if i == j:
                row.append("0")
            elif asymmetric:
                row.append(str(base_tt + (i * 7 + j * 13) % 50))
            else:
                row.append(str(base_tt))
        lines.append(f"{i}," + ",".join(row))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_fast_uniform_tt_csv(path: Path, n: int, val: int = 100) -> None:
    header = "," + ",".join(str(j) for j in range(n)) + "\n"
    row_tail = "," + ",".join([str(val)] * n) + "\n"
    with open(path, "w", encoding="utf-8") as f:
        f.write(header)
        for i in range(n):
            f.write(str(i))
            f.write(row_tail)


def write_requests_csv(path: Path, rows, mode: str = "standard") -> None:
    if mode == "standard":
        hdr = (
            ",time_stamp,reaction_time,origin,originnode_drive,destination,destinationnode_drive,"
            "max_walking,walk_speed,earliest_departure,latest_departure,direct_travel_time,direct_distance,"
            "stops_orgn,stops_orgn_walking_distance,latest_arrival,stops_dest,stops_dest_walking_distance,"
            "seed_location,reqid\n"
        )
    elif mode == "commuting":
        hdr = (
            ",time_stamp,reaction_time,time2_stamp,reaction2_time,origin,originnode_drive,"
            "destination,destinationnode_drive,max_walking,walk_speed,earliest_departure,latest_departure,"
            "earliest2_departure,latest2_departure,direct_travel_time,direct_distance,"
            "stops_orgn,stops_orgn_walking_distance,latest_arrival,latest2_arrival,"
            "stops_dest,stops_dest_walking_distance,seed_location,reqid\n"
        )
    elif mode == "festival":
        hdr = (
            ",time_stamp,reaction_time,time2_stamp,reaction2_time,time3_stamp,reaction3_time,"
            "origin,originnode_drive,destination,destinationnode_drive,max_walking,walk_speed,"
            "earliest_departure,latest_departure,earliest2_departure,latest2_departure,"
            "earliest3_departure,latest3_departure,direct_travel_time,direct_distance,"
            "stops_orgn,stops_orgn_walking_distance,latest_arrival,latest2_arrival,latest3_arrival,"
            "stops_dest,stops_dest_walking_distance,seed_location,reqid\n"
        )
    else:
        raise ValueError(mode)

    with open(path, "w", encoding="utf-8") as f:
        f.write(hdr)
        for idx, r in enumerate(rows):
            ed = r["ed"]
            ld = r["ld"]
            la = r["la"]
            dtt = r.get("dtt", 100)
            so = "[" + ", ".join(map(str, r["so"])) + "]"
            sd = "[" + ", ".join(map(str, r["sd"])) + "]"
            wo = "[" + ", ".join(map(str, r.get("wo", [50] * len(r["so"])))) + "]"
            wd = "[" + ", ".join(map(str, r.get("wd", [50] * len(r["sd"])))) + "]"
            if mode == "standard":
                f.write(
                    f'{idx},0,0,0,0,0,0,300,1.25,{ed},{ld},{dtt},1000,"{so}","{wo}",{la},"{sd}","{wd}",1,{idx}\n'
                )
            elif mode == "commuting":
                ed2 = r.get("ed2", ed + 1000)
                ld2 = r.get("ld2", ld + 1000)
                la2 = r.get("la2", la + 1000)
                f.write(
                    f'{idx},0,0,10,0,0,0,0,0,300,1.25,{ed},{ld},{ed2},{ld2},{dtt},1000,'
                    f'"{so}","{wo}",{la},{la2},"{sd}","{wd}",1,{idx}\n'
                )
            else:
                ed2 = r.get("ed2", ed + 1000)
                ld2 = r.get("ld2", ld + 1000)
                la2 = r.get("la2", la + 1000)
                ed3 = r.get("ed3", ed + 2000)
                ld3 = r.get("ld3", ld + 2000)
                la3 = r.get("la3", la + 2000)
                f.write(
                    f'{idx},0,0,10,0,20,0,0,0,0,0,300,1.25,{ed},{ld},{ed2},{ld2},{ed3},{ld3},{dtt},1000,'
                    f'"{so}","{wo}",{la},{la2},{la3},"{sd}","{wd}",1,{idx}\n'
                )


class TestMdodbrpStatic(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._tmp = tempfile.TemporaryDirectory()
        cls.build_dir = Path(cls._tmp.name)
        exe_ext = ".exe" if os.name == "nt" else ""
        cls.opt_bin = cls.build_dir / f"mdodbrp_static{exe_ext}"
        cls.dbg_bin = cls.build_dir / f"mdodbrp_static_dbg{exe_ext}"
        src = ROOT / "mdodbrp_static.cpp"

        subprocess.run(
            ["g++", "-fopenmp", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(cls.opt_bin)],
            check=True,
        )
        subprocess.run(
            [
                "g++",
                "-fopenmp",
                "-std=c++17",
                "-O1",
                "-g",
                "-D_GLIBCXX_DEBUG",
                "-Wall",
                "-Wextra",
                "-Werror",
                str(src),
                "-o",
                str(cls.dbg_bin),
            ],
            check=True,
        )

    @classmethod
    def tearDownClass(cls):
        cls._tmp.cleanup()

    def run_solver(self, binary: Path, args, check=True, cwd=None):
        return subprocess.run([str(binary)] + args, capture_output=True, text=True, check=check, cwd=cwd)

    def assert_audit_clean(self, inst_path: Path, tt_path: Path, out_path: Path, fleet=None):
        row_of, records = mh.read_instance(str(inst_path))
        sol = mh.read_heuristic_solution(str(out_path), row_of, fleet=fleet)
        found, recomputed = audit_sa.audit(records, mh.read_travel_time(str(tt_path)), sol)
        real_found = [f for f in found if f[0] in REAL_RULES]
        self.assertEqual(real_found, [], f"Real audit violations found: {real_found[:10]}")
        if sol["reported"] is not None:
            self.assertAlmostEqual(sol["reported"], recomputed, places=5)
        return sol, recomputed

    def test_standard_greedy_and_sa_audit_clean(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            tt = d / "tt.csv"
            inst = d / "inst.csv"
            out_gr = d / "gr.txt"
            out_sa = d / "sa.txt"
            write_travel_time_csv(tt, 12, base_tt=100, asymmetric=True)
            rows = [
                {"ed": 100, "ld": 500, "la": 1500, "so": [1, 2], "sd": [4, 5]},
                {"ed": 120, "ld": 520, "la": 1600, "so": [2, 3], "sd": [6, 7]},
                {"ed": 150, "ld": 600, "la": 1700, "so": [3, 4], "sd": [8, 9]},
                {"ed": 400, "ld": 900, "la": 2000, "so": [5, 6], "sd": [10, 11]},
                {"ed": 450, "ld": 950, "la": 2100, "so": [7, 8], "sd": [1, 2]},
                {"ed": 500, "ld": 1000, "la": 2200, "so": [9, 10], "sd": [3, 4]},
                {"ed": 600, "ld": 1100, "la": 2300, "so": [4, 5], "sd": [11, 2]},
                {"ed": 700, "ld": 1200, "la": 2400, "so": [6, 7], "sd": [8, 10]},
            ]
            write_requests_csv(inst, rows, mode="standard")

            base_args = [
                "--filename_requests", "3", str(inst),
                "--filename_travel_time", str(tt),
                "--number_depots", "2", "--depot", "0", "1",
                "--type_vehicles", "2", "--capacity_vehicles", "4", "8",
                "--fleet", "2", "1",
                "--seed", "7",
            ]
            self.run_solver(self.dbg_bin, base_args + ["--greedy_only", "--output_file", str(out_gr)])
            self.run_solver(
                self.dbg_bin,
                base_args + ["--max_static_iterations", "1500", "--output_file", str(out_sa)],
            )

            sol_gr, urt_gr = self.assert_audit_clean(inst, tt, out_gr, fleet=[(4, 2), (8, 1)])
            sol_sa, urt_sa = self.assert_audit_clean(inst, tt, out_sa, fleet=[(4, 2), (8, 1)])
            obj_gr = urt_gr + sum(rows[r].get("dtt", 100) * 4 for r in sol_gr["third"])
            obj_sa = urt_sa + sum(rows[r].get("dtt", 100) * 4 for r in sol_sa["third"])
            self.assertLessEqual(obj_sa, obj_gr)

            summary = out_sa.read_text(encoding="utf-8").splitlines()[0].split()
            pass_per_km = float(summary[4])
            self.assertTrue(math.isfinite(pass_per_km) and pass_per_km > 0.0)

    def test_request_stop_equals_depot_station(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            tt = d / "tt.csv"
            inst = d / "inst.csv"
            out = d / "out.txt"
            write_travel_time_csv(tt, 6, base_tt=60, asymmetric=False)
            rows = [
                {"ed": 100, "ld": 400, "la": 1000, "so": [0], "sd": [3]},
                {"ed": 150, "ld": 500, "la": 1100, "so": [2], "sd": [0]},
                {"ed": 300, "ld": 700, "la": 1300, "so": [0], "sd": [0]},
            ]
            write_requests_csv(inst, rows)
            self.run_solver(
                self.dbg_bin,
                [
                    "--filename_requests", "3", str(inst),
                    "--filename_travel_time", str(tt),
                    "--number_depots", "1", "--depot", "0",
                    "--type_vehicles", "1", "--capacity_vehicles", "4",
                    "--fleet", "2", "--output_file", str(out),
                    "--max_static_iterations", "300",
                ],
            )
            self.assert_audit_clean(inst, tt, out, fleet=[(4, 2)])

    def test_long_route_over_85_stops_on_single_vehicle(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            tt = d / "tt.csv"
            inst = d / "inst.csv"
            out = d / "out.txt"
            write_travel_time_csv(tt, 6, base_tt=20, asymmetric=False)
            rows = []
            for k in range(45):
                t0 = 100 + k * 200
                rows.append({"ed": t0, "ld": t0 + 100, "la": t0 + 300, "dtt": 20, "so": [1 + (k % 2)], "sd": [3 + (k % 2)]})
            write_requests_csv(inst, rows)

            res = self.run_solver(
                self.dbg_bin,
                [
                    "--filename_requests", "3", str(inst),
                    "--filename_travel_time", str(tt),
                    "--number_depots", "1", "--depot", "0",
                    "--type_vehicles", "1", "--capacity_vehicles", "4",
                    "--fleet", "1", "--output_file", str(out),
                    "--max_static_iterations", "200",
                ],
            )
            self.assertIn("served=45/45", res.stdout)
            sol, _ = self.assert_audit_clean(inst, tt, out, fleet=[(4, 1)])
            self.assertEqual(len(sol["routes"][0]), 90)

    def test_exceeds_old_static_station_and_passenger_caps(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            # 1) Stations > 4000 (old maxstations=4000)
            tt_big = d / "tt_big.csv"
            inst_st = d / "inst_st.csv"
            out_st = d / "out_st.txt"
            write_fast_uniform_tt_csv(tt_big, 4050, val=100)
            rows_st = [
                {"ed": 200, "ld": 600, "la": 1500, "so": [4010], "sd": [4040]},
                {"ed": 300, "ld": 700, "la": 1600, "so": [4020], "sd": [4049]},
            ]
            write_requests_csv(inst_st, rows_st)
            res_st = self.run_solver(
                self.opt_bin,
                [
                    "--filename_requests", "3", str(inst_st),
                    "--filename_travel_time", str(tt_big),
                    "--number_depots", "1", "--depot", "4005",
                    "--type_vehicles", "1", "--capacity_vehicles", "4",
                    "--fleet", "1", "--output_file", str(out_st), "--greedy_only",
                ],
            )
            self.assertIn("served=2/2", res_st.stdout)

            # 2) Requests > 6000 (old maxpassengers=6000)
            tt_small = d / "tt_small.csv"
            inst_many = d / "inst_many.csv"
            out_many = d / "out_many.txt"
            write_travel_time_csv(tt_small, 20, base_tt=50, asymmetric=False)
            rows_many = [
                {"ed": 100 + (i % 50) * 50, "ld": 1000 + (i % 50) * 50, "la": 5000 + (i % 50) * 50,
                 "dtt": 50, "so": [1 + (i % 8)], "sd": [10 + (i % 8)]}
                for i in range(6200)
            ]
            write_requests_csv(inst_many, rows_many)
            res_many = self.run_solver(
                self.opt_bin,
                [
                    "--filename_requests", "3", str(inst_many),
                    "--filename_travel_time", str(tt_small),
                    "--number_depots", "1", "--depot", "0",
                    "--type_vehicles", "1", "--capacity_vehicles", "8",
                    "--fleet", "40", "--output_file", str(out_many), "--greedy_only",
                ],
            )
            self.assertIn("/6200", res_many.stdout)

    def test_sa_accepts_worsening_and_is_deterministic_with_openmp(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            tt = d / "tt.csv"
            inst = d / "inst.csv"
            write_travel_time_csv(tt, 10, base_tt=80, asymmetric=True)
            rows = [
                {"ed": 100 + i * 30, "ld": 600 + i * 30, "la": 1800 + i * 30, "so": [1 + (i % 4)], "sd": [5 + (i % 4)]}
                for i in range(10)
            ]
            write_requests_csv(inst, rows)

            # Use overlapping tight windows (la=580, fleet=2) where relocations require detours (delta > 0)
            inst_sa = d / "inst_sa.csv"
            rows_sa = [
                {"ed": 100, "ld": 300, "la": 580, "so": [1 + (i % 4)], "sd": [5 + (i % 4)]}
                for i in range(6)
            ]
            write_requests_csv(inst_sa, rows_sa)

            # High temperature must accept strictly worsening moves
            out_hot = d / "hot.txt"
            res_hot = self.run_solver(
                self.dbg_bin,
                [
                    "--filename_requests", "3", str(inst_sa),
                    "--filename_travel_time", str(tt),
                    "--number_depots", "1", "--depot", "0",
                    "--type_vehicles", "1", "--capacity_vehicles", "4",
                    "--fleet", "2", "--seed", "42",
                    "--init_temperature", "1000.0", "--lambda", "0.99",
                    "--max_static_iterations", "400", "--output_file", str(out_hot),
                ],
            )
            m = re.search(r"sa_acc_worse=(\d+)", res_hot.stdout)
            self.assertIsNotNone(m)
            self.assertGreater(int(m.group(1)), 0)

            # Near-zero temperature must not accept worsening moves (no-op delta==0 is not counted)
            out_cold = d / "cold.txt"
            res_cold = self.run_solver(
                self.dbg_bin,
                [
                    "--filename_requests", "3", str(inst_sa),
                    "--filename_travel_time", str(tt),
                    "--number_depots", "1", "--depot", "0",
                    "--type_vehicles", "1", "--capacity_vehicles", "4",
                    "--fleet", "2", "--seed", "42",
                    "--init_temperature", "1e-6", "--lambda", "0.9",
                    "--max_static_iterations", "400", "--output_file", str(out_cold),
                ],
            )
            m_cold = re.search(r"sa_acc_worse=(\d+)", res_cold.stdout)
            self.assertIsNotNone(m_cold)
            self.assertEqual(int(m_cold.group(1)), 0)

            # Determinism for 1 thread and 2 OpenMP threads
            for threads in (1, 2):
                outs = []
                for run_idx in range(2):
                    out_f = d / f"det_t{threads}_{run_idx}.txt"
                    self.run_solver(
                        self.dbg_bin,
                        [
                            "--filename_requests", "3", str(inst),
                            "--filename_travel_time", str(tt),
                            "--number_depots", "1", "--depot", "0",
                            "--type_vehicles", "1", "--capacity_vehicles", "4",
                            "--fleet", "3", "--seed", "99",
                            "--threads", str(threads),
                            "--max_static_iterations", "250", "--output_file", str(out_f),
                        ],
                    )
                    lines = out_f.read_text(encoding="utf-8").splitlines()
                    # Strip the timing fields at end of summary line when comparing
                    parts = lines[0].split()
                    outs.append((parts[:-2], lines[1:]))
                self.assertEqual(outs[0], outs[1])

    def test_cli_order_fail_fast_and_zero_served(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            tt = d / "tt.csv"
            inst = d / "inst.csv"
            write_travel_time_csv(tt, 6, base_tt=100, asymmetric=False)
            # Infeasible without +3600 shift: ed=100, tt=100 -> earliest dropoff=200 > la=150
            rows = [
                {"ed": 100, "ld": 120, "la": 150, "so": [1], "sd": [2]},
                {"ed": 200, "ld": 220, "la": 250, "so": [3], "sd": [4]},
            ]
            write_requests_csv(inst, rows)

            # Reversed CLI flags (--depot before --number_depots, --number_vehicles1 before --filename_requests)
            out_rev = d / "rev.txt"
            res_rev = self.run_solver(
                self.dbg_bin,
                [
                    "--depot", "0", "--number_depots", "1",
                    "--number_vehicles1", "50", "--number_vehicles2", "0", "--number_vehicles3", "0",
                    "--type_vehicles", "1", "--capacity_vehicles", "4",
                    "--filename_travel_time", str(tt),
                    "--filename_requests", "3", str(inst),
                    "--output_file", str(out_rev),
                ],
            )
            self.assertIn("served=0/2", res_rev.stdout)
            raw_out = out_rev.read_text(encoding="utf-8")
            text = raw_out.lower()
            self.assertNotIn("nan", text)
            self.assertNotIn("inf", text)
            summary = raw_out.splitlines()[0].split()
            self.assertEqual(summary[1:4], ["0", "2", "2"])
            self.assertEqual(summary[9:11], ["0", "0"])
            self.assertIn("Passenger 0: UNSERVED (3rd party)", raw_out)
            self.assertIn("Passenger 1: UNSERVED (3rd party)", raw_out)
            # Check audit_sa directly with an empty-fleet structure (read_heuristic_solution
            # expects at least one active vehicle in === VEHICLE ROUTES ===)
            _, records = mh.read_instance(str(inst))
            empty_sol = {
                "vehicles": [(4, 0)],
                "routes": [[]],
                "times": [[]],
                "third": {0, 1},
                "ride": {},
                "reported": 0.0,
            }
            found, recomputed = audit_sa.audit(records, mh.read_travel_time(str(tt)), empty_sol)
            self.assertEqual(found, [])
            self.assertEqual(recomputed, 0)

            # Unknown flag fails fast
            bad_flag = self.run_solver(
                self.dbg_bin,
                [
                    "--filename_requests", "3", str(inst),
                    "--filename_travel_time", str(tt),
                    "--number_depots", "1", "--depot", "0",
                    "--type_vehicles", "1", "--capacity_vehicles", "4",
                    "--fleet", "1", "--lamba", "0.9",
                ],
                check=False,
            )
            self.assertNotEqual(bad_flag.returncode, 0)

            # Missing travel time file fails fast
            bad_file = self.run_solver(
                self.dbg_bin,
                [
                    "--filename_requests", "3", str(inst),
                    "--filename_travel_time", str(d / "does_not_exist.csv"),
                    "--number_depots", "1", "--depot", "0",
                    "--type_vehicles", "1", "--capacity_vehicles", "4",
                    "--fleet", "1",
                ],
                check=False,
            )
            self.assertNotEqual(bad_file.returncode, 0)

            # Missing fleet specification fails fast
            no_fleet = self.run_solver(
                self.dbg_bin,
                [
                    "--filename_requests", "3", str(inst),
                    "--filename_travel_time", str(tt),
                    "--number_depots", "1", "--depot", "0",
                    "--type_vehicles", "1", "--capacity_vehicles", "4",
                ],
                check=False,
            )
            self.assertNotEqual(no_fleet.returncode, 0)

    def test_sa_multi_depot_and_multi_capacity(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            tt = d / "tt.csv"
            inst = d / "inst.csv"
            out = d / "multi.txt"
            # Depot 0 far from station 5; depot 2 close to station 5
            n = 8
            lines = ["," + ",".join(str(j) for j in range(n))]
            for i in range(n):
                row = []
                for j in range(n):
                    if i == j:
                        row.append("0")
                    elif i == 0 and j >= 5:
                        row.append("2000")
                    elif i == 2 and j >= 5:
                        row.append("15")
                    else:
                        row.append("40")
                lines.append(f"{i}," + ",".join(row))
            tt.write_text("\n".join(lines) + "\n", encoding="utf-8")

            rows = [
                {"ed": 100, "ld": 400, "la": 900, "dtt": 40, "so": [3], "sd": [4]},
                {"ed": 100, "ld": 150, "la": 200, "dtt": 40, "so": [5], "sd": [6]},
                {"ed": 110, "ld": 180, "la": 260, "dtt": 40, "so": [5], "sd": [7]},
                {"ed": 120, "ld": 500, "la": 1000, "dtt": 40, "so": [3], "sd": [6]},
                {"ed": 200, "ld": 600, "la": 1200, "dtt": 40, "so": [4], "sd": [7]},
            ]
            write_requests_csv(inst, rows)
            res = self.run_solver(
                self.dbg_bin,
                [
                    "--filename_requests", "3", str(inst),
                    "--filename_travel_time", str(tt),
                    "--number_depots", "3", "--depot", "0", "1", "2",
                    "--type_vehicles", "2", "--capacity_vehicles", "4", "8",
                    "--fleet", "2", "2", "--seed", "5",
                    "--max_static_iterations", "400", "--output_file", str(out),
                ],
            )
            self.assertIn("served=5/5", res.stdout)
            self.assert_audit_clean(inst, tt, out, fleet=[(4, 2), (8, 2)])

    def test_commuting_and_festival_formats(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            tt = d / "tt.csv"
            write_travel_time_csv(tt, 8, base_tt=50, asymmetric=False)
            rows = [
                {"ed": 100, "ld": 500, "la": 900, "ed2": 1100, "ld2": 1500, "la2": 1900,
                 "ed3": 2100, "ld3": 2500, "la3": 2900, "so": [1], "sd": [4]},
                {"ed": 150, "ld": 550, "la": 950, "ed2": 1150, "ld2": 1550, "la2": 1950,
                 "ed3": 2150, "ld3": 2550, "la3": 2950, "so": [2], "sd": [5]},
            ]
            for mode, type_id in (("commuting", "2"), ("festival", "1")):
                inst = d / f"{mode}.csv"
                out = d / f"{mode}.txt"
                write_requests_csv(inst, rows, mode=mode)
                res = self.run_solver(
                    self.dbg_bin,
                    [
                        "--filename_requests", type_id, str(inst),
                        "--filename_travel_time", str(tt),
                        "--number_depots", "1", "--depot", "0",
                        "--type_vehicles", "1", "--capacity_vehicles", "4",
                        "--fleet", "2", "--seed", "11",
                        "--max_static_iterations", "100", "--output_file", str(out),
                    ],
                )
                self.assertIn("served=2/2", res.stdout)
                # Note: audit_sa checks window 1 of the CSV; verify format + structural invariants
                row_of, _ = mh.read_instance(str(inst))
                sol = mh.read_heuristic_solution(str(out), row_of, fleet=[(4, 2)])
                self.assertEqual(len(sol["third"]), 0)

    def test_hard_latest_departure_flag(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            tt = d / "tt.csv"
            inst = d / "inst.csv"
            # tt(0, 1) = 200, tt(1, 2) = 100
            tt.write_text(",0,1,2\n0,0,200,300\n1,200,0,100\n2,300,100,0\n", encoding="utf-8")
            write_requests_csv(inst, [{"ed": 100, "ld": 150, "la": 500, "dtt": 100, "so": [1], "sd": [2]}])

            out_soft = d / "soft.txt"
            res_soft = self.run_solver(
                self.dbg_bin,
                [
                    "--filename_requests", "3", str(inst),
                    "--filename_travel_time", str(tt),
                    "--number_depots", "1", "--depot", "0",
                    "--type_vehicles", "1", "--capacity_vehicles", "4",
                    "--fleet", "1", "--greedy_only", "--output_file", str(out_soft),
                ],
            )
            self.assertIn("served=1/1", res_soft.stdout)
            self.assert_audit_clean(inst, tt, out_soft, fleet=[(4, 1)])

            out_hard = d / "hard.txt"
            res_hard = self.run_solver(
                self.dbg_bin,
                [
                    "--filename_requests", "3", str(inst),
                    "--filename_travel_time", str(tt),
                    "--number_depots", "1", "--depot", "0",
                    "--type_vehicles", "1", "--capacity_vehicles", "4",
                    "--fleet", "1", "--greedy_only", "--hard_latest_departure",
                    "--output_file", str(out_hard),
                ],
            )
            self.assertIn("served=0/1", res_hard.stdout)

    def test_condensed_kpi_and_passenger_csv(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            tt = d / "tt.csv"
            write_travel_time_csv(tt, 8, base_tt=100, asymmetric=True)

            # Filename deliberately includes a comma to verify CSV escaping in kpi_file
            inst = d / "Chicago,Illinois_condensed_test.csv"
            rows = [
                {"ed": 150, "ld": 400, "la": 900, "dtt": 120, "so": [1, 2], "sd": [4]},
                {"ed": 180, "ld": 450, "la": 950, "dtt": 110, "so": [2], "sd": [5]},
                {"ed": 220, "ld": 500, "la": 1000, "dtt": 130, "so": [3], "sd": [6]},
                {"ed": 260, "ld": 550, "la": 1100, "dtt": 115, "so": [1], "sd": [7]},
                {"ed": 300, "ld": 600, "la": 1150, "dtt": 125, "so": [2, 3], "sd": [4, 5]},
                # Unservable request (ed + tt > la)
                {"ed": 500, "ld": 600, "la": 510, "dtt": 250, "so": [1], "sd": [6]},
            ]
            write_requests_csv(inst, rows, mode="standard")

            kpi_sa = d / "kpi_sa.csv"
            pax_sa = d / "pax_sa.csv"
            res_sa = self.run_solver(
                self.dbg_bin,
                [
                    "--filename_requests", "3", str(inst),
                    "--filename_travel_time", str(tt),
                    "--number_depots", "1", "--depot", "0",
                    "--type_vehicles", "1", "--capacity_vehicles", "4",
                    "--fleet", "2", "--seed", "7",
                    "--max_static_iterations", "200",
                    "--kpi_file", str(kpi_sa),
                    "--passenger_file", str(pax_sa),
                ],
                cwd=d,
            )
            self.assertIn("served=", res_sa.stdout)
            self.assertFalse((d / "results_static.txt").exists())

            with open(kpi_sa, newline="", encoding="utf-8") as f:
                kpi_rows = list(csv.DictReader(f))
            self.assertEqual(len(kpi_rows), 1)
            k = kpi_rows[0]
            self.assertEqual(k["instance"], "Chicago,Illinois_condensed_test.csv")
            self.assertEqual(k["mode"], "SA")
            self.assertEqual(int(k["requests"]), 6)
            self.assertEqual(int(k["served"]) + int(k["unserved"]), 6)
            self.assertGreaterEqual(int(k["unserved"]), 1)
            self.assertEqual(
                int(k["objective"]),
                int(k["total_ride_time"]) + int(k["third_party_cost"]),
            )
            self.assertLessEqual(int(k["vehicles_used"]), int(k["vehicles_total"]))

            with open(pax_sa, newline="", encoding="utf-8") as f:
                pax_rows = list(csv.DictReader(f))
            self.assertEqual(len(pax_rows), 6)
            served_ride_sum = 0
            for idx, p in enumerate(pax_rows):
                self.assertEqual(int(p["passenger_id"]), idx)
                if p["served"] == "1":
                    self.assertGreaterEqual(int(p["vehicle"]), 0)
                    self.assertIn(int(p["pickup_station"]), rows[idx]["so"])
                    self.assertIn(int(p["dropoff_station"]), rows[idx]["sd"])
                    self.assertEqual(
                        int(p["dropoff_time"]) - int(p["pickup_time"]),
                        int(p["ride_time"]),
                    )
                    self.assertGreaterEqual(int(p["wait_time"]), 0)
                    served_ride_sum += int(p["ride_time"])
                else:
                    self.assertEqual(p["served"], "0")
                    self.assertEqual(p["vehicle"], "-1")
                    self.assertEqual(p["ride_time"], "0")
            self.assertEqual(served_ride_sum, int(k["total_ride_time"]))

            # Also verify GR mode with --output_file + --kpi_file + --passenger_file together
            kpi_gr = d / "kpi_gr.csv"
            pax_gr = d / "pax_gr.csv"
            full_gr = d / "full_gr.txt"
            self.run_solver(
                self.dbg_bin,
                [
                    "--filename_requests", "3", str(inst),
                    "--filename_travel_time", str(tt),
                    "--number_depots", "1", "--depot", "0",
                    "--type_vehicles", "1", "--capacity_vehicles", "4",
                    "--fleet", "2", "--seed", "7", "--greedy_only",
                    "--output_file", str(full_gr),
                    "--kpi_file", str(kpi_gr),
                    "--passenger_file", str(pax_gr),
                ],
                cwd=d,
            )
            with open(kpi_gr, newline="", encoding="utf-8") as f:
                kgr = list(csv.DictReader(f))[0]
            self.assertEqual(kgr["mode"], "GR")
            _, recomputed = self.assert_audit_clean(inst, tt, full_gr, fleet=[(4, 2)])
            self.assertEqual(recomputed, int(kgr["total_ride_time"]))


if __name__ == "__main__":
    unittest.main()
