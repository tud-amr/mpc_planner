#!/usr/bin/env python3
"""PASS/FAIL checks of the demo on the summary written by analyse.py."""
import json
import sys

with open(sys.argv[1], encoding="utf-8") as f:
    cells = json.load(f)
ok = True
for name, runs in (("tmpcpp_12_cv", 3), ("lmpcc_12_cv", 2)):
    c = cells[name]
    checks = {
        f"{runs} runs reach the goal": c["runs"] == runs and c["completed"] == runs,
        "mean duration between 12 and 18 s": 12.0 <= c["duration"] <= 18.0,
        "own duration within 0.5 s of the authors' log": c["kept_diff_max"] <= 0.5,
        "own collision count equals the authors'": c["hit_agree_pct"] == 100.0,
        "robot stays between the walls": c["walls"] == 0,
        "control loop holds 20 Hz of simulated time (at least 19)": c["loop_hz"] >= 19.0,
        "95 % of the plans respect speed, acceleration and turn rate":
            min(c["speed_ok"], c["accel_ok"], c["turn_ok"]) >= 95.0,
        "95 % of the plans keep the distance to the predictions": c["plan_dist_ok"] >= 95.0,
    }
    for text, good in checks.items():
        print(f"[demo] {'PASS' if good else 'FAIL'} {name}: {text}")
        ok = ok and good
    print(f"[demo] {name}: duration {c['duration']:.1f} s, runs with a collision {c['hits']} of {runs}, loop {c['loop_ms']:.0f} ms")
sys.exit(0 if ok else 1)
