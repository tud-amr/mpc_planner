#!/usr/bin/env python3
"""Scale the wall-clock limits of the planner when Gazebo runs slower than real time.

Upstream gives the solvers 1/f - used - 6 ms of wall time. With the simulated clock slowed to a factor r (OSRR_RTF),
the same budget in simulated time is (1/f - r * used - 6 ms) / r of wall time. The 60 s limit
of a run is wall time as well and becomes 60 / r. With r = 1 nothing changes.
"""
import sys
from pathlib import Path

ROOT = Path(sys.argv[1])
RATE = '(std::getenv("OSRR_RTF") ? std::atof(std::getenv("OSRR_RTF")) : 1.0)'
CHANGES = {
    "mpc_planner/src/planner.cpp": (
        '1. / CONFIG["control_frequency"].as<double>() - used_time.count() - 0.006;',
        f'(1. / CONFIG["control_frequency"].as<double>() - {RATE} * used_time.count() - 0.006) / {RATE};'),
    "mpc_planner_modules/src/guidance_constraints.cpp": (
        "_planning_time - used_time.count() - 0.006;",
        f"(_planning_time - {RATE} * used_time.count() - 0.006) / {RATE};"),
    "mpc_planner_jackalsimulator/src/ros1_jackalsimulator.cpp": (
        "_timeout_timer.setDuration(60.);", f"_timeout_timer.setDuration(60. / {RATE});"),
}
for name, (old, new) in CHANGES.items():
    path = ROOT / name
    text = path.read_text(encoding="utf-8")
    if text.count(old) != 1:
        sys.exit(f"{name}: expected one place to change, found {text.count(old)}")
    path.write_text("#include <cstdlib>\n" + text.replace(old, new), encoding="utf-8")
