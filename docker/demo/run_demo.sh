#!/bin/bash
# Demo: T-MPC++ and LMPCC drive the Jackal through the paper's 12-pedestrian corridor; own checks give the result.
# OSRR_DEMO_RTF: real-time factor of Gazebo (0.3 suits 2 cores).
set -eo pipefail
RTF=${OSRR_DEMO_RTF:-0.3}
OUT=$(mktemp -d)
fail() { echo "[demo] RESULT: FAIL ($1)"; exit 1; }
/opt/demo/run_cell.sh tmpcpp 12 3 "$RTF" "$OUT" || fail "T-MPC++ did not finish"
/opt/demo/run_cell.sh lmpcc 12 2 "$RTF" "$OUT" || fail "LMPCC did not finish"
python3 /opt/demo/analyse.py "$OUT" || fail "evaluation"
python3 /opt/demo/check_demo.py "$OUT/summary.json" || fail "checks"
echo "[demo] RESULT: PASS"
