#!/bin/bash
# run_cell.sh METHOD PEDESTRIANS RUNS REALTIME_FACTOR OUT_DIR [social]
#   METHOD: lmpcc (P = 0), tmpc (P = 4) or tmpcpp (P = 4 and the non-guided planner); PEDESTRIANS: 0, 4, 8 or 12
set -eo pipefail
METHOD=$1 PEDS=$2 RUNS=$3 RTF=$4 OUT=$5 PRED=${6:-cv}
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash && source /ws/devel/setup.bash
case $METHOD in
  lmpcc) P=0 PP=true ;;
  tmpc) P=4 PP=false ;;
  tmpcpp) P=4 PP=true ;;
  *) echo "unknown method $METHOD"; exit 2 ;;
esac
CV=true; if [ "$PRED" = social ]; then CV=false; fi
NAME=${METHOD}_${PEDS}_${PRED}
mkdir -p "$OUT"
if [ -e "$OUT/$NAME.txt" ] || [ -e "$OUT/$NAME.npz" ]; then echo "$OUT/$NAME exists already"; exit 3; fi
WORK=$(mktemp -d)
CFG=/ws/src/mpc_planner/mpc_planner_jackalsimulator/config/settings.yaml
[ -f "$HOME/settings.orig" ] || cp "$CFG" "$HOME/settings.orig"
sed -e "s|^  folder: .*|  folder: $OUT|" -e "s|^  file: .*|  file: $NAME|" \
    -e "s|^  num_experiments: .*|  num_experiments: $RUNS|" \
    -e "s|^  use_t-mpc++: [a-z]*|  use_t-mpc++: $PP|" "$HOME/settings.orig" > "$CFG"
export OSRR_RTF=$RTF
export ROS_HOSTNAME=localhost ROS_MASTER_URI=http://localhost:11311  # also works without a network
PRM_MS=$(python3 -c "import sys; print(10 / float(sys.argv[1]))" "$RTF")
RATE=$(python3 -c "import sys; print(1000 * float(sys.argv[1]))" "$RTF")
cat > "$WORK/corridor.world" <<WORLD
<?xml version="1.0"?>
<sdf version="1.6"><world name="default">
  <include><uri>model://sun</uri></include>
  <include><uri>model://ground_plane</uri></include>
  <physics type="ode"><max_step_size>0.001</max_step_size><real_time_factor>$RTF</real_time_factor>
    <real_time_update_rate>$RATE</real_time_update_rate></physics>
</world></sdf>
WORLD
LIMIT=$(python3 -c "import sys; print(min(3500, int(180 + int(sys.argv[1]) * 30 / float(sys.argv[2]))))" "$RUNS" "$RTF")
echo "[cell] $NAME runs=$RUNS rtf=$RTF start $(date +%T) load $(cut -d' ' -f1 /proc/loadavg)"
roscore > "$WORK/roscore.log" 2>&1 &
CORE=$!
for _ in $(seq 60); do rosparam set /use_sim_time true 2> /dev/null && break; sleep 0.5; done
rosparam get /use_sim_time > /dev/null || { echo "roscore did not start"; exit 4; }
python3 /opt/demo/recorder.py "$OUT/$NAME.npz" > "$WORK/recorder.log" 2>&1 &
REC=$!
# The planner stops with abort() after the last run (upstream), so roslaunch ends with an error code: the files decide.
timeout -k 20 "$LIMIT" roslaunch /opt/demo/corridor.launch world:="$WORK/corridor.world" peds:="$PEDS" n_paths:=$P \
  constant_velocity:=$CV prm_timeout:="$PRM_MS" > "$OUT/$NAME.log" 2>&1 || true
kill -INT $REC && wait $REC || true
kill $CORE && wait $CORE || true
cat "$WORK/recorder.log"
echo "[cell] $NAME end $(date +%T) load $(cut -d' ' -f1 /proc/loadavg)"
[ -s "$OUT/$NAME.txt" ] && [ -s "$OUT/$NAME.npz" ]
