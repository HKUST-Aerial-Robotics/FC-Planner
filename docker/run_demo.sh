#!/bin/bash
# Headless FC-Planner demo: (1) standalone Skeleton-based Space Decomposition (rosa)
# on $SSD_SCENES, (2) full FC-Planner coverage planning (SSD + viewpoint generation +
# hierarchical LKH planning + trajectory optimisation + coverage evaluation) on $SCENES.
# The nodes normally wait for an RViz "2D Nav Goal"; here we publish it with rostopic.
set -u
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
SCENES=${SCENES:-mbs}
SSD_SCENES=${SSD_SCENES:-redbird}
TIMEOUT=${TIMEOUT:-1800}
PORT=${ROS_MASTER_PORT:-11653}
OUT=${OUT:-/out}
mkdir -p "$OUT"
export ROS_MASTER_URI=http://localhost:${PORT}
export ROS_HOSTNAME=localhost
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-3}

roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
CORE=$!
for i in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done

strip() { sed -r 's/\x1b\[[0-9;]*m//g'; }
wait_for() { # file pattern timeout pid
  local t=0
  while ! grep -aq "$2" "$1" 2>/dev/null; do
    sleep 2; t=$((t+2))
    if ! kill -0 "$4" 2>/dev/null; then echo "[demo] process died"; return 1; fi
    if [ $t -ge "$3" ]; then echo "[demo] timeout waiting for '$2'"; return 1; fi
  done
}
stop_launch() { kill -INT "$1" 2>/dev/null; sleep 3; kill -9 "$1" 2>/dev/null; pkill -9 -f "rosa_exec|hcplanner_exec" 2>/dev/null; wait "$1" 2>/dev/null; }

FAIL=0
SUMMARY=""
for s in $SSD_SCENES; do
  echo "================ [demo] SSD (rosa) scene: $s ================"
  log="$OUT/ssd_$s.log"
  stdbuf -oL -eL roslaunch rosa "$s.launch" > "$log" 2>&1 &
  L=$!
  if wait_for "$log" "SSD finished" 600 $L; then
    strip < "$log" | grep -aE "\[SSD\]" | grep -av Initialized
  else FAIL=1; strip < "$log" | tail -30; fi
  stop_launch $L
done

for s in $SCENES; do
  echo "================ [demo] FC-Planner scene: $s ================"
  log="$OUT/fcplanner_$s.log"
  stdbuf -oL -eL roslaunch hierarchical_coverage_planner "$s.launch" > "$log" 2>&1 &
  L=$!
  if ! wait_for "$log" "FC-Planner\] Initialized" 120 $L; then FAIL=1; strip < "$log" | tail -30; stop_launch $L; continue; fi
  sleep 2
  echo "[demo] host load at trigger: $(cat /proc/loadavg)"
  rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped \
    '{header: {frame_id: "world"}, pose: {orientation: {w: 1.0}}}' >/dev/null 2>&1
  if wait_for "$log" "trajectory coverage rate" "$TIMEOUT" $L; then
    strip < "$log" | grep -aE "\[(SSD|Planner|PathAnalyzer|Traj|TrajAnalyzer|CoverageAnalyzer|LocalRefine)\]" \
      | grep -avE "Initialized|calculate adj|time = .* ms\.$" | sed 's/^\[ INFO\] \[[0-9.]*\]: //'
    strip < "$log" | grep -aE "\[SSD\] SSD latency|\[Planner\].*time =|latency" | sed 's/^\[ INFO\] \[[0-9.]*\]: //' | sort -u > "$OUT/timing_$s.txt"
  else FAIL=1; strip < "$log" | tail -40; fi
  echo "[demo] host load after: $(cat /proc/loadavg)"
  v() { strip < "$log" | grep -a "$1" | tail -1 | sed -r "s/.*$1[^0-9]*([0-9]+(\.[0-9]+)?).*/\1/"; }
  SUMMARY+=$(printf '%-7s %8s %10s %9s %10s %9s %9s %9s' "$s" "$(v 'viewpoints quantity')" \
    "$(v 'path length =')" "$(v 'SSD latency =')" "$(v 'computation latency =')" "$(v 'traj exec time =')" \
    "$(v 'path coverage rate =')" "$(v 'trajectory coverage rate =')")$'\n'

  stop_launch $L
  cp /ws/src/hierarchical_coverage_planner/solution/Traj/*.txt "$OUT/" 2>/dev/null
done

echo "================ [demo] summary ================"
printf '%-7s %8s %10s %9s %10s %9s %9s %9s\n' scene n_vp path_m ssd_ms total_ms exec_s cov_path cov_traj
printf '%s' "$SUMMARY"
kill $CORE 2>/dev/null; wait $CORE 2>/dev/null
if [ $FAIL -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $FAIL
