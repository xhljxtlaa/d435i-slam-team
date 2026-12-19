#!/usr/bin/env bash
# Local SITL only. Uses domain 87 and a separate QGC profile.
set -e
single_run=0
if [[ "${1:-}" == "--single" ]]; then
  single_run=1
  shift
  set -- --repeats 1 --variants baseline "$@"
fi
lab="${SITL_LAB_ROOT:-/home/he/px4-sitl-lab}"
repo="$(cd "$(dirname "$0")/../.." && pwd)"
source "$lab/venv/bin/activate"
source /opt/ros/humble/setup.bash
source "$repo/vins_ws/build/px4_msgs_overlay/install/local_setup.bash"
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2 QT_QPA_PLATFORM=xcb QT_QUICK_BACKEND=software
export XDG_CONFIG_HOME="$lab/qgc-config" XDG_CACHE_HOME="$lab/qgc-cache"
output="$lab/results/task1_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$output"
exec 9>"$lab/task1.lock"
if ! flock -n 9; then
  echo "Another task-one simulation is running. Wait for it to finish."
  exit 1
fi
if ss -H -ltn | awk '$4 ~ /:11345$/ { found = 1 } END { exit !found }'; then
  echo "Gazebo port 11345 is occupied. Stop the previous Gazebo simulation first."
  exit 1
fi
if pgrep -x px4 >/dev/null; then
  echo "PX4 SITL is already running. Stop the previous simulation before restarting."
  exit 1
fi
echo "Results: $output"
if [[ "$single_run" -eq 1 ]]; then
  echo "Starting ONE hover flight using baseline gains; automatic takeoff and landing."
  echo "QGC will show the response. Gazebo 3D window is optional; use --gui to enable it."
else
  echo "Starting six hover trials; follow $output/experiment.log for progress."
fi
cmake -S "$repo/simulation/task1" -B "$lab/hover-build" > "$output/build.log"
cmake --build "$lab/hover-build" -j2 >> "$output/build.log"
agent_pid=""
cleanup() {
  if [[ -n "$agent_pid" ]]; then kill "$agent_pid" 2>/dev/null || true; fi
}
trap cleanup EXIT
if ! ss -H -lun | awk '$4 ~ /:8888$/ { found = 1 } END { exit !found }'; then
  "$repo/vins_ws/build/ardupilot_agent/MicroXRCEAgent" udp4 -p 8888 > "$output/agent.log" 2>&1 9>&- &
  agent_pid=$!
fi
if ! pgrep -x QGroundControl >/dev/null; then
  /home/he/.local/bin/qgroundcontrol > "$output/qgc.log" 2>&1 9>&- &
fi
if python "$repo/simulation/task1/run_experiment.py" --output "$output" --px4 "$lab/PX4-Autopilot" --controller "$lab/hover-build/px4_position_hold_guarded" --gui "$@" > "$output/experiment.log" 2>&1 9>&-; then
  echo "Flights complete; validating and plotting."
else
  failure_status=$?
  echo "Simulation failed. Details: $output/experiment.log"
  tail -n 20 "$output/experiment.log"
  exit "$failure_status"
fi
if [[ "$single_run" -eq 0 ]]; then
  python "$repo/simulation/task1/validate_results.py" "$output" > "$output/validation.log"
fi
python "$repo/simulation/task1/analyze_results.py" "$output" > "$output/analysis.log"
printf 'Results: %s\n' "$output"
