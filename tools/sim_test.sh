#!/usr/bin/env bash
# Runs one simulation test of rbi_bot in the background and keeps its results. Several commands, all return at once:
#   tools/sim_test.sh base | arm | loop | loop-quiet | explore | explore-quiet    start a test
#   tools/sim_test.sh status                                                         results of all tests, newest last
#   tools/sim_test.sh stop                                                           stop all tests started by this script
# When a test ends, everything left of its simulation is stopped. Every test gets its own ROS domain and Gazebo partition. At most two run at a time: more would falsify the results.
set -u
ws=$(cd "$(dirname "$0")/.." && pwd); out=$ws/test_results; mkdir -p "$out"
alive() { [ -f "$1/pid" ] && kill -0 "$(cat "$1/pid")" 2>/dev/null; }
case ${1:-} in
  status)
    for d in "$out"/*/; do
      [ -d "$d" ] || continue
      if [ -f "$d/exit" ]; then s="finished, exit code $(cat "$d/exit")"; elif alive "$d"; then s="RUNNING"; else s="STOPPED before its end: no result"; fi
      echo "== $(basename "$d"): $s"
      grep -E '^(PASS|FAIL)|TEST .*(PASSED|FAILED)' "$d/test.txt" 2>/dev/null || tail -n 1 "$d/test.txt" 2>/dev/null
    done; exit 0;;
  stop)
    ids=; for d in "$out"/*/; do if alive "$d"; then ids="$ids $(cat "$d/pid")"; echo "stopping $(basename "$d"), about 15 s"; fi; done
    for p in $ids; do pkill -INT -s "$p"; done
    [ -z "$ids" ] || sleep 14
    for p in $ids; do pkill -KILL -s "$p"; done      # Gazebo sometimes ignores the first signal
    exit 0;;
  base) launch="rbi_bot_laptop sim.launch.py world:=test_floor traffic:=false sensors:=lidar2d"; test="base_test.py"; most=300;;
  arm) launch="rbi_bot_arm arm.launch.py sim:=true"; test="arm_test.py"; most=900;;
  loop) launch="rbi_bot_mapping_lidar2d mapping_lidar2d.launch.py sim:=true map_folder:=DIR/maps"; test="navigation_test.py loop DIR/map.png --traffic"; most=1200;;
  loop-quiet) launch="rbi_bot_mapping_lidar2d mapping_lidar2d.launch.py sim:=true traffic:=false map_folder:=DIR/maps"; test="navigation_test.py loop DIR/map.png"; most=1200;;
  explore) launch="rbi_bot_exploration explore.launch.py sim:=true map_folder:=DIR/maps"; test="exploration_test.py DIR/maps/warehouse DIR/map.png 1600"; most=3600;;
  explore-quiet) launch="rbi_bot_exploration explore.launch.py sim:=true traffic:=false map_folder:=DIR/maps"; test="exploration_test.py DIR/maps/warehouse DIR/map.png 1600"; most=3600;;
  *) sed -n '2,6p' "$0"; exit 1;;
esac
running=0; for d in "$out"/*/; do alive "$d" && running=$((running + 1)); done
[ $running -lt 2 ] || { echo "Two tests are running already. Wait for them: tools/sim_test.sh status"; exit 1; }
dir=$out/$(date +%Y%m%d-%H%M%S)-$1; mkdir -p "$dir"
last=$(cat "$out/last_domain" 2>/dev/null || echo 130)
id=$((130 + (last - 130 + 1) % 90)); echo $id > "$out/last_domain"     # a new domain every time: a killed run can block its old one
export DIR_=$dir LAUNCH="${launch//DIR/$dir}" TEST="${test//DIR/$dir}" MOST=$most WS=$ws
export ROS_DOMAIN_ID=$id GZ_PARTITION=rbi$id ROS_LOG_DIR=$dir/log
setsid nohup bash -c '
  echo $$ > "$DIR_/pid"; trap : INT
  source /opt/ros/lyrical/setup.bash; source "$WS/install/setup.bash"
  timeout -s INT -k 12 $((MOST + 60)) ros2 launch $LAUNCH > "$DIR_/launch.txt" 2>&1 & L=$!
  sleep 8; timeout $MOST ros2 run rbi_bot_laptop $TEST > "$DIR_/test.txt" 2>&1; code=$?
  kill -INT $L 2>/dev/null; wait $L; echo $code > "$DIR_/exit"
  pkill -KILL -s $$' > /dev/null 2>&1 < /dev/null &
echo "Started $1, at most $((most / 60)) minutes. Results: $dir"
echo "Look again later with: tools/sim_test.sh status"
