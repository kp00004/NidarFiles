#!/usr/bin/env bash
# One scored Main Mission (Sim) run, start to finish, unattended (WSL Ubuntu 24.04):
#
#   1. start_sim.sh --world W (headless Gazebo + SITL + Cartographer + Jetson nodes + mission)
#   2. wait for SIM READY, then SETTLE_S more so the SITL IMUs settle
#      (START right after launch was refused: "Arm: Gyros inconsistent")
#   3. the GCS backend in sim mode (radio = TCP 5800), unless --external-gcs URL
#      (e.g. the Windows one start_gcs.ps1 starts, which also serves the browser panel)
#   4. sim/tools/score_run.py --record (Gazebo ground-truth pose, stops 5 s after landing)
#   5. START main_mission_sim through the GCS API (POST /api/mission/start) -- the same
#      radio START the browser's button sends; retried if the FCU refuses to arm
#   6. wait for the mission to end (complete/aborted/failed/pilot_override) or TIMEOUT_S
#   7. score, copy everything to ~/nidar_sim/runs/<time>-<world>/, one-line verdict, stop all
#
# Usage:
#   scripts/sim/run_scored.sh --world annex5
#   scripts/sim/run_scored.sh --world nidar_sim --external-gcs http://127.0.0.1:8000
#   scripts/sim/run_scored.sh --world annex5 --explore grid      (or frontier)
#   options: --settle S (default 60)  --timeout S (default 4500)  --keep (leave the sim running)
#            --explore grid|frontier: sent in the START (the GCS dropdown's explore_mode);
#            without it the mission flies NIDAR_EXPLORE (else frontier), as before
#            --ekf-slam: OPTIONAL EKF-SLAM mode (start_sim.sh --ekf-slam; same as NIDAR_EKF_SLAM=1)
set -uo pipefail
[ "$(id -u)" -eq 0 ] && { echo "ERROR: run as your normal user, not with sudo." >&2; exit 1; }

NIDAR_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SIM_HOME="${NIDAR_SIM_HOME:-$HOME/nidar_sim}"
GCS_VENV="${NIDAR_GCS_VENV:-$SIM_HOME/gcs_venv}"
WORLD=nidar_sim
SETTLE_S=60
TIMEOUT_S=4500  # WALL seconds: Gazebo in WSL runs at ~0.6x real time (a 740 s flight took 1200 s); flights now use up to 30 sim min
GCS_URL=""
KEEP=false
EXPLORE=""
EKF_SLAM=false
[ "${NIDAR_EKF_SLAM:-0}" = 1 ] && EKF_SLAM=true
while [ $# -gt 0 ]; do
  case "$1" in
    --world) WORLD="$2"; shift 2 ;;
    --settle) SETTLE_S="$2"; shift 2 ;;
    --timeout) TIMEOUT_S="$2"; shift 2 ;;
    --external-gcs) GCS_URL="$2"; shift 2 ;;
    --keep) KEEP=true; shift ;;
    --explore) EXPLORE="$2"; shift 2 ;;
    --ekf-slam) EKF_SLAM=true; shift ;;
    *) echo "unknown option: $1"; exit 1 ;;
  esac
done
case "$WORLD" in nidar_sim|annex5) ;; *) echo "unknown world: $WORLD"; exit 1 ;; esac
case "$EXPLORE" in ""|grid|frontier) ;; *) echo "unknown explore mode: $EXPLORE (grid|frontier)"; exit 1 ;; esac
# the mode this run flies: --explore (in the START) > NIDAR_EXPLORE > frontier
EFFECTIVE_EXPLORE="${EXPLORE:-${NIDAR_EXPLORE:-frontier}}"
START_BODY='{"mission":"main_mission_sim"}'
[ -n "$EXPLORE" ] && START_BODY="{\"mission\":\"main_mission_sim\",\"explore_mode\":\"$EXPLORE\"}"

EKF_MODE=flow; SIM_FLAGS=()
$EKF_SLAM && { EKF_MODE=slam; SIM_FLAGS=(--ekf-slam); }

RUN_DIR="$SIM_HOME/runs/$(date +%Y%m%d_%H%M%S)-$WORLD"
mkdir -p "$RUN_DIR"
say() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$RUN_DIR/run.log"; }
SIM_PID=""; GCS_PID=""; REC_PID=""; MAP_PID=""

stop_all() {
  [ -n "$REC_PID" ] && kill -INT "$REC_PID" 2>/dev/null
  [ -n "$MAP_PID" ] && kill -INT "$MAP_PID" 2>/dev/null
  [ -n "$GCS_PID" ] && kill "$GCS_PID" 2>/dev/null
  if ! $KEEP; then
    # start_sim.sh runs under setsid: its process group holds everything it
    # started (incl. the socat restart loop), so signal the whole group
    [ -n "$SIM_PID" ] && kill -INT -- "-$SIM_PID" 2>/dev/null
    sleep 5
    [ -n "$SIM_PID" ] && kill -KILL -- "-$SIM_PID" 2>/dev/null
    pkill -INT -f 'gz sim.*nidar_main_mission|gz launch .*websocket|arducopter --model JSON|lib/nidar_autonomy/(radio_command_node|command_node|heartbeat_node)|missions/(hover|motor_test|main_mission)/mission\.py|cartographer_(node|occupancy_grid_node)|socat .*nidar_radio|mavros_node|parameter_bridge|static_transform_publisher.*laser|odom_restamp|vision_pose_bridge_node' 2>/dev/null
    sleep 3
    pkill -KILL -f 'gz sim.*nidar_main_mission|arducopter --model JSON|socat .*nidar_radio' 2>/dev/null
    rm -f /tmp/nidar_radio
  fi
}
trap 'say "interrupted"; stop_all; exit 130' INT TERM

# -- 1/2. the sim ---------------------------------------------------------------------
# The commit under test. A git worktree made on Windows has a .git FILE that
# points at "D:/NidarFiles/.git/worktrees/...", which WSL's git can't follow:
# map the drive letter to /mnt/<d> and ask that git dir directly.
commit_id() {
  local id gd
  id=$(git -C "$NIDAR_DIR" rev-parse --short HEAD 2>/dev/null) && { echo "$id"; return; }
  [ -f "$NIDAR_DIR/.git" ] || return
  gd=$(sed -n 's/^gitdir: //p' "$NIDAR_DIR/.git" | tr -d '\r')
  case "$gd" in [A-Za-z]:/*) gd="/mnt/$(echo "${gd:0:1}" | tr 'A-Z' 'a-z')${gd:2}" ;; esac
  id=$(git --git-dir="$gd" rev-parse --short HEAD 2>/dev/null) \
    && echo "$id ($(git --git-dir="$gd" rev-parse --abbrev-ref HEAD 2>/dev/null))"
}
say "world=$WORLD  explore=$EFFECTIVE_EXPLORE  ekf=$EKF_MODE  commit=$(commit_id)  run dir=$RUN_DIR$([ -n "$EXPLORE" ] && echo "  (explore from --explore, sent in START)")"
before=$(ls -d "$NIDAR_DIR"/logs/sim_* 2>/dev/null | sort | tail -1)
setsid "$NIDAR_DIR/scripts/sim/start_sim.sh" --world "$WORLD" "${SIM_FLAGS[@]}" >"$RUN_DIR/start_sim.out" 2>&1 &
SIM_PID=$!
ready=false
for _ in $(seq 1 120); do   # up to 10 min (the first start of a world builds it)
  grep -q "SIM READY" "$RUN_DIR/start_sim.out" 2>/dev/null && { ready=true; break; }
  grep -q "^ERROR\|ERROR:" "$RUN_DIR/start_sim.out" 2>/dev/null && break
  kill -0 "$SIM_PID" 2>/dev/null || break
  sleep 5
done
if ! $ready; then
  say "VERDICT: FAILED -- sim never became ready (see $RUN_DIR/start_sim.out)"; tail -5 "$RUN_DIR/start_sim.out"; stop_all; exit 1
fi
SIM_LOG=$(ls -d "$NIDAR_DIR"/logs/sim_* | sort | tail -1)
[ "$SIM_LOG" = "$before" ] && say "WARNING: no new sim log folder?"
MLOG="$SIM_LOG/main_mission_sim.log"
say "SIM READY (logs $SIM_LOG); settling ${SETTLE_S}s"
sleep "$SETTLE_S"
# The FCU link must be steady before START: on a cold WSL start Gazebo can
# stall ("No JSON sensor message received" in sitl.log), SITL then stops
# heartbeating and MAVROS drops the link every ~17 s -> START refused
# (no battery reading / FCU_NOT_CONNECTED; run 20261128_142451). Wait until
# MAVROS has gone STABLE_S without losing the heartbeat (up to 10 min).
STABLE_S=60
stable=false
for _ in $(seq 1 60); do
  last=$(grep 'Lost connection' "$SIM_LOG/mavros.log" 2>/dev/null | tail -1 | grep -o '\[[0-9]\{10\}' | tr -d '[')
  if [ -z "$last" ] || [ $(( $(date +%s) - last )) -ge "$STABLE_S" ]; then stable=true; break; fi
  sleep 10
done
$stable || { say "VERDICT: FAILED -- FCU link never steady (MAVROS keeps losing the SITL heartbeat; Gazebo stalling?)"; stop_all; exit 1; }
say "FCU link steady (no heartbeat loss for ${STABLE_S}s)"

# -- 3. the GCS backend ---------------------------------------------------------------
if [ -z "$GCS_URL" ]; then
  GCS_URL="http://127.0.0.1:8000"
  if curl -s -m 2 "$GCS_URL/health" >/dev/null 2>&1; then
    say "a GCS already answers on $GCS_URL -- using it"
  else
    [ -x "$GCS_VENV/bin/python" ] || { say "VERDICT: FAILED -- no GCS venv at $GCS_VENV"; stop_all; exit 1; }
    ( cd "$NIDAR_DIR/custom-gcs/gcs/backend" && \
      GCS_TELEMETRY_SOURCE=radio GCS_ROS_ENABLED=false GCS_RADIO_PORT="socket://127.0.0.1:5800" \
      GCS_RADIO_BAUD=115200 GCS_RADIO_ENABLED=true GCS_SETUP_ENABLED=false \
      exec "$GCS_VENV/bin/python" -m uvicorn app.main:app --host 127.0.0.1 --port 8000 ) >"$RUN_DIR/gcs.log" 2>&1 &
    GCS_PID=$!
  fi
fi
for _ in $(seq 1 30); do curl -s -m 2 "$GCS_URL/health" >/dev/null 2>&1 && break; sleep 2; done
curl -s -m 2 "$GCS_URL/health" >/dev/null 2>&1 || { say "VERDICT: FAILED -- GCS not answering at $GCS_URL"; stop_all; exit 1; }
for _ in $(seq 1 30); do   # radio link up (heartbeats from the Jetson radio node)
  curl -s -m 2 "$GCS_URL/api/radio/status" | grep -q '"jetson_link_up": *true' && break; sleep 2
done
say "GCS $GCS_URL: $(curl -s -m 2 "$GCS_URL/api/radio/status" | head -c 200)"

# -- 4. the scorer ----------------------------------------------------------------------
set +u; source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; set -u
export PATH="/usr/bin:$PATH" GZ_CONFIG_PATH="/usr/share/gz${GZ_CONFIG_PATH:+:$GZ_CONFIG_PATH}"
python3 "$NIDAR_DIR/sim/tools/score_run.py" --record "$RUN_DIR/run.csv" --maze "$WORLD" --auto-stop >"$RUN_DIR/score.out" 2>&1 &
REC_PID=$!
# the live Cartographer /map every 10 sim s, to replay the planner offline on the real map
python3 "$NIDAR_DIR/sim/tools/record_maps.py" "$RUN_DIR/maps" --period 10 >"$RUN_DIR/maps.out" 2>&1 &
MAP_PID=$!
sleep 3

# -- 5. START -----------------------------------------------------------------------------
mark=$(wc -l <"$MLOG")
started=false
for attempt in 1 2 3 4; do
  resp=$(curl -s -m 30 -X POST "$GCS_URL/api/mission/start" -H 'Content-Type: application/json' -d "$START_BODY")
  say "START attempt $attempt: $resp"
  # did it arm and take off? (or fail to arm -> wait and retry)
  for _ in $(seq 1 30); do
    new=$(tail -n +"$((mark + 1))" "$MLOG")
    if echo "$new" | grep -q "taking off\|armed --"; then started=true; break; fi
    if echo "$new" | grep -q "main_mission_sim: failed --"; then break; fi
    sleep 2
  done
  $started && break
  say "not airborne yet: $(tail -n +"$((mark + 1))" "$MLOG" | grep -o 'main_mission_sim: [a-z_]* -- .*' | tail -1) -- waiting 30 s and retrying"
  mark=$(wc -l <"$MLOG")
  sleep 30
done
$started || { say "VERDICT: FAILED -- the mission never took off"; stop_all; exit 1; }
START_T=$(date +%s)
say "airborne -- waiting for the mission to end (timeout ${TIMEOUT_S}s)"

# -- 6. wait for the end ----------------------------------------------------------------
end_line=""
while [ $(( $(date +%s) - START_T )) -lt "$TIMEOUT_S" ]; do
  end_line=$(tail -n +"$((mark + 1))" "$MLOG" | grep -o 'main_mission_sim: \(complete\|aborted\|failed\|pilot_override\) -- .*' | tail -1)
  [ -n "$end_line" ] && break
  sleep 5
done
[ -z "$end_line" ] && end_line="TIMEOUT after ${TIMEOUT_S}s (mission still: $(tail -n +"$((mark + 1))" "$MLOG" | grep -o 'main_mission_sim: [a-z_]* -- .*' | tail -1))"
WALL_S=$(( $(date +%s) - START_T ))
say "mission end: $end_line (wall ${WALL_S}s)"

# -- 7. score + collect -----------------------------------------------------------------
for _ in $(seq 1 24); do kill -0 "$REC_PID" 2>/dev/null || break; sleep 5; done
kill -0 "$REC_PID" 2>/dev/null && { kill -INT "$REC_PID"; sleep 5; }
REC_PID=""
[ -n "$MAP_PID" ] && { kill -INT "$MAP_PID" 2>/dev/null; sleep 2; }
MAP_PID=""
cp "$MLOG" "$RUN_DIR/" 2>/dev/null; cp "$SIM_LOG/radio_command_node.log" "$RUN_DIR/" 2>/dev/null
grep -o 'main_mission_sim: [a-z_]* -- .*' "$MLOG" | uniq >"$RUN_DIR/mission_states.txt"
cat "$RUN_DIR/score.out" | tee -a "$RUN_DIR/run.log"
python3 - "$RUN_DIR" "$end_line" <<'EOF' | tee -a "$RUN_DIR/run.log"
import json, os, sys
d, end = sys.argv[1], sys.argv[2]
p = os.path.join(d, "run.score.json")
if not os.path.exists(p):
    print(f"VERDICT: NO SCORE -- {end}"); sys.exit()
s = json.load(open(p))
ok = end.startswith("main_mission_sim: complete") and s.get("returned") and s.get("seen_pct", 0) >= 70
if not s.get("flew"):
    print(f"VERDICT: FAILED -- never left the ground | {end}"); sys.exit()
print(f"VERDICT: {'OK' if ok else 'NOT OK'} | {s['maze']} | flight {s['flight_time_s']} s | "
      f"visited {s['visited_pct']}% | seen~ {s['seen_pct']}% | min wall {s['min_wall_clearance_m']:.2f} m | "
      f"returned {'yes' if s['returned'] else 'no'} | {end}")
EOF
stop_all
say "run dir: $RUN_DIR"
