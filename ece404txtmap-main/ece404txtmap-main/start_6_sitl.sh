#!/usr/bin/env bash

set -euo pipefail

ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot/ArduCopter}"
SIM_VEHICLE="${SIM_VEHICLE:-$ARDUPILOT_DIR/../Tools/autotest/sim_vehicle.py}"
LOG_DIR="${LOG_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/run_logs/sitl}"
MAVPROXY_HEADLESS_ARGS="${MAVPROXY_HEADLESS_ARGS:---non-interactive --nowait}"
TCP_MASTER_PORTS=(5760 5770 5780 5790 5800 5810)

mkdir -p "$LOG_DIR"

if [[ ! -d "$ARDUPILOT_DIR" ]]; then
  echo "ArduPilot directory not found: $ARDUPILOT_DIR" >&2
  exit 1
fi

if [[ ! -f "$SIM_VEHICLE" ]]; then
  echo "sim_vehicle.py not found: $SIM_VEHICLE" >&2
  exit 1
fi

PIDS=()

kill_matching_processes() {
  local index="$1"
  local instance="$2"
  local master_port="${TCP_MASTER_PORTS[$index]}"

  pkill -f "sim_vehicle.py -v ArduCopter -I${instance}" 2>/dev/null || true
  pkill -f "mavproxy.py --retries 5 --master tcp:127.0.0.1:${master_port}" 2>/dev/null || true
  pkill -f "arducopter.*-I${instance}" 2>/dev/null || true
}

cleanup() {
  local pid
  if [[ ${#PIDS[@]} -gt 0 ]]; then
    echo
    echo "Stopping SITL drones..."
    for pid in "${PIDS[@]}"; do
      kill "$pid" 2>/dev/null || true
    done
    wait || true
  fi

  kill_matching_processes 0 0
  kill_matching_processes 1 1
  kill_matching_processes 2 2
  kill_matching_processes 3 3
  kill_matching_processes 4 4
  kill_matching_processes 5 5
}

trap cleanup EXIT INT TERM

start_drone() {
  local instance="$1"
  local sysid="$2"
  local mission_port="$3"
  local map_port="$4"
  local lat="$5"
  local lon="$6"
  local log_file="$7"

  echo "Starting drone${sysid} on mission UDP ${mission_port} and map UDP ${map_port}"

  (
    cd "$ARDUPILOT_DIR"
    exec python3 "$SIM_VEHICLE" -v ArduCopter -I"$instance" -w --sysid "$sysid" \
      --out "udp:127.0.0.1:${mission_port}" \
      --out "udp:127.0.0.1:${map_port}" \
      --no-extra-ports \
      --no-rebuild \
      --custom-location="${lat},${lon},50,0" \
      -m "$MAVPROXY_HEADLESS_ARGS"
  ) >"$log_file" 2>&1 &

  PIDS+=("$!")
  sleep 2
}

echo "Launching 6 SITL drones from one terminal..."
echo "Logs will be written to: $LOG_DIR"
echo "MAVProxy mode: $MAVPROXY_HEADLESS_ARGS"

kill_matching_processes 0 0
kill_matching_processes 1 1
kill_matching_processes 2 2
kill_matching_processes 3 3
kill_matching_processes 4 4
kill_matching_processes 5 5
sleep 1

start_drone 0 1 14550 14551 35.145300 33.410900 "$LOG_DIR/drone1.log"
start_drone 1 2 14560 14561 35.145360 33.410980 "$LOG_DIR/drone2.log"
start_drone 2 3 14570 14571 35.145240 33.410980 "$LOG_DIR/drone3.log"
start_drone 3 4 14580 14581 35.145420 33.410860 "$LOG_DIR/drone4.log"
start_drone 4 5 14590 14591 35.145180 33.410820 "$LOG_DIR/drone5.log"
start_drone 5 6 14600 14601 35.145480 33.410940 "$LOG_DIR/drone6.log"

echo
echo "All drone launch commands have been started."
echo "Keep this terminal open while the simulation is running."
echo "Press Ctrl+C here to stop all 6 drones together."

wait