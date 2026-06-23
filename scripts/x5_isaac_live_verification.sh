#!/usr/bin/env bash
set -Eeuo pipefail

REPO_ROOT="${X5_TWIN_ROOT:-/home/yanziwei/swy/arx_twin}"
ARX_WS="${ARX_WS:-$REPO_ROOT/ARX_X5/ROS2/X5_ws}"
LOCAL_WS="${LOCAL_WS:-$REPO_ROOT/ros2_ws}"
CAN_ROOT="${CAN_ROOT:-$REPO_ROOT/ARX_X5/ARX_CAN/arx_can}"
SDK_ROOT="${SDK_ROOT:-$REPO_ROOT/ARX_X5/py/arx_x5_python}"
ISAAC_ROOT="${ISAAC_ROOT:-/home/yanziwei/software/isaac-sim-standalone-5.1.0-linux-x86_64}"
PY310="${PY310:-/usr/bin/python3.10}"

ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-90}"
UDP_HOST="${UDP_HOST:-127.0.0.1}"
UDP_PORT="${UDP_PORT:-5095}"
LOG_EVERY_N="${LOG_EVERY_N:-100}"
LOG_DIR="${X5_LIVE_LOG_DIR:-$REPO_ROOT/data/live_verification_logs/current}"
ROS_LOG_DIR="${ROS_LOG_DIR:-$LOG_DIR/ros_logs}"

usage() {
  cat <<EOF
Usage:
  $0 <command> [args]

Commands:
  can                         Run CAN setup: ./arx_can1.sh
  controller                  Launch the real arm ROS controller
  status [seconds]            Echo one /arm_status and measure hz, default 10s
  udp_bridge                  Forward /arm_status to localhost UDP
  bringup [args...]           Start CAN, controller, status check, and UDP bridge in one supervised terminal
  patch_d435                  Refresh the D435 mount/camera prims in the worktable USD
  isaac [extra args...]       Patch D435, then launch Isaac UDP mirror; gripper mirror is off unless --enable-gripper-mirror is passed
  gravity [--yes]             Switch to gravity compensation after RUN confirmation
  gripper_monitor [args...]   Run read-only gripper monitor with logs
  gripper_probe [args...]     Run gripper probe; existing script asks for RUN
  sdk_gripper_probe [args...] Run SDK direct gripper probe; existing script asks for RUN
  logs                        Print the log directory
  help                        Show this help

Environment overrides:
  ROS_DOMAIN_ID=$ROS_DOMAIN_ID
  UDP_HOST=$UDP_HOST
  UDP_PORT=$UDP_PORT
  X5_LIVE_LOG_DIR=$LOG_DIR
  ISAAC_ROOT=$ISAAC_ROOT

Typical terminals:
  $0 can
  $0 controller
  $0 status 10
  $0 udp_bridge
  $0 bringup
  $0 isaac
  $0 gravity

Bringup options:
  --status-seconds N          Measure /arm_status hz for N seconds, default 10
  --controller-wait N         Wait N seconds after starting controller before status check, default 8
  --no-can                    Skip starting CAN if it is already supervised elsewhere

Isaac options:
  --skip-d435-patch           Launch mirror without refreshing D435 prims first
EOF
}

timestamp() {
  date -Is
}

log_to() {
  local name="$1"
  mkdir -p "$LOG_DIR"
  local log_file="$LOG_DIR/${name}.log"
  echo "log_file: $log_file"
  exec > >(tee -a "$log_file") 2>&1
  echo
  echo "==== $(timestamp) $name ===="
  echo "repo: $REPO_ROOT"
  echo "ros_domain_id: $ROS_DOMAIN_ID"
}

warn_conda() {
  if [[ -n "${CONDA_PREFIX:-}" ]]; then
    echo "warning: conda env is active: $CONDA_PREFIX"
    echo "         deactivate in the parent shell if Isaac or ROS reports Python-path issues."
  fi
}

source_ros_arx() {
  warn_conda
  mkdir -p "$ROS_LOG_DIR"
  # This script is bash even when launched from zsh, so source setup.bash.
  set +u
  source /opt/ros/humble/setup.bash
  source "$ARX_WS/install/setup.bash"
  set -u
  export ROS_DOMAIN_ID
  export ROS_LOG_DIR
}

source_ros_arx_local() {
  source_ros_arx
  if [[ ! -f "$LOCAL_WS/install/setup.bash" ]]; then
    echo "missing $LOCAL_WS/install/setup.bash"
    echo "build it first: cd $LOCAL_WS && colcon build --packages-select x5_isaac_bridge --symlink-install"
    exit 2
  fi
  set +u
  source "$LOCAL_WS/install/setup.bash"
  set -u
}

cmd_can() {
  log_to can
  cd "$CAN_ROOT"
  ./arx_can1.sh
}

cmd_controller() {
  log_to controller
  source_ros_arx
  ros2 launch arx_x5_controller open_single_arm.launch.py
}

cmd_status() {
  local seconds="${1:-10}"
  log_to status
  source_ros_arx
  echo "echoing one /arm_status message, timeout ${seconds}s"
  set +e
  timeout "$seconds" ros2 topic echo /arm_status --once
  local echo_code=$?
  set -e
  if [[ "$echo_code" -ne 0 ]]; then
    echo "failed to receive one /arm_status message within ${seconds}s"
    exit "$echo_code"
  fi
  echo
  echo "measuring /arm_status for ${seconds}s"
  set +e
  timeout "$seconds" ros2 topic hz /arm_status
  local code=$?
  set -e
  if [[ "$code" -ne 0 && "$code" -ne 124 ]]; then
    exit "$code"
  fi
}

cmd_udp_bridge() {
  log_to udp_bridge
  source_ros_arx_local
  ros2 run x5_isaac_bridge x5_status_udp_bridge --ros-args \
    -p status_topic:=/arm_status \
    -p udp_host:="$UDP_HOST" \
    -p udp_port:="$UDP_PORT" \
    -p log_every_n:="$LOG_EVERY_N"
}

clear_ros_env_for_isaac() {
  warn_conda
  cd "$ISAAC_ROOT"
  unset PYTHONPATH
  unset AMENT_PREFIX_PATH
  unset CMAKE_PREFIX_PATH
  unset COLCON_PREFIX_PATH
  unset ROS_PACKAGE_PATH
  unset ROS_DISTRO
  unset RMW_IMPLEMENTATION
}

cmd_patch_d435() {
  log_to patch_d435
  clear_ros_env_for_isaac
  ./python.sh "$REPO_ROOT/sim/x5_worktable/scripts/add_x5_d435_sensor.py" --headless "$@"
}

cmd_isaac() {
  local patch_d435=1
  local isaac_args=()
  while [[ "$#" -gt 0 ]]; do
    case "$1" in
      --skip-d435-patch)
        patch_d435=0
        shift
        ;;
      *)
        isaac_args+=("$1")
        shift
        ;;
    esac
  done

  log_to isaac
  clear_ros_env_for_isaac
  if [[ "$patch_d435" -eq 1 ]]; then
    ./python.sh "$REPO_ROOT/sim/x5_worktable/scripts/add_x5_d435_sensor.py" --headless
  fi
  ./python.sh "$REPO_ROOT/sim/x5_worktable/scripts/run_x5_isaac_mirror.py" \
    --transport udp \
    --udp-bind-host "$UDP_HOST" \
    --udp-port "$UDP_PORT" \
    --log-every-n "$LOG_EVERY_N" \
    "${isaac_args[@]}"
}

BRINGUP_PIDS=()
BRINGUP_NAMES=()

start_supervised_command() {
  local name="$1"
  shift
  echo "starting $name..."
  setsid "$0" "$name" "$@" &
  local pid=$!
  BRINGUP_PIDS+=("$pid")
  BRINGUP_NAMES+=("$name")
  echo "$name supervisor pid: $pid"
}

stop_bringup_children() {
  if [[ "${#BRINGUP_PIDS[@]}" -eq 0 ]]; then
    return
  fi

  echo "stopping supervised processes..."
  for pid in "${BRINGUP_PIDS[@]}"; do
    kill -TERM "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
  done
  sleep 1
  for pid in "${BRINGUP_PIDS[@]}"; do
    kill -KILL "-$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null || true
  done
  for pid in "${BRINGUP_PIDS[@]}"; do
    wait "$pid" 2>/dev/null || true
  done
}

interrupt_bringup() {
  trap - EXIT INT TERM
  stop_bringup_children
  exit 130
}

cmd_bringup() {
  local status_seconds=10
  local controller_wait=8
  local start_can=1

  while [[ "$#" -gt 0 ]]; do
    case "$1" in
      --status-seconds)
        if [[ "$#" -lt 2 ]]; then
          echo "--status-seconds requires a value"
          exit 2
        fi
        status_seconds="$2"
        shift 2
        ;;
      --controller-wait)
        if [[ "$#" -lt 2 ]]; then
          echo "--controller-wait requires a value"
          exit 2
        fi
        controller_wait="$2"
        shift 2
        ;;
      --no-can)
        start_can=0
        shift
        ;;
      *)
        echo "unknown bringup argument: $1"
        exit 2
        ;;
    esac
  done

  log_to bringup
  echo "bringup will supervise CAN, controller, and UDP bridge."
  echo "logs directory: $LOG_DIR"
  echo "stop this command with Ctrl-C to stop the supervised processes."

  trap stop_bringup_children EXIT
  trap interrupt_bringup INT TERM

  if [[ "$start_can" -eq 1 ]]; then
    echo "validating sudo for CAN setup; this may ask for your password."
    sudo -v
    start_supervised_command can
    sleep 2
  fi

  start_supervised_command controller
  echo "waiting ${controller_wait}s for ROS controller startup..."
  sleep "$controller_wait"

  echo "verifying /arm_status before starting UDP bridge..."
  "$0" status "$status_seconds"

  start_supervised_command udp_bridge

  echo
  echo "bringup ready:"
  echo "  CAN/controller/UDP logs: $LOG_DIR"
  echo "  now run in another terminal: $0 isaac"
  echo "  optional after Isaac is healthy: $0 gravity"
  echo

  while true; do
    local i=0
    for pid in "${BRINGUP_PIDS[@]}"; do
      if ! kill -0 "$pid" 2>/dev/null; then
        local name="${BRINGUP_NAMES[$i]}"
        echo "supervised process exited: $name pid=$pid"
        wait "$pid" || true
        exit 1
      fi
      i=$((i + 1))
    done
    sleep 2
  done
}

cmd_gravity() {
  local assume_yes=0
  while [[ "$#" -gt 0 ]]; do
    case "$1" in
      --yes|-y)
        assume_yes=1
        shift
        ;;
      *)
        echo "unknown gravity argument: $1"
        exit 2
        ;;
    esac
  done

  log_to gravity
  if [[ "$assume_yes" -ne 1 ]]; then
    echo "This will switch the real arm into gravity compensation."
    echo "Confirm the workspace is clear and your hand is away from pinch points."
    read -r -p "Type RUN to continue: " answer
    if [[ "$answer" != "RUN" ]]; then
      echo "aborted before publishing /arx_joy"
      exit 1
    fi
  fi
  source_ros_arx
  ros2 topic pub --once /arx_joy std_msgs/msg/Int32MultiArray "{data: [1, 0]}"
}

cmd_gripper_monitor() {
  log_to gripper_monitor
  source_ros_arx
  "$PY310" "$REPO_ROOT/scripts/x5_stage2/x5_ros_gripper_monitor.py" \
    --log-dir "$LOG_DIR" \
    "$@"
}

cmd_gripper_probe() {
  log_to gripper_probe
  source_ros_arx
  "$PY310" "$REPO_ROOT/scripts/x5_stage2/x5_ros_gripper_probe.py" \
    --log-dir "$LOG_DIR" \
    "$@"
}

cmd_sdk_gripper_probe() {
  log_to sdk_gripper_probe
  warn_conda
  set +u
  source /opt/ros/humble/setup.bash
  cd "$SDK_ROOT"
  source ./setup.sh
  set -u
  cd "$REPO_ROOT"
  "$PY310" "$REPO_ROOT/scripts/x5_stage2/x5_sdk_gripper_step.py" \
    --log-dir "$LOG_DIR" \
    "$@"
}

cmd_logs() {
  mkdir -p "$LOG_DIR"
  echo "$LOG_DIR"
}

main() {
  local command="${1:-help}"
  if [[ "$#" -gt 0 ]]; then
    shift
  fi

  case "$command" in
    can) cmd_can "$@" ;;
    controller) cmd_controller "$@" ;;
    status) cmd_status "$@" ;;
    udp_bridge) cmd_udp_bridge "$@" ;;
    bringup) cmd_bringup "$@" ;;
    patch_d435) cmd_patch_d435 "$@" ;;
    isaac) cmd_isaac "$@" ;;
    gravity) cmd_gravity "$@" ;;
    gripper_monitor) cmd_gripper_monitor "$@" ;;
    gripper_probe) cmd_gripper_probe "$@" ;;
    sdk_gripper_probe) cmd_sdk_gripper_probe "$@" ;;
    logs) cmd_logs "$@" ;;
    help|-h|--help) usage ;;
    *)
      echo "unknown command: $command"
      echo
      usage
      exit 2
      ;;
  esac
}

main "$@"
