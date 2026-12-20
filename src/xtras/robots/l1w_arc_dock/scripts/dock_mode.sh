#!/usr/bin/env bash
# dock_mode.sh arc|sdk|status  -- switch the L1W docking backend (run on the Jetson with sudo).
#
#   arc : vendor ARC docks the robot (roamer control). arc_state_machine and
#         charging_alignment_server run (robot_alg_manager default_launch: true) and
#         l1w-arc-bridge.service runs.
#   sdk : Pashupati's docking_node docks the robot (SDK control). Those two vendor modules are
#         off (default_launch: false) and l1w-arc-bridge-sdk.service owns /arc/arc_state.
#
# The robot must be IDLE when switching: standing or sitting off the dock, not docking, not
# charging. Stopping arc_state_machine while ARC is docking/charging makes arc_platform
# drop the dock and, in ARC mode, ARC backs the robot off the dock by itself.
set -euo pipefail

CONFIGS=(/opt/robot/robot-alg-manager/config/alg_manager_arc.yaml
         /opt/robot/robot-alg-manager/config/alg_manager_arc_mid.yaml)
MODULES=(arc_state_machine arc_navigo_charging_alignment)
LAUNCH_ARC_SM='ros2 launch arc_state_machine arc_state_machine.launch.py'
LAUNCH_ALIGN='ros2 launch navigo_charging_alignment charging_alignment.launch.py'
# The node binaries: a launch stopped with SIGINT does not always take its node with it.
NODE_ARC_SM='/opt/robot/robot_arc/install/arc_state_machine/lib/arc_state_machine/arc_state_machine_node'
NODE_ALIGN='/opt/robot/robot_arc/install/navigo_charging_alignment/lib/navigo_charging_alignment/charging_alignment_server'
ROBOT_TYPE="${ALG_MGR_ROBOT_TYPE:-xgw}"
BRIDGE_ARC=l1w-arc-bridge.service
BRIDGE_SDK=l1w-arc-bridge-sdk.service
VENDOR_ENV='source /opt/ros/humble/setup.bash; source /opt/robot/robot_arc/install/setup.bash; export ROS_DOMAIN_ID=24 RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_VERSION=humble'

usage() { echo "usage: sudo $0 arc|sdk|status" >&2; exit 2; }

# PIDs of the `ros2 launch` process for a module (exact command prefix; never matches this shell).
launch_pids() { pgrep -f "^/usr/bin/python3 /opt/ros/humble/bin/$1" || true; }

module_flag() {   # print default_launch of module $2 in config $1
  python3 - "$1" "$2" <<'PY'
import sys, yaml
cfg = yaml.safe_load(open(sys.argv[1]))
print(cfg.get('modules', {}).get(sys.argv[2], {}).get('launch_config', {}).get('default_launch', 'absent'))
PY
}

set_flag() {      # set default_launch of every MODULES entry in config $1 to $2 (true|false)
  python3 - "$1" "$2" "${MODULES[@]}" <<'PY'
# Text edit scoped to each module block, so comments and layout of the vendor file survive
# (a yaml round-trip would drop them).
import re, sys
path, value, modules = sys.argv[1], sys.argv[2], sys.argv[3:]
lines = open(path).read().split('\n')
changed, found = 0, set()
current = None
for i, line in enumerate(lines):
    m = re.match(r'^  ([A-Za-z0-9_]+):\s*$', line)          # a module key under "modules:"
    if m:
        current = m.group(1)
        continue
    if re.match(r'^\S', line):                              # left the modules block
        current = None
    if current in modules:
        m = re.match(r'^(\s+default_launch:\s*)(true|false)(.*)$', line)
        if m:
            found.add(current)
            if m.group(2) != value:
                lines[i] = m.group(1) + value + m.group(3)
                changed += 1
missing = set(modules) - found
if missing:
    print('  (no default_launch for %s in %s, left as is)' % (','.join(sorted(missing)), path))
open(path, 'w').write('\n'.join(lines))
print('  %s: %d line(s) changed' % (path, changed))
PY
}

node_pids() { pgrep -f "^$1( |\$)" || true; }

stop_module() {   # SIGINT the module's launch, then make sure launch and node are gone
  local cmd="$1" node="$2" pids
  pids=$(launch_pids "$cmd")
  if [ -n "$pids" ]; then
    echo "  stopping $cmd (pid $pids)"
    kill -INT $pids || true
    for _ in $(seq 1 20); do [ -z "$(launch_pids "$cmd")" ] && break; sleep 0.5; done
    pids=$(launch_pids "$cmd"); [ -n "$pids" ] && { echo "  launch still running, SIGTERM"; kill -TERM $pids || true; sleep 2; }
  else
    echo "  $cmd: not running"
  fi
  pids=$(node_pids "$node")
  if [ -n "$pids" ]; then
    echo "  node $(basename "$node") left running (pid $pids), SIGINT"
    kill -INT $pids || true; sleep 3
    pids=$(node_pids "$node"); [ -n "$pids" ] && { echo "  SIGTERM"; kill -TERM $pids || true; sleep 2; }
  fi
  [ -z "$(node_pids "$node")" ] || { echo "  WARNING: $(basename "$node") still running" >&2; }
  return 0
}

start_module() {  # same command and env robot_alg_manager uses (it does not restart a killed module)
  local cmd="$1" log="$2"
  if [ -n "$(launch_pids "$cmd")" ]; then echo "  $cmd: already running"; return 0; fi
  echo "  starting $cmd robot_type:=$ROBOT_TYPE (log $log)"
  bash -c "$VENDOR_ENV; cd /home/robot; setsid nohup $cmd robot_type:=$ROBOT_TYPE > $log 2>&1 < /dev/null & disown"
}

bridge_units() {  # enable/start $1, disable/stop $2
  echo "  bridge: $1 on, $2 off"
  systemctl disable --now "$2" 2>/dev/null || true
  systemctl enable --now "$1"
}

status() {
  echo "== docking backend status"
  for c in "${CONFIGS[@]}"; do
    [ -f "$c" ] || { echo "  $c: missing"; continue; }
    for m in "${MODULES[@]}"; do echo "  $(basename "$c") $m default_launch=$(module_flag "$c" "$m")"; done
  done
  echo "  arc_state_machine launch/node pids: $(launch_pids "$LAUNCH_ARC_SM" | tr '\n' ' ')/ $(node_pids "$NODE_ARC_SM" | tr '\n' ' ')"
  echo "  charging_alignment launch/node pids: $(launch_pids "$LAUNCH_ALIGN" | tr '\n' ' ')/ $(node_pids "$NODE_ALIGN" | tr '\n' ' ')"
  for u in "$BRIDGE_ARC" "$BRIDGE_SDK"; do
    echo "  $u: $(systemctl is-enabled "$u" 2>/dev/null || echo absent) / $(systemctl is-active "$u" 2>/dev/null || true)"
  done
  local arc sdk
  arc=$(systemctl is-active "$BRIDGE_ARC" 2>/dev/null || true); sdk=$(systemctl is-active "$BRIDGE_SDK" 2>/dev/null || true)
  if [ "$sdk" = active ] && [ -z "$(node_pids "$NODE_ARC_SM")" ]; then echo "  MODE: sdk"
  elif [ "$arc" = active ] && [ -n "$(node_pids "$NODE_ARC_SM")" ]; then echo "  MODE: arc"
  else echo "  MODE: mixed/unknown (run arc or sdk to make it consistent)"; fi
}

backup() {
  local ts; ts=$(date +%Y%m%d_%H%M%S)
  for c in "${CONFIGS[@]}"; do
    [ -f "$c" ] && cp -a "$c" "$c.bak_dockmode_$ts" && echo "  backup $c.bak_dockmode_$ts"
  done
}

[ $# -eq 1 ] || usage
case "$1" in
  status) status; exit 0 ;;
  arc|sdk) ;;
  *) usage ;;
esac
[ "$(id -u)" -eq 0 ] || { echo "run with sudo" >&2; exit 1; }
for u in "$BRIDGE_ARC" "$BRIDGE_SDK"; do
  [ -f "/etc/systemd/system/$u" ] || { echo "missing /etc/systemd/system/$u (install it from share/l1w_arc_dock/systemd first)" >&2; exit 1; }
done

echo "== switching docking backend to $1 (robot must be idle, off the dock)"
backup
if [ "$1" = sdk ]; then
  for c in "${CONFIGS[@]}"; do [ -f "$c" ] && set_flag "$c" false; done
  stop_module "$LAUNCH_ARC_SM" "$NODE_ARC_SM"
  stop_module "$LAUNCH_ALIGN" "$NODE_ALIGN"
  bridge_units "$BRIDGE_SDK" "$BRIDGE_ARC"
else
  for c in "${CONFIGS[@]}"; do [ -f "$c" ] && set_flag "$c" true; done
  bridge_units "$BRIDGE_ARC" "$BRIDGE_SDK"
  start_module "$LAUNCH_ARC_SM" /tmp/arc_sm_dockmode.log
  start_module "$LAUNCH_ALIGN" /tmp/arc_align_dockmode.log
fi
sleep 3
status
