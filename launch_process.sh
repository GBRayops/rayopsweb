#!/usr/bin/env bash
# Launch the whole stack (see step.txt) in a tmux session, one window per process.
# Works over SSH, and keeps running if the SSH connection drops.
# Usage: ./launch_process.sh [--motor] [--rebuild] [--detach]   (any order)
#   --motor    starts with the motors ON (TURRET_MOTOR_ENABLE=1, the turret MOVES);
#              they can also be switched on/off live from the DEBUG panel.
#   --rebuild  runs `npm run build` first (refreshes dist/ served by server.py on :8080);
#              without it the existing dist/ is served (built anyway if missing).
#   --detach   starts the session in the background without attaching (used at boot).
#   --install-boot / --uninstall-boot  start the stack at every boot (systemd service
#              rayops, motor off, no rebuild; asks for sudo once).
#   Console at http://rayops.local:8080 (office network) or http://10.42.0.1:8080
#   (direct cable), see camera_utils/setup_lan_network.sh.
#   Runs camera_utils/setup_camera_network.sh and setup_lan_network.sh first
#   (sudo only if something needs changing; skipped with a warning at boot).
#   Re-running while the session exists just re-attaches to it.
#   Prefix = Ctrl+B or Ctrl+A (Ctrl+A works in the VS Code terminal, which eats Ctrl+B).
#   Prefix then 0-4 = switch window, d = detach, K = kill everything (asks y/n).
#   The Frontend window runs `npm run dev` (hot reload on :5173), after the build
#   with --rebuild; Enter after Ctrl+C relaunches the same.
set -e
SESSION=rayops
ROOT="$(cd "$(dirname "$0")" && pwd)"
VENV="source $ROOT/.venv/bin/activate"
PORT=8080
SERVICE=/etc/systemd/system/rayops.service

# Basler pylon's variables (GENICAM_GENTL64_PATH: where pylon finds the blaze
# ToF driver; PYLON_ROOT) come from /etc/profile.d, read by login shells only.
# Started by systemd at boot there is no login shell: without this the depth
# publisher never finds the blaze. The tmux session inherits them.
if [[ -z "$PYLON_ROOT" ]]; then
  for f in /etc/profile.d/basler-*.sh; do
    [[ -r "$f" ]] && source "$f"
  done
fi

MOTOR=""
REBUILD=0
DETACH=0
for arg in "$@"; do
  case "$arg" in
    --motor) MOTOR="TURRET_MOTOR_ENABLE=1" ;;
    --rebuild) REBUILD=1 ;;
    --detach) DETACH=1 ;;
    --install-boot)
      sudo tee "$SERVICE" >/dev/null <<EOF
[Unit]
Description=RayOps stack (tmux session $SESSION, motor off)
Wants=network-online.target
After=network-online.target

[Service]
Type=oneshot
RemainAfterExit=yes
User=$(id -un)
ExecStart=$ROOT/launch_process.sh --detach
ExecStop=/usr/bin/tmux kill-session -t $SESSION

[Install]
WantedBy=multi-user.target
EOF
      sudo systemctl daemon-reload
      sudo systemctl enable rayops.service
      echo "Installed: the stack starts at every boot. Attach with ./launch_process.sh"
      exit 0 ;;
    --uninstall-boot)
      sudo systemctl disable rayops.service 2>/dev/null || true
      sudo rm -f "$SERVICE"
      sudo systemctl daemon-reload
      echo "Removed: the stack no longer starts at boot."
      exit 0 ;;
    *) echo "Unknown option $arg. Usage: $0 [--motor] [--rebuild] [--detach] [--install-boot|--uninstall-boot]" >&2; exit 1 ;;
  esac
done

command -v tmux >/dev/null || { echo "tmux missing: sudo apt install tmux"; exit 1; }
if tmux has-session -t $SESSION 2>/dev/null; then
  (( DETACH )) && { echo "Session $SESSION already running"; exit 0; }
  [[ -n "$MOTOR" || $REBUILD == 1 ]] && echo "Stack already running: options ignored (prefix then K to stop it first)" >&2
  exec tmux attach -t $SESSION
fi

# Bring up the camera network links (static IPs, jumbo frames) before tmux, so the
# sudo prompt shows here. Non-fatal: the stack still starts if a camera is unplugged.
echo "Connecting cameras..."
"$ROOT/camera_utils/setup_camera_network.sh" || echo "Warning: camera network setup failed, continuing anyway" >&2
echo "Configuring LAN port..."
WEBRTC_PORT=$PORT "$ROOT/camera_utils/setup_lan_network.sh" || echo "Warning: LAN network setup failed, continuing anyway" >&2

FRONTEND="npm run dev"
if (( REBUILD )) || [[ ! -f "$ROOT/frontend/dist/index.html" ]]; then
  FRONTEND="npm run build && npm run dev"
fi

# Each window loops: Ctrl+C stops the process, Enter relaunches it, Ctrl+D drops to a shell.
# `trap : INT` keeps the wrapper alive when Ctrl+C kills the child (otherwise the window closes).
wrap() {
  local title="$1" cmd="$2"
  echo "
    trap : INT
    export WEBRTC_PORT=$PORT
    while true; do
      ($cmd)
      echo
      read -p '[$title stopped] Enter = relaunch, Ctrl+D = shell ' || break
    done
    cd $ROOT; exec bash"
}

win() {
  local title="$1" cmd="$2"
  if tmux has-session -t $SESSION 2>/dev/null; then
    tmux new-window -t $SESSION -n "$title" bash -c "$(wrap "$title" "$cmd")"
  else
    tmux new-session -d -s $SESSION -n "$title" bash -c "$(wrap "$title" "$cmd")"
    tmux set -t $SESSION mouse on   # click window names in the status bar, scroll with wheel
    tmux set -t $SESSION prefix2 C-a
    tmux bind-key K confirm-before -p "Kill all rayops processes? (y/n)" kill-session
  fi
}

win "MediaMTX" "cd $ROOT/mediamtx_test && ./mediamtx mediamtx.yml"
sleep 2
win "Backend" "cd $ROOT && $VENV && WEBRTC_HOST=0.0.0.0 $MOTOR python server.py"
sleep 3
win "RGB" "cd $ROOT && $VENV && WEBRTC_CAMERA_BACKEND=basler python mediamtx_publisher.py"
win "Depth" "cd $ROOT && $VENV && python depth_publisher.py"
win "Frontend" "cd $ROOT/frontend && $FRONTEND"

(( DETACH )) && { echo "Stack started in tmux session $SESSION (attach: ./launch_process.sh)"; exit 0; }
exec tmux attach -t $SESSION
