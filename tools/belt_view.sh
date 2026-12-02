#!/usr/bin/env bash
# Opens the belt viewer: the Pi's camera in, depth on this laptop, and the MOTORS button.
#
#     tools/belt_view.sh                          # motors OFF until you click MOTORS (or press b)
#     tools/belt_view.sh --zone-metres 0.8        # anything after it goes to live.py
#     PI_HOST=hben09@10.44.219.98 tools/belt_view.sh    # when raspberrypi.local doesn't resolve
#
# What it does (by hand, it's the steps in docs/raspberry-pi.md):
#   1. On the Pi, starts the camera stream (ustreamer) and tools/belt_gpio.py unless they're already
#      running. belt_gpio.py sets every motor pin low as it starts, with the default 40-75% duty.
#   2. Opens one SSH tunnel for the stream (port 8080) and the motor link (8090), unless one is open.
#      If another live.py is already connected to belt_gpio.py, it stops there: that one has the motors.
#   3. Runs live.py with --belt and without the browser 3D view. The motors start OFF and Strength at
#      40%; nothing runs until you turn them on, or click a zone to run its motor by hand. Red zones
#      pulse from 1.5 m (--zone-metres 1.5), faster as they get closer, and run steady at 0.1 m.
#      --no-view is refused: it runs the motors from the start.
# On quit the tunnel closes. The Pi's programs keep running for next time, and belt_gpio.py sets every
# pin low as soon as live.py disconnects.

set -euo pipefail

PI_HOST=${PI_HOST:-hben09@raspberrypi.local}
PI_KEY=${PI_KEY:-$HOME/.ssh/id_ed25519_pi}

for arg in "$@"; do
  case $arg in
    --no-v*) echo "belt_view.sh: $arg would run the motors with no button; use live.py directly" >&2; exit 2 ;;
  esac
done

SSH_OPTS=(-o ConnectTimeout=10)
[[ -f $PI_KEY ]] && SSH_OPTS+=(-i "$PI_KEY" -o IdentitiesOnly=yes)

echo "Pi ($PI_HOST):"
ssh "${SSH_OPTS[@]}" "$PI_HOST" bash -s <<'PI'
set -u
listening() { ss -Hltn "sport = :$1" | grep -q .; }

if listening 8080; then
  echo "  camera stream: already running"
else
  v4l2-ctl -d /dev/video0 -c power_line_frequency=2 -c exposure_dynamic_framerate=0 \
    || echo "  no camera at /dev/video0: is it plugged in?"
  setsid nohup ustreamer --device=/dev/video0 --format=MJPEG --resolution=640x360 --desired-fps=30 \
    --encoder=HW --host=127.0.0.1 --port=8080 --persistent > /tmp/ustreamer.log 2>&1 < /dev/null &
  echo "  camera stream: started"
fi

if listening 8090; then
  echo "  motor program: already running"
else
  setsid nohup ~/.local/bin/uv run ~/ME571-Final-Project/tools/belt_gpio.py \
    > /tmp/belt_gpio.log 2>&1 < /dev/null &
  echo "  motor program: started, every pin low"
fi

for _ in $(seq 60); do
  listening 8080 && listening 8090 && break
  sleep 0.5
done
listening 8080 || { echo "  the camera stream didn't start: /tmp/ustreamer.log on the Pi says"; tail -5 /tmp/ustreamer.log; exit 1; }
listening 8090 || { echo "  the motor program didn't start: /tmp/belt_gpio.log on the Pi says"; tail -5 /tmp/belt_gpio.log; exit 1; }
echo "  motor program: $(grep -o 'PWM.*' /tmp/belt_gpio.log | tail -1)"
if ss -Htn state established '( sport = :8090 )' | grep -q .; then
  echo "  another live.py is already connected to the motor program, and it takes one at a time:"
  echo "  quit that viewer first (a second one couldn't drive the motors and would slow the stream)"
  exit 1
fi

volts=$(vcgencmd pmic_read_adc EXT5V_V | awk -F= '{printf "%.2f V", $2}')
throttled=$(vcgencmd get_throttled | cut -d= -f2)
echo "  power: 5 V rail at $volts, throttled=$throttled"
if (( throttled != 0 )); then
  echo "  WARNING: undervoltage or throttling since boot, see docs/raspberry-pi.md#power"
fi
PI

port_open() { lsof -nP -iTCP:"$1" -sTCP:LISTEN > /dev/null 2>&1; }
tunnel=
if port_open 8080 && port_open 8090; then
  echo "tunnel: using the one already open on ports 8080 and 8090"
elif port_open 8080 || port_open 8090; then
  echo "something on this laptop already holds port 8080 or 8090; see: lsof -nP -iTCP:8080 -iTCP:8090" >&2
  exit 1
else
  ssh "${SSH_OPTS[@]}" -nN -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 \
    -L 8080:127.0.0.1:8080 -L 8090:127.0.0.1:8090 "$PI_HOST" &
  tunnel=$!
  trap 'kill "$tunnel" 2> /dev/null' EXIT
  trap 'exit 130' INT TERM
  echo "tunnel: opened"
fi

camera_online() { [[ $(curl -sf --max-time 2 http://127.0.0.1:8080/state || true) == *'"online": true'* ]]; }
for _ in $(seq 30); do
  camera_online && break
  [[ -n $tunnel ]] && ! kill -0 "$tunnel" 2> /dev/null && { echo "the SSH tunnel closed" >&2; exit 1; }
  sleep 0.5
done
camera_online || { echo "the camera isn't online: see /tmp/ustreamer.log on the Pi" >&2; exit 1; }

echo "viewer: motors OFF; click MOTORS at the top left of the camera window, or press b, to turn them on"
cd "$(dirname "$0")/.."
uv run tools/live.py --source http://127.0.0.1:8080/stream --model 5 --hfov 93 \
  --belt 127.0.0.1:8090 --motor-strength 40 --zone-metres 1.5 --no-3d "$@"
