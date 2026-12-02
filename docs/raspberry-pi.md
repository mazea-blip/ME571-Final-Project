# Raspberry Pi

The belt's Raspberry Pi: how it is set up, how its camera reaches a laptop, and what was measured on
2026-11-23. The depth model runs on the laptop ([design](design.md#changes-since-the-pre-proposal)); the Pi
streams the camera, drives the motor pins and will handle the ToF sensors. Running DA3 on the Pi was tried and
dropped, see [DA3 on the Pi](#da3-on-the-pi-tried-and-dropped).

## The board

| | |
|---|---|
| Board | Raspberry Pi 5 Model B Rev 1.1, 16 GB |
| OS | Ubuntu Server 24.04.5 LTS (no desktop), kernel 6.8.0-1068-raspi |
| Bootloader | 2025-12-08 build |
| Storage | 58 GB microSD |
| Network | Wi-Fi, `raspberrypi.local` (mDNS), user `hben09` |
| Interfaces | I2C (`/dev/i2c-1`) and SPI (`/dev/spidev0.*`) on in `/boot/firmware/config.txt`; UART on |

All packages, snaps and the bootloader were updated on 2026-11-23 (265 packages upgraded, 22 new).
Ubuntu 26.04.1 LTS is offered by `do-release-upgrade` but was not installed.

`hben09` is in the `gpio`, `i2c`, `spi`, `dialout` and `video` groups. On this image `/dev/i2c-1`,
`/dev/spidev0.*` and `/dev/gpiochip4` (the 40-pin header's GPIO on a Pi 5) belong to `dialout`, so the
sensor and motor code can run without `sudo`. Other `gpiochip`s are root-only.

## Power

**The Pi needs a 5 V / 5 A USB-C supply** (the official 27 W one). With less it browns out:

- Powered from a laptop's USB-C port, it logged an undervoltage warning about every 25 s and then lost
  power: the journal ends at 11:38:12 on `hwmon hwmon3: Undervoltage detected!`, with no shutdown.
- On a wall phone adapter, the 5 V rail sagged to 4.73–4.88 V under load, with 6 undervoltage warnings in
  the first minutes, and the Pi throttled its CPU (`throttled=0x50005`).
- With a supply that doesn't negotiate 5 A, the firmware also limits the USB ports to 600 mA in total
  (`usb_max_current_enable=0`), and the camera draws from that.

The design's 5 V / 3 A power bank is below the Pi 5's rating, so check the belt's supply under full load
before relying on it. To check power:

```sh
vcgencmd get_throttled            # 0x0 = no problems since boot
vcgencmd pmic_read_adc EXT5V_V    # the 5 V rail: 5.08 V idle here; the warnings came with it at 4.7-4.9 V
journalctl -b -k | grep -c "Undervoltage detected"
journalctl -b -1 | tail           # the previous boot's last lines, after an unexpected restart
```

`get_throttled` bits: `0x1` undervoltage now, `0x2` frequency capped now, `0x4` throttled now, `0x8` soft
temperature limit now; `0x10000`, `0x20000`, `0x40000` and `0x80000` mean the same things happened since
boot.

## Getting in from a laptop

The Pi accepts SSH keys as well as its password. Give each laptop its own key:

```sh
ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_pi -N "" -C mac-to-pi     # on the laptop
cat ~/.ssh/id_ed25519_pi.pub                                          # copy this line
# then on the Pi, with that line in place of <pubkey>:
mkdir -p ~/.ssh && echo '<pubkey>' >> ~/.ssh/authorized_keys && chmod 700 ~/.ssh && chmod 600 ~/.ssh/authorized_keys
```

```sh
ssh -i ~/.ssh/id_ed25519_pi hben09@raspberrypi.local
```

The login password isn't kept in this repo. `raspberrypi.local` sometimes fails to resolve on the Mac;
then use the IP address (`hostname -I` on the Pi; it was `10.44.219.98`, assigned by DHCP so it can
change) and keep the host key check with `ssh -o HostKeyAlias=raspberrypi.local hben09@<ip>`.

If your terminal is Ghostty, the Pi doesn't know its terminal type (`'xterm-ghostty': unknown terminal
type`, which breaks `clear`, `htop` and `vim`). Install it once from the Mac:
`infocmp -x xterm-ghostty | ssh hben09@raspberrypi.local -- tic -x -`.

## Camera

The ELP chest camera (see [design](design.md#hardware)) shows up as `HD USB Camera`, USB ID `32e4:9601`,
on `/dev/video0` (UVC driver). `/dev/video19`–`37` are the Pi 5's own image and video blocks, not cameras.

| Format | Sizes and frame rates offered | Measured |
|---|---|---|
| MJPEG | 1280×720, 960×720 at 30/25/15 fps; 800×600 at 30; 640×360 at 60; 640×480, 352×288, 320×240 at 30/15 | 1280×720: 30.0 fps, 165–250 KB per frame. 640×360: 50–70 KB per frame |
| YUYV (raw) | 1280×720, 960×720 at 10/5 fps; 800×600 at 15; 640×360 at 31; 640×480, 352×288, 320×240 at 30/15 | 1280×720: 10.0 fps |

640×360 is the full 1280×720 view scaled down, not a crop, so `--hfov 93` holds at both sizes.

Two of the camera's defaults are wrong for this project. Both reset when the camera is replugged or the Pi
restarts, so set them each time:

```sh
v4l2-ctl -d /dev/video0 -c power_line_frequency=2        # 60 Hz mains (default 1 = 50 Hz) against light flicker
v4l2-ctl -d /dev/video0 -c exposure_dynamic_framerate=0  # hold 30 fps; on, it dropped to 21 fps indoors
```

`v4l2-ctl --list-formats-ext` and `--list-ctrls` (package `v4l-utils`) show the rest.

## Streaming the camera to the laptop

[ustreamer](https://github.com/pikvm/ustreamer) (`apt install ustreamer`) serves the camera's own MJPEG
frames over HTTP without re-encoding them. It listens only on the Pi itself, and an SSH tunnel carries it
to the laptop, so nobody else on the network can open the camera. Nothing starts at boot, so after every
restart:

```sh
# on the Pi
v4l2-ctl -d /dev/video0 -c power_line_frequency=2 -c exposure_dynamic_framerate=0
setsid nohup ustreamer --device=/dev/video0 --format=MJPEG --resolution=640x360 --desired-fps=30 \
  --encoder=HW --host=127.0.0.1 --port=8080 --persistent > /tmp/ustreamer.log 2>&1 < /dev/null &

# on the laptop: keep this running, then use http://127.0.0.1:8080/stream
ssh -N -i ~/.ssh/id_ed25519_pi -L 8080:127.0.0.1:8080 hben09@raspberrypi.local
```

`/stream` is the video, `/snapshot` one JPEG and `/state` a JSON status (`online`, `captured_fps`, number
of viewers). ustreamer renames its process to `main`, so find it with `pgrep -f '^ustreamer'`, not
`pgrep ustreamer`. A single `Persistent device timeout (unplugged)` line right after it starts is the
camera warming up and can be ignored.

### Depth on the laptop from the Pi's camera

```sh
uv run tools/live.py --source http://127.0.0.1:8080/stream --model 5 --hfov 93
```

A URL source goes straight to OpenCV and is never mirrored, so `--no-mirror` isn't needed. On the M4 Pro
it ran at 9.6 fps with DA3METRIC-LARGE at 392 px (99 ms per frame), about 11 fps with DA3-BASE in 3D map
mode, and about 20 fps with DA3-SMALL at 280 px. If the stream drops, `live.py` treats the URL like a
finished video file and keeps trying to rewind it, and the windows freeze: quit with `q` and start it again.

### Delay

How long a frame takes from the Pi grabbing it to the laptop having all of it. ustreamer stamps each
frame with the Pi's clock (`/stream?extra_headers=1`, header `X-Timestamp`); the laptop compared that
with its own receive time, after measuring the offset between the two clocks over SSH. It leaves out the
camera's own exposure and encoding before the frame reaches the Pi.

| Stream | Viewers | Data received | Frames received | Median delay | Trend over 8–15 s |
|---|---|---|---|---|---|
| 1280×720, SSH tunnel | 2 | 26 Mbit/s | 16 fps | 1.35 s | 0.66 s → 1.9 s, growing |
| 1280×720, SSH tunnel | 1 | 37.5 Mbit/s | 23 fps | 0.17 s | 55 ms → 1.5 s, growing |
| 640×360, SSH tunnel | 1 | 9–15 Mbit/s | 21–37 fps | 60–64 ms | steady (46–122 ms) |
| 640×360, SSH tunnel | 2 | 9.6 Mbit/s | 22 fps | 300 ms | 266 → 352 ms |
| 640×360, direct HTTP | 1 | 10.3 Mbit/s | 22 fps | 69 ms | steady |
| 640×360, direct HTTP | 2 | 7.0 Mbit/s | 16 fps | 329 ms | 188 → 291 ms |

- **Wi-Fi is the limit.** The link between the Pi and the laptop carried between about 10 and 40 Mbit/s,
  varying from minute to minute. 1280×720 MJPEG needs about 47 Mbit/s, so frames pile up in SSH's buffer
  (about 2 MB) and the delay grows without limit.
- **Use 640×360 and one viewer.** That holds about 65 ms. Every extra viewer, such as a browser tab left
  open next to `live.py`, shares the link and raises the delay for all of them.
- **The tunnel costs nothing measurable.** Serving the stream straight to the network wasn't faster, so
  the stream stays private behind SSH.

## Motor pins

`tools/belt_gpio.py` runs on the Pi and drives one motor per belt zone from `live.py` on the laptop. A
motor runs while its zone is red, at the level of `live.py`'s Strength slider. Its pin is switched with PWM,
or held high at 100%, and is low while the zone is clear.

| Zone | GPIO | Header pin |
|---|---|---|
| Far-Left | 26 | 37 |
| Left | 19 | 35 |
| Near-Left | 13 | 33 |
| Near-Right | 17 | 11 |
| Right | 27 | 13 |
| Far-Right | 22 | 15 |

All six are on the header's odd-numbered column: the left zones near the bottom (pins 33–37) and the
right zones near the top (pins 11–15). Ground pins 9 and 39 sit next to them. Each motor was checked
against its zone on the bench on 2026-11-30. None of these pins is used by I2C, SPI or the UART, which are all
switched on, and all of them are pulled low at boot, so no motor runs before the program starts. GPIO 2
and 3 wouldn't work: their I2C pull-ups hold them at 3.3 V.

A pin supplies only a few mA, so it never powers a motor. The motors run through a ULN2803A driver
module: eight Darlington switches with the base resistors and flyback diodes built in.

- **Pin to input, with no resistor.** Each zone's GPIO goes to one of the inputs 1B–8B. Each input draws
  about 1 mA at 3.3 V, which is enough to switch the current of a coin motor.
- **Motor + to the motor supply's +, motor − to the output with the input's number** (input 3B switches
  output 3C). An output connects to ground while its input is high. It sinks current and doesn't supply
  voltage.
- **COM to the motor supply's + as well.** This connects the built-in flyback diodes. Without it, nothing
  absorbs the voltage spike a motor makes when it switches off.
- **GND to both the Pi's ground and the motor supply's −.** The inputs don't work without the shared
  ground.
- **Use 4 or 5 V for the motors, not 3.3 V.** A Darlington drops about 1 V when on, so a 3.3 V supply
  leaves about 2.3 V for a 3 V motor. With 4 V, a pin held fully on (strength 100 with `--max-duty 100`)
  gives the motor about 3 V; this is the bench setup used on 2026-11-30. 5 V leaves about 4 V, which is
  above the motor's 3.7 V maximum, so full strength is capped at 75% PWM (`--max-duty`), about 3 V on average.
  Take the motor supply from the power bank or a bench supply rather than the Pi's 5 V pin, because the
  Pi already browns out on weak supplies (see [Power](#power)).

```sh
# on the Pi (with a 4 V motor supply, add --min-duty 1 --max-duty 100: the Strength slider's % is then
# the duty, and 100% holds the pin high, about 3 V at the motor)
setsid nohup ~/.local/bin/uv run ~/ME571-Final-Project/tools/belt_gpio.py > /tmp/belt_gpio.log 2>&1 < /dev/null &

# on the laptop: a second tunnel, kept running (or add the -L to the camera's tunnel)
ssh -N -i ~/.ssh/id_ed25519_pi -L 8090:127.0.0.1:8090 hben09@raspberrypi.local
uv run tools/live.py --source http://127.0.0.1:8080/stream --model 5 --hfov 93 --belt 127.0.0.1:8090
```

`tools/belt_view.sh` on the laptop does these steps, and the camera stream's above, in one go. It starts ustreamer and
`belt_gpio.py` on the Pi if they aren't running (with the default duty), prints the 5 V rail and
`get_throttled`, opens one tunnel for ports 8080 and 8090 and runs `live.py` with the motors off, Strength at
40%, the alert distance at 1.5 m and no browser 3D view. It refuses `--no-view`, which would run the motors from the start, and stops if
another `live.py` is already connected to `belt_gpio.py`, which serves one at a time. On quit it
closes the tunnel it opened (it reuses one that's already open) and leaves the Pi's programs running. `PI_HOST` and `PI_KEY` override the SSH host and key.

- **Strength and distance.** Every motor runs at the same strength, 0 to 100: `--motor-strength`
  (default 100) at the start, then whatever the camera window's Strength slider is set to. A zone turns
  red when its nearest part is closer than the alert distance: `--zone-metres` (default 1.0 m) at the
  start, then the Distance slider's value (0.10 to 3.00 m, with model 5). Click or drag along a slider,
  or use `[` `]` for strength and `-` `=` for distance. Nothing is saved between runs. The depth window
  shows `belt GPIO: connected` while the link is up.
- **Pulses.** A red zone's motor pulses: on for 0.1 s (`--pulse-on`), once every 1.5 s (`--pulse-slow`)
  at the alert distance. The time from one pulse to the next shrinks in step with the distance, so
  halfway between the alert distance and 0.1 m it's halfway between 1.5 s and 0.1 s, and at 0.1 m
  (`--pulse-solid`) and closer the motor runs steady. A red zone's box shows its strength and that time,
  for example `40%, 0.8 s`, or `40%, steady`. With a model other than 5 there are no metres, so the
  zone's closeness sets the pulse rate instead. After each depth frame `live.py` sends a plan for each
  motor, Far-Left first: `0` for off, a strength alone for steady, or `STRENGTH/ON/OFF` with the on and
  off times in ms for pulses, for example `0 0 40/100/700 0 0 40`. `belt_gpio.py` times the pulses
  itself, so delays on the link don't make them uneven. The two programs must be the same version
  (protocol 3): with an older `belt_gpio.py` on the Pi, the depth window says they don't match.
- **The motors start off.** Click `MOTORS OFF` at the top left of the camera window, or press `b`, to
  turn them on. Clicking again turns them off and sets every pin low at once. While they're off,
  `live.py` sends zeros for them, so the zones still show red but nothing runs. The depth window's
  `belt GPIO` line shows the state. With `--no-view` there's no button, so the motors run from the start.
- **A motor by hand.** Click a zone's box in the camera window to run its motor steady at the Strength
  slider's level, whether MOTORS is on or off. The box turns green and shows `40% by hand`, and the
  depth window's `belt GPIO` line lists it. Click it again to stop it; turning MOTORS off stops these
  too. The zones have to be showing (`z`).
- **PWM.** The program switches each motor 1000 times a second (`--freq`) with
  [lgpio](https://abyz.me.uk/lg/py_lgpio.html), whose timing runs in C. The motor is on for 40% of each
  cycle at strength 1 (`--min-duty`), rising to 75% at strength 100 (`--max-duty`); with
  `--min-duty 1 --max-duty 100` the duty is the strength itself. 40% is a guess at
  the least that still starts a coin motor, so tune both limits on the bench: at 14–19% on the pin
  from a 3 V supply, under 0.5 V at the motor, none of them moved. Sampled hundreds of thousands of times
  on the pin, lgpio's PWM came out 0–5 points over what's asked, varying between runs and pins (14% read
  13.7–18.7%, 75% read 75–80%), and 100% once read 96%.
- **Each pin's PWM is never stopped while the program runs.** It starts at 0% and only its duty changes,
  0% while the motor is off. The program used to stop the PWM whenever a motor stopped and start it again
  for the next one; on 2026-12-02 that made every pin's PWM go dead after a few minutes of use (on unused
  pins: after 70–150 s and 1,200–1,600 stops and starts of pulsing), while the program, the link and every
  lgpio call carried on as if nothing were wrong. Only a new process recovered, and `belt_view.sh` reuses
  the running one, so the motors stayed dead until the Pi restarted. Changing a running PWM's duty
  instead held up for 4 minutes and 3,400 changes on six pins. lgpio also lost a start that came within a
  PWM cycle of a stop. So 100% is PWM too now, not a pin held high.
- **It doesn't need `sudo`.** `/dev/gpiochip4` belongs to `dialout`. `uv run` installs `lgpio` from the
  script's own header, so it doesn't need the project's environment, which doesn't install on the Pi.
  lgpio makes a notification pipe, `.lgd-nfy0`, which the program puts in `/tmp`.
- **Every pin goes low when the link stops.** That happens when nothing has come for 1 s (`--watchdog`),
  when `live.py` quits or disconnects, and when the program is stopped (`pkill -f '[b]elt_gpio.py'`; the
  brackets stop it matching an SSH command that contains the name). So a frozen view or a dropped Wi-Fi
  link can't leave a motor running. After such a pause, `live.py` reconnects by itself.
- **Each motor starting, stopping, changing strength or switching between pulsing and steady is
  logged** in `/tmp/belt_gpio.log`, for example
  `13:15:32.008 on: Far-Left 40 (duty 22%, 100/700 ms), Right 40 (duty 22%)`: Far-Left pulsing, on
  100 ms and off 700 ms at that moment, and Right steady. A change in pulse rate alone isn't logged.
- **`--test` checks the wiring without the laptop.** It ramps each zone's motor from weak to full over
  2 s, Far-Left to Far-Right. Stop the server first, because only one program can hold the pins.

## DA3 on the Pi (tried and dropped)

DA3-SMALL at 280 px took about 0.93 s per frame on the Pi's CPU (1.1 fps), compared with 40 ms on the
M4 Pro. Even before counting the slowdown from undervoltage, that is too slow for walking-speed warnings,
so the model stays on the laptop and the ToF sensors cover close range.

What it took, for the record:

- **The project's `uv.lock` doesn't install on the Pi.** `pycolmap` 4.2.1 and `torchvision` 0.29.2 have no
  Linux arm64 wheels in it, and `torch` is locked to its CUDA build on all of Linux, which would pull
  several GB of NVIDIA libraries. A separate environment, `~/me571-venv` on the Pi (1.3 GB), outside the
  repo so `uv run` can't replace it, has the CPU build of `torch` 2.15.0 and `torchvision` 0.29.2 from
  `https://download.pytorch.org/whl/cpu`, DA3 at the pinned commit installed with `--no-deps`, and the
  packages DA3 imports at runtime, pinned to the Mac's versions.
- `moviepy` must be 1.0.3: DA3 imports `moviepy.editor`, which 2.x removed.
- `pycolmap` has no wheel for Python 3.12 on arm64. DA3 imports it only to export COLMAP files, so an empty
  placeholder `pycolmap.py` in the environment lets it load.
- **DA3 is slow on any CPU unless it runs in float32.** DA3's `forward()` always runs under
  `torch.autocast` with float16 (bfloat16 only on CUDA cards that support it). On the Pi's CPU that took
  5–26 s per frame; calling the network directly, `model.model(images, None, None, [], False, False,
  "first")` under `torch.inference_mode()`, brought it to 0.93 s. This matters to anyone who runs
  `live.py` on a laptop without a usable GPU.

## What's on the Pi

- `~/ME571-Final-Project`: a clone of this repo.
- `~/me571-venv`: the DA3 environment above, no longer used.
- `uv` in `~/.local/bin`; `ustreamer` and `v4l-utils` from apt.
- Nothing runs at boot apart from the stock Ubuntu services: the camera settings, ustreamer and
  `belt_gpio.py` above have to be started by hand after each restart.
