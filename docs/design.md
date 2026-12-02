# Design

Haptic Peripheral Vision Assist: a wearable obstacle-sensing belt for peripheral vision loss.
ME571 Medical Robotics, Boston University. Team: Michael Sherris, Ben Hsu, Thanu Jayakumar, Manuel Zea.

This is the design from the project pre-proposal ([`preproposal.pdf`](../preproposal.pdf)), plus what has
changed since. Where they differ, [Changes since the pre-proposal](#changes-since-the-pre-proposal) is
current.

## Problem

Peripheral vision loss from glaucoma, retinitis pigmentosa and some strokes leaves central vision intact
but removes awareness of the sides. People collide with poles, doorframes, and people stepping in from the
left or right. The white cane sweeps only the ground directly ahead, so it misses obstacles at hip or
shoulder height to the side. Glaucoma and retinitis pigmentosa are progressive and largely irreversible,
so patients live with the loss; side collisions cause injuries and falls and erode confidence in
travelling independently.

The belt restores awareness of the sides through touch, without occupying the user's hands or hearing,
for about $51 in purchased parts.

## Approach

Three ideas set it apart:

- **Peripheral-only feedback.** It signals only the side zones that peripheral loss removes. The user's
  central vision handles the area straight ahead.
- **Complementary sensing.** A wide-angle camera finds obstacles; laser time-of-flight (ToF) sensors give
  fast, direct distance at the sides, so close-range warnings stay responsive when the camera pipeline
  runs slowly.
- **Spatial haptic encoding.** Four belt motors map one-to-one to four zones: which motor vibrates gives
  the direction, and intensity and pulse rate give how close the obstacle is.

## Zones

Four zones flank the user's central vision across the camera's 100° view.

| Zone | Camera | ToF | Motor |
|---|---|---|---|
| Left | yes | left hip sensor | Left |
| Mid-Left | yes (only sensor) | none | Mid-Left |
| Mid-Right | yes (only sensor) | none | Mid-Right |
| Right | yes | right hip sensor | Right |

Straight ahead gets no feedback. When the camera and a ToF sensor both see an obstacle in a zone, the
nearer reading wins. Each zone's nearest obstacle sets its motor's duty cycle, which rises as the obstacle
gets closer, in a continuous sense-to-actuate loop: about 3 m gives a slow pulse, 0.5 m a rapid, strong
buzz.

## Hardware

| Part | Pre-proposal spec | Notes |
|---|---|---|
| Chest camera | 720p USB, 100° lens, angled ~10° down | ELP-USB100W07M-MHV100: OV9712 sensor, 1280×720, M7 lens sold as 100° but 93° horizontal and 98° diagonal per its spec sheet, so `--hfov 93` and a focal length of about 607 px at 1280 px wide. 30 fps at 1280×720 only in MJPEG (10 fps in YUY2, measured on the Pi). The 93° hasn't been measured, and a wrong value scales every metric distance by the same factor. Draws 150 mA at 5 V. The board is 32×32 mm with a mounting hole in each corner. |
| ToF sensors | 2× VL53L1X at the hips, angled ~30° outward, 0–4 m | Shared I2C bus; separate XSHUT pins give each a unique address at startup. A third is kept as a spare. |
| Controller | Raspberry Pi (a Pi 5 in the risk estimates) | Pocket unit, with the battery. A Pi 5 (16 GB) on Ubuntu Server 24.04, set up as in [raspberry-pi.md](raspberry-pi.md). |
| Power | 5 V / 3 A, 10,000 mAh bank in a vented pocket enclosure | About 3–4 hours of use. A Pi 5 is rated for 5 V / 5 A; on weaker supplies it browned out (see [Risks](#risks)). |
| Motors | 4× 3 V coin vibration motors, two on each hip, none at the front | DIANN 10×3 mm coin motors (pack of ten): rated 3 V and 85 mA, 1.5–3.7 V, 12,000 rpm, with an adhesive back. Red lead to +, blue (or black) to −. Six running at once draw about 0.5 A. Driven through a ULN2803A Darlington array module (eight channels rated 50 V / 500 mA each, 2.7 kΩ base resistors and flyback diodes built in); it came in a pack of three, so two are spares. Wiring in [raspberry-pi.md](raspberry-pi.md#motor-pins) |

Signal chain. In the pre-proposal (Fig. 1) the Pi did everything: camera and ToF sensors → Raspberry Pi
(object detection and distance mapping) → transistor drivers → vibration motors. The image processing has
since moved to a laptop ([changes](#changes-since-the-pre-proposal)), and the Pi doesn't process images:

camera → Pi (streams it) → Wi-Fi → laptop (`tools/live.py`: depth, zones, a strength and pulse rate per zone) → Wi-Fi →
Pi (`tools/belt_gpio.py`: PWM) → ULN2803A → vibration motors

The ToF sensors will connect to the Pi. Merging their readings with the camera's isn't built yet.

## Validation

- Check camera and ToF distances against a tape measure.
- Bench-test the zone-to-motor mapping.
- Walk an obstacle course blindfolded or in peripheral-restricting goggles, with and without the belt,
  and compare collisions and reaction distance.

## Risks

From the pre-proposal:

- Detection runs at about 5–10 fps on a Pi 5, so the faster ToF loop has to cover near-range side hazards.
- Camera distance error is about ±10–20%.
- Sunlight reduces ToF range.
- A 10,000 mAh bank gives roughly 3–4 hours of use.

Found since:

- **Power.** Powered from a laptop's USB port, the Pi 5 logged undervoltage warnings and then lost power;
  on a phone wall adapter its 5 V rail sagged to 4.7–4.9 V and it throttled its CPU. The 5 V / 3 A bank is
  below the Pi 5's 5 V / 5 A rating, so test the belt's supply under full load. Details in
  [raspberry-pi.md](raspberry-pi.md#power).

## Changes since the pre-proposal

| | Pre-proposal | Now |
|---|---|---|
| Camera distance | YOLOv8n boxes plus a resolution and aperture calculation | Depth Anything 3 (DA3) depth maps, from the tools in `tools/`. YOLOv8n stays an option. |
| Where the camera model runs | Raspberry Pi | A laptop. The Pi handles the ToF sensors and the motors, and streams the camera. DA3-SMALL on the Pi 5's CPU managed about 1 fps at 280 px ([raspberry-pi.md](raspberry-pi.md#da3-on-the-pi-tried-and-dropped)). |

On an M4 Pro laptop, DA3-BASE runs at about 18 fps at 392 px (see the [README](../README.md)), compared
with the 5–10 fps the pre-proposal expected from YOLOv8n on a Pi 5.

## Open questions

- **Metres from the camera.** DA3-SMALL, BASE and LARGE give relative depth, but the motor mapping needs
  real distances. Options: `DA3METRIC-LARGE` (needs the camera's focal length; model `5` in
  `tools/live.py`, accuracy not yet checked against a tape measure), or scaling the relative depth with
  the ToF readings in the Left and Right zones.
- **Belt-to-laptop link.** Camera frames now reach the laptop as an MJPEG stream over Wi-Fi from
  ustreamer on the Pi, through an SSH tunnel: about 65 ms from the Pi to the laptop at 640×360 with one
  viewer, but delay grows without limit at 1280×720, which needs more than the Wi-Fi carries
  ([raspberry-pi.md](raspberry-pi.md#delay)). Zone strengths go back to the Pi the same way, through a
  second SSH tunnel to `tools/belt_gpio.py` ([raspberry-pi.md](raspberry-pi.md#motor-pins)). The link's
  delay adds to every camera-based warning, and Wi-Fi drops cut both directions at once. On 2026-11-30
  the Pi's Wi-Fi stalled for about 45 s, and the motors stopped within a second, as designed.
- **Which ToF sensor.** The pre-proposal text names the VL53L1X (one distance per sensor); its Fig. 1
  labels the VL53L5CX (an 8×8 grid of distances per sensor).
- **Zone boundaries.** The pre-proposal doesn't give the angle each zone covers or how wide the central
  gap is. `tools/live.py` starts with equal fifths of the image width (the middle fifth is the gap) in a
  band across the bottom 30% of the image height (70% to 100%), measured in pixels rather than angles.
