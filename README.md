# Haptic Peripheral Vision Assist

ME571 Medical Robotics final project: a wearable belt that warns people with peripheral vision loss about
obstacles at their sides through vibration. The design, and what has changed since the pre-proposal
(`preproposal.pdf`), is in [`docs/design.md`](docs/design.md).

This repo holds the vision side. [Depth Anything 3](https://github.com/ByteDance-Seed/Depth-Anything-3)
(DA3) turns chest-camera frames into depth maps that give the distance to obstacles in each peripheral
zone. YOLOv8n detection from the preproposal stays an option on top of it. A laptop runs the model; the
belt's Raspberry Pi handles the ToF sensors and the motors and streams the camera to the laptop. How the
Pi is set up, its power needs and the camera stream are in [`docs/raspberry-pi.md`](docs/raspberry-pi.md).

## Setup

```sh
uv sync
```

Python 3.12, managed by [uv](https://docs.astral.sh/uv/). DA3 is pinned to an upstream commit in
`pyproject.toml`. Three things make it run on macOS:

- `xformers` is limited to Linux. It has no macOS wheels, and DA3 falls back to plain PyTorch without it.
- `addict` is added. DA3 imports it but doesn't declare it.
- The scripts set `KMP_DUPLICATE_LIB_OK=TRUE`, because PyTorch and pycolmap each ship their own OpenMP
  library and the process aborts when both load.

Tested on Apple Silicon (MPS). The scripts use CUDA or the CPU when there is no MPS, but that is untested.

Models download from Hugging Face on first use. Put photos and clips in `footage/`; results go to
`outputs/`. Both folders are ignored by git, so the lab test footage that `compare.py` uses
(`footage/Photos-1-001/`, about 190 MB) has to be copied in by hand.

## Layout

| Path | What it is |
|---|---|
| `tools/depth.py` | Depth maps for photos; depth videos, point clouds and camera paths for short clips |
| `tools/compare.py` | Runs four DA3 models on the same frames and measures how much they disagree |
| `tools/live.py` + `web/live3d.html` | Webcam depth, live, with the belt's motor zones and a browser 3D view |
| `tools/belt_gpio.py` | Runs on the Pi: one motor per belt zone, driven by `live.py --belt` with PWM |
| `tools/belt_view.sh` | One command for the belt: starts the Pi's camera stream and motor program, opens the tunnel and runs `live.py --belt` with the motors off |

## Live webcam

```sh
uv run tools/live.py
uv run tools/live.py --model 5                    # metric model: distances in metres
uv run tools/live.py --source footage/Photos-1-001/PXL_20261116_161842089.mp4 --headless 120   # timing, no camera
uv run tools/live.py --source http://127.0.0.1:8080/stream --model 5 --hfov 93   # belt camera, streamed from the Pi
uv run tools/live.py --source http://127.0.0.1:8080/stream --model 5 --hfov 93 --belt 127.0.0.1:8090   # and the motor pins
```

The last two lines need the Pi's camera stream and an SSH tunnel; see
[docs/raspberry-pi.md](docs/raspberry-pi.md#streaming-the-camera-to-the-laptop). With `--belt`, each zone
that turns red pulses its motor on the Pi, through `tools/belt_gpio.py` running there: slowly at the
alert distance, faster as it gets closer, and steady at 0.1 m. The motors start off: the camera window
has a MOTORS button, a Strength slider for the motor level and a Distance slider for the alert
distance, and clicking a zone runs its motor by hand; see [docs/raspberry-pi.md](docs/raspberry-pi.md#motor-pins).

`tools/belt_view.sh` does all of that in one step: it starts whatever isn't running on the Pi, opens the
tunnel and runs the last line with Strength at 40%, the alert distance at 1.5 m and no browser 3D view. The motors stay off until you
click MOTORS. Options after it go to `live.py`.

## Headless quadrant logging

Run the metric model without camera or depth windows:

```sh
uv run tools/live.py --no-view --model 5 --hfov 75 --source 0
```

Use `--source 1` for an external USB camera. Edit `zone_config.json` to change the
thresholds or log file:

```json
{
  "very_close_m": 0.10,
  "close_m": 0.30,
  "slightly_close_m": 0.50,
  "log_directory": "outputs",
  "log_repeat_seconds": 1.0
}
```

Triggered quadrants are appended to a text log with their timestamp, quadrant name,
closeness zone, and estimated distance. Objects farther than `slightly_close_m` are ignored.
At every run, a file named `outputs/live_log_YYYYMMDD_HHMMSS.txt` is created.

Opens a camera window, a depth window and the 3D view at http://127.0.0.1:8766. Keys: `1`–`5` model,
`r` input size, `s` flicker smoothing, `m` 3D mode (live frame / build map), `c` clear the map, `z` belt
zones, `q` quit. `--source` takes a camera index (default `0`, the built-in camera) or a video file. On an
M4 Pro, DA3-BASE runs at about 18 fps at 392 px and DA3-SMALL at about 30.

Both windows show six belt zones—three on the left (Far-Left, Left, Near-Left) and three on the right
(Near-Right, Right, Far-Right)—in a band across the bottom 30% of the image. The left and right bands cover 40% of the
image width each, and the center 20% is left out. A zone turns red
when its nearest 10% of pixels is closer than `--zone-near` (default 0.5) times the frame's median depth;
the number shown in each zone is that ratio. Webcams are mirrored by default and the zones follow the
camera's own left and right; pass `--no-mirror` for a chest camera. `--headless` also prints how often
each zone alerted.

Model `5`, DA3METRIC-LARGE, gives metres: `metres = focal length × output / 300`, with the focal length in
pixels at the model's input size. The focal length comes from the camera's horizontal field of view,
`--hfov` (default 75°, a guess for a laptop webcam; `--hfov 93` for the belt camera at 1280×720, see
[docs/design.md](docs/design.md#hardware)). A wrong field of view scales every distance by the same
factor, so check against a tape measure. With it, the zones show metres and alert when their nearest part
is closer than `--zone-metres` (default 1.0).

Without `--belt`, a red zone also shows its closeness, a percentage that rises from 1% at the alert
distance to 100% at `--zone-full` (default 0.3) times it: 0.3 m with the metric model's defaults. With
`--belt` it shows what its motor is doing instead.

## Depth maps and short clips

```sh
uv run tools/depth.py footage/photo.jpg
uv run tools/depth.py footage/clip.mp4 --fps 5 --glb
```

A clip's sampled frames all go through the model in one pass, so depth is on one scale across the clip
(no flicker) and DA3 estimates a camera position per frame. One pass holds about 96 frames with
DA3-LARGE-1.1 on 24 GB; longer clips are thinned to fit. Writes `depth.mp4`, the matching `rgb.mp4`,
`depth.npz` and, with `--glb`, `scene.glb`.

## Comparing models

```sh
uv run tools/compare.py
```

Runs DA3-SMALL, DA3-BASE, DA3MONO-LARGE and DA3-LARGE-1.1 on a lab photo and one frame each from the
tables and hallway clips. Each model is compared with DA3-LARGE-1.1 after a scale-and-shift fit, because
these models predict relative depth. That measures agreement, not accuracy: there is no ground truth.
Writes depth maps, disagreement overlays and `metrics.json` to `outputs/compare/`.

## Models

| Model | Params | Notes | License |
|---|---|---|---|
| DA3-SMALL | 0.08B | Fastest; real time on the webcam | Apache 2.0 |
| DA3-BASE | 0.12B | Closest to LARGE in our comparison at under half the cost | Apache 2.0 |
| DA3MONO-LARGE | 0.35B | Single image only, no camera estimate | Apache 2.0 |
| DA3-LARGE-1.1 | 0.35B | Default for `depth.py` | CC BY-NC 4.0 per the DA3 README (Hugging Face lists Apache 2.0) |
| DA3METRIC-LARGE | 0.35B | Single image, depth in metres given the focal length; key `5` in `live.py` | Apache 2.0 |
