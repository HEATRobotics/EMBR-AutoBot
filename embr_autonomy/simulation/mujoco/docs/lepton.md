# PureThermal 3 / Lepton stream

The viewer can read a FLIR Lepton on a GroupGets PureThermal 3 that is plugged
into the operator laptop. MuJoCo keeps stepping if that camera is absent.
The image is the laptop's view. It is not a render of the simulated grove, and
the camera is not mounted on the simulated robot.

## What is converted

PureThermal boards expose the Lepton as a USB video device. The capture thread
asks for Y16 (16-bit gray), 160×120.

| Frame | What the code does |
| --- | --- |
| 160×120, pixels in centi-Kelvin | `celsius = (raw - 27315) / 100`. A raw value of 30000 is 26.85 °C. This is the GroupGets `ktoc` conversion used for radiometric Lepton output (Lepton 3.1R and 3.5). |
| 160×121 through 160×124 | The rows after 120 are telemetry. They are dropped and are not treated as temperature. |
| 14-bit raw, maximum at or below 16383 | Stored and shown as a picture. **Celsius is left invalid.** A non-radiometric Lepton 3.1 emits this kind of frame. This package does not invent a °C scale for it. |
| All zeros, or all 65535 | Marked invalid (dropped packet or the flat-field shutter). |
| No device, or OpenCV missing | The capture thread records the error and retries every 2 s. Physics uses the synthetic Gaussian field. |
| Windows 8-bit BGR, shape `(120, 160, 3)` | Not converted. DirectShow's color converter ate the samples. The reader asks for Y16 after the device is open and accepts only a `uint16` frame, 160 wide and 120 or 122 tall. |
| Raw pixel 0 inside a Y16 frame | Left out of min / mean / max. `(0 - 27315) / 100` is −273.15 °C and is not a scene temperature. |

The display picture is a 1st–99th percentile stretch. It is for the browser
panel. Mission code does not read those 8-bit colors.

FLIR states radiometric accuracy of about ±5 °C or ±5% in high gain for a
radiometric module, and about ±10 °C in low gain. No blackbody reading from
this board is in the repository, so that tolerance is not checked here.

Lepton 3.1 (no R) and Lepton 3.1R are different parts. The 3.1R is the
radiometric 160×120 module GroupGets pairs with PureThermal 3 for temperature.
If `launch --lepton` reports `14-bit raw counts`, the module is not sending
T-linear Celsius. Changing the formula will not fix that.

On Windows, the opener asks for T-linear before the Y16 stream starts. It
writes three PureThermal RAD controls, four little-endian bytes each, and
reads them back:

| Control | Command | Value |
| --- | --- | --- |
| 5 | radiometry enable (`0x10`) | 1 |
| 50 | T-linear resolution (`0xC4`) | 1, which is 0.01 K per count |
| 49 | T-linear enable (`0xC0`) | 1 |

The DirectShow capture filter on this host does not expose the radiometry
node, so the same camera index is opened by its device path for that write
and closed before OpenCV takes the camera. The launch log prints the three
read-back values and the Y16 median. A room in this mode is near raw
29000–31000, about 17–37 °C. A failed control means the module did not accept
radiometry. The Y16 stream still starts, and no other Celsius scale is used.

Inside a container the process is Linux, including when the laptop is Windows
or macOS. The same three controls are written with V4L2 `UVCIOC_CTRL_QUERY`
on `/dev/videoN`. The extension unit is the one whose USB GUID is
`pt1-lep-rad-0000`. OpenCV then opens that node with the V4L2 backend. macOS
has no control path when the program runs outside Docker.

## Run in Docker

The simulator is installed in `/opt/embr-local-sim` in both the Humble
development image and the Jazzy autonomy image. It is not installed into the
`rlpy` virtualenv. ROS Humble and ROS Jazzy are unchanged. The container sets
`EMBR_SIM_HOST=0.0.0.0`, so the browser on the laptop can open the page.

From the repository root, after the image is built:

```bash
docker compose -f compose.windows.yaml up -d development
docker compose -f compose.windows.yaml exec development embr-local-sim launch --lepton
```

macOS uses `compose.macos.yaml`. Linux can use either file. The development
container publishes host port **43147**. The autonomy container publishes host
port **43148** (container port 43147) so both containers can run together.
Open `http://127.0.0.1:43147` for development, or `http://127.0.0.1:43148`
for autonomy.

The camera is not plugged into the image. Compose V2 has no `--device` or
`--group-add` flag on `docker compose run`, so the node is declared in
`compose.camera.yaml` and merged only for a camera run. A container that is
already running cannot gain the device later. Without that file, the viewer
still starts and the thermal field stays synthetic.

`LEPTON_DEVICE` is the `/dev/videoN` path the Docker engine can see. It
defaults to `/dev/video0`. `VIDEO_GID` is required. It is the numeric group
that owns that node. The group named `video` inside the image is often a
different number, and OpenCV then fails with permission denied.

Linux, with the PureThermal already plugged in:

```bash
export LEPTON_DEVICE=/dev/video0
export VIDEO_GID=$(stat -c '%g' "$LEPTON_DEVICE")
docker compose -f compose.windows.yaml -f compose.camera.yaml up -d development
docker compose -f compose.windows.yaml -f compose.camera.yaml exec development embr-local-sim launch --lepton
```

Autonomy uses the same files plus `--profile autonomy`. macOS swaps in
`compose.macos.yaml`. One camera can be open in one container, so do not
attach the overlay to development and autonomy at the same time.

A one-off container uses `run` with the overlay and no device flag:

```bash
docker compose -f compose.windows.yaml -f compose.camera.yaml run --rm --service-ports development embr-local-sim launch --lepton
```

Windows: attach the PureThermal to the Docker Desktop VM with `usbipd` first.
The node then exists inside that VM. Read its group with `docker run`, which
still accepts `--device`:

```bash
docker run --rm --device /dev/video0 alpine stat -c '%g' /dev/video0
```

Set `VIDEO_GID` to that number and add `-f compose.camera.yaml` as on Linux.
macOS has no guaranteed UVC passthrough. The container still uses the Linux
V4L2 path. The overlay starts only when Docker Desktop has created
`/dev/videoN` in its VM.

`--lepton-index` is the `/dev/videoN` index inside the container. The overlay
uses the same path on both sides, so `/dev/video0` is index 0. For
`/dev/video1`, set `LEPTON_DEVICE` and pass `--lepton-index 1`.

## Threads

```text
embr-lepton          USB read, normalize, store one LeptonFrame under a lock
embr-physics         copies latest() into SensorObservations at the control tick
Viser render loop    draws display_rgb and the min/mean/max line
```

The lepton thread does not call MuJoCo. A frame older than 0.50 s is reported
stale and is not Celsius. The synthetic thermal bins stay in place unless
`--lepton-drive` is set. That flag replaces `thermal_c` with the max °C of
each horizontal slice of the live image. Leave it off for wildfire and yard:
those scenes' heat is not in front of the laptop camera.

`SensorObservations.lepton_celsius` and `MissionView.lepton_celsius` hold the
120×160 float image when conversion succeeded. Planners can read it. The
mission state machine still follows `thermal_c`.

## Run

From `embr_autonomy/simulation/mujoco`, in the same virtualenv as the viewer:

```bash
python -m pip install -e ".[lepton]"
embr-local-sim launch --lepton
embr-local-sim launch --lepton --lepton-index 1
embr-local-sim cad --lepton
```

`--lepton-index` is the UVC camera index, default 0. On Windows the opener
tries DirectShow first. OpenCV is not in `requirements.txt`. That pin file is
the set that was run without a camera attached.

Without `--lepton`, behavior matches the previous viewer. `embr-local-sim doctor`
lists `cv2` as optional.

## What was not tested on hardware

- Opening the team's PureThermal 3, including the T-linear control write.
  The board was unplugged when that write was added, so the three RAD values
  and the Y16 median were not read back on hardware. Selector 5 / 49 / 50 and
  the four-byte payload are covered without a camera. The Linux V4L2 write
  was not run against a plugged-in board. Set `LEPTON_DEVICE` to
  the camera index and run pytest to attempt one live read.
- Agreement with a known surface temperature. There is no blackbody log.
- Which telemetry words this firmware puts in the extra rows. The rows are
  discarded rather than decoded.
- Radiometric accuracy across high-gain and low-gain, or during the shutter
  event beyond the all-zero / all-ones check.

The conversions, the stale flag, a missing-device thread, and the copy into
`Simulator.snapshot` are covered by `tests/test_lepton.py` with synthetic buffers.
