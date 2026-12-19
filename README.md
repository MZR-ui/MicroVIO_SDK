# micovio_sdk

ROS 1 (catkin) driver for the **MicoVIO** monocular visual-inertial odometry module
(MicoAir / 微空科技). It reads the module's MAVLink 2 stream over a serial port,
parses odometry / rangefinder data, and publishes ROS topics ready for UAV
navigation, hover, and position-hold control.

> **Disclaimer**: This is an unofficial, community-developed driver. It is not
> affiliated with, sponsored by, or endorsed by MicoAir / 微空科技. MicoVIO and
> other product names are trademarks of their respective owners. The protocol
> details documented here were obtained by observing the module's serial output
> and are provided for interoperability purposes only.

## Features

- **Custom, dependency-free protocol parser** — no vendored MAVLink library.
  The MicoVIO wire format is non-standard (see [Protocol notes](#protocol-notes)):
  MAVLink 2 framing with a MAVLink 1-style CRC (`crc_extra` included) and a
  custom `ODOMETRY` field layout.
- **Layered architecture** — serial + parser live in a ROS-free core library
  (`micovio_core`), making a ROS 2 port straightforward.
- **Automatic port discovery** — `port: auto` scans candidate `/dev` serial
  devices and identifies the MicoVIO by its data signature. Handles multiple
  identical CH340 USB-UART adapters (which share the same by-id name) and
  automatic re-discovery after unplug / port change.
- **Coordinate normalization** — converts the module's FRD output to ROS FLU.
- **Passthrough or throttled publishing** — `publish_rate: 0` forwards every
  frame at the sensor's native rate; a positive value throttles to that Hz.
- **Diagnostics** — a `Status` message reports estimator state, quality, rates,
  CRC/frame counters, stale flag, and serial status.
- **RViz visualization** — includes a ready-to-use config showing TF, pose
  arrow, and trajectory path.

## Requirements

- ROS **Noetic** (catkin, C++14)
- Standard ROS packages: `roscpp`, `tf2_ros`, `nav_msgs`, `sensor_msgs`,
  `std_msgs`, `message_generation`, `message_runtime`
- No third-party libraries; no external MAVLink installation needed

```bash
sudo apt install ros-noetic-roscpp ros-noetic-tf2-ros ros-noetic-nav-msgs \
  ros-noetic-sensor-msgs ros-noetic-std_msgs
```

## Build

Clone this repository into the `src/` directory of a catkin workspace, then build:

```bash
cd ~/catkin_ws/src
git clone <this-repo-url> micovio_sdk
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

## Run

```bash
roslaunch micovio_sdk micovio.launch
```

Parameters are loaded from `config/micovio.yaml` in the node's private
namespace. Topics are published under the node namespace: `/micovio_node/*`.
To publish on global topic names (e.g. `/odom`), add a `<remap>` to the launch
file.

### RViz visualization

The node and RViz are launched separately:

```bash
# Terminal 1: driver node
roslaunch micovio_sdk micovio.launch
# Terminal 2: RViz
roslaunch micovio_sdk rviz.launch
```

The bundled config (`rviz/micovio.rviz`) uses a dark background with a grid and
displays TF (`odom` → `base_link` only), the current pose arrow, and the
green trajectory path. Fixed frame: `odom`.

## Topics

| Topic | Type | Description |
|---|---|---|
| `~/odom` | `nav_msgs/Odometry` | Pose, twist, and covariances; frame `odom` → `base_link` |
| `~/range` | `sensor_msgs/Range` | Downward ToF range; frame `range_link` |
| `~/status` | `micovio_sdk/Status` | Diagnostics: estimator type, quality, reset counter, rates, frame/CRC counters, stale flag, serial state |
| `~/path` | `nav_msgs/Path` | Accumulated trajectory (~10 Hz, max 2000 poses); frame `odom` |
| `/tf` | `tf2` | `odom` → `base_link` transform |

`Status` fields: `estimator_type` (3 = VIO), `quality`, `reset_counter`
(increments on VIO re-initialization), `pose_frame` (20 = FRD),
`velocity_frame` (12 = BODY_FRD), `odom_hz`, `range_hz`, `good_frames`,
`bad_frames`, `crc_errors`, `stale`, `serial_open`.

## Parameters

| Parameter | Default | Description |
|---|---|---|
| `port` | `"auto"` | `auto` = scan and auto-detect; or an explicit path such as `/dev/ttyUSB1` |
| `baudrate` | `921600` | Fixed 8N1 |
| `scan_patterns` | `["ttyUSB", "ttyACM", "ttyTHS"]` | `/dev` name prefixes to scan in `auto` mode |
| `probe_ms` | `300` | Probe duration per candidate port (ms) |
| `rescan_interval` | `2.0` | Rescan interval when device is missing/disconnected (s) |
| `frame_id` | `"odom"` | Odometry reference frame |
| `child_frame_id` | `"base_link"` | Body frame |
| `range_frame_id` | `"range_link"` | Range sensor frame |
| `publish_rate` | `0` | `0` = passthrough (native rate); `>0` = throttle to that Hz |
| `watchdog_timeout` | `1.0` | Seconds without valid frames before stale + reconnect |

## Automatic port discovery

In `auto` mode the node enumerates serial devices matching `scan_patterns`,
opens each one briefly, and feeds the received bytes through the parser. A port
is accepted as the MicoVIO once a valid frame matches the signature:

```
0xFD + sysid=1 + compid=197 + msgid=331 (ODOMETRY) / 132 (DISTANCE_SENSOR) + valid CRC
```

Because the device uses MAVLink 1-style CRC (with `crc_extra` 91 / 85) inside a
MAVLink 2 frame, standard MAVLink 2 devices (flight controllers, etc.) will not
pass the CRC check — false positives are effectively impossible.

On disconnect or port change, the watchdog closes the port and re-runs the same
scan loop, so the node recovers automatically. A fixed path can always be
forced via `port: "/dev/ttyUSB1"`.

## Protocol notes

The MicoVIO stream was reverse-engineered from observed serial traffic and
verified against hardware. The SDK implements the measured protocol directly:

- **Framing**: standard MAVLink 2 (`0xFD`, len, flags, seq, sysid=1, compid=197,
  3-byte msgid LE, payload, CRC LE).
- **Checksum**: CRC-16/MCRF4XX over `bytes[1 .. 10+len-1]`, then
  `crc_accumulate(crc_extra)` — i.e. MAVLink 1-style CRC.
  `crc_extra`: `ODOMETRY` = 91, `DISTANCE_SENSOR` = 85.
- **ODOMETRY (331) layout**: same 233-byte size as standard, but
  `frame_id` / `child_frame_id` are at offsets 228 / 229 (not 8 / 9).
- **DISTANCE_SENSOR (132)**: standard 39-byte layout.
- **Frames**: `pose_frame = 20` (`MAV_FRAME_LOCAL_FRD`),
  `velocity_frame = 12` (`MAV_FRAME_BODY_FRD`).
- **Observed rates**: ODOMETRY ≈ 65 Hz (bursty), DISTANCE_SENSOR ≈ 43 Hz.

## Hardware

The module uses a **3.3 V LVTTL UART** and **5 V power**; data lines can be
wired directly (no level shifter).

### USB

Plug into any USB port. (`port: "auto"` detects the CH340 adapter as
`/dev/ttyUSB*`.)

### Onboard UART (Jetson Xavier NX 40-pin header)

| MicoVIO | Header pin | Notes |
|---|---|---|
| TX | pin 10 | board RX |
| RX | pin 8 | board TX |
| 5V | pin 2 | power |
| GND | pin 6 | common ground |

> The 4-pin GH1.25 connector pinout on the module follows its silkscreen /
> manual. The header UART device node varies by carrier board/image (measured
> as `/dev/ttyTHS0` on this Xavier NX; other boards use `ttyTHS1`). `port: auto`
> scans all `ttyTHS*`, so no manual selection is required.

## Coordinate frames

The module outputs **FRD** (x forward, y right, z down). The driver normalizes to
**ROS FLU** (x forward, y left, z up) via a 180° rotation about the x-axis,
matching PX4's `MAV_FRAME_LOCAL_FLU` policy without forcing ENU. NaN covariance
entries are mapped to `-1` (unknown), per ROS convention.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `open failed: Permission denied` | `sudo usermod -aG dialout $USER`, then re-login |
| Onboard UART is root-only (`/dev/ttyTHS0`) | `sudo chmod 666 /dev/ttyTHS0`. To persist across reboots, use a udev `RUN+` rule plus a systemd oneshot, and **disable `nvgetty.service`** (NVIDIA's debug getty resets ttyTHS0 permissions on boot) |
| No data for ~12 s after power-up | Expected: VIO initialization takes about 12 s |
| `timeout → rescan` loop for a few seconds after replug | Expected: replugging power-cycles the module |
| Auto-scan finds nothing | Check baudrate 921600, that `scan_patterns` covers the device prefix, and `rostopic echo /micovio_node/status` (`serial_open`) |

## Tests

```bash
catkin_make run_tests   # unit tests: CRC, decoding, FRD→FLU, identity check, resync
```

## ROS 2 migration

The `micovio_core` library (`serial_port`, `mavlink_parser`, `serial_scanner`,
`mavlink_crc`, `types`) has **no ROS dependency** and can be reused as-is. A
ROS 2 port only requires rewriting `micovio_node.cpp` with `rclcpp` and updating
the message/build files for `ament_cmake`.

## License

MIT — see [LICENSE](LICENSE).
