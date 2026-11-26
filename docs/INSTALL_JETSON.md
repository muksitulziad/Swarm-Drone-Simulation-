# Jetson Orin Nano 8 GB: Ubuntu 22.04 / ROS 2 Humble / Gazebo Harmonic

## Validation boundary

The generator was executed against the exact upstream resources below on Windows
Python 3.14. Generated XML, nested Iris dynamics, four motor controls per drone,
eight lift/drag systems per drone, IMU sensors, camera settings, separate JSON
ports, resource paths and textured human assets passed the resource integration
test. Bash scripts pass `bash -n`. **Gazebo, ArduPilot flight, ROS bridge QoS and
Jetson rendering/build are not runtime-validated on this Windows host.** These
scripts are a runnable Linux implementation, not evidence of a successful flight.

The simulated aircraft is the supported upstream **Iris**, not the uploaded CAD
vehicle. CAD geometry, mass, inertia, propellers and aerodynamics have **not** been
integrated or validated. Do not describe this as a flight model of that vehicle.

## Prerequisites and conflicts

For the automatic installation and full mission, follow the [8 GB Jetson quick start](../README.md#quick-start-on-an-8-gb-jetson). The board needs JetPack 6 / Ubuntu 22.04, functional NVIDIA EGL, internet, storage and sudo access. Setup uses one native build job by default and asks apt to preserve installed packages. An incompatible existing Gazebo installation may require resolving apt conflicts before retrying.

The installer adds the ROS and OSRF package sources if needed. On architectures without the Humble/Harmonic bridge binary, it builds the pinned ROS bridge and interface packages serially in the project prefix. The launcher sources that overlay automatically. To provision without starting a mission, run `bash scripts/setup_jetson.sh --install-deps`. To repeat the source builds on an already provisioned host, omit `--install-deps`.

The dedicated prefix is `~/.local/share/two_drone_search`:
- `sources/ardupilot`: pinned SITL source and `build/sitl/bin/arducopter`.
- `sources/ardupilot_gazebo`: pinned official model/plugin source.
- `plugin-build`: CMake Harmonic plugin output, not globally installed.
- `venv`: Python **3.10** `--system-site-packages` venv for ROS imports.

`config/jetson-constraints.txt` keeps NumPy below 2 and OpenCV below 4.12 for the
Python 3.10 Jetson/TFLite ABI. It is separate from development on Python 3.14.
The installer provisions TFLite Runtime, verifies the model checksum and invokes the model before finishing.

## Launch

```bash
source /opt/ros/humble/setup.bash
source "$HOME/.local/share/two_drone_search/venv/bin/activate"
bash scripts/run_sim.sh               # GUI
# Or:
bash scripts/run_sim.sh --headless    # server + EGL/OGRE2 camera rendering
```

Headless still requires a working GPU/EGL rendering path for images. It is not a
physics-only mode. Avoid `LIBGL_ALWAYS_SOFTWARE=1` for normal Jetson use. Logs are
under `run/logs/`. The world starts unpaused at requested real-time factor 1;
actual achieved speed depends on hardware. The launcher owns separate process
groups and on Ctrl-C terminates/reaps only those groups. It does not stop the
mission process launched in another terminal; stop the mission first so it can
request LAND, then stop the simulator. Each launcher has a Gazebo transport
partition and a run-directory lock; TCP/UDP ports remain fixed, so only run one
instance of this stack per host.

`run/` is generated, disposable, and should not be committed. EEPROM persists in
`run/sitl_1` and `run/sitl_2`; for a clean start stop the launcher and remove only
those two generated directories. No automatic EEPROM wipe occurs.

### Transport contract

| Aircraft | SITL instance / sysid | JSON plugin UDP | MAVLink TCP -> MAVProxy output | ROS Image |
|---|---|---|---|---|
| drone_1 | 0 / 1 | 9002 | 5760 -> udp:127.0.0.1:14550 | /drone_1/camera/image_raw |
| drone_2 | 1 / 2 | 9012 | 5770 -> udp:127.0.0.1:14560 | /drone_2/camera/image_raw |

The launcher directly runs the built `arducopter` with the same `copter.parm` +
`gazebo-iris.parm` defaults selected by upstream `sim_vehicle.py -f gazebo-iris
--model JSON`. Direct execution avoids terminal-spawning helpers and permits
safe process-group cleanup. `--sim-port-out` explicitly selects each plugin port.
Each MAVProxy owns one TCP master and one mission UDP endpoint. ROS images are
bridged **Gazebo -> ROS only**, with explicit rclcpp QoS overrides for best-effort,
volatile, keep-last depth 1. Both images and the clock share one bridge process.

World is ENU: origins `(2,2)` and `(12,2)`, spawn body yaw `+pi/2` (north), humans
`(5,9)` and `(15,14)`, base-station visual marker `(10,0.6)`. Ground spans exactly
`0..20` in each horizontal axis. Aircraft body spawns at `z=0.2 m` for the Iris
landing legs; the mission's planar origins represent ground level. Search areas
are left/right halves with clearance between them. Mission local NED setpoints
must subtract the appropriate spawn and map `(x,y,z)` ENU to `(y,x,-z)` NED.
ArduPilot EKF/home alignment must be checked before treating geographic reports
as validated geolocation. The base station is a visible mast/console marker, not
a Gazebo radio model; the mission radio simulation is a separate process.

Each camera: 640x480 RGB, 5 Hz with the Jetson launcher or 10 Hz with the manual launcher, horizontal FOV 80 degrees,
body-relative pose `[0.18, 0, -0.04, 0, 0.6, 0]` (meters, radians). Gazebo camera
looks along +X, +Y left, +Z up; positive pitch here points down 34.38 degrees.
At 4 m altitude this observes humans ahead and on the ground rather than the
sky. ROS pixel projection uses the optical convention (+Z forward, +X right,
+Y down), not the sensor's Gazebo frame; apply the documented camera rotation
in the detector. These Image messages alone are **not** a TF tree or a calibrated
CameraInfo stream. Intrinsics can be derived as `fx=fy=width/(2*tan(hfov/2))`,
`cx=width/2`, `cy=height/2`. Flight yaw changes matter for ground projection.

`config/default.json` is **contract metadata**, not an automatically loaded mission
configuration. It has `schema_version`, `world`, `camera`, `drones`, `notes`; each
drone records id, sysid, instance, origin, yaw, JSON/TCP ports, mission endpoint,
image topic and search bounds. Editing it alone does not regenerate changed
routes or sensor settings. Keep generator/mission settings synchronized.

## Runtime acceptance checks (must be performed on Linux)

In a sourced ROS terminal while the launcher runs:

```bash
ros2 topic info /drone_1/camera/image_raw --verbose
ros2 topic info /drone_2/camera/image_raw --verbose
ros2 topic hz /drone_1/camera/image_raw --qos-reliability best_effort
ros2 topic echo /clock --once
ros2 run rqt_image_view rqt_image_view /drone_1/camera/image_raw
```

Confirm `sensor_msgs/msg/Image`, best-effort publisher QoS and live human pixels,
not just topic existence. Observe both streams. Confirm MAVLink heartbeat sysids
1/2 on the corresponding mission ports, fresh `LOCAL_POSITION_NED`, EKF ready,
GUIDED ACK, takeoff and both independently controlled aircraft. Verify each
vehicle's local origin and north/east directions before accepting localization.
Run the mission CLI documented in the main README from another terminal.
If real-time factor is low, reduce camera rate/resolution consistently in the
generator/config and increase mission wall-clock deadlines; lockstep simulation
time does not extend wall-time watchdogs automatically.

## Reproduce generator tests without Gazebo

```bash
export ARDUPILOT_GAZEBO_SOURCE="$HOME/.local/share/two_drone_search/sources/ardupilot_gazebo"
# Default generator fetches the pinned human checkout here on first launch:
export GAZEBO_MODELS_SOURCE="$HOME/.cache/two_drone_search/sources/gazebo_models"
python -m unittest discover -s sim -p 'test_*.py' -v
```

The resource integration test explicitly skips when either checkout variable is
absent, so offline CI does not silently download large third-party meshes. No
Gazebo flight test is implied by a passing XML/resource test.

## Exact upstream revisions and asset attribution

- Official `ArduPilot/ardupilot_gazebo`:
  `f116b03552d05c8d0b0bed5ed67033a1183121d1`.
  Source inspected: `models/iris_with_ardupilot/model.sdf`,
  `models/iris_with_standoffs/model.sdf`, `src/ArduPilotPlugin.cc`,
  `worlds/iris_runway.sdf`, camera SDF examples and CMake Harmonic API selection.
  The generated per-aircraft model retains original Iris mass/inertia, collision
  meshes, IMU pose, rotor joints, eight lift/drag systems, four motor controls and
  JSON transforms. Only wrapper name, plugin UDP port and added camera differ.
- ArduPilot **Copter-4.5.7**:
  `2a3dc4b7bf2507120f7378a7b2fde73185e0c325`, GPLv3.
  Build uses source-pinned recursive submodules. Inspected JSON port handling,
  SITL command line, UART TCP API, vehicle frame/default selection.
- `osrf/gazebo_models`:
  `8163eb4b5e7e21985c6591d1c0bfb56468c0093f`, repository CC BY 3.0.
  `person_standing`, authored by **Marina Kollmitz**, created with MakeHuman;
  repository copyright Nathan Koenig (2012). Source:
  <https://github.com/osrf/gazebo_models/tree/8163eb4b5e7e21985c6591d1c0bfb56468c0093f/person_standing>.
  License: <https://creativecommons.org/licenses/by/3.0/>.
  Actual `standing.dae` human geometry and supplied skin/clothing textures are
  copied, not approximated by boxes. The only human-model modification is
  `static=true`; two named instances use the original visual geometry. Original
  model.config attribution and repository license are copied into generated run
  resources. Preserve attribution when redistributing generated assets.

Source pins are enforced: mismatched or dirty input checkouts cause refusal,
not automatic checkout/reset. Build output remains outside plugin source so it
will not invalidate the generator's source-integrity check.
