# Local validation evidence

Host: Windows 11 / MSYS Bash / Python 3.14. No Linux Gazebo or ROS runtime.

## RED (before generator implementation)

`python sim/test_generate_world.py`

```
FAIL: test_generates_isolated_physical_iris_and_textured_people
AssertionError: 2 != 0 : ... can't open file '...sim\\generate_world.py':
[Errno 2] No such file or directory
Ran 1 test in 0.092s
FAILED (failures=1)
```

## GREEN (real pinned assets, not fixtures)

```
ARDUPILOT_GAZEBO_SOURCE=<scratch>/ardupilot_gazebo \
GAZEBO_MODELS_SOURCE=<scratch>/gazebo_models \
python -m unittest discover -s sim -p 'test_*.py' -v

test_generates_isolated_physical_iris_and_textured_people ... ok
Ran 1 test in 0.389s
OK
```

The test invokes the actual generator subprocess, parses its XML, and checks
both physical Iris models, motors/lift/drag, original IMUs, distinct UDP ports,
camera topics/dimensions/pitch, human mesh/texture resources and model URI
resolution. It does not import Gazebo or claim flight validation.

The generator was also invoked directly, producing
`<scratch>/swarm-generated-check/search.sdf`. A second run used a **new** human
cache path and exercised its pinned sparse/partial Git fetch; it fetched
`8163eb4b5e7e21985c6591d1c0bfb56468c0093f`, checked it out successfully and
produced `<scratch>/swarm-fetch-generated/search.sdf`.

Offline CI without checkout environment variables:

```
Ran 1 test in 0.000s
OK (skipped=1)
```

This is an explicit resource-integration skip, not a fabricated pass.

All three scripts (`setup_jetson.sh`, `doctor.sh`, `run_sim.sh`) passed `bash -n`.
`bash scripts/doctor.sh` correctly exited 1 on this host with:
`FAIL: Requires native Ubuntu 22.04 Linux; native Windows cannot execute this stack.`

## Still required on Ubuntu/Jetson

Compile pinned ArduPilot/plugin, run Gazebo Harmonic with EGL, verify both actual
ROS image publishers and best-effort QoS, inspect human visibility, receive both
MAVLink heartbeats, check EKF/local origin/ENU-NED/yaw calibration, and exercise
arm/takeoff/routes/landing/failsafes. None of those runtime results are claimed
here. See `docs/INSTALL_JETSON.md` for commands and acceptance checks.
