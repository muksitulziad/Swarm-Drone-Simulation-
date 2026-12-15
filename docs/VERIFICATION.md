# Ubuntu Noble laptop verification

The target reported Ubuntu 24.04.5 amd64, system Python 3.12.3, ROS Jazzy and Gazebo Sim 8.16.0. The i5-12500H had 12 cores and 16 threads, with 15 GiB RAM, 4 GiB swap and 62 GiB free on root before provisioning. NVIDIA reported an RTX 3050 Laptop GPU with 4096 MiB, driver 620.73.04 and PRIME on-demand.

The validation copy is `~/swarm-noble-validation` and the build prefix is `~/.local/share/two_drone_search-jazzy`. The pinned ArduPilot SITL executable and plugin were built there with one job. The system-site-packages venv used NumPy 1.26.4, OpenCV 4.6.0, cv_bridge and LiteRT 2.4.1. Both real Gazebo camera frames and a blank frame passed through the verified EfficientDet model. Jazzy and Harmonic are a supported pair. LiteRT provides a CPython 3.12 Linux x86-64 wheel. The older tflite-runtime 2.14 release provides wheels through CPython 3.11. [Gazebo compatibility](https://gazebosim.org/docs/harmonic/ros_installation/) [LiteRT wheels](https://pypi.org/project/ai-edge-litert/2.4.1/#files) [tflite-runtime wheels](https://pypi.org/project/tflite-runtime/2.14.0/#files)

The system apt transaction needed interactive sudo. Validation used the official Noble bridge and its dependencies unpacked under the dedicated prefix. The target-only `validation-env.sh` selects that overlay when the system bridge is absent. Sourcing this file also selects ROS domain 68 for the validation run.

| Measurement | Target result |
|---|---|
| Tests including pinned SDF generation | 42 passed, 0 skipped |
| Shell parsers and Python packages | All shell files passed Bash syntax checking. Linux sdist and wheel built. |
| Gazebo systems and renderer | ArduPilotPlugin loaded for two separate entities. OGRE2 reported NVIDIA RTX 3050. |
| Bridged cameras, 18-second mission sample | 640x480 RGB. Drone 1 delivered 7.90 images/s and drone 2 delivered 7.27 images/s, measured in wall time. |
| Successful inference completions | 3.73/s and 3.77/s in the same interval. |
| Real-time factor | 0.819 from advancing bridged clock and elapsed monotonic time. |
| Flight with validation-mission.json | Both aircraft took off to 4 m, completed ten waypoints and disarmed. Final simulated time 93.049 s. |
| Simulated LoRa | 18 transmissions, 18 endpoint deliveries, 9 base observations, 4 sightings at drone 1 and 5 at drone 2. Nine collisions and two exhausted retries. |
| HTTP | Dashboard responded to localhost requests during the mission. The server stops with the coordinator. |

A second flight with default settings also completed ten waypoints per aircraft and confirmed disarm. Its live dashboard recorded eight delivered observations and unknown unique-person count. Airborne Ctrl-C and termination of the vision process returned launcher codes 130 and 1. Both aircraft disarmed in each case. Freezing the vision process produced a stale-perception failure and exit 1. All three interruption checks found no surviving owned process groups. Repeating setup preserved the SHA-256 hashes of the SITL binary, plugin and model.

The camera reports contain boxes and the observing aircraft's position. Actor identity, detector recall and human world coordinates remain unmeasured.

## Reproduce on the validation laptop

1. Open a terminal and run `cd ~/swarm-noble-validation && source validation-env.sh`.
2. For system installation after approval, run `SWARM_ALLOW_DOWNLOADS=1 JOBS=1 bash scripts/laptop.sh --install-only`. For the staged build and bridge overlay, continue with `bash scripts/doctor.sh`.
3. Verify pinned resources and Python behavior with `ARDUPILOT_GAZEBO_SOURCE="$p/sources/ardupilot_gazebo" GAZEBO_MODELS_SOURCE="$HOME/.cache/two_drone_search/sources/gazebo_models" python -m pytest -q -rs tests sim/test_generate_world.py`. Check that the resource test actually ran.
4. Run `bash scripts/run_sim.sh --laptop --config config/noble-mission.json`. The saved validation configuration uses bounded, more generous wall deadlines and the standard search routes.
5. From another terminal run `cd ~/swarm-noble-validation && source validation-env.sh`, then `curl -fsS http://127.0.0.1:8080/status`. Use `ros2 topic hz /drone_1/inference_stamp` and repeat for drone_2. The running coordinator logs each aircraft's system ID, state, observer position and last successful inference stamp.
6. Press **Ctrl-C** in the launch terminal. Inspect `tail -1 run/logs/mission.log` for the final state and armed flag of each aircraft. The first validation flight is preserved under `run-flight/logs`.

# Earlier Windows release verification

Build environment: native Windows, Python 3.14. This environment has no configured Linux/Gazebo/ROS runtime.

Actual parent-agent verification after integration:

- Combined suite: `python -m pytest -q` → **37 passed in 1.65s**. Includes real local UDP MAVLink command/ACK IO, HTTP requests, radio and image-processing checks.
- Real source-backed generator test with pinned upstream checkouts: **1 test, OK, 0.368s**. Verified model resources/XML; not simulator execution.
- `python -m build` → source archive and wheel built successfully.
- All shell launch/setup/doctor scripts passed `bash -n`.
- `git diff --cached --check` passed before packaging.
- Explicit synthetic radio demo ran: 4 transmissions, 4 endpoint deliveries, 2 base reports, 1 delivered sighting per peer. These inputs are synthetic, not vision or flight evidence.
- Official EfficientDet-Lite0 file independently verified: 4,563,519 bytes; SHA-256 `2e04c53bfeac0ac2a30c057c7e2a777594ce39baaac35a92f74fb1e8c4fc4e0b`.
- Real model allocation/invocation on a blank image: 0 person detections.
- Real model inference on the official Grace Hopper photograph: person confidence **0.96484375**. Photograph not bundled; this is not Gazebo actor/aerial-domain accuracy evidence.
- Separate read-only review checked launch syntax, exact pinned upstream CLI handling, absolute serial ports vs SITL instance offsets, IMU JSON keys/scope, DroneCAN fallback dependencies and ENU/NED conversions. No confirmed static integration blocker found. This is not runtime proof.

## Limitations of the earlier Windows run

Linux apt resolution, native laptop builds, GPU/EGL camera rendering, live ROS bridge QoS, ArduPilot flight/landing and detector recall on the actual Gazebo humans **must still be tested on target**. No successful two-drone flight or completed two-human search is claimed.

The uploaded custom drone URDF has not been integrated as a validated aircraft. This release uses the supported Iris reference vehicle. Human world-coordinate estimation and identity association are intentionally not implemented; person locations remain unknown. No claim of two unique human discoveries is produced from arbitrary observation counts.

See ACCEPTANCE.md for the remaining run checklist. Model sources and weights are fetched separately by the scripts; release ZIP intentionally excludes generated assets, weights, source checkouts, virtual environments, caches and binary build outputs.
