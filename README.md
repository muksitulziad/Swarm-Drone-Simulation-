# Two-drone cooperative human-search simulation

## ASUS laptop running Ubuntu 24.04 Noble

Use the Jazzy profile for the i5-12500H / RTX 3050 laptop. It uses the system Python 3.12, system NumPy/OpenCV and cv_bridge, the Jazzy binary ros_gz_bridge and Harmonic gz-sim8. The default install prefix is `~/.local/share/two_drone_search-jazzy`. Existing home-directory ArduPilot installations are independent of this build. [Gazebo ROS compatibility](https://gazebosim.org/docs/harmonic/ros_installation/) [LiteRT wheels](https://pypi.org/project/ai-edge-litert/2.4.1/#files)

1. From the project directory run `bash scripts/doctor.sh`. Missing dedicated build outputs are expected before installation.
2. After approval, run `SWARM_ALLOW_DOWNLOADS=1 JOBS=1 bash scripts/laptop.sh --install-only`. Review the apt transaction in the terminal before confirming. Then run `bash scripts/doctor.sh`.
3. Run `bash scripts/run_sim.sh --laptop`. To supply a mission configuration use `bash scripts/run_sim.sh --laptop --config config/noble-mission.json`. The JSON schema is in [CORE_CONTRACT.md](src/swarm_search/CORE_CONTRACT.md).
4. In a second terminal source `/opt/ros/jazzy/setup.bash`. Check `curl -fsS http://127.0.0.1:8080/status` and `ros2 topic echo /clock --once`. Measure each camera with `ros2 topic hz /drone_1/camera/image_raw` and its successful inference rate with `ros2 topic hz /drone_1/inference_stamp`. Repeat for drone_2. Inference stamps use the image capture time and include successful zero-person frames. Rates observed by ROS CLI include subscriber overhead.
5. Press **Ctrl-C** in the launcher. Inspect `run/logs/mission.log` for both final aircraft states and any landing timeout. Use the [acceptance checklist](docs/ACCEPTANCE.md) for a complete flight check.

## Earlier Ubuntu 26.04 provisioning notes

The native Ubuntu 26.04.1 amd64 laptop has ROS 2 Lyrical, 14 GiB usable RAM, no swap and a working RTX 3050 driver. **Provisioning is blocked at the reported 2.6 GB free.** From the existing checkout, run the read-only diagnostic now:

```bash
bash scripts/doctor.sh
```

The installer checks for 6 GiB free on the OS filesystem and 12 GiB at the build prefix before apt, fetches or builds. These are provisioning floors, not measured peak usage. Moving only the prefix cannot fix 2.6 GB free on the OS filesystem. Review storage independently and rerun the check. Once space is available and downloads are approved:

```bash
SWARM_ALLOW_DOWNLOADS=1 JOBS=1 bash scripts/laptop.sh --install-only
bash scripts/doctor.sh
SWARM_INFERENCE_THREADS=2 SWARM_INFERENCE_HZ=5 bash scripts/run_sim.sh --laptop
```

The Lyrical profile uses the ROS vendor packages for Gazebo Jetty and ros_gz, the existing pinned ArduPilot plugin's Jetty configuration, and the repository's pinned Copter SITL checkout. End-to-end compatibility still requires a native build and the acceptance run. [Gazebo compatibility](https://gazebosim.org/docs/latest/ros_installation/) [Pinned plugin CMake configuration](https://github.com/ArduPilot/ardupilot_gazebo/blob/f116b03552d05c8d0b0bed5ed67033a1183121d1/CMakeLists.txt)

The venv inherits Ubuntu system packages so ROS message bindings, OpenCV and rclpy use the system interpreter ABI. Legacy tflite-runtime 2.14 lacks a CPython 3.14 wheel. The existing detector also supports LiteRT 2.4.1, which publishes a CPython 3.14 Linux x86-64 wheel. Setup verifies model bytes and invokes the interpreter. [LiteRT files](https://pypi.org/project/ai-edge-litert/2.4.1/#files) [Legacy runtime files](https://pypi.org/project/tflite-runtime/2.14.0/#files)

The Jammy profile retains Humble/Harmonic and its existing dependency pins. Lyrical uses the default prefix `~/.local/share/two_drone_search-lyrical`. Set `SWARM_PREFIX` consistently for a custom location. Laptop mode requests headless NVIDIA rendering and reuses the installed driver. Each camera requests 640?480 at 10 Hz. Set 1?4 inference threads per worker and the per-camera inference rate with the variables above.

Open **http://127.0.0.1:8080/** during the simulated mission. Press **Ctrl-C** in the launcher to request landing. Process logs are in `run/logs/` and delivered sightings are in `logs/events.jsonl`.

ROS 2 Humble · Gazebo Harmonic · ArduPilot ArduCopter SITL · host camera inference · simulated LoRa

## Status — read first

The Noble laptop completed a two-aircraft Gazebo mission. Both SITL systems reached all ten waypoints, landed and reported disarm. The base logged nine delivered camera observations. Human identity and target coordinates remain unknown. The validation record includes the exact bridge environment, metrics and test commands. [Target verification](docs/VERIFICATION.md)

**No real hardware is required. No ESP32 firmware or physical radio tests are included.**

## Scenario

- Flat outdoor 20 m × 20 m search area, two textured standing human models, one visible base-station marker.
- Two independently simulated Iris quadcopters, two ArduPilot SITL processes, separate sensor/command ports.
- Autonomous 4 m takeoff, separated left/right lawnmower search routes, landing.
- RGB camera on each aircraft, real pixel-based person detector, debounced observation events.
- Three-endpoint simulated LoRa channel: both drones plus base. Airtime, contention/collisions, half-duplex, random loss, bounded retries and duplicate filtering.
- The first reporting aircraft sends its observation through this channel. The peer stores delivered sightings and continues its own search sector.
- Delivered-only base log and browser dashboard at **http://127.0.0.1:8080/**.

### Deliberate limitations

1. The flying reference vehicle is upstream **Iris**, not a validated flight model of the uploaded `drone_urdf.zip`. Its CAD geometry/dynamics are not silently substituted. First establish this working baseline; custom geometry and physical parameters need a separate integration.
2. Host inference is a software stand-in for the intended onboard pipeline. EfficientDet-Lite0 is a pretrained COCO neural baseline, **not a demonstrated ESP32-S3 TinyML deployment**. HOG fallback is classical vision, not TinyML.
3. No calibrated target-position projection or person re-identification is implemented. Reports contain image boxes and the observing aircraft's position, **not a fabricated human GPS location**. Dashboard `unique_humans` remains unknown; two reports do not prove two distinct humans were found.
4. Radio frames are approximate virtual JSON packets, not hardware-compatible LoRa PHY frames or a regulatory model. Retry decisions use the simulator delivery ledger; on-air ACK packets are not modeled.
5. Pixel detectors can miss the Gazebo humans. There is no ground-truth shortcut or fake fallback detection. Flight and image recognition must be measured on target.

## Repository map

```text
config/                   Ubuntu 22.04 constraints and simulator contract metadata
sim/                      SDF world/model generation and resource integration test
scripts/                  Laptop setup, doctor, simulator launcher, model downloader
src/swarm_search/         MAVLink missions, LoRa emulator, base dashboard, ROS adapter
src/swarm_vision/         image decoding, HOG/TFLite inference, debounce, ROS node
tests/                    Python verification (no ROS/Gazebo required)
docs/PERCEPTION.md         model contract, inference verification and limitations
docs/ACCEPTANCE.md         required on-target checks
docs/GITHUB.md             publishing and cloning instructions
```

## Manual installation and detector setup

The manual workflow below uses Jammy paths. To separate installation from launch, run `SWARM_ALLOW_DOWNLOADS=1 bash scripts/laptop.sh --install-only`. The installer provisions the model at `~/.local/share/two_drone_search/models/efficientdet_lite0.tflite`. The following three-terminal workflow is for running the components individually.

## 3. Start the simulation (three terminals)

In **each terminal**, use the repository root and activate the environment:

```bash
source /opt/ros/humble/setup.bash
source "$HOME/.local/share/two_drone_search/venv/bin/activate"
```

### Terminal 1 — world, two autopilots and bridges

```bash
bash scripts/run_sim.sh
# For lower GUI overhead, instead:
# bash scripts/run_sim.sh --headless
```

Wait for live `/clock`, both camera streams and both autopilots. The launcher reports process startup, not flight readiness. Logs are in `run/logs/`.

### Terminal 2 — image inference

```bash
python -m swarm_vision --backend tflite \
  --model "$HOME/.local/share/two_drone_search/models/efficientdet_lite0.tflite" \
  --rate-hz 5 --inference-delay 0.2 --consecutive 3 \
  --confidence 0.5 --threads 2 --use-sim-time
```

Or, for the classical baseline only:

```bash
python -m swarm_vision --backend hog --use-sim-time
```

Image topics default to `/drone_1/camera/image_raw` and `/drone_2/camera/image_raw`. The detector publishes `/drone_1/detections` and `/drone_2/detections`. It never reads simulator human positions.

### Terminal 3 — autonomous mission, LoRa and base

**This starts autonomous arming/takeoff in the simulated vehicles. Do not connect these endpoint settings to real aircraft.**

```bash
python -m swarm_search run
```

Open **http://127.0.0.1:8080/** in the ASUS laptop's browser. For viewing from a laptop without exposing the service publicly, use SSH forwarding from that laptop:

```bash
ssh -L 8080:127.0.0.1:8080 YOUR_USER@LAPTOP_IP
```

Then open the same localhost URL on the laptop. Status JSON is `/status`; delivered reports append to `logs/events.jsonl`.

**Stop order:** Ctrl-C the mission first and wait for LAND confirmation or explicit timeout, then stop perception, then the simulator. Stopping physics first prevents landing. A LAND request alone is not evidence of landing.

## 4. Confirm actual behaviour

While the simulator runs, in another sourced terminal:

```bash
ros2 topic echo /clock --once
ros2 topic info /drone_1/camera/image_raw --verbose
ros2 topic info /drone_2/camera/image_raw --verbose
ros2 topic hz /drone_1/camera/image_raw --qos-reliability best_effort
ros2 topic echo /drone_1/detections
```

Inspect camera images with `rqt_image_view` if installed. Check real human visibility, actual pixel detections, independent vehicle flight and delivered radio records. A topic's existence is not sufficient. Follow the full [acceptance checklist](docs/ACCEPTANCE.md).

## Configuration and experiment details

- `config/default.json` records the simulator contract; it is **not automatically consumed**. Editing it alone does not change routes/cameras. Generator constants and mission settings must remain aligned.
- Mission/radio overrides use a separate `{mission, radio, runtime}` JSON schema described in [CORE_CONTRACT.md](src/swarm_search/CORE_CONTRACT.md). Do not pass `config/default.json` to `swarm_search --config`.
- `python -m swarm_search run --help` and `python -m swarm_vision --help` show actual supported arguments.
- Radio timing follows `/clock`; safety timeouts use wall time. A paused clock triggers a stop. Low real-time factor may require longer watchdog deadlines.
- The initial world assumes outdoor positioning, flat ground, stationary humans and fixed search sectors. It is not GPS-denied indoor autonomy or general collision avoidance.

## Offline developer verification

For Windows/Linux without ROS or Gazebo:

```bash
python -m venv .venv
# Linux: source .venv/bin/activate
# Windows PowerShell: .venv\Scripts\Activate.ps1
python -m pip install -e '.[test,vision,flight]'
python -m pytest -q
python -m build
python -m swarm_search demo --log logs/synthetic_demo.jsonl
```

The demo deliberately injects **synthetic observation events** to exercise radio/base code. It does not simulate flight or validate camera perception. Records are marked `synthetic_demo`.

The source-backed SDF test is separate:

```bash
export ARDUPILOT_GAZEBO_SOURCE="$HOME/.local/share/two_drone_search/sources/ardupilot_gazebo"
export GAZEBO_MODELS_SOURCE="$HOME/.cache/two_drone_search/sources/gazebo_models"
python -m unittest discover -s sim -p 'test_*.py' -v
```

Without those checkouts it explicitly skips. See [sim/VALIDATION.md](sim/VALIDATION.md) for source pins and executed resource tests. GitHub CI checks Python/shell code; it does not run Gazebo flight.

## Licensing and GitHub

Original code is MIT; downloaded dependencies/assets retain their upstream licenses. See [THIRD_PARTY.md](THIRD_PARTY.md). No credentials, model weights, source dependencies or generated run files should be committed. See [docs/GITHUB.md](docs/GITHUB.md) for publishing instructions.
