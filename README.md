# Two-drone cooperative human-search simulation

ROS 2 Humble · Gazebo Harmonic · ArduPilot ArduCopter SITL · host camera inference · simulated LoRa

## Status — read first

This repository implements a two-drone search scenario and includes unit/integration tests, model generation, dependency setup and launch scripts. **It has NOT been flown in Gazebo or run on a Jetson by its authoring environment.** The build host is Windows without a Linux/Gazebo runtime. Treat this as an integration-ready implementation requiring the on-target acceptance run in [docs/ACCEPTANCE.md](docs/ACCEPTANCE.md), not a proven one-command flight demonstration.

What has actually been exercised: the combined Python suite (37 tests), real localhost MAVLink command/ACK exchange, actual HTTP dashboard requests, constrained-channel event delivery, resource-backed SDF generation against pinned upstream model assets, and real EfficientDet-Lite0 model inference. What has not: Linux compilation, ROS live camera transport, NVIDIA rendering, autonomous Gazebo flight, or recognition of these specific rendered human actors.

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
config/                   Jetson constraints and simulator contract metadata
sim/                      SDF world/model generation and resource integration test
scripts/                  Jetson setup, doctor, simulator launcher, model downloader
src/swarm_search/         MAVLink missions, LoRa emulator, base dashboard, ROS adapter
src/swarm_vision/         image decoding, HOG/TFLite inference, debounce, ROS node
tests/                    Python verification (no ROS/Gazebo required)
docs/INSTALL_JETSON.md     detailed installation and conflict handling
docs/PERCEPTION.md         model contract, inference verification and limitations
docs/ACCEPTANCE.md         required on-target checks
docs/GITHUB.md             publishing and cloning instructions
```

## 1. Install on the Jetson

Target **JetPack 6 / Ubuntu 22.04 / system Python 3.10 / ROS 2 Humble**. The same stack can be tested on an Ubuntu 22.04 desktop. A working GPU/EGL path is required even for headless camera rendering.

Your earlier commands install Humble's default **Fortress** integration. This project intentionally uses **Harmonic** for the selected ArduPilot integration. Read [docs/INSTALL_JETSON.md](docs/INSTALL_JETSON.md) before changing packages. Add the documented OSRF apt repository and review its simulated installation. The setup script refuses common conflicts; it does **not** uninstall your existing stack or alter swap, `.bashrc`, or another ArduPilot checkout.

After the repository/package prerequisites in that document are resolved:

```bash
cd two-drone-search-sim  # or the extracted folder containing this README
source /opt/ros/humble/setup.bash
bash scripts/setup_jetson.sh --install-deps
source "$HOME/.local/share/two_drone_search/venv/bin/activate"
bash scripts/doctor.sh
```

This fetches exact source revisions into a dedicated prefix, builds the ArduPilot plugin and SITL, installs this project in a Python3.10 system-site-packages venv, and generates the world. Build jobs default to 2; use `JOBS=1` if memory is constrained. First setup requires Internet and potentially substantial source/build disk space.

## 2. Prepare the neural detector

In the same venv:

```bash
python -m pip install -c config/jetson-constraints.txt tflite-runtime==2.14.0
python scripts/download_detector.py --verify-inference
```

The downloader retrieves the official quantized EfficientDet-Lite0 file and verifies its SHA-256. Never proceed with a failed model/runtime check. If a compatible runtime wheel is unavailable, consult [docs/PERCEPTION.md](docs/PERCEPTION.md); do not blindly change your Jetson's NumPy ABI.

For a no-download classical baseline, use `--backend hog` instead. This has significant aerial-view limitations and may produce no detections.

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
  --model models/efficientdet_lite0.tflite \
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

Open **http://127.0.0.1:8080/** in the Jetson's browser. For viewing from a laptop without exposing the service publicly, use SSH forwarding from that laptop:

```bash
ssh -L 8080:127.0.0.1:8080 YOUR_JETSON_USER@JETSON_IP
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
