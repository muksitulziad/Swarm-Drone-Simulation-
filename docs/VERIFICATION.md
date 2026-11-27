# Release verification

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

## Unverified and incomplete acceptance

Linux apt resolution, native laptop builds, GPU/EGL camera rendering, live ROS bridge QoS, ArduPilot flight/landing and detector recall on the actual Gazebo humans **must still be tested on target**. No successful two-drone flight or completed two-human search is claimed.

The uploaded custom drone URDF has not been integrated as a validated aircraft. This release uses the supported Iris reference vehicle. Human world-coordinate estimation and identity association are intentionally not implemented; person locations remain unknown. No claim of two unique human discoveries is produced from arbitrary observation counts.

See ACCEPTANCE.md for the remaining run checklist. Model sources and weights are fetched separately by the scripts; release ZIP intentionally excludes generated assets, weights, source checkouts, virtual environments, caches and binary build outputs.
