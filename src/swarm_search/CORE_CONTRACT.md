# Mission / radio core contract

## Commands

- `python -m swarm_search run --help`: all run options; no ROS import for help.
- `python -m swarm_search run`: ROS2 node `swarm_coordinator`, built-in settings.
- `python -m swarm_search demo --log logs/demo_events.jsonl`: deterministic **synthetic radio smoke demo**, NOT flight or camera/person-detection validation. Every demo JSONL record has `provenance: synthetic_demo`.
- `python -m swarm_search run --config my_core_settings.json`: optional JSON with only `mission`, `radio`, `runtime` objects. Keys correspond exactly to `MissionConfig`, `RadioConfig`, `RuntimeConfig`. Unknown keys fail. `config/default.json` is simulator contract metadata, NOT this settings schema. There is no implicit dependency on its existence.

Example override:

```json
{
  "mission": {"altitude": 4.0, "waypoint_timeout": 90.0, "land_timeout": 60.0},
  "radio": {"sf": 7, "bandwidth": 125000, "coding_rate": 1, "seed": 42, "retries": 3},
  "runtime": {"clock_timeout": 15.0, "http_port": 8080}
}
```

Defaults: independent `udpin:127.0.0.1:14550` / `14560`, expected autopilot system IDs 1 / 2, source IDs 250 / 251. HTTP localhost:8080, `/status` JSON, `/` dashboard. Delivered event log `logs/events.jsonl` (append-only per invocation). HTTP port 0 chooses an ephemeral port. `--no-http` disables it.

## Flight semantics and safety

World ENU spawns `(2,2,0)` / `(12,2,0)`. Routes at 4m have x extents `[1,9]` / `[11,19]`, y rows `2,6,10,14,18`, alternating x direction. Routes never redirect to detections or world human coordinates. Peers update delivered shared sightings and continue their own route.

The EKF local origin must coincide with each spawn and NED north must align to world +Y (Gazebo spawn yaw pi/2). Conversion is `N = world_y - spawn_y`, `E = world_x - spawn_x`, `D = -world_z`. Uses `MAV_FRAME_LOCAL_NED=1`, position-only mask 3576. SITL acceptance must verify this origin/alignment; the offline tests do not prove it.

One receive thread per independent MAVLink socket; no concurrent recv_match in mission code. Heartbeat, local position, armed/mode state, EKF flags and COMMAND_ACK are shared locked snapshots. Incoming system/component filters prevent cross-vehicle telemetry. EKF report freshness is limited to 5 wall seconds. Local-position and EKF streams are explicitly requested after the first matching heartbeat.

Mission states await GUIDED ACK + heartbeat mode, ARM ACK + armed heartbeat, TAKEOFF ACK + altitude, then waypoint convergence and LAND ACK + disarmed heartbeat. Nonaccepted ACKs are failures; IN_PROGRESS is bounded by the same ACK deadline. Position targets are rate-limited but flight commands are not sent in unbounded retry loops. Readiness defaults 60s, heartbeat 5s, position 3s, ACK 5s, takeoff 60s, each waypoint 90s, landing 60s. Global wall limit 1200s. Loss, rejection, or any mission failure requests LAND once on each still-active mission if a matching heartbeat was ever received, including a best-effort attempt on a stale link. Timeout reports **landing unconfirmed**, never fabricated success. SIGINT/SIGTERM request bounded cleanup; forced kill/power loss cannot run cleanup. No real-aircraft safety certification is implied; configure ArduPilot GCS/link failsafes independently.

## ROS clock and perception

Requires `use_sim_time=true`, `/clock` (`rosgraph_msgs/Clock`) and `/drone_1/detections`, `/drone_2/detections` (`std_msgs/String`, JSON). Detection schema: drone_id, integer sequence, ROS simulation stamp, confidence [0,1], bbox x1/y1/x2/y2 within positive integer image_width/image_height, location and location_source from the vision node. Wrong ID, duplicate sequence, invalid/nonfinite, >5s stale, >0.1s future events are rejected. The adapter never treats a world entity pose as a detection.

Radio/detection timing is exclusively explicit ROS `/clock` seconds. Mission and socket watchdogs use wall monotonic time; a missing/paused clock for 15 wall seconds requests LAND. Clock reset requests stop/restart rather than reusing old-world packets. Slow simulation may hit conservative wall watchdogs: these are configurable, and the radio is NOT claimed to reproduce physical realtime under slow simulation.

Incoming person `location` is deliberately discarded: no calibrated camera-ground projection is implemented. A report retains `observer_stamp` (image capture) and latest aircraft `observer_position`; `position_association=latest_telemetry_at_receipt` / `position_association_stamp` explicitly distinguish that sample from exposure-time interpolation. Base adds separate radio delivery `receipt_stamp`. Drone position is NOT person position. No claim of two unique humans is made: `unique_humans` stays null. Optional externally supplied estimated positions in the base's core API form complete-link spatial clusters within 2m, labelled estimates, not identities. The ROS adapter supplies none.

## Channel model

Three symmetric endpoints: drone_1, drone_2, base. All endpoint callbacks, including the base, run only after successful shared-channel delivery. Broadcast logical packets have JSON byte-size airtime with SF/BW/CR, explicit header/CRC, preamble, and low-data-rate optimization. It is an approximation with virtual JSON frames (max 1024 bytes), NOT a hardware-compatible packet format, PHY fragmentation/reassembly model, regulatory duty-cycle model or LoRaWAN implementation. Sender serialization, half-duplex reception failure while transmitting, common-receiver overlap collision, optional hard distance range, optional seeded random loss, bounded exponential randomized retry/backoff, per-recipient dedup, and bounded pending queue (256) are modeled. No capture effect/propagation model. Retry slots scale with packet airtime. Broadcast retries use a simulator's delivery ledger, not a modeled on-air ACK protocol; no failed data is delivered through an out-of-band bypass. Metrics count transmissions, endpoint deliveries, overlap/half-duplex failures, drops, duplicate suppressions and exhausted packets. Repeated packets are suppressed at recipients; logical packets may be partially delivered before retry exhaustion.

## Verified here / remaining on target

Windows Python 3.14 core suite: `pytest tests/test_radio.py tests/test_mission.py tests/test_base.py -q` -> **23 passed**, including real localhost UDP MAVLink telemetry/command/ACK/NED target roundtrip with pymavlink 2.4.50 and background-reader teardown, actual HTTP GET, synthetic demo, clock-watchdog and SIGTERM handling. Tests were run red before newly introduced behavior, then green; one integration harness failure was traced to pymavlink's Windows udpout binding the destination port and corrected with an ephemeral raw UDP peer (not a production workaround).

ROS2/rclpy, Gazebo Harmonic, ArduPilot SITL and laptop flight/camera integration cannot run on this Windows host. `run --no-http` fails clearly with missing-rclpy dependency diagnostic and exit 2. On-target acceptance must still verify ROS subscription QoS/clock, real camera image detection, EKF local origins, ACK/arm/takeoff behavior, separation, full routes, failsafe landing and laptop performance. This document is not a substitute for those tests.
