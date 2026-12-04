# Mission definition and acceptance checklist

## Intended scenario

- Flat outdoor 20 m × 20 m search region; no claim of indoor GPS realism.
- Two autonomous ArduCopter SITL instances, independent vehicle identities and simulator/telemetry links.
- Drone 1 starts at global ENU (2, 2), drone 2 at (12, 2).
- Two stationary, rendered human models near (5, 9) and (15, 14).
- One base-station application and three simulated LoRa endpoints total.
- Both drones detect people from camera pixels using a host inference implementation. No detector receives simulator human positions.
- A valid camera observation enters a constrained LoRa channel. Only delivered packets update the base and peer. A direct ROS detection topic is local onboard plumbing, not the radio channel.
- The peer records received observations and continues its own assigned search sector.
- Real ESP32-S3 execution and physical radios are deliberately out of scope.

## Honesty boundaries

Host ML execution is not ESP32 emulation or a measurement of microcontroller performance. Configured processing delay is an assumption. A pretrained general-purpose model is not a trained custom ESP32-S3 TinyML model. OpenCV HOG fallback is a classical baseline, not TinyML.

Rendered-human recognition is a domain-transfer problem. No test based on synthetic event injection demonstrates camera detection. Simulator truth may be used in world creation and offline evaluation, never as detector input. Do not claim detection of two unique people from two arbitrary detection packets. Unless target localization/association is enabled and validated, records are observations, not unique human identities.

LoRa channel simulation is an application/network abstraction. It is not an RF hardware certification, regulatory assessment, antenna model or measured range result. Settings and random seed must accompany experiment results.

## ASUS laptop acceptance run (must be executed on Linux/Gazebo)

- [ ] Record doctor output, ROS distro, Gazebo major (Jetty 10 on Lyrical), free disk and available ports.
- [ ] Confirm the headless OGRE2 renderer uses the RTX 3050 from its renderer log and GPU activity during camera streaming. A successful nvidia-smi probe alone proves driver visibility.
- [ ] World visibly contains two drones, two actual human models, and a base marker.
- [ ] Each SITL receives only its matching vehicle's physics sensors.
- [ ] Both camera image topics produce current images with distinct viewpoints.
- [ ] Drone 1 can take off, navigate its sector, and land without moving drone 2.
- [ ] Drone 2 can do the same without commanding drone 1.
- [ ] Both fly their search sectors safely and remain within the intended bounds.
- [ ] Human detection is observed from actual rendered images; save image evidence.
- [ ] A delivered detection updates both base and peer state through radio code.
- [ ] Deliberate packet loss/collisions cause measurable loss/retry events.
- [ ] Stop or timeout requests LAND; actual landing is observed (request alone is insufficient).
- [ ] Record real-time factor, CPU/RAM use, detector frame rate and event latency.

A successful Python test suite and generated XML are necessary but do not complete this checklist.
