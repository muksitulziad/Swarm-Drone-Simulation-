# Camera perception: pixel-only host inference

## What runs, and what does not

`swarm_vision` subscribes to real ROS camera `sensor_msgs/Image` pixels and
publishes person-observation events as `std_msgs/String` JSON. It never reads
Gazebo model poses, actor names, segmentation labels, collision data, or mission
waypoints. No location is inferred: `location` is always JSON null and
`location_source` is `unknown`.

**This is host CPU inference, a software proxy for a possible embedded pipeline.
It is not ESP32 firmware, TinyML validation, or evidence that EfficientDet-Lite0
fits an MCU's RAM, flash, operator support, power budget, or real-time budget.**
The laptop CPU path needs separate hardware benchmarking; no CUDA delegate is
configured. ROS/Gazebo integration could not be run on the Windows build host.

## Backends and domain gap

* `--backend hog` is the dependency-light, no-download default: OpenCV's bundled
  pretrained upright pedestrian HOG + linear SVM. It is actual image inference,
  **not a guarantee of detection**. It needs sufficiently large mostly upright
  people viewed from the front/side (native window 64x128). A downward-pitched
  aerial camera, small distant people, top-down silhouettes, occlusion, and
  rendered Gazebo actors can fail entirely. Input width is bounded to 640 for
  CPU cost; very wide images can shrink a person below detection size. Its
  reported confidence is a sigmoid of the SVM margin, **not calibrated probability**.
* `--backend tflite` is recommended for the pretrained neural baseline. It uses
  Google's **quantized uint8 EfficientDet-Lite0 COCO** 320x320 model, class index
  0 = person. Download it explicitly. It was really downloaded, allocated,
  invoked, and decoded on this host (see evidence below). COCO photography and
  Gazebo renderings differ: synthetic textures, lighting, camera pitch, pose,
  and scale may substantially reduce precision/recall. This is not an aerial
  search model and has not been validated on the two simulation actors.

Do not claim success merely because a human actor is in the world. Inspect
camera images, measure actor visibility and bounding-box size, and compare
pixel detections with a separately labelled evaluation set. Keep any evaluation
ground truth outside the runtime perception data path. No fake fallback events
are emitted when a detector misses a person. A paused/empty image stream never
creates a detection.

## Ubuntu 24.04 / ROS 2 Jazzy

Laptop mode explicitly selects EfficientDet-Lite0 and the verified model file. Each camera publishes a Float64 capture stamp on `/drone_N/inference_stamp` after a fresh inference, including a successful empty result. An inference exception publishes NaN. The coordinator requires fresh stamps from both cameras before issuing mission commands. An error, stalled capture stamps or missing completions cause a failed mission and a landing request. Image capture and detection timestamps use simulation seconds. The independent wall watchdog also detects a frozen pipeline or clock.

The target results and reproducible commands are in [VERIFICATION.md](VERIFICATION.md).

## Ubuntu 22.04 / ROS 2 Humble

From the repository root, after installing ROS 2 Humble and camera bridges:

```bash
source /opt/ros/humble/setup.bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install 'numpy>=1.24,<2' 'opencv-python-headless>=4.8,<4.12' pytest
# For the neural detector, obtain a CPython 3.10 Linux x86_64 runtime wheel:
python -m pip install 'tflite-runtime==2.14.0'
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
python scripts/download_detector.py --verify-inference
```

The runtime import order is `tflite_runtime`, `ai_edge_litert`, then TensorFlow.
Wheel availability depends on Python, architecture, and platform. If a
`tflite-runtime` wheel is unavailable, use a compatible vendor-built runtime or
TensorFlow/LiteRT and check interpreter allocation before launching. **Do not
silently fall back to an untested runtime or change the NumPy ABI on the laptop.**
NumPy <2 is intentional for older TFLite binary compatibility. `cv_bridge` is
not required. ROS `rclpy`, `sensor_msgs`, `std_msgs`, and ROS time `/clock` are
required only to launch the node, not to import/run its core tests.

On the Windows Python 3.14 build host, a separate `.venv-vision` used NumPy
2.5.5, OpenCV 4.11.0.86, pytest 9.2.0, and `ai-edge-litert` 2.4.1 because NumPy
1.x does not support Python 3.14. This is verification of the software path,
**not a supported Ubuntu dependency lockfile**. OpenCV 5.1 lacked HOGDescriptor
on that host; keep the documented OpenCV <4.12 pin.

## Launch: self-contained arguments, no YAML dependency

Neural baseline (download required):

```bash
python -m swarm_vision --backend tflite \
  --model models/efficientdet_lite0.tflite \
  --drone-ids drone_1 drone_2 \
  --camera-topics /drone_1/camera/image_raw /drone_2/camera/image_raw \
  --rate-hz 5 --inference-delay 0.2 --consecutive 3 --confidence 0.5 \
  --max-frame-age 1.0 --threads 2 --use-sim-time
```

No-download baseline:

```bash
python -m swarm_vision --backend hog --rate-hz 5 --inference-delay 0.2 \
  --consecutive 3 --confidence 0.5 --use-sim-time
```

For a down/front camera with another ROS topic, supply matching camera topic
arguments. Each drone ID must be unique; one camera per drone is processed by
one node invocation. Do not run two node instances publishing independent
sequence counters to the same output topic. Use `--no-use-sim-time` only with
wall-time stamped images. `python -m swarm_vision --help` works without ROS or
any detector runtime. Standard ROS flags can follow `--ros-args`.

Camera inputs use best-effort, keep-last depth 1 QoS (compatible with common
sensor-data publishers). Bind the actual Gazebo image topics to the requested
ROS topics with `ros_gz_bridge`; the default names here are **ROS** topic names,
not a promise about native Gazebo Transport names. Bridge `/clock` too.

## Timing, bounded work, and observation semantics

* Default maximum inference start rate is 5 Hz **per camera**, in ROS time.
  There is a dedicated detector instance per camera; interpreter objects are
  never concurrently invoked. CPU inference happens in a bounded-size thread
  pool, outside ROS callbacks.
* Per camera: one inference in flight, one pending delayed result, and one
  replaceable latest frame. While processing, newer camera images replace the
  waiting frame rather than adding to an unbounded backlog.
* `--inference-delay 0.2` adds 0.2 **simulated ROS seconds after actual inference
  completion is observed**. It does not claim measured ESP32 latency. Inference
  wall-clock duration is additional. During paused `/clock`, release waits;
  no results should be interpreted as new observations until time advances.
* `stamp` is the original image header capture time, never replaced by publish
  time. ROS logs record both `capture=...` and `emit=...`; these are separate.
  The required JSON schema intentionally has no additional emit timestamp.
* Inputs and results older than `--max-frame-age` (default 1 second) are
  discarded, duplicate capture stamps are not inferred again, and ROS clock
  rollback clears pending observation/debounce state. Increase max age for
  deliberately slow inference, accepting the freshness tradeoff.
* Default debounce requires 3 consecutive **inferred**, spatially overlapping
  strongest-person observations (IoU >=0.25). A missing detection, substantial
  box jump, inference failure, or observation timeout resets the run. One event
  is latched while that candidate remains visible; disappearance/reappearance
  can generate another event. Non-inferred skipped frames do not count.
* This lightweight strongest-box debounce is **not tracking, re-identification,
  unique-person counting, or cross-drone deduplication**. A frame with two
  people does not establish two unique people. The strongest box can switch
  between people. Mission/radio code must not interpret the event sequence as
  a distinct-person ID or claim that two people were uniquely found.

## Output contract

Outputs are `/drone_1/detections` and `/drone_2/detections`, reliable String
publishers with depth 10. Each event's JSON fields are exactly:

```json
{"drone_id":"drone_1","sequence":1,"stamp":12.3,"confidence":0.82,"bbox":[10.0,20.0,90.0,180.0],"image_width":640,"image_height":480,"location":null,"location_source":"unknown"}
```

`sequence` is a monotonic event number per drone for the current process, not
an object identity; `bbox` is `[x1,y1,x2,y2]` in original image pixel coordinates.
No geo-coordinate, world pose, or position is invented. Preserve capture time
and unknown location when forwarding to radio or base station.

## Image and model tensor details

The raw NumPy decoder supports `rgb8`, `bgr8`, `rgba8`, `bgra8`, and `mono8`,
respects padded `step` row stride, and copies contiguous RGB data. The endian
flag has no effect for 8-bit channels. 16-bit, depth, Bayer, malformed stride,
and truncated buffers are explicitly rejected, never silently reinterpreted.

The pinned neural model uses raw RGB uint8 `[1,320,320,3]` input. Resize directly
to 320x320; normalized output boxes map back by the original width/height (no
letterbox offsets). Input quantization metadata is scale 0.0078125, zero point
127; the image API accepts byte RGB, **not externally normalized float input**.
Four outputs, in this pinned model's interpreter order:

1. `[1,25,4]` normalized `ymin,xmin,ymax,xmax` boxes;
2. `[1,25]` zero-based classes;
3. `[1,25]` scores;
4. `[1]` detection count.

The exported model includes `TFLite_Detection_PostProcess` with NMS. The decoder
uses count, person class, threshold, finite-value checks, and clipping, then
converts to source-image `xyxy`. Integer output tensors are dequantized using
their own scale/zero point. Other exports (notably MediaPipe raw-anchor
`[1,19206,90]` variants) are **not interchangeable** and are rejected rather
than given a stub decoder. Use the hash-pinned artifact.

## Verified download and execution evidence

Official model asset:
<https://storage.googleapis.com/download.tensorflow.org/models/tflite/task_library/object_detection/rpi/lite-model_efficientdet_lite0_detection_metadata_1.tflite>

* Actual downloaded size: **4,563,519 bytes**.
* SHA-256: `2e04c53bfeac0ac2a30c057c7e2a777594ce39baaac35a92f74fb1e8c4fc4e0b`.
* Downloader checks the hash and `TFL3` FlatBuffer magic before atomic write;
  an existing wrong-hash file fails rather than being silently overwritten.
* Real LiteRT CPU allocation/invocation returned **0 persons on a blank frame**.
* Real photograph smoke test, not generated tensor output:
  <https://storage.googleapis.com/download.tensorflow.org/example_images/grace_hopper.jpg>
  (600x512 RGB) produced a person score **0.96484375**, bounding box approximately
  `[3.10,19.44,508.90,600.00]`. This demonstrates a working person inference and
  decoding path, **not Gazebo accuracy, aerial recall, or TinyML feasibility**.
  The photograph was used in memory only and is not bundled.

Unit test invocation (no ROS/TFLite installation required; OpenCV needed for
one actual HOG blank-frame test):

```bash
PYTHONPATH=src python -m pytest tests/test_vision.py -q
```

Tests cover raw pixels, padding/encoding/endian rules, synthetic model output
decoding/quantization, real HOG blank-frame inference, capture-vs-release timing,
latest-frame replacement, debounce, rate limits, stale frames, clock rollback,
inference errors, CLI defaults, and corrupt-model rejection. **Synthetic tensor
outputs in unit tests test postprocessing only; they are not detector results.**
Test-first checkpoints observed missing-module failures before each image,
detector, scheduler/CLI, and downloader implementation, then passing checkpoints.
The focused suite completed with **14 passed** on the Windows test environment.
A clock-rollback concurrency regression was first reproduced as a failing test,
then fixed by retaining the running interpreter's busy slot until completion.

## Dependencies and licensing/provenance

* OpenCV 4.11: Apache-2.0; bundled default pedestrian detector comes with OpenCV.
  <https://github.com/opencv/opencv/blob/4.11.0/LICENSE>
* NumPy: BSD-3-Clause. <https://numpy.org/doc/stable/license.html>
* TensorFlow / TFLite runtime / LiteRT: Apache-2.0, with their included third-party
  notices. <https://github.com/tensorflow/tensorflow/blob/master/LICENSE>
  <https://github.com/google-ai-edge/LiteRT/blob/main/LICENSE>
* EfficientDet-Lite0 pretrained model: TensorFlow model family distributed under
  Apache-2.0; retain model license/notices when redistributing. Official card:
  <https://www.kaggle.com/models/tensorflow/efficientdet/tfLite/lite0-detection-metadata/1>
  Related quantized model card explicitly lists Apache-2.0:
  <https://www.kaggle.com/models/tensorflow/efficientdet/tfLite/lite0-int8>.
* Training data provenance: COCO 2017, <https://cocodataset.org/#termsofuse>.
  Annotation and source-image rights differ; model licensing does not grant
  redistribution rights to arbitrary training/evaluation photographs.
* ROS 2 packages retain their own licenses. No pretrained weights or evaluation
  photos are committed by this layer; the explicit download script retrieves
  weights from Google's official bucket.
