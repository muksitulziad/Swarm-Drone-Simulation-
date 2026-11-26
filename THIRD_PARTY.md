# Third-party software, models and assets

Original implementation code is MIT. This does not replace any upstream license.
No downloaded dependency source trees or model weights are bundled in the release ZIP.

| Component | Source / pinned revision | License / notes |
|---|---|---|
| ArduPilot ArduCopter SITL | https://github.com/ArduPilot/ardupilot ; Copter-4.5.7 commit `2a3dc4b7bf2507120f7378a7b2fde73185e0c325` | GPLv3; fetched separately, retain upstream license |
| ArduPilot Gazebo integration + Iris resources | https://github.com/ArduPilot/ardupilot_gazebo ; `f116b03552d05c8d0b0bed5ed67033a1183121d1` | Retain upstream COPYING/LICENSE and model-specific notices; generated copies include provenance |
| Gazebo standing human | https://github.com/osrf/gazebo_models/tree/8163eb4b5e7e21985c6591d1c0bfb56468c0093f/person_standing | Repository CC BY 3.0; human authored by Marina Kollmitz using MakeHuman. Repository copyright Nathan Koenig (2012). Generated model sets static=true, geometry/textures retained. https://creativecommons.org/licenses/by/3.0/ |
| EfficientDet-Lite0 quantized model | https://storage.googleapis.com/download.tensorflow.org/models/tflite/task_library/object_detection/rpi/lite-model_efficientdet_lite0_detection_metadata_1.tflite | Official TensorFlow distribution; model card and attribution references in docs/PERCEPTION.md. SHA-256 `2e04c53bfeac0ac2a30c057c7e2a777594ce39baaac35a92f74fb1e8c4fc4e0b`. Downloaded explicitly, not committed. |
| OpenCV | https://github.com/opencv/opencv | Apache-2.0 for selected 4.x release; keep package notices |
| NumPy | https://numpy.org/doc/stable/license.html | BSD-3-Clause |
| TFLite / LiteRT | https://github.com/tensorflow/tensorflow ; https://github.com/google-ai-edge/LiteRT | Apache-2.0 plus third-party notices |
| pymavlink / MAVProxy | https://github.com/ArduPilot/pymavlink ; https://github.com/ArduPilot/MAVProxy | Retain their LGPL/GPL and bundled notices as distributed upstream |
| Gazebo / ROS packages | https://gazebosim.org/ ; https://www.ros.org/ | Retain individual package licenses |

The Grace Hopper evaluation photograph mentioned in perception evidence is not bundled. COCO-trained weights do not grant redistribution rights to arbitrary COCO images. No user-provided drone CAD is redistributed or represented as a validated flight model in this release.

Before redistributing generated resources, include the copied upstream attribution, licenses and generated provenance records; the release's MIT license alone is insufficient.
