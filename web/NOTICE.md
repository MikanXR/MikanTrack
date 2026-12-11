# MikanTrack web module: third-party code and models

This folder is the MikanTrack tracker built for a browser (https://github.com/MikanXR/MikanTrack). MikanTrack's own code is under the MIT license, in `LICENSE`. The folder carries the following third-party code and models.

## Compiled into `mikantrack_web.wasm`

- **OpenCV** 4.10.0 (`core`, `imgproc`, `calib3d`, `features2d`, `flann`), Apache-2.0, https://github.com/opencv/opencv. Its license and the texts of the third-party code it compiles in are in `licenses/opencv`.
- **glm**, MIT, https://github.com/g-truc/glm
- **nlohmann/json**, MIT, https://github.com/nlohmann/json
- **cgltf**, MIT, https://github.com/jkuhlmann/cgltf
- **Emscripten** runtime and system libraries, MIT and the University of Illinois/NCSA license, https://github.com/emscripten-core/emscripten. Its license is in `licenses/emscripten`.
- The mouth stage is a C++ port of **uLipSync** (MIT, hecomi, https://github.com/hecomi/uLipSync).

## Beside the module

- **onnxruntime-web** 1.31.1 (`ort/`), MIT, Microsoft, https://github.com/microsoft/onnxruntime. Its license is in `licenses/onnxruntime`.

## Webcam table (`webcam_table.json`)

- The entries whose origin names the FTC SDK are taken from the **FIRST Tech Challenge FtcRobotController** project, Copyright (c) 2014-2022 FIRST, https://github.com/FIRST-Tech-Challenge/FtcRobotController. Its license is in `licenses/webcam_table`.

## Models (`models/`)

- `palm_detection.onnx`, `hand_landmark.onnx` and `person_detection.onnx`: the MediaPipe hand models and person detector (Apache-2.0, Google) in their OpenCV Zoo ONNX conversions (https://github.com/opencv/opencv_zoo, Apache-2.0): palm_detection_mediapipe_2023feb, handpose_estimation_mediapipe_2023feb and person_detection_mediapipe_2023mar.
- `rtmw_m_256_web_fp16.onnx`: RTMW-m (Apache-2.0, OpenMMLab, https://github.com/open-mmlab/mmpose), the model rtmw-dw-l-m_simcc-cocktail14_270e-256x192 from the MMPose model zoo at a batch of one, with its head's two 7x7 convolutions rewritten as a gather and a matrix multiply that compute the same values, and its weights converted to half precision.
