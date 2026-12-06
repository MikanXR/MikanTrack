# Third-party and borrowed code

## Code shared with MikanXR

The logger, the thread helpers, the profiler macros, the path, string and OS helpers, the USB id parser, the GLM math helpers, the frame timer, the automation socket and protocol, the OpenCV forward declarations, averages and type converters, the camera math, the calibration pattern finders, the lens calibrator, the SHA-256 helper (`HashUtils`), the video device interfaces, the Media Foundation and V4L2 capture backends, and the GPU execution provider for ONNX Runtime (`OnnxProviders`, with `CudaDriverUtils`) are not in this repository. The build fetches them from MikanCommon (https://github.com/MikanXR/MikanCommon) at a pinned commit and compiles them into the exe, and MikanXR compiles the same files. They began as copies of MikanXR sources under `src/Utility`, `src/Math`, `src/App`, `src/Automation`, `src/Calibration`, `src/Video/Interfaces` and `src/Video/WMF`. MikanCommon's `NOTICE.md` carries their origins, including the device enumeration adapted from Evgeny Pereguda's CodeProject Media Foundation capture articles.

## Code copied from MikanXR

The following sources were copied (and locally adapted) from the MikanXR
project (https://github.com/MikanXR/MikanXR) by the same author, rather than
linked, so this app builds standalone.

| File(s) here | MikanXR origin |
|---|---|
| `src/App/LocalizationManager.*` | API shape modeled on `src/Editor/Localization/LocalizationManager.*`; storage rewritten from CSV to JSON, UTF-16 path and CDN fetcher dropped, English-fallback behavior added |
| `src/Math/MikanMathTypes.h`, `MikanVideoSourceTypes.h` | plain-struct retypes of `src/Libraries/MikanClientAPI/Public/` types (reflection/serialization removed) |
| `src/Calibration/ArucoMarkerPoseSampler.*`, `CVVideoFrameProcessor.*` | `src/Editor/Calibration/` (editor/ECS/renderer coupling removed) |
| `src/Render/DebugDraw.*` | ported from `src/Editor/Renderer/MikanLineRenderer.*` |
| `src/Render/OrbitCamera.*` | orbit-camera math ported from `src/Editor/Renderer/MikanCamera.*` |
| `src/Render/Colors.h` | `src/Editor/Renderer/` |
| `src/Osc/UdpSocket.*` | adapted from `src/Libraries/MikanDMX/Private/UdpMulticastSocket.*` |
| `src/Automation/AutomationServer.*` | registry, dispatch, and the `gui`, `input`, `screenshot`, and `log` namespaces adapted from `src/Editor/Server/AutomationServer.*`; the editor's other namespaces dropped, input injected through SDL directly |
| `src/UI/GuiViewports.*` | the viewport listing and float request ported from `src/Libraries/MikanGUI/Private/MkGuiContext.cpp` |
| `tools/automate.py` | `tools/automate.py` (verbatim, default port and launch flag changed) |
| `tools/7zip/7za.exe` | 7-Zip standalone console (see `tools/7zip/License.txt`) |

## Third-party libraries

- **Dear ImGui** (docking branch) — MIT — `thirdparty/imgui` (submodule)
- **ImPlot** 1.1 — MIT — `thirdparty/implot` (submodule)
- **ImGuizmo** — MIT — `thirdparty/ImGuizmo` (submodule)
- **tinyfiledialogs** 3.8.8 — zlib — `thirdparty/tinyfiledialogs` (vendored, two files)
- **Mochiy Pop One** (UI font) — SIL OFL 1.1 — `resources/fonts/` (license text alongside as `OFL.txt`)
- **M PLUS 1 Code** (monospace font for expression text, with Japanese glyphs) — SIL OFL 1.1 — `resources/fonts/` (license text alongside as `OFL-MPLUS1Code.txt`)
- **glm** — MIT/Happy Bunny — `thirdparty/glm` (submodule)
- **nlohmann/json** — MIT — `thirdparty/nlohmann_json` (submodule)
- **readerwriterqueue** — BSD-2 — `thirdparty/readerwriterqueue` (submodule)
- **cgltf** — MIT — `thirdparty/cgltf` (submodule), the glTF 2.0 parser behind the VRM avatar loader
- **Tracy** 0.15.0 (profiler client, compiled into local builds and left out of one configured without `MIKANTRACK_TRACY`) — BSD-3-Clause — `thirdparty/tracy` (submodule), its viewer prebuilt in `deps/`
- **SDL2** 2.30.10, zlib, prebuilt in `deps/` on Windows, built from source into `deps/` on Linux
- **GLEW** 2.2.0 — BSD/MIT — prebuilt in `deps/` on Windows, the distro package on Linux
- **OpenCV** 4.10.0 — Apache-2.0 — prebuilt in `deps/` on Windows, built from source into `deps/` on Linux
- **ONNX Runtime (DirectML)** 1.20.1 — MIT — NuGet package in `deps/`, the CPU package on Linux
- **ONNX Runtime (GPU)** 1.20.1, MIT, the NuGet package `microsoft.ml.onnxruntime.gpu.linux` in `deps/` on Linux in place of the CPU package with `InitialSetup.sh --cuda`, its `LICENSE` and `ThirdPartyNotices.txt` kept beside it
- **NVIDIA CUDA runtime, NVRTC, cuBLAS, cuFFT and cuRAND** 12.4, and **cuDNN** 9.5.1, under the NVIDIA license each redistributable archive carries, placed beside the ONNX Runtime library on Linux by `InitialSetup.sh --cuda` only, through MikanCommon's `fetch-nvidia.sh`, with each archive's license text in `deps/onnxruntime/nvidia-licenses`
- **DirectML** 1.15.4 — Microsoft binary license — NuGet package in `deps/`, Windows only
- **OpenSSL** libcrypto 3, Apache-2.0, the distro package on Linux, where MikanCommon's `HashUtils` hashes through it (Windows CNG on Windows)
- **libjpeg-turbo**, IJG and BSD-3-Clause licenses, the distro package on Linux, the V4L2 backend's Motion-JPEG decoder
- **libpng** 1.6, the libpng license, the distro package on Linux, which OpenCV's image codecs link

### Redistributed in the release files

The Windows zip carries the SDL2, GLEW, OpenCV, ONNX Runtime (DirectML), DirectML and Oculus Lipsync binaries above, and the Microsoft Visual C++ runtime DLLs under the Visual Studio redistributable terms.

The Linux tarball `MikanTrack_<version>_Linux64.tar.gz` carries these libraries beside the binary, each with its license text under `licenses/`:

- OpenCV 4.10.0 (`core`, `imgproc`, `imgcodecs`, `calib3d`, `features2d`, `flann`, `objdetect`), Apache-2.0, with the texts of the third-party code it compiles in, in `licenses/opencv`
- ONNX Runtime 1.20.1 from the GPU package, MIT, with its third-party notices, in `licenses/onnxruntime`
- SDL2 2.30.10, zlib, in `licenses/sdl2`
- GLEW, libjpeg-turbo, libpng and OpenSSL's libcrypto from the Steam Linux Runtime 4.0 SDK image, which is Debian 13, each with its Debian `copyright` file in `licenses/<package>`

The Linux tarball carries no NVIDIA library. Its `fetch-nvidia.sh` downloads, on the machine it is run on, the ONNX Runtime CUDA provider library (MIT) from nuget.org and the NVIDIA CUDA runtime, NVRTC, cuBLAS, cuFFT, cuRAND and cuDNN libraries from NVIDIA's own site, under the NVIDIA license each redistributable archive carries, and leaves those texts in `nvidia-licenses`.

## ML models

The MediaPipe hand models and person detector (Apache-2.0, Google) are used in their
OpenCV Zoo ONNX conversions (https://github.com/opencv/opencv_zoo,
Apache-2.0), downloaded into `models/` by `InitialSetup_x64.bat`:

- `palm_detection.onnx` — palm_detection_mediapipe_2023feb
- `hand_landmark.onnx` — handpose_estimation_mediapipe_2023feb
- `person_detection.onnx` — person_detection_mediapipe_2023mar

The RTMPose body model (Apache-2.0, OpenMMLab) is the body landmark
model, downloaded from the MMPose model zoo
(https://github.com/open-mmlab/mmpose):

- `rtmpose_body.onnx` — rtmpose-m_simcc-body7_pt-body7_420e-256x192

The mouth backend (`src/Audio/MfccFeatures`, `src/Audio/LipSyncProfile`, `src/Audio/MfccBackend`) is a
C++ port of uLipSync (MIT, hecomi, https://github.com/hecomi/uLipSync): its MFCC feature chain, its
phoneme scoring, and its profile JSON format.

## Oculus Lipsync native SDK

The Oculus LipSync mouth model (`src/Audio/OvrLipSyncBackend.cpp`) uses the Oculus Lipsync native SDK
(OVRLipSync 1.61.0, Meta Platforms) when it is present at build time. The SDK is not in this repository:
a developer downloads it from https://developer.oculus.com/downloads/package/oculus-lipsync-native/ and
unpacks it to `deps/OVRLipSyncNative`. Release builds of MikanTrack ship its `OVRLipSync.dll` beside the
executable. Both uses are under the Oculus SDK License (https://developer.oculus.com/licenses/oculussdk/).

## Audio bench clips

`resources/audio/bench/bench_en.wav` and `bench_ja.wav`, the speech clips `--viseme-bench` measures
the mouth backend on, were synthesized once with Kokoro-82M (Apache-2.0, hexgrad,
https://huggingface.co/hexgrad/Kokoro-82M) through kokoro-onnx (MIT) from Harvard Sentences and
original Japanese text, and are published as assets of this repository's `bench-audio-1` release,
which `InitialSetup_x64.bat` fetches.

## Sample avatars

`models/avatars/fem_vroid.vrm` and `masc_vroid.vrm` are the VRoid Studio sample avatars from the
vrm-samples collection (https://github.com/madjin/vrm-samples), published under CC0, downloaded by
`InitialSetup_x64.bat`. They are used by `--test-vrm-samples` and as ready-made avatars for the Avatar panel.

`rtm_demo.jpg` is MMDeploy's demo image (Apache-2.0), used only as the
fixture the pose model cross-check scores against.
