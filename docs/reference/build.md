# Build System

How MikanTrack is configured and built: toolchain, dependency setup, the CMake target, and the ONNX model set it depends on. A copy-paste command cheat sheet is in [commands.md](./commands.md); how to run and interpret the two kinds of test output is in [debugging.md](./debugging.md).

---

## Toolchain

MikanTrack builds on three platforms:

- Windows 10/11 for x64, with MSVC through Visual Studio 2026 or 2022.
- Linux for x64, with Ubuntu 24.04 and its system GCC 13 as the baseline, Ninja, single-config.
- macOS 14 or newer for arm64, with the Xcode command line tools' Apple Clang, Ninja, single-config. The build is the app bundle `MikanTrack.app` ([macos-port.md](../proposals/macos-port.md)).

Details:

- CMake 3.22 or newer (`cmake_minimum_required` in the root `CMakeLists.txt`, MikanCommon's own minimum). The `Visual Studio 18 2026` generator needs CMake 4.2 or newer.
- The root `CMakeLists.txt` branches on `WIN32`, `APPLE` and `CMAKE_SYSTEM_NAME STREQUAL "Linux"`, refuses any other platform, and on Windows refuses a compiler other than MSVC.
- C++20 (`CMAKE_CXX_STANDARD 20`) with `GLM_ENABLE_EXPERIMENTAL` defined globally. On Windows `/MP /W3`, with `NOMINMAX`, `_CRT_SECURE_NO_WARNINGS` and `WIN32_LEAN_AND_MEAN` defined globally. On Linux and macOS `-Wall`, without `-Werror`. The project also enables the C language, solely for `thirdparty/tinyfiledialogs/tinyfiledialogs.c`, and on macOS Objective-C++, solely for MikanCommon's AVFoundation capture backend.
- The whole project is one file: a single `CMakeLists.txt` at the repo root configuring two targets, the static library `MikanTrackCore` and the executable `MikanTrack` that links it. There is no `cmake/` subtree of included modules.

---

## Build sequence

Three steps, in order, on Windows:

1. `InitialSetup_x64.bat`: fetches submodules, dependencies, and models. Only needs rerunning when dependency versions change.
2. `GenerateProjectFiles_X64_VS2026.bat` (or `GenerateProjectFiles_X64_VS2022.bat`): configures `build/` and produces `build/MikanTrack.slnx` (or `build/MikanTrack.sln`).
3. `cmake --build build --config Release`, or open the solution in Visual Studio and build there.

The same three on Linux:

1. `./InitialSetup.sh --apt` (see Linux setup below).
2. `tools/GenerateProjectFiles_Linux.sh`: configures `build/` with Ninja.
3. `cmake --build build --parallel`, which writes `build/bin/MikanTrack`.

And on macOS:

1. `./InitialSetup_macOS.sh --brew` (see macOS setup below).
2. `tools/GenerateProjectFiles_macOS.sh`: configures `build/` with Ninja.
3. `cmake --build build --parallel`, which writes `build/bin/MikanTrack`.

---

## First-time setup

`InitialSetup_x64.bat` (run from the repo root):

- Runs `git submodule update --init --recursive` to populate `thirdparty/`.
- Deletes any existing `deps/` folder and recreates it from scratch. This is a full wipe-and-redownload every time, roughly 1.3 GB total, with OpenCV alone around 900 MB. Never store anything by hand in `deps/`; it does not survive a re-run. The one exception is `deps/OVRLipSyncNative`, the optional SDK below, which the script moves aside before the wipe and puts back after it.
- Downloads pinned dependency versions with `curl` and extracts them with the vendored `tools/7zip/7za.exe` (zips, self-extracting `.exe` archives, and NuGet `.nupkg` files, which are zips under a different extension).
- Downloads the ONNX models into `models/`.

`deps/` and `models/` are both gitignored; nothing under either is checked in.

### Dependencies on Windows (`deps/`)

| Dependency | Version | Location | Source |
|---|---|---|---|
| SDL2 | 2.30.10 (devel VC) | `deps/SDL2-2.30.10` | GitHub release zip |
| GLEW | 2.2.0 | `deps/glew-2.2.0` | GitHub release zip |
| OpenCV | 4.10.0, `opencv_world` build | `deps/opencv` | GitHub release self-extracting `.exe`, unpacked with `7za` |
| ONNX Runtime | 1.20.1, DirectML flavor | `deps/onnxruntime` | NuGet package `microsoft.ml.onnxruntime.directml` |
| DirectML | 1.15.4 | `deps/directml` | NuGet package `microsoft.ai.directml` |
| Tracy viewer | 0.15.0 | `deps/tracy` | GitHub release zip, the profiler's viewer and capture tools. `RunProfiler.bat` fetches it on first use where `deps/` predates it |
| Tracy MCP server | 0.15.0 | `deps/tracy-mcp` | A venv with `extra/mcp/requirements.txt` from PyPI, and Tracy's server Python bindings built from `thirdparty/tracy` (pybind11 and the server's libraries fetched by its CMake). `RunTracyMcp.bat` makes both on first use |

### Linux setup (`InitialSetup.sh`)

`InitialSetup.sh` (run from the repo root) is the Linux counterpart. `--skip-submodules` leaves `thirdparty/` alone, for a checkout that has fetched the submodules it wants, as CI has. Unlike the Windows script it never deletes `deps/` on a plain run: each dependency, model and file is skipped when it is already present, so a rerun after a failed step picks up where it stopped. Its flags:

- `--apt`: installs the distro packages first, with `sudo`
- `--cuda`: takes the GPU package of ONNX Runtime and the NVIDIA libraries its CUDA provider loads, for inference on an NVIDIA GPU
- `--clean`: removes `deps/` first, so every dependency is fetched again

It runs `git submodule update --init --recursive` when the tree is a git checkout, then fills `deps/` and fetches the same models, avatars, bench clips and `rtm_demo.jpg` from the same URLs as `InitialSetup_x64.bat`.

The `--apt` packages:

- `build-essential`, `cmake`, `ninja-build`, `pkg-config`, `git`, `curl`, `unzip`
- `libglew-dev`, `libgl-dev`, `libjpeg-dev`, `libssl-dev`
- the display, input and sound headers the SDL2 build compiles its backends against (X11 and its extensions, Wayland, `libxkbcommon`, `libdecor`, `libdrm`, `libgbm`, EGL, ALSA, PulseAudio, `libudev`, D-Bus)
- `zenity`, which the file dialogs open

On Linux, GLEW, OpenGL, libjpeg (the V4L2 backend's Motion-JPEG decoder) and OpenSSL's libcrypto (SHA-256) come from those packages through `find_package`. `deps/` holds the rest:

| Dependency | Version | Location | Source |
|---|---|---|---|
| SDL2 | 2.30.10, the Windows build's version, shared | `deps/sdl2` | GitHub release source tarball, built by the script |
| OpenCV | 4.10.0, shared modules `core`, `imgproc`, `imgcodecs`, `calib3d`, `features2d`, `flann`, `objdetect` | `deps/opencv` | GitHub source tarball, built by the script |
| ONNX Runtime | 1.20.1, CPU, or GPU with `--cuda` | `deps/onnxruntime` | NuGet package `microsoft.ml.onnxruntime`, or `microsoft.ml.onnxruntime.gpu.linux` with `--cuda`, its headers, `runtimes/linux-x64/native` and its license texts |
| CUDA runtime, cuBLAS, cuFFT, cuRAND, NVRTC | 12.4, with `--cuda` only | `deps/onnxruntime/runtimes/linux-x64/native` | NVIDIA's redistributable archives, their versioned libraries, with each archive's license in `deps/onnxruntime/nvidia-licenses`, fetched by MikanCommon's `fetch-nvidia.sh` from its `runtime.txt` list |
| MikanCommon's fetch script and list | The commit `CMakeLists.txt` pins, with `--cuda` only | `deps/nvidia-runtime` | `nvidia/fetch-nvidia.sh` and `nvidia/runtime.txt` from MikanCommon's repository at that commit, with the commit in `COMMIT` |
| cuDNN | 9.5.1 for CUDA 12, with `--cuda` only | `deps/onnxruntime/runtimes/linux-x64/native` | The same, from NVIDIA's cuDNN redistributable archive |

SDL2 is built from source because a distro's `libSDL2` may be the sdl2-compat layer over SDL3, as Debian 13's is. That layer loads the SDL3 of the machine it runs on, and an SDL3 built for a newer distro does not load on an older one, so a release cannot bundle it. The source build loads the display and sound libraries at run time by name and links nothing past glibc. A backend whose headers are missing at build time is left out without an error, which is why the headers are in the package list. Its PipeWire backend is off, since 2.30.10 does not compile against the PipeWire headers of a current distro, and sound reaches PipeWire through the PulseAudio server it runs. `CMakeLists.txt` sets `SDL2_DIR` to `deps/sdl2` outright, so a build tree configured against another SDL2 moves to this one.

OpenCV is built from source because the code needs 4.7 or later for objdetect's ArUco detector, and Ubuntu 24.04 packages 4.6. The build has PNG and JPEG on, since the app decodes PNG and writes images, and has FFmpeg, GStreamer, GTK, V4L, OpenCL, IPP, the tests, the apps, Java and Python off, so it links no library the machine happens to have beyond those two codecs. Its install writes the third-party license texts to `deps/opencv/share/licenses/opencv4` and leaves OpenCV's own out, so the script fetches that `LICENSE` there from the same tag, also into a tree built before it did, since the Linux release carries it. ONNX Runtime comes from the same NuGet feed the Windows script uses, in the same layout, with a `libonnxruntime.so.1` link beside the library under the soname the loader asks for.

Without `--cuda` the script takes the CPU package, which is what CI builds against, and every ONNX session runs on the CPU provider. With it the script takes the GPU package, which is the CPU package plus the CUDA provider library, deletes its TensorRT provider library, which nothing uses, and places the NVIDIA libraries the CUDA provider loads beside it, about 2 GB of downloads and 2.6 GB on disk. The versions of those libraries, and the sha256 each archive is checked against, are in MikanCommon's `nvidia/runtime.txt`, which the script reads at the MikanCommon commit `CMakeLists.txt` pins, so the libraries are the ones the compiled preload asks for. A list that changes with a new pin fetches them again. A tree set up without `--cuda` has its `deps/onnxruntime` replaced by a rerun with it. A rerun without the flag keeps a GPU package as it is. The build links either package the same way, since both export the same API.

The CUDA provider needs an NVIDIA driver that supports CUDA 12. MikanCommon's `OnnxProviders` asks the driver for its version before it attaches the provider, and loads the NVIDIA libraries beside the ONNX Runtime library, since the provider library carries no run path of its own. A session that cannot attach it, with the CPU package, without the driver, or on another GPU, logs why and runs on the CPU provider.

Left out of a Linux build:

- the Oculus Lipsync SDK, which ships Windows binaries only
- the Tracy viewer and MCP server under `deps/`, which only the Windows scripts fetch

The Joy-Con IMU backend reads the controllers' hidraw nodes, which belong to root unless a udev rule grants them. `resources/linux/70-mikantrack-joycon.rules` is that rule. The build copies it with the rest of `resources/` without installing it. The app installs it from that copy through `pkexec` when the user asks it to, or it is installed by hand with `sudo`, as its header describes ([imu.md](./imu.md)).

A Linux build runs on X11. GLEW loads GL through GLX, and the docked panels tear out into windows the app positions itself, so `App::startup` and `HeadlessGlContext` ask SDL for its `x11` video driver, which a Wayland session provides through XWayland. The `SDL_VIDEODRIVER` environment variable overrides the choice.

On X11 SDL draws the splash window's surface through a GL renderer of its own, and closing that window leaves no GL context current. `App::revealMainWindow` makes the main context current again after it closes the splash. Without that, the GL calls of the following frame go nowhere, and every glyph first drawn on that frame stays blank for the session.

### macOS setup (`InitialSetup_macOS.sh`)

`InitialSetup_macOS.sh` (run from the repo root) is the macOS counterpart. Like the Linux script it skips whatever is already present, and it fetches the same models, avatars, bench clips and `rtm_demo.jpg`. Its flags:

- `--brew`: installs `cmake` and `ninja` with Homebrew first
- `--clean`: removes `deps/` first, so every dependency is built again
- `--skip-submodules`: leaves `thirdparty/` alone

Homebrew supplies tools only. A Homebrew library is built for the macOS of the machine it was installed on, so every library the build links is built or unpacked into `deps/` for arm64 with a deployment target of macOS 14:

| Dependency | Version | Location | Source |
|---|---|---|---|
| SDL2 | 2.30.10, shared | `deps/sdl2` | GitHub release source tarball, built by the script |
| GLEW | 2.2.0, shared | `deps/glew` | GitHub release source tarball, built by the script from its `build/cmake` folder without the utilities |
| OpenCV | 4.10.0, the Linux build's shared modules | `deps/opencv` | GitHub source tarball, built by the script with its own zlib, PNG and JPEG and with AVFoundation, FFmpeg and OpenCL off |
| ONNX Runtime | 1.32.0, with the CoreML provider | `deps/onnxruntime` | GitHub release archive `onnxruntime-osx-arm64`, checked against a sha256 in the script |

The libraries are installed with `@rpath` install names. OpenGL is the system's framework, SHA-256 comes from CommonCrypto, and AVFoundation decodes a camera's Motion-JPEG, so the build needs no OpenSSL and no libjpeg. ONNX Runtime is the version MikanXR's macOS build takes, the one MikanCommon's CoreML provider code is written against. Windows and Linux stay on 1.20.1.

`tools/GenerateProjectFiles_macOS.sh` passes `CMAKE_OSX_DEPLOYMENT_TARGET` 14.0, `CMAKE_OSX_ARCHITECTURES` arm64 and `CMAKE_FIND_FRAMEWORK=LAST`, and `CMakeLists.txt` finds SDL2, GLEW and OpenCV by their paths under `deps/` with no search of the machine.

The deployment target rules out a part of the C++ library: `std::from_chars` for a floating point value is marked unavailable before macOS 26, so `FaceService.cpp` parses its numbers with `strtof_l` in the C locale there.

`src/Imu/ImuMountingMath.cpp` is compiled with `-fno-slp-vectorize` under an Apple Clang older than 21. Apple Clang 17, which Xcode 26 carries, at `-O3` returns NaN for the hinge axis of the two-motion mounting solve, and case (n) of `--test-imufilter` fails where it does. Apple Clang 21 compiles the file correctly, and the versions between the two are not measured.

On macOS the GPU provider is CoreML, and a model takes it only when its class says so through `OnnxCompiledProviderConfig` (`src/Vision/OnnxSession.h`), since CoreML can end the process on a graph it cannot build. The two pose models take it. The three MediaPipe-derived models stay on the CPU provider, where each runs in 2 to 4 ms: CoreML's compiler refuses their graphs. `--onnx-probe` measures one model on both providers ([commands.md](./commands.md)).

On macOS `OnnxSession` also turns off spinning for a session's worker threads (`session.intra_op.allow_spinning`). The tracker runs its models one after another each frame, and the waiting workers of the three CPU sessions otherwise hold the cores the running one needs, which keeps the live loop under the camera's frame rate.

What a macOS build does not do yet:

- CoreML's compiled models are not kept between sessions, so each session compiles the pose model it loads again.
- The 3D scene's render target is sized in window units, so the scene is soft on a Retina display.
- A project loaded before macOS has listed the cameras does not open its camera once the list arrives.
- The Oculus Lipsync SDK is left out, since its macOS library is built for x86_64 alone.
- The settings folder is `~/Library/Application Support/MikanTrack`.

### Optional: the Oculus Lipsync SDK (`deps/OVRLipSyncNative`)

The microphone mouth stage's Oculus LipSync model needs the Oculus Lipsync native SDK (OVRLipSync 1.61.0), a manual download from https://developer.oculus.com/downloads/package/oculus-lipsync-native/ under the Oculus SDK License. It sits behind the developer portal, so the setup script cannot fetch it, and its 40 MB DLL is not committed. Release builds are made with the SDK present, so `OVRLipSync.dll` ships beside the exe under that license. The release workflow reads the SDK from a private repository (see Release below). Unpack it so these exist:

- `deps/OVRLipSyncNative/Include/OVRLipSync.h`
- `deps/OVRLipSyncNative/Lib/Win64/OVRLipSyncShim.lib`
- `deps/OVRLipSyncNative/Lib/Win64/OVRLipSyncShimd.lib`
- `deps/OVRLipSyncNative/Lib/Win64/OVRLipSync.dll`

Then rerun `GenerateProjectFiles_X64_VS2022.bat`. CMake detects `Include/OVRLipSync.h` at configure time and prints a status line either way. When it is present, CMake defines `MIKANTRACK_OVRLIPSYNC` on the target, adds the include directory, links the shim (`OVRLipSyncShim.lib`, or `OVRLipSyncShimd.lib` under Debug, a static loader that loads `OVRLipSync.dll` at run time and resolves its `ovrLipSyncDll_*` exports), and copies the DLL beside the exe post-build. Without it the Oculus backend's source compiles to nothing and the Audio panel hides the entry. `InitialSetup_x64.bat` preserves `deps\OVRLipSyncNative` across its wipe of `deps/` and prints a note at the end when the SDK is absent.

### Submodules (`thirdparty/`)

- `thirdparty/imgui`: Dear ImGui, `docking` branch, compiled directly into the exe (not a prebuilt library).
- `thirdparty/implot`: ImPlot, pinned to the `v1.1` tag, the plots drawn over Dear ImGui. `implot.cpp` and `implot_items.cpp` are compiled directly into the exe, and its demo is not built. An ImPlot release declares the Dear ImGui versions it supports through its `IMGUI_VERSION_NUM` gates, so the two submodules move together.
- `thirdparty/ImGuizmo`: ImGuizmo, the scene's view cube and transform gizmo, pinned to the commit MikanXR pins. Only `src/ImGuizmo.cpp` is compiled into the exe, and its other widgets and examples are not built. `ImGuizmo::BeginFrame` runs right after `ImGui::NewFrame` in `App::tick`.
- `thirdparty/glm`: header-only.
- `thirdparty/nlohmann_json`: header-only, the include path is `thirdparty/nlohmann_json/single_include`.
- `thirdparty/readerwriterqueue`: header-only.
- `thirdparty/cgltf`: header-only glTF 2.0 parser behind the VRM avatar loader; the one `CGLTF_IMPLEMENTATION` is in `src/Avatar/VrmLoader.cpp`.
- `thirdparty/tracy`: the Tracy profiler, pinned to the `v0.15.0` tag. Only `public/TracyClient.cpp` is compiled, and only with `MIKANTRACK_TRACY` on, which the project generation scripts pass. The viewer under `deps/tracy` is the same version, which the two must be.
- `thirdparty/tinyfiledialogs`: native file dialogs, vendored directly (two files, not a submodule), compiled into the exe. Needs `comdlg32` and `ole32` in `target_link_libraries`.

### Shared sources (MikanCommon)

`CMakeLists.txt` fetches [MikanXR/MikanCommon](https://github.com/MikanXR/MikanCommon) with `FetchContent` at configure time, into `build/_deps/mikancommon-src`. It holds the sources shared with MikanXR and builds no library. Its `cmake/MikanCommonSources.cmake` sets file lists, and nine of them are compiled into the exe, the capture backend's chosen by platform:

- `MIKAN_COMMON_UTILITY_SOURCES`: `PathUtils`, `StringUtils`, `OSUtils`, `UsbDeviceIds`, `HashUtils`, `CudaDriverUtils`, `MemoryUtils.h`, linking `MIKAN_COMMON_UTILITY_LIBS` (`bcrypt` on Windows, `OpenSSL::Crypto` and the dynamic loader on Linux, nothing on macOS)
- `MIKAN_COMMON_COREAPP_SOURCES`: `Logger`, `ThreadUtils`, `WorkerThread`, `MikanProfiler.h`
- `MIKAN_COMMON_MATH_SOURCES`: `MathUtility`, `MathGLM`, `Transform.h`, compiled against the `thirdparty/glm` submodule
- `MIKAN_COMMON_APP_SOURCES`: `FrameTimer`, `AutomationSocket`, `AutomationProtocol`
- `MIKAN_COMMON_OPENCV_SOURCES`: `OpenCVFwd.h`, `MathOpenCV`, `MathTypeConversion`, `CameraMath`, compiled against the OpenCV under `deps/`
- `MIKAN_COMMON_CALIBRATION_SOURCES`: `CalibrationPatternTypes.h`, the four calibration pattern finders and `MonoLensDistortionCalibrator`, compiled against the same pack and `thirdparty/nlohmann_json`
- `MIKAN_COMMON_VIDEO_SOURCES`: the video device interfaces
- `MIKAN_COMMON_ONNX_SOURCES`: `OnnxProviders`, the GPU execution provider `OnnxSession` tries first (DirectML on Windows, CUDA on Linux, and CoreML on macOS for the models that allow it), compiled against the ONNX Runtime under `deps/` and linking `MIKAN_COMMON_ONNX_LIBS` (`dxgi` on Windows, the dynamic loader on Linux)
- `MIKAN_COMMON_WMFVIDEO_SOURCES` on Windows: the Media Foundation capture backend
- `MIKAN_COMMON_V4L2VIDEO_SOURCES` on Linux: the V4L2 capture backend, linking `MIKAN_COMMON_V4L2VIDEO_LIBS` (libjpeg)
- `MIKAN_COMMON_AVFVIDEO_SOURCES` on macOS: the AVFoundation capture backend, its Objective-C++ files compiled with `-fobjc-arc`, linking `MIKAN_COMMON_AVFVIDEO_LIBS` (the system frameworks)

The shared files expect the following of this repository, under `src/Utility` and `src/Math` or in `CMakeLists.txt`:

- `MikanUtilityExport.h` and `MikanCoreAppExport.h`, which define the export macros empty, and `MikanMathExport.h` under `src/Math`, which does the same
- for profiler zones, the definition `MIKAN_TRACY`, Tracy's `public` folder on the include path and its client compiled in, which the `MIKANTRACK_TRACY` option supplies together
- the definitions `MIKAN_PROJECTS_FOLDER_NAME` (`MikanTrack`) and `MIKAN_FONT_FOLDER_NAME` (`fonts`)
- `MikanMathTypes.h`, `MikanVideoSourceTypes.h` and `MikanCameraTypes.h` under `src/Math`, which define the Mikan types `MathTypeConversion` names. It reads the matrix types as column-major arrays, so their field order is part of what it expects, and it asserts their size at compile time.

The fetch is pinned to a full commit SHA, and taking a MikanCommon change means moving that pin. The fetch needs CMake 3.22 or newer, which is MikanCommon's own minimum. To build against a local checkout instead, set the `MIKAN_COMMON_DIR` environment variable before running a generation script, which passes `-DFETCHCONTENT_SOURCE_DIR_MIKANCOMMON`. The build tree keeps that cache entry until `cmake -UFETCHCONTENT_SOURCE_DIR_MIKANCOMMON build` clears it. The configure log prints `MikanCommon sources:` with the folder in use. A file under `build/_deps` is changed in the MikanCommon repository, never there.

---

## Models (`models/`)

`InitialSetup_x64.bat` downloads five model files into `models/`. `hand_landmark.onnx`, `palm_detection.onnx`, and `person_detection.onnx` come from the OpenCV Zoo project's ONNX conversions of the MediaPipe models, fetched from Hugging Face. `rtmpose_body.onnx` comes from an OpenMMLab MMDeploy SDK zip; only its `end2end.onnx` is extracted and renamed. `rtmw3d_wholebody.onnx` is the RTMW3D-X torch export published on Hugging Face (369 MB; OpenMMLab ships no SDK bundle for it). The setup script also fetches `rtm_demo.jpg` into the repo root, a reference photo the `--test-posemodel` numeric cross-check scores its RTMPose decode against; if it is missing, that check is skipped rather than failed. The script also fetches the two audio bench clips (`bench_en.wav`, `bench_ja.wav`) into `resources/audio/bench/` from the `bench-audio-1` release of this repository; a failed clip fetch warns rather than fails, and `--viseme-bench` reports a missing clip itself.

| Model file | Consumed by |
|---|---|
| `palm_detection.onnx` | `src/Vision/PalmDetector.h`/`.cpp` |
| `hand_landmark.onnx` | `src/Vision/HandLandmarkModel.h`/`.cpp` |
| `person_detection.onnx` | `src/Vision/PoseDetector.h`/`.cpp` |
| `rtmpose_body.onnx` | `src/Vision/RtmPoseModel.h`/`.cpp` |
| `rtmw3d_wholebody.onnx` | `src/Vision/RtmPoseModel.h`/`.cpp` |

`InitialSetup_x64.bat` also fetches the two CC0 VRoid Studio sample avatars into `models/avatars/` (`fem_vroid.vrm`, `masc_vroid.vrm`, about 12 MB each, skipped when already present). They ride the same post-build `models/` copy, are read by `--test-vrm-samples`, and can be loaded from the Avatar panel by their relative path.

Each model's exact tensor input/output contract (shapes, layout, normalization, decode math) is documented as a comment block directly above its wrapper class in the corresponding header, not in this doc. Read `PalmDetector.h`, `PoseDetector.h`, `HandLandmarkModel.h`, or `RtmPoseModel.h` before changing how a model is invoked.

---

## Configuring and the target

Both `GenerateProjectFiles_X64_VS*.bat` wrappers call `tools/GenerateProjectFiles_X64.bat` with their generator name, which runs `cmake .. -G <generator> -A x64 -DMIKANTRACK_TRACY=ON` from a `build/` directory it creates. A `build/` tree keeps the generator that first configured it, so switching Visual Studio versions means deleting `build/` first. Every dependency path is a fixed relative path under `deps/` or `thirdparty/` set directly in `CMakeLists.txt`. There are two cache variables, `MIKAN_BRANDING_DIR` (see Branding below) and `MIKANTRACK_TRACY`. `MIKANTRACK_TRACY` builds the Tracy profiler client into the exe. It is off by default in `CMakeLists.txt` and the generation scripts turn it on, so a local build carries the profiler and a release build is a configure that does not pass it:

```
cmake -S . -B <release build dir> -G <generator> -A x64
```

On Linux, `tools/GenerateProjectFiles_Linux.sh` runs `cmake -G Ninja` on `build/` with `CMAKE_BUILD_TYPE` at `RelWithDebInfo` (or the `CMAKE_BUILD_TYPE` environment variable's value) and `-DMIKANTRACK_TRACY=ON`, and passes its own arguments on to cmake. `MIKAN_BUILD_TREE` names another folder under the repo to configure in place of `build/`, and `MIKAN_COMMON_DIR` works as on Windows. A release configure passes `-DCMAKE_BUILD_TYPE=Release -DMIKANTRACK_TRACY=OFF`. `tools/GenerateProjectFiles_macOS.sh` is the same script with the three macOS settings above added.

An existing `build/` tree keeps the value it was configured with until the generation script, or `cmake -S . -B build -DMIKANTRACK_TRACY=ON`, runs again. With the option on, `TracyClient.cpp` joins the exe's sources and the target is compiled with `MIKAN_TRACY` (the definition the shared `MikanProfiler.h` tests), `TRACY_ENABLE`, `TRACY_ON_DEMAND`, `TRACY_ONLY_LOCALHOST`, `TRACY_NO_BROADCAST` and `TRACY_DATA_PORT` at 8286 (`MIKANTRACK_TRACY_PORT`). The port is the app's own because Tracy's default, 8086, goes to whichever program on the machine took it first, and a viewer pointed there reaches that program. With it off no Tracy header is included and no Tracy code is linked: `MikanProfiler.h` and `src/Render/ProfilerGpu.h` define their macros as empty. See [debugging.md](./debugging.md) for using it.

`MikanTrackCore` is the part of the tracker with no window, capture device, thread or settings folder: the models and their sessions, the trackers, the lift, the retarget, the face and mouth stages, the VRM parse, the config mappings, `FrontCameraTracker`, and the stream's encoding with the socket it can send on (so the core links `ws2_32` on Windows). It compiles MikanCommon's `UTILITY`, `COREAPP`, `MATH`, `OPENCV` and `ONNX` sets and carries OpenCV and ONNX Runtime to whatever links it. Only `OnnxSession.cpp` includes an ONNX Runtime header. Its sources are named one by one in `CORE_SRC`.

### The web module

Configured with Emscripten's toolchain, the same `CMakeLists.txt` builds two targets and nothing of the app: `MikanTrackCore` and `mikantrack_web`, the tracker as an ES module for a Web Worker (`mikantrack_web.mjs` and `mikantrack_web.wasm`, about 3.4 MB with OpenCV linked in). The Emscripten branch ends in a `return()` ahead of every app section.

- The core swaps `src/Vision/OnnxSession.cpp` for `src/Web/OnnxSessionWeb.cpp`, which names no runtime: it reaches onnxruntime-web in the page's inference worker through the module's shared memory ([architecture.md](./architecture.md)).
- Of MikanCommon it compiles the files that need no system library: `OSUtils`, `PathUtils`, `StringUtils`, `Logger`, and the `MATH` and `OPENCV` sets. The hash, the driver probe and the execution provider stay out.
- `mikantrack_web` adds `src/Web/WebTracker.cpp` (the module's exported functions) and the app's `AppConfig.cpp`, for the project's JSON.
- Every object carries `-pthread -msimd128 -fwasm-exceptions`, as OpenCV's WebAssembly build does. The thread flag is there for the shared memory, which the inference worker reads and writes. The module starts no thread.
- The module links with `-sMODULARIZE -sEXPORT_ES6 -sENVIRONMENT=worker --no-entry`, 256 MB of memory that grows to 2 GB, and `wasmMemory` exported.

`tools/setup_web.py` fills `deps-web/`, which is ignored by git and sits outside `deps/` so the desktop setup's wipe leaves it alone:

- `deps-web/emsdk`: the Emscripten SDK at 5.0.6
- `deps-web/opencv`: OpenCV 4.10.0's `core`, `imgproc` and `calib3d` (with `flann` and `features2d`, which `calib3d` needs) as static libraries, with no image codecs and no parallel framework
- `deps-web/onnxruntime-web`: the module and WebAssembly files of onnxruntime-web 1.31.1 from the npm registry, and its license text. The module is `ort.webgpu.min.mjs`, the build whose WebGPU provider is compiled into its WebAssembly (`ort-wasm-simd-threaded.asyncify`), which runs the whole-body model in about two thirds of the time the `ort.all` build takes and the small models on the WASM provider at the same speed

`tools/web_models.py` adds `deps-web/models`: RTMW-m as OpenMMLab exports it (`rtmw_m_256.onnx`, 123 MB) and the model a release ships (`rtmw_m_256_web_fp16.onnx`, 61.6 MB): the same model at a batch of one, with its head's two 7x7 convolutions rewritten and its weights at half precision. Those two convolutions, which make the 133 keypoint channels, took two thirds of the model's GPU time under onnxruntime-web's WebGPU provider, so each is rewritten as what it computes: the 7x7 patch around every cell gathered into a row, and one matrix multiply of the rows by the weights. The conversion keeps the inputs and outputs as 32-bit floats and is checked against the original on random inputs. The rewritten model at half precision gives wrong keypoints under the `ort.all` build's WebGPU provider, so it ships only with the build below.

`web/` holds the scripts that run the module in a page: `mikantrack.mjs` (the page's loader), `tracker-worker.mjs`, `inference-worker.mjs`, `audio-worklet.js`, `test.html` and `parity.html`, and `NOTICE.md`, the third-party notice a release carries.

A web release is a folder a page serves as it is, and its zip: the scripts, the module, onnxruntime-web's module and the one WebAssembly build it loads, the three small models and the half-precision whole-body model, the webcam table, the license texts, and a `manifest.json` with the tag, the source commit and each file's size and SHA-256. `tools/package_web.py` assembles it from an allowlist and prints the zip's SHA-256, which a consumer pins beside the tag. Web releases are tagged `web-<n>`, apart from the app's `v<version>` tags.

The executable target is `MikanTrack`, with the `WIN32` keyword on Windows. `WIN32` means a GUI subsystem with no console window attached, so the logger writes to `.log` files next to the exe rather than stdout being visible interactively (console output still appears when the exe is launched from a terminal). ImGui's `.cpp` files are listed directly in the target's sources and compiled into the exe; there is no separate ImGui static library.

On Linux the binary is written to `build/bin/MikanTrack`. Its build run path is `$ORIGIN` plus the `deps/` library folders CMake adds for the OpenCV and ONNX Runtime it links, so the build tree runs in place. The link passes `--disable-new-dtags`, so the run path is a `DT_RPATH` rather than a `DT_RUNPATH`. The loader applies an executable's `DT_RPATH` to the dependencies of every library that carries no run path of its own, which the Linux release relies on (see Release below). The Windows resource script, the `WIN32` keyword and the Win32 link libraries are Windows only.

On macOS the build writes the bundle `build/bin/MikanTrack.app`, with the binary at `Contents/MacOS/MikanTrack`. Its `Info.plist` comes from `src/mac/Info.plist.in`, which holds the usage strings for the camera, the microphone, the local network and the Documents folder. Its icon is made from the branding PNG with `sips`, and `models` and `resources` are copied under `Contents/Resources`. CMake adds the `deps/` library folders to its build run path, so the build tree runs in place. Nothing writes inside a bundle, since a change inside it breaks its signature: `InstallPaths` (`src/Utility`) puts the logs in `~/Library/Logs/MikanTrack`, exported files in `~/Library/Caches/MikanTrack`, and the window layout (`imgui.ini`) in `~/Library/Application Support/MikanTrack`.

Source collection is per-directory `file(GLOB ...)` (one glob per `src/<Dir>`, e.g. `APP_SRC`, `VISION_SRC`, `TESTS_SRC`). Because glob results are captured at configure time, adding a new `.cpp` file to an existing `src/<Dir>` requires re-running CMake configure (a generation script or the equivalent `cmake ..`) before it is picked up; Visual Studio's F5 build alone will not see it. A file in `CORE_SRC` is taken out of its folder's glob, so a new `.cpp` in a folder the core draws on (`Vision`, `Tracking`, `Osc`, `Face`, `FaceExpr`, `Audio`, `Avatar`) joins the app until it is added to `CORE_SRC`. Adding a whole new `src/<Dir>/` requires editing `CMakeLists.txt`: a new `file(GLOB ...)` line, adding that variable to the `add_executable` and `source_group` calls, and adding the directory to `target_include_directories`.

OpenCV's Windows pack maps `MSVC_VERSION` to a runtime folder only up to 194x (VS2022), so under the VS2026 compiler its `OpenCVConfig.cmake` finds no binaries and configure fails. `CMakeLists.txt` presets `OpenCV_ARCH`/`OpenCV_RUNTIME` to `x64`/`vc16` for `MSVC_VERSION` 1950 and newer, the only runtime the pack ships.

Every module directory under `src/` is on the include path (see the `target_include_directories` block), so includes across the codebase use bare filenames (`#include "HandLandmarkModel.h"`) rather than directory-qualified paths.

---

## Branding

The app icon and the splash image come from one folder holding `icon.ico`, `icon.png` and `splash.png`, chosen at configure time:

- `-DMIKAN_BRANDING_DIR=<folder>` when it is passed
- `branding/official/mikantrack` when that folder holds the icon the platform takes, `icon.ico` on Windows and `icon.png` on Linux
- `branding/generic` otherwise

`branding/generic` is committed. `branding/official` is a gitignored checkout of the private `MikanXR/MikanBranding` repository, which holds the logo art. That art is trademark art and is never committed here, so a clone without access builds with the generic set. The checkout is not under `deps/`, which the setup script wipes and the release workflow caches. `CMakeLists.txt` prints the folder it resolved as `Branding:` at configure time and fails the configure when either file is missing. A checkout of the official set from before it carried `icon.png` falls back to the generic set on Linux, with a `Branding:` line that says so. `MIKAN_BRANDING_DIR` is a cache variable, so a `build/` tree keeps a passed folder until `cmake -S . -B build -UMIKAN_BRANDING_DIR` clears it.

A Windows build takes `icon.ico` and `splash.png`, and a Linux build takes `icon.png` and `splash.png`. A macOS build takes the files a Linux build takes and embeds them the same way. The configure fails when a file its platform takes is missing, so a branding folder used on Linux needs the PNG icon beside the `.ico`.

On Windows both files are compiled into `MikanTrack.exe` through `src/winapp_resources.rc.in`, which CMake configures into the build tree: the icon as the exe's icon and the splash image as an `RCDATA` resource named `MIKAN_SPLASH`. Nothing is copied beside the exe, so the post-build copies and `tools/package.py` do not know about branding. `SplashWindow` (`src/App/SplashWindow.h`) decodes the resource and shows it in a borderless window from `SDL_Init` until the main window's first frame has presented.

On Linux there is no resource compiler, so `tools/EmbedBrandingImages.cmake` writes `BrandingImages.generated.cpp` into the build tree: the two PNG files as byte arrays, declared in `src/App/BrandingImages.h`, regenerated when either file or the script changes. `SplashWindow` decodes the splash array, and `applyAppWindowIcon` (`src/App/WindowIcon.h`) decodes the icon array and hands it to `SDL_SetWindowIcon` for the main window. A panel torn out into its own window keeps the desktop's default icon. Nothing is copied beside the binary on Linux either.

---

## Post-build steps

A `POST_BUILD` custom command on the `MikanTrack` target:

- On Windows, copies the SDL2, GLEW, ONNX Runtime, DirectML, and OpenCV (`opencv_world4100.dll`, or the `d` debug variant under a Debug config) runtime DLLs next to the exe.
- On Windows, copies `OVRLipSync.dll` next to the exe when the optional Oculus Lipsync SDK is present.
- On every platform, `copy_directory`s `models/` and `resources/` into `<exe dir>/models` and `<exe dir>/resources`.

A Linux or macOS build copies no library: the build run path finds them where they are.

`VS_DEBUGGER_WORKING_DIRECTORY` is set to the exe's own directory, which is the working directory Visual Studio's F5 launches with. This matters beyond the debugger: every model load path in the code is relative (`models/palm_detection.onnx`, `models/rtmpose_body.onnx`, ...), so the exe must be run with its current working directory set to the exe's directory. Running it with the repo root as the working directory silently fails to load models (or loads the wrong stale copy if the same exe was previously run correctly from its own directory).

---

## Continuous integration

`.github/workflows/build.yml` runs on every pull request and on every push to `main`, unless the change touches only `docs/` and Markdown files. It has three jobs, and each builds the release configuration without the profiler client and then runs the self-tests through `tools/run_selftests.sh`:

- `build-linux` on `ubuntu-24.04`, through `InitialSetup.sh --apt --skip-submodules` and `tools/GenerateProjectFiles_Linux.sh`
- `build-macos` on `macos-15`, an Apple silicon runner, through `InitialSetup_macOS.sh --brew --skip-submodules` and `tools/GenerateProjectFiles_macOS.sh`. It also fails when the binary or a library under `deps/` links anything from Homebrew.
- `build-windows` on the release workflow's runner image and generator, through `InitialSetup_x64.bat`

Each job caches `deps/` and `models/` under the hash of its setup script, and the Windows job uses the release workflow's key, so the two share one entry. The jobs read no secret: they build with the generic branding and without the Oculus Lipsync SDK, so a pull request from a fork builds the same way. The runners have no GPU, so every ONNX session in the tests runs on the CPU provider, on Windows through the fallback from DirectML. No job opens a window or a camera.

---

## Release

A release is three files attached to the GitHub release of the tag `v<version>`:

- `MikanTrack_<version>_Win64.zip`
- `MikanTrack_<version>_Linux64.tar.gz`
- `MikanTrack_<version>_MacArm64.zip`

`<version>` is the `VERSION` of the `project()` call in `CMakeLists.txt`, the one place the version is defined. The zip is flat: `MikanTrack.exe` is at its root with everything it needs at run time, and the extracted folder runs as it is. The Linux tarball is flat the same way: the `MikanTrack` binary at its root with everything it needs at run time, and the launcher `mikantrack.sh` beside it, which makes the folder the working directory and starts the binary with the arguments it was given. A flat archive unpacks into whatever folder the consumer names, which is what MikanLauncher's package script expects. The macOS zip holds `MikanTrack.app` at its root.

`tools/package.py` assembles the files from a built tree into `dist/`, for the platform it runs on. Its contents are an allowlist rather than a copy of the build folder:

- on Windows, `MikanTrack.exe` and the DLLs the post-build step copied, with `OVRLipSync.dll` when the build has it (`--require-ovrlipsync`, which the workflow passes, fails without it), and the VC++ runtime DLLs of the installed Visual Studio
- on Linux, the binary, the launcher (`tools/linux/mikantrack.sh`), and the shared libraries the binary needs that are not base system, with their license texts under `licenses/`
- on macOS, the binary, `Info.plist` and the icon of the built bundle, and the libraries the binary links from `deps/` under `Contents/Frameworks`, with their license texts under `Contents/Resources/licenses/`. The three entries below go under `Contents/Resources`.
- the five models and two avatars the setup scripts fetch, from `models/`
- the files git tracks under `resources/`, which include the Joy-Con udev rule
- `NOTICE.md`

Logs, `imgui.ini`, generated calibration images, the bench clips, and models only the measurement tools load stay out. The script refuses a tree configured with `MIKANTRACK_TRACY` unless `--allow-tracy` is passed. `--resource-list <file>` names the `resources/` files in place of `git ls-files`, for a copy of the tree that is not a git checkout.

### The Linux tarballs

The release is built inside the steamrt4 SDK container, the build environment of Steam Linux Runtime 4.0 (see the container section below), so one tarball serves a Steam package and a machine outside Steam. The binary and every bundled library ask for glibc 2.38 at most, and the release promises 2.39, Ubuntu 24.04's. `package.py` finds the libraries to bundle by walking the `NEEDED` entries of the binary's dynamic section, resolved through `ldd`, against two lists in the script:

- base system, which the host supplies and the walk stops at: glibc and the compiler runtimes, zlib and zstd, the GL dispatch libraries, and the display, input and sound libraries SDL2 loads at run time (X11, Wayland, `libdrm`, `libgbm`, `libxkbcommon`, `libdecor`, ALSA, PulseAudio)
- bundled, which the walk follows in turn: SDL2, the OpenCV modules and ONNX Runtime from `deps/`, and GLEW, libjpeg, libpng (which OpenCV's image codecs link) and libcrypto from the container

The Platform image holds some of the bundled libraries itself. They are bundled all the same, since a machine outside Steam may not have them under the names Debian gives them (`libjpeg.so.62`, where Ubuntu has `libjpeg.so.8`).

A library on neither list fails the packaging with its name, and so does a bundled one the binary no longer links. Each bundled library is copied under the name the loader asks for, as a regular file.

Every copied file that carries a run path gets `$ORIGIN` in its place, through CMake's `file(RPATH_SET)` run by `cmake -P`, which needs no `patchelf`. That rewrites the binary and the OpenCV modules. ONNX Runtime carries `$ORIGIN` already. A run path cannot be added to a file that has none, and the distro libraries carry none. Those that link only base system need none, SDL2 among them. The CUDA provider, which a person fetches and which carries no run path, links the NVIDIA libraries and finds them through the binary's run path, a `DT_RPATH` the loader applies to every library without a run path of its own. The script fails when the binary's run path is a `DT_RUNPATH`.

The license texts land under `licenses/`: the `copyright` file of the distro package each system library came from (found with `dpkg -S`), and `licenses/sdl2`, `licenses/opencv`, `licenses/onnxruntime` and `licenses/nvidia` from `deps/`.

The tarball holds no CUDA provider library and no NVIDIA library, and the script fails when one is staged. `--cuda` makes it the tarball a release ships, from a tree set up with `InitialSetup.sh --cuda`: it carries the GPU package's `libonnxruntime`, the small `libonnxruntime_providers_shared.so` the runtime loads a provider through, and two files at its root from `deps/nvidia-runtime`, `fetch-nvidia.sh` and `nvidia-runtime.txt`. The script fails when those two are not from the MikanCommon commit `CMakeLists.txt` pins.

`fetch-nvidia.sh`, run from the unpacked folder with no arguments, downloads what the list names into that folder: ONNX Runtime's GPU package from nuget.org, of which it keeps the CUDA provider library, and NVIDIA's redistributable archives, of which it keeps the libraries the provider loads, with each archive's license text in `nvidia-licenses/`. It checks every archive against the sha256 in the list, changes no file, and leaves the folder as it was when a download or a check fails. It is about 1.9 GB of downloads and 2.5 GB on disk, and it needs `tar`, `xz`, `unzip`, `sha256sum`, and `curl` or `wget`. Until it has run, every session logs that the CUDA provider is unavailable and runs on the CPU provider.

In MikanLauncher's package the same list fills one `nvidia` folder beside the app folders, and each app folder holds a link to the provider library there, since ONNX Runtime opens a provider only from beside its own library. MikanCommon's preload finds the NVIDIA libraries in either place.

### The macOS app

`package.py` assembles `MikanTrack.app` anew in `dist/` and does not ship the build tree's bundle, whose run paths point into `deps/`. It finds the libraries by walking what the binary links, as `otool -L` lists it:

- the system's, under `/System/Library/` and `/usr/lib/`, where the walk stops
- an `@rpath` name on the script's bundle list, found through the run paths of the binary and of the file that links it, and walked in turn: SDL2, GLEW, the OpenCV modules and ONNX Runtime

Anything else fails the packaging with its name, and so does a bundled library the binary no longer links. `install_name_tool` then replaces the binary's run paths with `@executable_path/../Frameworks` and those of each library that links another bundled one with `@loader_path`, and the script checks that no file of the bundle links or names a path outside it.

The signature depends on `MIKAN_CODESIGN_IDENTITY`:

- unset, the bundle is signed ad hoc, which runs on the machine that built it. It carries no hardened runtime, under which the loader refuses a library that no team signed.
- naming a Developer ID Application identity in the keychain, every library and then the bundle are signed with the hardened runtime and Apple's timestamp, and the bundle with `src/mac/MikanTrack.entitlements`, which holds the camera and the microphone. The Joy-Cons, the network and the files need no entitlement outside the sandbox.

`--notarize` sends the signed bundle to Apple's notary service, prints the service's log, staples the ticket to the bundle, and requires `spctl` to accept it, all before the zip is made, so the zip holds the stapled bundle. It reads the App Store Connect API key from the environment:

- `MIKAN_NOTARY_KEY`, the path of the key's `.p8` file
- `MIKAN_NOTARY_KEY_ID`
- `MIKAN_NOTARY_ISSUER_ID`

The zip is written with `ditto`, which keeps the bundle's file modes and the stapled ticket.

### The steamrt4 container

The container tooling is the `MikanXR/MikanSteamRT` submodule at `tools/steamrt`, which MikanXR uses as well. `tools/steamrt/run.sh <command>` runs a command inside the SDK image with the checkout mounted at its own path, and builds the image on first use. `MIKAN_STEAMRT_IMAGE=platform` runs it inside the Platform image instead, which holds what a player's machine gives a Steam title and nothing else. What this repository adds is in `tools/steamrt-project/`:

- `provision.sh`: the packages the build needs over the SDK image, the `--apt` list under its Debian 13 names
- `config.sh`: the image name and the folders the container keeps for itself, `build`, `deps` and `dist`

Those three folders are mounted from `build-steamrt/` over the checkout's own, so a container build and a build on the machine itself never share a build tree or a dependency built for another system. The container's tarballs are therefore in `build-steamrt/dist/`. `models/` is the checkout's own, since models are the same files everywhere. The runtime build is pinned in the submodule's `Dockerfile`, and a new one is a new commit of the submodule.

Three scripts check an unpacked tarball, each run through `run.sh` in the Platform image:

- `tools/steamrt/check_platform.sh <folder>`: every ELF file resolves every library it links from the folder or the runtime
- `tools/linux/smoke_test.sh <folder> <--test-flag>...`: runs self-tests through the launcher from another working directory and prints their logs
- `tools/linux/check_cuda_tree.sh <folder>`: with the folder's `fetch-nvidia.sh` run, every library the provider libraries and the NVIDIA libraries link that the folder holds resolves to the folder's copy, and the CUDA provider links no CUDA or cuDNN library the fetch did not bring

The Platform image has neither `zenity` nor `kdialog`, so the file dialogs do not open inside the runtime.

### The release workflow

`.github/workflows/release.yml` cuts the release on hosted runners, in four jobs:

- `release-windows` on the build workflow's Windows runner image, which builds, packages the zip, runs `--test-vmc` and `--loc-test` from the extracted zip, and uploads it as the `MikanTrack-Release-Windows` workflow artifact
- `release-linux` on `ubuntu-24.04`, which builds inside the steamrt4 container, packages both tarballs, checks them inside the Platform image as below, and uploads them as the `MikanTrack-Release-Linux` workflow artifact
- `release-macos` on `macos-15`, which builds, packages, signs, notarizes and staples the app, checks the extracted zip as below, and uploads it as the `MikanTrack-Release-macOS` workflow artifact
- `draft-release`, on a tag push only, which waits for the three, downloads the artifacts, and creates the draft release with every file

The Linux job extracts the base tarball into `build-steamrt/dist/smoke` and, inside the Platform image, runs `check_platform.sh` over it and then `--test-vmc` and `--loc-test` through `smoke_test.sh`. It then runs the folder's own `fetch-nvidia.sh` on the runner, runs `check_cuda_tree.sh`, and runs `--test-charuco`, which loads the hand models. The runner has no NVIDIA driver, so those sessions fall back to the CPU provider with the NVIDIA libraries present.

The macOS job imports the Developer ID certificate into a keychain made for the run, which it deletes afterward, and passes the identity and the notary key to `package.py --notarize`. It then extracts the zip outside the workspace and checks the bundle a person would get: the signature verifies, it carries the hardened runtime, the ticket validates, `spctl` accepts it, every self-test passes through `tools/run_selftests.sh`, and the signature still verifies after the tests. It reads five Actions secrets:

- `MACOS_DEVELOPER_ID_P12_BASE64` and `MACOS_DEVELOPER_ID_P12_PASSWORD`, the Developer ID Application certificate with its key
- `MACOS_NOTARY_KEY_P8_BASE64`, `MACOS_NOTARY_KEY_ID` and `MACOS_NOTARY_ISSUER_ID`, the App Store Connect API key

Without all five, as in a fork, the job signs ad hoc, skips the notarization and the checks that need it, and still runs the self-tests from the extracted zip. A tag build under the `MikanXR` owner fails without them.

To release:

1. Set the `project()` `VERSION` in `CMakeLists.txt` and merge it to `main`.
2. Dry run: `gh workflow run release.yml`. The three build jobs build, package, check, and upload their workflow artifacts. It publishes nothing, and the macOS job still notarizes.
3. Push the tag `v<version>`. Each build job refuses a tag that does not match `CMakeLists.txt`, and once the three pass the draft job creates a draft release with the three files attached.
4. Read the draft's notes and publish it by hand.

The Windows job reads the Oculus Lipsync SDK from the private repository `MikanXR/OVRLipSyncNative` (the SDK's header, its Win64 libraries and its license texts) into `deps/OVRLipSyncNative`, with a read-only deploy key of that repository held in the `OVRLIPSYNC_DEPLOY_KEY` Actions secret. It deletes the folder before the dependency cache is saved, since a cache of a public repository is readable from pull request workflows. A new SDK version is a commit to that repository.

The three build jobs check out `MikanXR/MikanBranding` at the tag `v2` into `branding/official` with a read-only deploy key held in the `MIKAN_BRANDING_DEPLOY_KEY` Actions secret, so the configure picks up the official set. The step is skipped when the secret is absent, as in a fork, and that run builds with the generic set. A tag build under the `MikanXR` owner fails when the file its platform takes is missing after it: `branding/official/mikantrack/icon.ico` on Windows, `branding/official/mikantrack/icon.png` on Linux and macOS. New art is a new tag on that repository and a change of the pinned ref here.

The Windows job caches `deps/` and `models/` under the hash of `InitialSetup_x64.bat`, the key the build workflow's Windows job uses. The Linux job runs `InitialSetup.sh --cuda --skip-submodules` through `run.sh` and caches `build-steamrt/deps` and `models/` under `deps-models-steamrt4-` and the hash of `InitialSetup.sh`, the submodule's `Dockerfile` and `tools/steamrt-project/provision.sh`, apart from the build workflow's Linux entry, since this one is built in the container and holds the GPU package and the NVIDIA libraries. The macOS job caches `deps/` and `models/` under the hash of `InitialSetup_macOS.sh`, the key the build workflow's macOS job uses. A change to any of those files refetches its entry.

A release can also be cut by hand. On Windows, on a machine that has the SDK, from a tree configured without Tracy:

```
cmake -S . -B build-release -G "Visual Studio 18 2026" -A x64
cmake --build build-release --target MikanTrack --config Release --parallel
python tools/package.py --build-dir build-release/Release --require-ovrlipsync
```

On Linux, on a machine with podman, through the container:

```
git submodule update --init tools/steamrt
tools/steamrt/run.sh ./InitialSetup.sh --cuda --skip-submodules
tools/steamrt/run.sh tools/GenerateProjectFiles_Linux.sh -DCMAKE_BUILD_TYPE=Release -DMIKANTRACK_TRACY=OFF
tools/steamrt/run.sh cmake --build build --parallel
tools/steamrt/run.sh python3 tools/package.py --build-dir build/bin --out dist --cuda
```

On macOS, on a machine whose keychain holds the Developer ID certificate, from a tree configured without Tracy:

```
tools/GenerateProjectFiles_macOS.sh -DCMAKE_BUILD_TYPE=Release -DMIKANTRACK_TRACY=OFF
cmake --build build --parallel
MIKAN_CODESIGN_IDENTITY="Developer ID Application: <team>" MIKAN_NOTARY_KEY=<key.p8> MIKAN_NOTARY_KEY_ID=<id> MIKAN_NOTARY_ISSUER_ID=<issuer> python3 tools/package.py --build-dir build/bin --notarize
```

The tarball lands in `build-steamrt/dist/`. Then attach every file to one draft:

```
gh release create v<version> dist/MikanTrack_<version>_Win64.zip build-steamrt/dist/MikanTrack_<version>_Linux64.tar.gz --draft --generate-notes
```
