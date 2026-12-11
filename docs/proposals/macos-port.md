# Proposal: macOS port

The decisions below are accepted and no phase has started. This document records the goal of the macOS port, the decisions it rests on, the assumptions made while drafting, what each phase delivers, and what is deferred. The build as it stands is described in [build.md](../reference/build.md).

## Goal

MikanTrack shipped to macOS users as `MikanTrack.app`, with every feature of the Windows build except the Oculus LipSync mouth model:

- hand, body and face tracking from USB cameras, streamed as VMC
- the microphone mouth stage with the Simple Loudness and MFCC models
- the phone face stream
- the Joy-Con wrist IMUs
- the self-tests, the replay tools and the automation server

Windows and Linux stay the shipping platforms throughout, and the web module is not touched. Every phase lands on `main` with the self-tests passing on all three platforms.

## Decisions

### Platform and build

- **Architecture.** arm64 only. Intel Macs are unsupported, and no universal binary is built.

- **Minimum OS.** macOS 14 is the deployment target of the app and of every dependency built or fetched for it.

- **Base branch.** The port starts from `main` once the `tracker-core` branch has merged, so it builds on the `MikanTrackCore` split.

- **Landing.** Incremental on `main` behind platform guards. A `build-macos` CI job on a GitHub-hosted arm64 runner arrives with the first phase.

- **Dependencies.** A macOS setup script beside `InitialSetup_x64.bat` and `InitialSetup.sh`. Homebrew installs build tools only. Every linked library is a pinned upstream binary or a source build into `deps/` at the deployment target, so a development build and a release build link the same binaries.

- **GL loader.** GLEW 2.2.0, built from source by the setup script, so the three platforms keep one loader and no render code changes.

- **First phase linking.** A module with no macOS implementation yet gets one behind its existing interface that reports the feature unavailable. The Joy-Con backend is the one known case.

### Rendering and window

- **Backend.** Apple's OpenGL 4.1 core profile through SDL's Cocoa path. The app asks for a 3.3 core context, every shader is `#version 330 core`, and no call in `src/` is newer than GL 4.1. None of the shaders has been compiled by Apple's GLSL compiler.

- **Retina.** High-DPI windows. The main window and the splash already ask SDL for a high-DPI surface and the frame reads the drawable size. Windows and Linux render one framebuffer pixel per window unit, so the windowed phase includes an audit of every place that assumes the two are equal: the camera views and their overlays, the gizmos, the torn-out panels, and the automation server's click coordinates.

### Devices

- **USB video.** MikanCommon's `AVFVIDEO` source set, the AVFoundation backend MikanXR's macOS port wrote, with its UVC control layer. `VideoCaptureSystem` gains a third backend beside Media Foundation and V4L2.

- **Microphone.** SDL's audio capture, as on the other two platforms.

- **Joy-Con IMU.** A third backend on IOKit's HID manager, beside the Win32 and hidraw ones, in its own phase after the windowed app. Until then the wrist IMU reports unavailable on macOS.

### Inference

- **ONNX Runtime.** The pinned 1.20.1, in its macOS arm64 build, which carries the CoreML execution provider.

- **CoreML.** The CoreML branch of MikanCommon's `OnnxProviders` is written under this port and measured on MikanTrack's models, which run every frame. MikanXR takes it afterwards by moving its pin. CoreML takes the subgraphs it supports and leaves the rest on the CPU, so each model is compared against a CPU-only run for its output and its time. A model that is slower or wrong on CoreML is pinned to the CPU.

- **Order.** The CoreML phase comes second, ahead of the windowed app. The frame rate is the port's main unknown, and the self-tests and replay tools measure it with no window.

### Audio

- **Oculus LipSync.** Left out, as on Linux. The SDK's macOS library in OVRLipSync 1.61.0 is built for x86_64 alone, and an arm64 process cannot load it.

### Packaging and release

- **Bundle.** `MikanTrack.app`, holding the binary, its libraries, the models and `resources/`.

- **Distribution.** A signed and notarized download attached to the GitHub release beside the Windows zip and the Linux tarball. A Steam depot and a macOS MikanLauncher are deferred.

- **Signing.** The Developer ID Application certificate of the MikanXR Project, LLC team, as MikanXR's macOS release uses. A macOS job in `release.yml` signs with the hardened runtime, notarizes and staples, from secrets held in GitHub Actions. No release depends on a developer's machine.

## Assumptions

These were chosen while drafting and not put to a decision. Each stands until corrected.

- The bundle identifier is `org.mikanxr.mikantrack`.
- The models and `resources/` sit in the bundle's `Contents/Resources`, found through MikanCommon's `PathUtils`.
- User data goes where MikanCommon's `PathUtils` places it on macOS.
- The bundle's icon is an `.icns` file made from the branding folder's `icon.png` at build time. The splash and the window icon come from the generated source file the Linux build uses.
- The file dialogs open through `osascript`, which is what `tinyfiledialogs` calls on macOS.
- The streaming software check reads the process list through `libproc`.
- The Tracy client builds on macOS under `MIKANTRACK_TRACY`. The setup script fetches no viewer, as on Linux.
- Objective-C++ stays in MikanCommon's `.mm` files and any private `.mm` file the bundle needs. The build is Ninja with Apple clang.
- The release file is `MikanTrack_<version>_MacArm64.zip`, holding the stapled app.
- Development happens in a checkout on the Mac, with CI as the gate for the other two platforms.

## Prerequisites

These are steps for the maintainer, outside the port's own changes.

- [ ] Merge `tracker-core` to `main`.
- [ ] Add the Developer ID Application certificate and the App Store Connect API key to this repository's Actions secrets. Needed by the release phase.

## What macOS does not have yet

- **Build.** `CMakeLists.txt` refuses any system but Windows, Linux and Emscripten. No setup script fetches or builds the macOS dependencies.

- **Shared sources.** The MikanCommon pin predates its macOS branches: the bundle paths in `PathUtils`, `HashUtils` on CommonCrypto, and the `AVFVIDEO` set. The pin moves once for those and again for the CoreML branch.

- **Branches that mean Linux.** Several places test for Windows and give every other system the Linux code:
	- `VideoCaptureSystem.cpp`, which takes the V4L2 device manager
	- `StreamingSoftware.cpp`, which reads `/proc`
	- the Joy-Con source filter in `CMakeLists.txt`
	- the capture backend's source list and include folder in `CMakeLists.txt`

- **Inference.** `OnnxProviders` attaches DirectML on Windows and CUDA on Linux, and has no macOS branch. Until it has one every session runs on the CPU provider.

- **Joy-Con.** `JoyconDevice` and `JoyconDeviceManager` have Win32 and Linux implementations only.

- **Working directory.** Model paths are relative to the working directory, and `AppConfig` falls back to it for its settings folder. An app started from Finder has no useful working directory.

- **Privacy.** A bundle needs usage strings for the camera, the microphone and the local network before macOS lets it open any of them. The local network covers VMC sent to another machine and the phone's face stream.

- **Packaging.** `tools/package.py` assembles a Windows zip and a Linux tarball. Nothing builds, signs or notarizes an app bundle.

### Dependencies

The macOS column is the plan, not a record.

| Dependency | Windows | Linux | macOS |
|---|---|---|---|
| SDL2 | 2.30.10 prebuilt | 2.30.10 source build | 2.30.10 source build |
| GLEW | 2.2.0 prebuilt | distro package | 2.2.0 source build |
| OpenCV | 4.10.0 prebuilt | 4.10.0 source build | 4.10.0 source build, the Linux module set |
| ONNX Runtime | 1.20.1 DirectML | 1.20.1 CPU or GPU | 1.20.1 for macOS arm64, with CoreML |
| JPEG decode for capture | Media Foundation | libjpeg | AVFoundation |
| SHA-256 | bcrypt | OpenSSL | CommonCrypto |
| Oculus Lipsync SDK | optional | none | none |

## Phases

Each phase lands on `main` and ends with the self-tests passing on Windows, on the Linux CI job, and on the macOS CI job.

1. **Headless build.** Done when `MikanTrack` builds on macOS 14 or newer for arm64, `tools/run_selftests.sh` passes on the CPU provider, and the `build-macos` CI job enforces it.
	- the macOS setup script and its pinned dependencies
	- the Apple branch of `CMakeLists.txt` and a project generation script
	- the MikanCommon pin moved to a commit with its macOS branches
	- a third arm for each branch that means Linux
	- a Joy-Con backend that reports unavailable

2. **ONNX on CoreML.** Done when the five models run with CoreML and CPU fallback, each compared against a CPU-only run for output and time, with any model that loses pinned to the CPU, and the measured frame times recorded in `LEARNINGS.md`.
	- the CoreML branch of `OnnxProviders` in MikanCommon, and the pin moved to it
	- the time a session takes to load, since CoreML compiles a model when it first sees it
	- a replay of a recorded take, for the frame time of the whole vision loop

3. **Windowed app.** Done when `MikanTrack.app` starts from Finder on a Retina display, a USB camera runs the intrinsics wizard, hands track with the video shown, VMC reaches a receiver, and the microphone drives the mouth.
	- the app bundle, its icon, and its resource and model paths
	- the GL context through SDL's Cocoa path, with the forward-compatible flag if that path needs it
	- every shader through Apple's GLSL compiler
	- the audit of window units against pixels, and torn-out panels
	- `AVFVIDEO` behind `VideoCaptureSystem`
	- the camera, microphone and local network usage strings
	- the file dialogs and the streaming software check

4. **Joy-Con IMU.** Done when both controllers stream at their full rate through the IOKit backend, reconnect while the app runs, and the mounting wizard completes.
	- `JoyconDevice` and `JoyconDeviceManager` on IOKit's HID manager
	- whatever permission macOS asks for before a process reads the controllers, and its place in the IMU stage's access notice

5. **Release.** Done when the macOS job in `release.yml` attaches a signed, notarized and stapled `MikanTrack.app` to a release, and that download opens on a Mac with no Gatekeeper override.
	- the macOS branch of `tools/package.py`
	- the hardened runtime and its entitlements
	- every bundled library signed
	- the release's self-tests run from the packaged app

## Deferred

Each enters [plan.md](../plan.md) when its phase lands.

- The Oculus LipSync mouth model on macOS, if a later SDK ships an arm64 library.
- A Steam depot and a macOS MikanLauncher.
- Usage strings in Japanese, which need an `InfoPlist.strings` per language in the bundle.
- A Metal or Vulkan renderer, taken up if Apple removes OpenGL.
