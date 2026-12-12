# Proposal: macOS port

The decisions below are accepted and phases 1 to 4 are in. This document records the goal of the macOS port, the decisions it rests on, the assumptions made while drafting, what each phase delivers, and what is deferred. The build as it stands is described in [build.md](../reference/build.md).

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

- **ONNX Runtime.** 1.32.0 in its macOS arm64 build, which carries the CoreML execution provider. It is the version MikanXR's macOS build takes and MikanCommon's CoreML code is written against. Windows and Linux stay on 1.20.1.

- **CoreML.** The CoreML branch of MikanCommon's `OnnxProviders` landed under MikanXR's port ahead of this one, so this port measures it on MikanTrack's models, which run every frame, and writes none of it. CoreML can end the process on a graph it cannot build, with nothing thrown, so `OnnxSession` attaches it per model and only once that model is known to build. CoreML takes the subgraphs it supports and leaves the rest on the CPU, so each model is compared against a CPU-only run for its output and its time. A model that is slower or wrong on CoreML is pinned to the CPU.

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

- [x] Add the Developer ID Application certificate and the App Store Connect API key to this repository's Actions secrets. Needed by the release phase.

## What macOS does not have yet

- **A release.** The packaging, the signing and the release job are built and a dry run passed. No release carries the macOS zip until a tag is pushed.

### Dependencies

| Dependency | Windows | Linux | macOS |
|---|---|---|---|
| SDL2 | 2.30.10 prebuilt | 2.30.10 source build | 2.30.10 source build |
| GLEW | 2.2.0 prebuilt | distro package | 2.2.0 source build |
| OpenCV | 4.10.0 prebuilt | 4.10.0 source build | 4.10.0 source build, the Linux module set |
| ONNX Runtime | 1.20.1 DirectML | 1.20.1 CPU or GPU | 1.32.0 for macOS arm64, with CoreML |
| JPEG decode for capture | Media Foundation | libjpeg | AVFoundation |
| SHA-256 | bcrypt | OpenSSL | CommonCrypto |
| Oculus Lipsync SDK | optional | none | none |

## Phases

Each phase lands on `main` and ends with the self-tests passing on Windows, on the Linux CI job, and on the macOS CI job.

1. **Headless build.** In. `MikanTrack` builds on macOS 14 or newer for arm64, `tools/run_selftests.sh` passes on the CPU provider, and the `build-macos` CI job enforces it ([build.md](../reference/build.md)).

2. **ONNX on CoreML.** In. The two pose models run on CoreML and the three MediaPipe-derived models, which CoreML's compiler refuses, stay on the CPU provider. The measurements are in section 41 of `LEARNINGS.md`.

3. **Windowed app.** In. `MikanTrack.app` runs on a Retina display: a USB camera ran the intrinsics wizard, hands and body track at the camera's 30 fps with the video shown, VMC reaches a receiver on the same machine, and the microphone is captured. Apple's OpenGL 4.1 takes the context and the three shaders as they are. What the phase left is in [plan.md](../plan.md), and the thread setting the frame rate needed is in section 42 of `LEARNINGS.md`.

4. **Joy-Con IMU.** In. Both controllers stream at 200 Hz through the IOKit backend, in the test tool and in a two-camera project, and macOS asks for no permission. Two of the phase's checks are open in [plan.md](../plan.md): no controller was seen to reconnect while the app ran, after both dropped on their own 32 minutes into a session, and the mounting wizard accepted the left wrist only.
	- `JoyconDevice` and `JoyconDeviceManager` on IOKit's HID manager
	- whatever permission macOS asks for before a process reads the controllers, and its place in the IMU stage's access notice

5. **Release.** Built. A dry run of the macOS job in `release.yml` signed `MikanTrack.app` with the Developer ID under the hardened runtime, had it notarized and stapled, and passed Gatekeeper's check and every self-test from the extracted zip on the runner. Done when a tagged release carries that zip and the download opens on a Mac with no Gatekeeper override.
	- the macOS branch of `tools/package.py`
	- the hardened runtime and its entitlements
	- every bundled library signed
	- the release's self-tests run from the packaged app

## Deferred

Each enters [plan.md](../plan.md) when its phase lands.

- The Oculus LipSync mouth model on macOS, if a later SDK ships an arm64 library.
- CoreML's compiled models kept between sessions, which is in [plan.md](../plan.md).
- A Steam depot and a macOS MikanLauncher.
- Usage strings in Japanese, which need an `InfoPlist.strings` per language in the bundle.
- A Metal or Vulkan renderer, taken up if Apple removes OpenGL.
