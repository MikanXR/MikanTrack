# Command Cheat Sheet

Handy commands for working in the MikanTrack repo, all run from the repo root unless noted. Background on the build system, dependency versions, and the model set is in [build.md](./build.md). How to read test/log output and the replay tooling workflows are in [debugging.md](./debugging.md), and what each test asserts, plus the command that runs the whole self-test batch, is in [testing.md](./testing.md).

---

## One-time setup

```
InitialSetup_x64.bat
```

Populates git submodules, wipes and re-downloads `deps/` (roughly 1.3 GB), and downloads the ONNX models into `models/`. See [build.md](./build.md) for exactly what it fetches.

On Linux:

```
./InitialSetup.sh --apt
```

Installs the distro packages with `sudo`, builds SDL2 into `deps/sdl2` and OpenCV into `deps/opencv`, fetches ONNX Runtime into `deps/onnxruntime`, and downloads the same models and files. It skips whatever is already present and never deletes `deps/` unless `--clean` is passed. Without `--apt` it leaves the packages alone.

For inference on an NVIDIA GPU:

```
./InitialSetup.sh --cuda
```

Takes the GPU package of ONNX Runtime in place of the CPU one, and the CUDA 12.4 and cuDNN 9.5 libraries its CUDA provider loads, about 2 GB of downloads and 2.6 GB on disk. A tree set up without the flag has its ONNX Runtime replaced. It needs an NVIDIA driver that supports CUDA 12.

On macOS:

```
./InitialSetup_macOS.sh --brew
```

Installs `cmake` and `ninja` with Homebrew, builds SDL2, GLEW and OpenCV into `deps/`, unpacks ONNX Runtime into `deps/onnxruntime`, and downloads the same models and files. It skips whatever is already present and never deletes `deps/` unless `--clean` is passed. Without `--brew` it leaves Homebrew alone.

---

## Generate project files

```
GenerateProjectFiles_X64_VS2026.bat
GenerateProjectFiles_X64_VS2022.bat
```

Configures `build/` with the `Visual Studio 18 2026` generator (producing `build/MikanTrack.slnx`) or the `Visual Studio 17 2022` generator (producing `build/MikanTrack.sln`). A `build/` tree is tied to the generator that first configured it, so switching versions means deleting `build/` first. Rerun after `InitialSetup_x64.bat`, and rerun any time a `.cpp` file is added to an existing `src/<Dir>` (the source list is a configure-time glob).

To build against a local MikanCommon checkout in place of the pinned commit, set `MIKAN_COMMON_DIR` to its folder before running either script ([build.md](./build.md)). The build tree remembers the override. Clear it with:

```
cmake -UFETCHCONTENT_SOURCE_DIR_MIKANCOMMON build
```

On Linux:

```
tools/GenerateProjectFiles_Linux.sh
MIKAN_COMMON_DIR=<path> tools/GenerateProjectFiles_Linux.sh
```

Configures `build/` with Ninja as RelWithDebInfo with Tracy on. Extra arguments go to cmake (`-DCMAKE_BUILD_TYPE=Release -DMIKANTRACK_TRACY=OFF` for a release tree), and `MIKAN_BUILD_TREE` names another tree under the repo.

On macOS, with the same arguments and variables:

```
tools/GenerateProjectFiles_macOS.sh
```

---

## Build

```
cmake --build build --target MikanTrack --config Release --parallel
```

Or open `build\MikanTrack.sln` in Visual Studio 2022 and build there. There is only the one target, `MikanTrack`.

On Linux and macOS the tree is single-config and the binary lands in `build/bin`:

```
cmake --build build --parallel
```

The build the generation scripts configure carries the Tracy profiler client. To profile, start the viewer and run the app:

```
RunProfiler.bat
```

It starts `deps\tracy\tracy-profiler.exe` connected to this machine on port 8286, fetching the viewer first where `deps\` has none, and the viewer waits for the app. `deps\tracy\tracy-capture.exe -p 8286 -o <file.tracy>` records a run without the viewer, and `tracy-csvexport.exe <file.tracy>` lists its zones.

To let an AI assistant query captures, start Tracy's MCP server:

```
RunTracyMcp.bat
```

It serves `http://127.0.0.1:47380/mcp` from its own window, building its venv and Tracy's Python server bindings into `deps\tracy-mcp` on first use. Claude Code registers it once with `claude mcp add --transport http --scope user tracy http://127.0.0.1:47380/mcp`.

---

## Web module

The tracker as a module for a browser ([build.md](./build.md)). Run from the repo root, under Git Bash on Windows.

```
python tools/setup_web.py
```

Fetches the Emscripten SDK, builds OpenCV for WebAssembly and fetches onnxruntime-web, all into `deps-web/` (about 2.3 GB, most of it the SDK). A step whose result is present is skipped. `--clean` rebuilds OpenCV.

```
export EMSDK="$PWD/deps-web/emsdk" EM_CONFIG="$PWD/deps-web/emsdk/.emscripten"
cmake -S . -B build-web -G Ninja -DCMAKE_TOOLCHAIN_FILE=$EMSDK/upstream/emscripten/cmake/Modules/Platform/Emscripten.cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build-web
```

Builds `build-web/mikantrack_web.mjs` and `.wasm`.

```
python tools/web_serve.py --models <folder holding rtmw_m_256_web_fp16.onnx>
```

Serves `web/`, the module from `build-web/`, onnxruntime-web and the models on `http://127.0.0.1:8817/`, cross-origin isolated. `test.html` (the default page) tracks a webcam and shows the landmarks, the frame rate, the tracker's time per frame and the datagram rate, and drives the mouth from the microphone. `--models` may repeat, then `deps-web/models/` and `models/` are searched. `--release <folder>` serves a release folder alone, as a host would.

```
python tools/web_models.py
```

Downloads RTMW-m and writes its half-precision conversion, both into `deps-web/models/`. Needs the `onnx`, `onnxconverter-common`, `onnxruntime` and `numpy` packages.

```
python tools/package_web.py --tag web-2
```

Writes the release folder `dist/MikanTrackWeb_web-2/` and its zip, and prints the zip's SHA-256.

The parity check runs a take's raw frames through the browser tracker and compares its datagrams with the desktop build's:

```
build/RelWithDebInfo/MikanTrack.exe --front-camera-datagrams <recording.jsonl> native.bin model=rtmw_m_256.onnx
python tools/web_serve.py --models <folder> --take <recording.jsonl> --reference native.bin --out web.bin
```

Then open `http://127.0.0.1:8817/parity.html?model=rtmw_m_256.onnx` in a browser with WebGPU. `gpu=0` keeps every model on the WASM provider and `limit=<frames>` stops early. The page's title turns to `done` when `web.bin` is written. The mouth has its own check, against `--replay-audio` under the loudness model on a recording with an audio sidecar:

```
build/RelWithDebInfo/MikanTrack.exe --replay-audio <recording.jsonl> native.json --model loudness
python tools/web_serve.py --audio <recording.jsonl> --audio-reference native.json --audio-out web.json
```

Then open `http://127.0.0.1:8817/parity.html?audio=1`. `web.json` holds every mouth frame of the clip. The `replayed` rows of `native.json` are the frames the live stage released, so they appear in `web.json` in order with gaps between them.

The two datagram files hold the same frames in the same layout. They are compared bone by bone, not byte by byte: the two builds run the models on different providers, and a hand found a frame earlier on one side shows as a short run of frames that differ.

## Package a release

```
python tools/package.py --build-dir build/Release --allow-tracy
gh workflow run release.yml
```

The first writes `dist/MikanTrack_<version>_Win64.zip` from a built tree (`--allow-tracy` because the tree the generation scripts configure carries the profiler, which a real release does not). The second is the release workflow's dry run, which builds and checks the Windows zip, the Linux tarball and the macOS zip and publishes nothing. The release procedure is in [build.md](./build.md).

On Linux the release is built inside the steamrt4 container, which needs podman:

```
git submodule update --init tools/steamrt
tools/steamrt/run.sh ./InitialSetup.sh --cuda --skip-submodules
tools/steamrt/run.sh tools/GenerateProjectFiles_Linux.sh -DCMAKE_BUILD_TYPE=Release -DMIKANTRACK_TRACY=OFF
tools/steamrt/run.sh cmake --build build --parallel
tools/steamrt/run.sh python3 tools/package.py --build-dir build/bin --out dist --cuda
```

Writes `build-steamrt/dist/MikanTrack_<version>_Linux64.tar.gz`. With `--cuda` it is the release's tarball, which also holds `fetch-nvidia.sh` and `nvidia-runtime.txt`. The first `run.sh` builds the container image. The container's `build`, `deps` and `dist` are folders under `build-steamrt/`.

On macOS:

```
python3 tools/package.py --build-dir build/bin --allow-tracy
```

Writes `dist/MikanTrack_<version>_MacArm64.zip`, holding `MikanTrack.app` signed ad hoc. With `MIKAN_CODESIGN_IDENTITY` naming a Developer ID Application identity it is signed for a release, and `--notarize` adds the notarization ([build.md](./build.md)). To run the self-tests from the packaged app:

```
mkdir dist/smoke
ditto -x -k dist/MikanTrack_*_MacArm64.zip dist/smoke
tools/run_selftests.sh dist/smoke
```

To check the base tarball inside the runtime's Platform image:

```
mkdir build-steamrt/dist/smoke
tar -xzf build-steamrt/dist/MikanTrack_*_Linux64.tar.gz -C build-steamrt/dist/smoke
MIKAN_STEAMRT_IMAGE=platform tools/steamrt/run.sh tools/steamrt/check_platform.sh dist/smoke
MIKAN_STEAMRT_IMAGE=platform tools/steamrt/run.sh tools/linux/smoke_test.sh dist/smoke --test-vmc --loc-test
```
 `--resource-list <file>` names the `resources/` files to ship in a copy of the tree that is not a git checkout.

---

## Automation server

```
cd build/Release && ./MikanTrack.exe --automation-server
python tools/automate.py "app info" "screenshot window"
```

`--automation-server` opens the loopback command channel for that launch (off by default), and `--automation-port=<n>` picks a port other than 21140 and implies it. The client script sends each argument as one command and prints the replies. The namespaces and the drive loop are in [automation.md](./automation.md).

---

## Run the app and its self-tests

The app exe doubles as the test runner: every self-test, hardware check, and headless tool is a flag handled before `App::exec` ever starts, and `MikanTrack.exe` must be run with its own directory as the working directory (see [build.md](./build.md)).

```
MikanTrack.exe --list-tests
```

Prints every registered command grouped by category (self-tests, hardware required, tools). Each command logs to `<flag-without-dashes>.log` next to the exe in addition to console output (`--test-fusion` writes `test-fusion.log`), and returns exit code 0 on pass.

### Self-tests (deterministic, no hardware or input files needed)

All of them in one pass, from the repo root, with the folder that holds the binary (`build/bin` on Linux and macOS):

```bash
tools/run_selftests.sh build/Release
```

- `--loc-test`: localization tables: key parity, printf specifiers, window IDs, glyph coverage
- `--selftest`: OSC writer packet round-trip
- `--test-angleprior`: finger-angle prior fitting (mean, correlations, floors)
- `--test-audio`: audio stage: the mouth columns and the viseme frame, window policy, wav reader, filter, the MFCC chain against a uLipSync reference, the profile JSON round trip, the viseme table, the backend, the loudness backend and the model names, the level gate, the audio config round trip, the wav writer, the sidecar recorder, the pacer, the replay alignment and the shared chain with a backend that runs while gated, the calibration frames and the gate suggestion, and the Oculus LipSync backend in a build carrying its SDK (skipped when `OVRLipSync.dll` is absent)
- `--test-automation`: automation server: the command tokenizer and reply framing, and a loopback session on an ephemeral port
- `--test-bodycalib`: body dimension calibration recovers known landmark separations
- `--test-bodypose`: body-pose solver: rays + known lengths, root choice, hold, gates
- `--test-bonecalib`: hand bone calibration from triangulated landmarks
- `--test-charuco`: Charuco board finder + synthetic intrinsics recovery
- `--test-deskhand`: desk-plane hand calibration: bones from one camera, flatness gates, lift depth scale
- `--test-deviceaccess`: device access installer: pkexec exit mapping, argument list, manual commands
- `--test-dump`: diagnostic dump writer + schema
- `--test-extrinsics`: Aruco marker pose + table-plane raycast
- `--test-framerecorder`: raw frame recording: round trip, naming, overflow drops
- `--test-face`: iFacialMocap receiver: datagram parser, receive filter, loopback socket
- `--test-faceexpr`: face expressions, the webcam face source and the Blink stage: precedence, functions, names, variables, smooth, the time rule, hysteresis, state slots across a recompile, input sets, profile JSON, the library
- `--test-fusion`: multi-camera fusion, clustering, triangulation, holds
- `--test-handestimator`: angle-space multi-view hand state estimator
- `--test-handpose`: palm frame, finger angles, FK round-trip, conventions
- `--test-imudiscovery`: IMU device discovery never blocks the caller
- `--test-imufilter`: IMU orientation EKF, observability, gating
- `--test-pnp`: monocular PnP recovers a synthetic hand pose
- `--test-replay`: record/replay determinism, checksums, what-if, the audio and face sidecars
- `--test-roiquality`: hand ROI image-quality metrics + flicker tracker
- `--test-scene-view`: camera-matched scene view and overlay projection
- `--test-seeding`: the seed redundancy gate, the body model's hand hints, the eviction rule and the hand side by shape
- `--test-vmc`: VMC retarget: axis conversion, rest identity, chain round trip, the face profile binding and blend messages
- `--test-avatar-retarget`: avatar retarget: rest identity, reach scaling, two-bone IK, hands, fingers, root, VMC
- `--test-avatar-rig`: avatar rig: sidecar round trip, mapping overrides, trims, finger tweaks, elbow hint
- `--test-front-camera-retarget`: front-camera retarget: camera world, neutral capture, the depth planes, unseen elbow, hold and rest, determinism, the body-wrist gate on hand slots
- `--test-retarget-golden`: retarget golden: the live position retarget path against its frozen copy, bit for bit, over synthetic sequences, and the front-camera source pose's clock and group states on the live solver alone
- `--test-setup-flow`: guided setup: the step chain of every tracking variant
- `--test-stage-view`: Stage View: the content of every view mode and the mode names
- `--test-video-privacy`: camera video: the shown cameras, the pixelated preview and the streaming program names
- `--test-pipeline-model`: pipeline model: layout per project shape, stage ids, status rules, string table coverage
- `--test-vrm`: VRM loader and rest skeleton on synthetic in-memory files, both VRM generations
- `--test-webcam-table`: webcam table: USB ids, table lookup and scaling, the nominal pinhole, the intrinsics source

### Hardware (need a camera or controller physically connected to mean anything)

- `--audio-probe [seconds] [--device name] [--gate dbfs] [--gain db]`: live microphone mouth stage: devices, level, gate, the backend's info line, frames per second with their dominant visemes, and the calibration wizard's capture tap
- `--test-imuaxes [seconds]`: live Joy-Con axis convention measurement, collecting for 30 seconds unless given
- `--test-joycon`: Joy-Con sample decode + live HID streaming, plus on Linux the refused-node enumeration over a temp tree
- `--test-posemodel`: body pose ONNX models load + match the reference decode
- `--test-vrm-samples`: the shipped VRoid sample avatars load with full humanoid maps (needs `models/avatars/`)

### Tools (headless diagnostics that operate on a file the user names)

- `--calibrate-bones`: measure hand bone lengths from a recording's stereo frames
- `--export-board`: writes + opens the printable Charuco board PNG
- `--export-marker`: writes + opens the printable origin Aruco marker PNG
- `--fit-angle-prior`: fit the finger-angle prior from recordings' stereo frames
- `--gate-wholebody`: the whole-body model's face and hand blocks on one camera's raw frames, at every frame and at the live divider: face point jitter, the face shape ratios and blinks against the phone's face sidecar, the blink evaluation's face model candidates found in `models/`, the body model's hands and the hand slot's side against the stereo rig's triangulated hands, and the hand slots the front-camera solver turns away on the other arm's wrist, split by what the hands were doing and what the slot was (`labels` runs that report alone)
- `--onnx-probe <model.onnx> [runs=<count>] [pause=<ms>] [cache=<folder>]`: load one model on the CPU provider and then on the GPU provider, run both on the same noise input, and report each one's load time, first run, median run and the largest difference between their outputs. One model per process, since CoreML can end the process on a graph it cannot build. `pause=` sleeps that long before each run, the cadence a camera's frame rate gives a model. `cache=` names a folder CoreML keeps its compiled model in.
- `--replay-bodypose <recording.jsonl> [cameraIndex] [rtmpose|rtmw3d] [divider=<n>] [ep=gpu|cpu]`: re-run body pose over a recording's raw frames, on the recorded backend or a named one. The camera defaults to the first one the recorded project's mode runs body pose on (a front-camera take's front camera, a multi-camera take's first camera with body pose on), and the backend to the one the take's body observations name on it (RTMW3D when they carry depth), RTMPose where they name none. `divider` runs the models every nth frame as the live stage does, and the report counts the model frames the person was lost on and the longest stage time
- `--replay-hands <recording.jsonl> [cameraIndex] [out.csv] [lag=<n>]`: re-run the hand landmark model over a recording's raw frames from the recorded ROIs, reporting estimate time and the landmark difference against the recording. `lag=<n>` takes each ROI from the landmarks n fresh frames back, and the CSV carries the raw handedness
- `--replay-hands-mirror <recording.jsonl> <cameraIndex> [out.csv]`: run the whole hand pipeline over one camera's raw frames with mirrored reads kept and then dropped, reporting the reads dropped, the hands published, the longest gap and the winding changes per side
- `--replay-dump`: emits a recording frame range with regenerated fusion diagnostics
- `--replay-elbow-roots <recording.jsonl>...`: replays each recording with the IMU overlay off and reports the body solver's elbow root choice per arm (wrist bends, forearm reach shortfall, root switches)
- `--replay-extrinsics`: A/B a candidate extrinsics config against a recording
- `--replay-intrinsics <frames_dir> chessboard|charuco [cols rows] [capture_set.json]`: runs the intrinsics wizard's pattern finder, hold-still gate and lens solve over a folder of frames recorded by `tools/intrinsics_spike/pattern_probe.py`, reporting the samples the gate took and the solved focal length, distortion and reprojection error, the check for a change to the gate or a finder. A trailing `.json` path receives the captured views, the file the wizard leaves in the project's `dumps/` after each run
- `--replay-mono-baseline`: single-camera output of a recording measured against its multi-camera output, with the single-camera plan's acceptance gates
- `--replay-popmetrics`: pop statistics of a recording: baseline vs hand estimator
- `--render-avatar`: renders a VRM at rest (or the built-in custom pose through the retarget with a trailing `demo`) to a PNG through the scene renderer from a hidden window, with the model's rig sidecar applied
- `--render-front-camera <recording.jsonl> <outDir> [cameraIndex] [vrm=<file.vrm>] [tilt=<degrees>] [forearm=<meters>] [view=front] [near=<fraction>] [far=<fraction>]`: renders the avatar a one-camera front-camera project would show for every raw frame of a take, from the camera at the frame's size, one `frame_<frameIndex>.jpg` per raw frame. The whole-body model runs over the camera's raw frames, the hands are the recorded ones, and the retarget stage is the app's for a front-camera project on that camera (by default the first the recorded project's mode runs body pose on: a front-camera take's front camera), so the take need not be a front-camera recording. `vrm` names the avatar in place of the recorded one, and `tilt` and `forearm` stand in for the recorded front-camera tilt and forearm length. `view=front` draws the avatar from a 35 degree lens 1.4 m ahead of its hips in place of the tracking camera, so the arms stay in the picture when the user's hands leave the frame. `near` and `far` stand in for the depth planes' fractions of the reach. The face is at rest
- `--front-camera-datagrams <recording.jsonl> <out.bin> [cameraIndex] [vrm=<file.vrm>] [model=<file.onnx>] [ep=gpu|cpu]`: writes the VMC datagrams `FrontCameraTracker` makes of a take's raw frames, every stage live on the frame and none read from the recording. The take gives the project, the frames and their times. `model` names the whole-body model file in `models/` in place of the tracker's own, `vrm` the avatar, `ep` the execution provider. The file is little endian: the bytes `MTDG`, a uint32 version of 1, then per raw frame an int64 frame index, a float64 time in milliseconds, a uint32 datagram count, and per datagram a uint32 byte count and the bytes. Two runs of one build differ only in the `/VMC/Ext/T` message, which carries the run's clock
- `--front-camera-trace <recording.jsonl> [out.csv]`: solves every frame of a front-camera take through the retarget stage and writes the solve state per frame as CSV, with the shoulder jitter, inboard elbow and elbow pop counts in the log, the before and after of a front-camera solver or filter change
- `--pose-report <recording.jsonl> [frameIndex] [outDir]`: re-solves one frame of a front-camera take or a dump's `dump.jsonl` through the retarget stage under the take's own chain settings and reports the posed avatar against the landmarks (reprojection per joint, each arm's mapping and IK weight with its wrist goal, arm angles and depths, finger angles) with a compare image, the loop after a solver change or a chain edit
- `--replay-verify`: re-runs a recording and verifies every frame checksum
- `--retarget-golden <recording.jsonl>`: the live position retarget path against its frozen copy over a recording, bit for bit (a front-camera take is not compared and exits 1)
- `--replay-audio <recording.jsonl> [out.json] [--model loudness|mfcc|ovrlipsync] [--profile path] [--gain db] [--gate dbfs]`: re-runs the microphone mouth stage over a recording's audio sidecar on the live hop grid (under the recording's model unless `--model` names another) and reports the per-viseme difference against the recorded frames, the A/B for a model, profile, gain, or gate change; the JSON carries the `recorded` and `replayed` series, `model`, and `recordedModel` for `--render-mouth`
- `--replay-blink <recording.jsonl> [out.csv] [--defaults]`: runs the Blink stage over the face points a front-camera project's recording holds, with no model and no raw frames, and reports each output column's share of frames over a half, its runs, and the share a wink was held on; the CSV has a row per model frame with each eye's openness, baseline, floor, state, closure, held wink and difference, then the two outputs, the A/B for a change to the stage (`--defaults` runs the stage's own settings in place of the recorded project's)
- `--viseme-bench <clip.wav> [out.json] [--model loudness|mfcc|ovrlipsync] [--hop ms] [--window ms] [--lookahead frames] [--profile path] [--cutoff hz] [--beta b]`: runs a mouth model over a wav clip under the live rolling-window policy (defaults: `mfcc`, volume-only without a profile, the live hop, window, and lookahead) and reports the share of frames each viseme dominated, the chunked frames' drift from one whole-clip run, the per-run inference p50 and p95 against the hop, and the viseme weights as JSON (the `offline`, `chunked`, and `filtered` series, with `model`)
- `--render-mouth <file.vrm> <bench.json> [out.png] [tiles] [chunked|offline|filtered]`: renders a contact sheet of the avatar's face under a bench JSON's viseme frames through the scene renderer and the avatar's Auto face profile from a hidden window, tiles spread evenly over the clip and labelled with the frame index and the dominant viseme
- `--vrm-info`: prints what the loader reads from a VRM file and the derived skeleton
- `--test-imupair`: solves the transform between two rigidly coupled IMUs from a dump (categorized as a Tool despite the `--test-` name, since it takes a dump file argument rather than running standalone)

Python, no build needed:

- `python tools/finger_bias.py <dump.json> [cameraIndex]`: the hand model's bend on a straight finger (the front-camera retarget's open-hand bias) from a dump taken with the hands held up open, palms to the camera: per-joint medians per hand and pooled
- `tools/intrinsics_spike/`: the lens what-if scripts over recordings (header patching, raw-equivalent frames, the focal length estimators, the phone pattern probes), run from their own venv as its README sets out
- `tools/kalidokit_ab/`: Kalidokit's 3d sample page fed a take's front-camera frames, rendered beside `--render-front-camera` into a side-by-side video, run as its README sets out

---

## Token stats

The badges in `README.md` and the tables in `TOKEN_STATS.md` are rendered from `docs/ai-usage.json`, a committed ledger of per-session token counts:

```
python tools/token_stats.py            # scan local Claude Code transcripts, update the ledger, re-render
python tools/token_stats.py --render   # rewrite the ledger and the docs without scanning
python tools/token_stats.py --check    # verify the rendered files match the ledger
```

A session started from another checkout is claimed by adding its id to the ledger's `sessions` map with a `label` before the scan. `TOKEN_STATS.md` sets out the attribution and exclusion rules.
