# MikanTrack

<!-- AI_USAGE_BADGES:BEGIN -->
![AI tokens](https://img.shields.io/badge/AI_tokens-21M_out_%2F_5.6B_read-blueviolet) ![API-equiv. cost](https://img.shields.io/badge/API--equiv._cost-~$4.2k-green)
(cost is the API-equivalent at list prices, see [TOKEN_STATS.md](TOKEN_STATS.md))
<!-- AI_USAGE_BADGES:END -->

Standalone app for Windows and Linux for GPU hand and upper-body tracking
from one or more webcams, streaming the tracked hands, arms and head over OSC as the
[VMC protocol](https://protocol.vmc.info), for VRM avatars in Unreal Engine
(through VRM4U's VMC node) and other VMC receivers.

The `Mikan` prefix places this alongside sibling tools such as
[MikanXR](https://github.com/MikanXR/MikanXR), but MikanTrack is standalone
and does not require or talk to any of them at runtime.

Runs the Google MediaPipe hand models (palm detection + hand landmark) via
**ONNX Runtime with the DirectML execution provider** — real GPU inference on
any Windows GPU, no Bazel, no MediaPipe framework build. On Linux the models
run on an NVIDIA GPU through ONNX Runtime's CUDA provider when the setup
script was run with `--cuda`, and on its CPU provider otherwise. The two-stage
detector→landmark graph logic (SSD anchors, weighted NMS, rotated crops,
frame-to-frame ROI tracking) is implemented in C++, ported from the
[OpenCV Zoo](https://github.com/opencv/opencv_zoo) reference demos. Webcam
capture, calibration and app scaffolding are borrowed from
[MikanXR](https://github.com/MikanXR/MikanXR) (see `NOTICE.md`).

Body pose (measured elbows, shoulders, head pose) is an OPT-IN per-camera
stage: enable it on a camera that sees you upright (a person detector never
fires on top-down views, so overhead cameras leave it off). The landmark
model is RTMPose-m, which is top-down - this app supplies the person box and
each joint is scored independently, so joints outside the frame read as low
confidence rather than being invented.

Everything above the wrist is solved from 2D rays plus known body lengths,
never the pose model's own metric 3D (measured unusable per frame): the elbow
is the elbow ray against a forearm-length sphere around the FUSED wrist, the
shoulders take their depth from the calibrated shoulder width, and the head
takes its depth from the apparent ear separation. A calibrated wrist IMU still wins for the forearm
when present. Rigs with only overhead cameras measure no elbow or shoulder,
and the streamed arm degrades as described under [VMC output](#vmc-output).

## Features

- Webcam capture via Media Foundation (device/mode selection, hotplug,
  hardware-decode policy with vendor-MFT hang workarounds, NV12/YUY2 passthrough)
- Two-hand tracking as a parametric model: 6-DoF palm transform (solvePnP
  over the articulated metric hand) + per-finger bend angles — low-noise,
  scale-aware, EKF/IMU-fusion-ready
- **Multi-camera fusion**: add a second camera at a different angle (Device
  panel -> Add Camera), calibrate it against the same printed marker, and the
  visibility-weighted pose/angle blend rides through hand poses that defeat
  a single view (e.g. clapping edge-on to an overhead camera). Left/right is
  resolved at the fusion level (view-ray-aware world-space clustering + votes +
  a fixed "right hand toward -Y" spatial prior, guaranteed by the labelled
  calibration board), the two views continuously refine the hand scale by stereo
  triangulation, and a hand tracked by one camera but lost by another is
  projected into the lost camera's image to re-seed its search directly.
  Prefer 720p per camera and separate USB controllers for two streams.
- **Camera video hidden by default**: MikanTrack runs beside streaming
  software, so the camera views draw only the tracking overlay on a dark
  frame. A camera's video shows after its Show video button and a
  confirmation (with a hold-to-look pixelated preview), the choice is never
  saved, and the camera calibrations warn before they turn video on. The
  warnings name OBS or Streamlabs when one is running.
- **VRM avatar**: load a VRM 0.x or 1.0 avatar (Retarget stage, or File > Load Avatar) and see it
  toon-shaded in the 3D scene, posed from the tracked hands, elbows and head
  with the avatar's own proportions (reach scaled onto its arms, elbows from a
  two-bone solve hinted by the measured elbow, fingers on its own hand rig).
  The VMC stream then carries that avatar's bones. The Retarget stage's
  Mapping group and its chains fix a rig's bone mapping, trim its rest pose, place the
  elbow hints (draggable in the 3D scene) and tune the fingers, saved in a
  `<name>.mikanrig.json` beside the VRM.
- Live preview with landmark overlay; alternate 3D scene view rendering the
  forward-kinematics hand reconstruction (what the VMC finger bones are built from),
  camera frustums, marker grid, orbit camera
- **Body measurement wizard** (Body solver stage -> Measure My Body): the elbow,
  shoulder and head estimates rest on lengths that are NOT anatomical - they
  are distances between the pose model's own landmarks, which sit inside the
  real joints by an amount that varies per person and per model. Raise ONE hand
  beside your shoulder: that puts a metric wrist at roughly the depth of your
  torso, and the fused wrists (the only metric, world-anchored points, measured
  by the other cameras) become the ruler for the shoulder and head widths. A
  second step turns the head, which swings the nose's forward offset into the
  image where it can be measured. Only WIDTHS are measured; the upper arm is
  taken as a multiple of the shoulder width, because measuring it directly
  needs the arm straight and square to the camera - a pose that is hard to hold
  at a desk and reads 20% short when missed, which is enough to make the elbow
  bend the wrong way.
- **Charuco intrinsics calibration** wizard (full-board captures, with a
  tilted-sample quota so the focal length is actually observable)
- **Aruco extrinsics** wizard: one large printed aruco marker defines the
  tracking world - its center is the origin and it pins the axes (+X forward,
  +Y left, +Z up; the right hand is always toward -Y, a fixed convention the
  L/R hand assignment relies on). A charuco board was tried here and rejected:
  at desk working distances its small squares do not resolve enough corner
  detail to detect, while one large aruco square does. All cameras calibrate
  in one session against one placement, and the wizard validates the result by
  triangulating the marker corners across each camera pair and checking the
  reconstruction against the marker's known size (reprojection px, size error
  in mm, scale) - the numbers are saved with the config as a baseline. Hand
  scale is measured continuously by stereo triangulation while tracking runs,
  until calibrated hand skeletons supersede it.
- **Microphone mouth** (Microphone stage): with no phone face streaming, the
  voice drives the avatar's mouth from the microphone through uLipSync's
  method, scored against your own calibrated vowels at a fraction of a
  percent of a core. A VRM avatar with the vowel presets gets them straight
  from the visemes, and one with ARKit shapes gets the jaw and lip shape of
  each viseme. Pick the device and set the gate just above the room's noise
  floor (the meter turns green when it opens). Before calibration the jaw
  opens with the voice's volume alone. Calibrate records the five vowels
  and the room's silence through six three-second prompts, builds your
  profile, and sets the gate from the silence. Import loads a profile
  exported from uLipSync or VTube Studio instead. The stage shows the
  viseme weights live, and the Profile stage shows what they become on
  the loaded avatar. Under the built-in Auto face profile the phone's face
  takes the mouth back whenever it streams. A face profile authored in the
  Profile stage can mix them instead, for example the phone's
  eyes and brows with the voice's mouth. The Model combo switches between
  Simple Loudness (the jaw by volume alone), MFCC (uLipSync, the
  calibrated default above), and Oculus LipSync (Meta's engine; release
  builds include it, and a source build needs the Oculus Lipsync native
  SDK unpacked to `deps/OVRLipSyncNative`,
  [build.md](docs/reference/build.md)). Each model has its own Smoothing
  slider, and Oculus LipSync also exposes the engine's own smoothing.
- VMC protocol output (OSC 1.0 over UDP unicast, rate-limited)
- Localized UI (English and Japanese; machine-translated Japanese for now),
  switchable live from the main menu or the Settings panel
- Dear ImGui (docking) UI: every panel docks, floats, or tears out into its
  own window (drag its tab outside the main window, drag it back to redock),
  with the layout remembered in `imgui.ini` beside the exe and the View menu
  reopening a closed panel; per-project config persisted to
  `%USERPROFILE%/Documents/MikanTrack/<project>/project.json` (the last-project
  pointer lives in `%APPDATA%/MikanTrack/config.json`, on Linux in
  `~/.config/MikanTrack/config.json`)
- **Image quality diagnostics** (Capture stage): per-camera statistics of
  each hand's region in the exact image the model consumed - luminance,
  highlight/shadow clipping, contrast, hand-vs-background separation,
  sharpness, sensor noise, plus whole-frame flicker/auto-exposure-hunting
  detection. Landmark jitter is almost always a lighting or camera-settings
  problem; this readout names the knob (hover each metric for what to
  adjust). The **hold-still jitter test** (Diagnostics section) turns a few
  seconds of holding still into one mm number per hand, for A/B-ing exposure,
  gain, lighting and background changes.
- **Diagnostic dump (F9)**: writes the last few seconds of tracking/fusion
  history (per-camera hand states with image-quality statistics, fusion
  clusters and the L/R side-assignment scores), the live config and each
  camera's current frame (raw + annotated PNG) to
  `<project folder>/dumps/<timestamp>/` - hit it the moment
  tracking misbehaves and attach the folder to a bug report
- **Frame-loop hitch watchdog**: every camera is served by one vision thread,
  so any phase that overruns the frame budget drops frames on all of them at
  once and reads downstream as a camera or USB fault. Iterations over 50 ms are
  logged with a per-phase breakdown (capture/inference, IMU, fusion, OSC,
  diagnostics) and counted in the Performance panel. Device discovery, which used
  to block that thread for ~200 ms at a time, runs on its own worker.
- **Tracking recording + deterministic replay (F10 / Timeline panel)**:
  records every input to the post-inference stages (per-camera landmarks and
  timestamps - no video, ~1 MB/s) as JSONL under the project folder's
  `recordings/`, then re-runs the whole
  triangulation/fusion/estimation pipeline offline, verified bit-exact by
  per-frame checksums. The Timeline panel scrubs/steps/plays a recording in
  the 3D scene view, marks any divergent frames, and re-simulates the same
  incident with edited fusion parameters ("what-if") to judge a candidate
  fix against the recorded original. With the microphone mouth on, the
  recording also carries the microphone as a wav beside it, and
  `MikanTrack --replay-audio <file>` re-runs the mouth stage over it against
  the recorded mouth frames. Headless:
  `MikanTrack --replay-verify <file>` re-verifies a recording;
  `MikanTrack --replay-dump <file> <first> <last>` emits a frame range
  with regenerated fusion diagnostics for offline analysis. Starting a
  recording resets transient tracking state (brief blip); editing tracking
  settings mid-recording finalizes the file. Checksums only verify against
  the same build that recorded them.
- **Raw frame recording (opt-in, off by default)**: a landmark recording
  replays every stage after inference, so it cannot answer whether a
  different pose model would have done better - that model's input is gone.
  Ticking "Also record raw camera frames" in the Timeline panel additionally
  writes the exact images the models consumed as JPEGs beside the recording,
  which makes `MikanTrack --replay-bodypose <file> [camera] [backend]`
  a real measurement (per-joint scores, 2D jitter, box source, inference
  cost) rather than a live impression. **This is video of your room**, which
  is why it defaults off and is a local choice; it costs roughly 3-6 MB per
  second per camera, and frames are dropped rather than stalling tracking if
  the encoder falls behind.

## Documentation

Developer reference lives in [docs/reference/](docs/reference/):

- [architecture.md](docs/reference/architecture.md): module map, frame anatomy, threading, config
- [build.md](docs/reference/build.md) and [commands.md](docs/reference/commands.md): build system and command cheat sheet
- [conventions.md](docs/reference/conventions.md): coordinate spaces, frames, angle conventions
- [hand-tracking.md](docs/reference/hand-tracking.md) and [body-pose.md](docs/reference/body-pose.md): the tracking pipelines
- [calibration.md](docs/reference/calibration.md): the wizards and where results persist
- [imu.md](docs/reference/imu.md): the wrist IMU system
- [face.md](docs/reference/face.md): the iFacialMocap face stream, the face profiles and their expression language
- [audio.md](docs/reference/audio.md): the microphone mouth stage
- [avatar.md](docs/reference/avatar.md): the VRM avatar loader, rest skeleton, and MToon renderer
- [wire-protocol.md](docs/reference/wire-protocol.md): the OSC contract
- [debugging.md](docs/reference/debugging.md): dumps, record/replay, diagnostics
- [testing.md](docs/reference/testing.md): running the tests, what each verifies, coverage gaps

[docs/plan.md](docs/plan.md) is the living plan, [LEARNINGS.md](LEARNINGS.md) the experiment history, and [CLAUDE.md](CLAUDE.md) the guide for AI-assisted sessions.

## Installing a release

Each [release](https://github.com/MikanXR/MikanTrack/releases) has a Windows zip
and a Linux tarball, and from the first release cut with the macOS job, a macOS
zip.

On Windows, unpack `MikanTrack_<version>_Win64.zip` anywhere and run
`MikanTrack.exe` from the unpacked folder.

On macOS the release needs an Apple silicon Mac on macOS 14 or newer. Unzip
`MikanTrack_<version>_MacArm64.zip` and open `MikanTrack.app`. It is signed and
notarized, so it opens with no Gatekeeper override.

On Linux the release needs glibc 2.39 or newer (Ubuntu 24.04 or a distro on its
base, or a newer one). The tarball holds its files at its root, so unpack
`MikanTrack_<version>_Linux64.tar.gz` into a folder of its own and start the app
through the launcher there, which runs the app with that folder as its working
directory, where it finds its models:

```bash
mkdir MikanTrack
tar -xzf MikanTrack_<version>_Linux64.tar.gz -C MikanTrack
MikanTrack/mikantrack.sh
```

As unpacked, inference runs on the CPU. For an NVIDIA GPU with a driver that
supports CUDA 12, run the script the folder holds. It downloads ONNX Runtime's
CUDA provider from nuget.org and the CUDA and cuDNN libraries from NVIDIA's own
site (about 1.9 GB, under NVIDIA's license, which it leaves in
`nvidia-licenses/`), checks each download, and puts the libraries beside the
app, which uses them on its next start:

```bash
MikanTrack/fetch-nvidia.sh
```

The app runs on X11, or under XWayland in a Wayland session. To use Joy-Cons as
wrist IMUs, see the Joy-Con note under [Building](#building).

## Building

Windows 10/11, Visual Studio 2026 (CMake >= 4.2) or Visual Studio 2022 (CMake >= 3.22).

```bat
git clone <this repo>
cd MikanTrack
InitialSetup_x64.bat            :: downloads deps/ (SDL2, OpenCV, GLEW, ONNX Runtime, DirectML) + models/ (ONNX models, sample avatars)
GenerateProjectFiles_X64_VS2026.bat :: or GenerateProjectFiles_X64_VS2022.bat
cmake --build build --config Release
build\Release\MikanTrack.exe
```

Linux (Ubuntu 24.04 or a distro on its base), GCC 13, CMake >= 3.22, Ninja.

```bash
git clone <this repo>
cd MikanTrack
./InitialSetup.sh --apt              # installs the distro packages, builds SDL2 and OpenCV into deps/, fetches ONNX Runtime + models/
./InitialSetup.sh --cuda             # optional: ONNX Runtime's GPU package and the NVIDIA libraries, for inference on an NVIDIA GPU
tools/GenerateProjectFiles_Linux.sh
cmake --build build --parallel
cd build/bin && ./MikanTrack
```

Without `--cuda` the Linux build runs inference on the CPU.

To use Joy-Cons as wrist IMUs on Linux, pair them in the system's Bluetooth
settings. The app opens their raw HID nodes, which a udev rule must grant to
you. Steam's current rules do. Where no rule does, the IMU stage says the
controller is connected and you have no access to it: select the stage and
press Grant Access in its Inspector. The system asks for your password once,
the app installs its own rule, and the controller opens without a restart.

If that cannot run (no `pkexec`, or no password prompt in your session), the
Inspector shows the commands to run instead. From the source checkout, or from the
unpacked release folder, which holds the rule at the same path, they are:

```bash
sudo cp resources/linux/70-mikantrack-joycon.rules /etc/udev/rules.d/
sudo udevadm control --reload
sudo udevadm trigger --settle --subsystem-match=hidraw
```

`MikanTrack.exe --list-tests` lists every self-test and headless
diagnostic tool, grouped by whether it needs hardware or an input file. Each
one lives in its own file under `src/Tests` and registers itself, so adding a
test means adding a file. Run one by passing its flag (for example
`--test-fusion`); it logs to `<flag>.log` next to the exe and exits non-zero on
failure.

The code is under the MIT license ([LICENSE](./LICENSE)). The MikanXR name
and logo are not covered by the code's license. A build from this repository
uses a generic icon and splash image in their place.

## Projects

A tracking setup is a project: a folder under `%USERPROFILE%/Documents/MikanTrack/`
holding `project.json` plus that project's `recordings/` and `dumps/`. The app
starts at a menu (Resume / New Project / Load Project), so several setups (say
a dual-camera and a triple-camera rig) can coexist and be switched or shared
without disturbing each other. **New Project** runs a guided setup: pick the
tracking variant (two overhead cameras, with or without wrist Joy-Cons,
overhead pair + front camera, a single front camera that drives a VRM avatar
directly with no marker, or a single camera over the desk, the single-camera
variants needing the avatar loaded first), assign camera devices, print and
measure the calibration patterns, and the calibration wizards below run in the
right order; the single front camera ends with a neutral-pose capture instead.
Cancelling the guided setup (after a confirmation) deletes the new project again, and Resume returns to whatever
project came before it.
On first run an existing `%APPDATA%/MikanTrack/config.json` is migrated into a
`Default` project automatically (a `config.json.bak` is left beside it).

## Calibration workflow

1. **Intrinsics** (Calibration menu → Intrinsics Wizard): export the charuco
   board PNG, print at 100% scale (verify a square with a ruler), capture it
   from 12 poses. Target reprojection error < 0.5 px.
2. **Extrinsics** (requires intrinsics on every camera): export and print the
   origin aruco marker from the wizard, lay it flat where the tracking origin
   should be, oriented as labelled (the marker center becomes the world
   origin), and capture - every camera samples the one placement together.
   Review shows per-camera reprojection plus the cross-camera agreement
   metrics; accept saves all cameras atomically. Re-run the wizard if a camera
   or the marker moves. `--replay-extrinsics <recording> <config.json>`
   A/Bs a new calibration against a recorded session offline.

Both wizards show live camera video while they run and warn before they
start. Camera video is hidden otherwise.

Without calibration the app still tracks and streams, but only image-space
data is meaningful (no metric 3D / world space).

## VMC output

MikanTrack streams the [VMC protocol](https://protocol.vmc.info): OSC 1.0
bundles over UDP unicast, default target `127.0.0.1:39539` (VMC's
conventional port; **VMC stream stage -> Target IP / Port**). It was developed
against [VMC4UE](https://github.com/HAL9HARUKU/VMC4UE). In Unreal Engine the
consumer is [VRM4U](https://github.com/ruyo/VRM4U)'s VMC node
(`AnimNode_VrmVMC`): point it at the configured port and it drives the VRM's
skeleton directly.

Hands are tracked as a PARAMETRIC model (palm transform + finger bend
angles) rather than raw landmarks: angles come from the network's local
articulation (its most reliable output) and are depth-noise-free, and
poses/angles fuse cleanly across cameras where landmark blending distorted
bones. The retarget turns that model, the solved elbows and shoulders, and
the head into parent-relative bones.

| Address | Types | Meaning |
|---|---|---|
| `/VMC/Ext/OK` | `iiii` | loaded, calibration state, calibration mode, tracking status |
| `/VMC/Ext/T` | `f` | seconds since the socket opened |
| `/VMC/Ext/Root/Pos` | `sfffffff` | `"root"` + identity; the avatar keeps whatever root it has |
| `/VMC/Ext/Bone/Pos` | `sfffffff` | bone name + local position xyz (m) + rotation xyzw, Unity convention |
| `/VMC/Ext/Blend/Val` | `sf` | blendshape name + value 0..1, one per face profile target, while the phone face stream is live or the microphone mouth is on |
| `/VMC/Ext/Blend/Apply` | (none) | after the last blendshape value |
| `/VMC/Ext/VRM` | `sss` | loaded avatar's local file path, title, SHA-256 of the file (once a second) |

With the face stream on (Phone stage, under Face and mouth), the blendshapes go out
under the names the avatar's face profile targets, and the phone's head rotation
drives the `Head` bone. The built-in Auto profile sends the loaded avatar's own
expression names, or the 52 ARKit names with no avatar loaded. The
Profile stage authors other profiles (see
[face.md](docs/reference/face.md)).

Bones streamed, using Unity's `HumanBodyBones` names: `Head`, `Spine`,
`Chest`, `UpperChest`, `Neck`, both `Shoulder`/`UpperArm`/`LowerArm`/`Hand`,
and all 30 finger bones. The torso and neck bones go out only when the front-camera
retarget places them (a lean); the position retarget never does. A bone not
sent stays at the receiver's rest pose, and legs, eyes and jaw are never
streamed.

**Identity means the avatar's rest pose.** Streamed rotations are
parent-relative and measured against a VRM-style rest: a T-pose with the palms
facing down, all humanoid bones at identity local rotation. Finger rest
directions are not assumed: they come from the hand skeleton's
`neutralDirInPalm`, so a hand at zero finger angles emits identity finger
rotations whatever the avatar's own finger authoring.

**The avatar takes the measured bone lengths.** A VMC receiver replaces both
the rotation and the translation of every bone it is sent, so each one carries
a real offset: shoulder width, upper arm and forearm from the Body panel, and
the finger offsets from the calibrated hand skeleton. The one length nothing
here measures is neck-to-head, which is the **Head offset** slider (raise it if
the head sinks into the shoulders). With a VRM loaded in the Retarget stage the
bones carry that avatar's own proportions instead.

**Bones degrade one at a time.** VMC carries no confidence, so an unmeasured
joint is expressed by which bones arrive. Without body pose there is no
shoulder, so the clavicle and upper arm are simply not streamed and the hand
still arrives correctly oriented. With no measured elbow the upper arm aims
straight at the wrist and the forearm takes the hand's orientation. Positions
are in the marker-anchored world frame, so before extrinsics calibration no
hand bones are streamed at all.

**Confidence and loss.** Hand confidence is `presence x stability`, where
stability is measured from the observed palm jitter (the constant-velocity
residual) rather than taken from the network. MediaPipe's own presence score
answers "is a hand here" and stays near 1.0 on a badly conditioned edge-on
view whose depth swings by centimeters, so it is not usable as a trust signal
on its own. Fusion weights each camera by `confidence x how face-on the palm
is`, so a camera with a poor view of a hand stops polluting the fused pose.
Set **Delivery rules stage -> Min confidence** to treat a hand below a threshold as lost.
A lost hand keeps streaming its last good pose for the **Dropout hold**
(default 250 ms), which bridges brief losses. Past the hold its bones keep
streaming frozen. Choosing Release instead stops the messages, which returns
that arm to the avatar's rest T-pose. Both are per arm, under the Retarget
stage's arm chains (**Dropout hold** and **Then**). Tune the
threshold with the live per-camera confidence table in the Inspector (select
the Fusion stage, Diagnostics).

**Palm frame and finger angles.** The Source pose stage shows what the solver
measures for each hand, the inputs the bones are built from. The palm frame
(Ultraleap-compatible) has its origin at the palm center (midway wrist to
middle knuckle), **+X toward the fingers**, **+Z out of the palmar surface**,
+Y completing right-handed. Angles are shown in degrees:

- **Zero = the rest pose.** Forward kinematics starts from the per-finger
  `neutralDirInPalm` (the flat-hand default: four fingers parallel to palm
  +X, thumb along its own metacarpal). **Fusion stage -> Calibrate
  Hands...** in the Inspector measures your bone lengths and then captures your rest pose (in
  that order, since measured bones move the thumb's angle zero), so your rest
  pose reads zeros on all four angles and streams as the avatar's rest hand.
  Without the capture a hand hovering over a keyboard reports 20-50 degrees of
  knuckle flexion, which is *correct* but rarely what an avatar wants as its
  rest.

  The capture needs **both hands seen by two cameras**: the zero reference
  is taken from the stereo-triangulated angles, because MediaPipe's model
  landmarks are view-dependent (two cameras watching the same physical hand
  disagree about its articulation by tens of degrees) and a single camera's
  reading would bake that camera's bias into the zero.
- **`lateral`** rotates about palm **+Z, positive counter-clockwise**, i.e.
  toward palm **+Y = cross(palmZ, palmX)**. Purely geometric and identical
  for both hands (the palm frame carries the chirality), so on a right hand
  positive splays toward the pinky and on a left hand toward the thumb.
- **`proximal`** is positive **curling toward the palm** (the +Z side).
- **`intermediate` and `distal` are relative to their PARENT BONE**, not to
  the palm: `intermediate` is the middle bone's bend from the proximal bone,
  `distal` the tip bone's bend from the intermediate bone. Zero means
  collinear with the parent. They chain, so an evenly curling finger reads
  three similar values.

**Skeleton/bone lengths** come from MediaPipe's metric hand model scaled by
the calibrated hand scale, or from the hand bone calibration when it has run.

**A frame is several datagrams.** 39 bone messages come to about 3.4 KB, which
is split into complete bundles of at most 1400 bytes each (3 datagrams for a
fully tracked frame). This is not an optimization: a single oversized datagram
does not reach common VMC receivers at all. It exceeds a 1500-byte ethernet
MTU, so it relies on IP fragmentation where one lost fragment costs the whole
bundle, and tools built on
[Rug.Osc](https://www.nuget.org/packages/Rug.Osc) (among them
[VMCProtocolMonitor](https://github.com/gpsnmeajp/VMCProtocolMonitor))
allocate a **2048-byte** receive buffer by default, which a 3.4 KB bundle
cannot fit. Each datagram carries its own `#bundle` header because UDP does
not reassemble at the OSC layer.

**Troubleshooting a receiver that sees nothing:** only one process at a time
gets a unicast UDP port on Windows. A generic OSC monitor left running on
39539 will take the packets and the avatar tool will sit silent, so close the
monitor before testing the real receiver.

## Notes

- The overlay HUD shows the active execution provider: green `DirectML` (Windows)
  or `CUDA` (Linux) = GPU inference; yellow `CPU` = fallback (forceable with `"onnxEp": "cpu"` in config).
- MediaPipe's handedness assumes a mirrored selfie view; the **Flip handedness**
  toggle (default on) corrects for a normal non-mirrored camera. Verify on your
  rig and flip if L/R are swapped. A front-camera project checks this
  against the body model: the guided setup switches the toggle itself, and the
  Front-camera solver stage warns when the hands are swapped.
- Depth accuracy from a single camera is in the ±2 cm class; it depends on a
  good intrinsics calibration and an accurate hand-scale measurement.
