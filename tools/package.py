#!/usr/bin/env python3
"""Assemble the MikanTrack release files from a built tree.

    python tools/package.py --build-dir build/Release           on Windows
    python tools/package.py --build-dir build-release/bin --cuda    on Linux
    python3 tools/package.py --build-dir build/bin                  on macOS

On Windows it writes dist/MikanTrack_<version>_Win64.zip. On Linux it writes
dist/MikanTrack_<version>_Linux64.tar.gz. On macOS it writes
dist/MikanTrack_<version>_MacArm64.zip. With --cuda the tarball is the one a
release ships, from a tree set up with InitialSetup.sh --cuda: it also holds
fetch-nvidia.sh and nvidia-runtime.txt, MikanCommon's script and list, which
fetch ONNX Runtime's CUDA provider library and the NVIDIA libraries it loads
into the folder they are run from. The tarball itself holds none of those
libraries. <version> is the VERSION of the project() call in CMakeLists.txt.
The platform is the one the script runs on unless --platform names it.

The Windows zip is flat: MikanTrack.exe and everything it needs at run time sit
at the zip root, so the extracted folder runs as it is, with that folder as the
working directory. The Linux tarball is flat the same way, with a launcher script
beside the binary that makes the folder it was unpacked into the working directory.
It is unpacked into a folder of its own, as tar makes none.

The macOS zip holds MikanTrack.app, assembled anew from the built bundle: the
binary, the libraries it links under Contents/Frameworks, and the models and
resources under Contents/Resources. The bundle is signed ad hoc unless
MIKAN_CODESIGN_IDENTITY names a Developer ID Application identity in the
keychain, which signs it with the hardened runtime for a release. --notarize
then sends it to Apple's notary service and staples the ticket before the zip
is made, with the App Store Connect API key named by MIKAN_NOTARY_KEY (the path
of its .p8 file), MIKAN_NOTARY_KEY_ID and MIKAN_NOTARY_ISSUER_ID.

The contents are an allowlist, not a copy of the build folder. A working build
folder also holds logs, imgui.ini, generated calibration images, and models
that only the measurement tools load, none of which ship.

  from the build folder   the exe and the DLLs the post-build step copied, the
                          Linux binary, or the binary, Info.plist and icon of
                          the macOS bundle
  from models/            the models the app loads at run time, and the avatars
  from resources/         the files git tracks there
  from Visual Studio      the VC++ runtime DLLs, so no redistributable install
                          is needed on the target machine
  from the build machine  on Linux, every shared library the binary links that
                          is not part of the base system, with its license
  from deps/              on macOS, every library the binary links that is not
                          the system's, with its license
  from the repo root      NOTICE.md

The release workflow runs this script, and so does a release cut by hand.
"""

import argparse
import fnmatch
import glob
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# Copied next to the exe by the post-build step.
REQUIRED_BINARIES = [
    "MikanTrack.exe",
    "SDL2.dll",
    "glew32.dll",
    "onnxruntime.dll",
    "DirectML.dll",
    "opencv_world4100.dll",
]

# Present only in a build made with the Oculus Lipsync SDK under deps/.
OPTIONAL_BINARIES = ["OVRLipSync.dll"]

# The models the app itself loads. The setup scripts fetch exactly these.
MODELS = [
    "palm_detection.onnx",
    "hand_landmark.onnx",
    "person_detection.onnx",
    "rtmpose_body.onnx",
    "rtmw3d_wholebody.onnx",
    "avatars/fem_vroid.vrm",
    "avatars/masc_vroid.vrm",
]

ROOT_FILES = ["NOTICE.md"]

LINUX_BINARY = "MikanTrack"
LINUX_LAUNCHER = ROOT / "tools" / "linux" / "mikantrack.sh"
ONNXRUNTIME_DIR = ROOT / "deps" / "onnxruntime"
ONNXRUNTIME_LIB_DIR = ONNXRUNTIME_DIR / "runtimes" / "linux-x64" / "native"

# Libraries the host supplies, by the name the loader asks for. They are left out of the
# tarball, and what they link in turn is the host's as well.
LINUX_BASE_SYSTEM = {
    # glibc and the compiler runtimes
    "ld-linux-x86-64.so.2",
    "libc.so.6",
    "libm.so.6",
    "libdl.so.2",
    "libpthread.so.0",
    "librt.so.1",
    "libstdc++.so.6",
    "libgcc_s.so.1",
    # zlib and zstd, which the package manager itself and Mesa's GL link
    "libz.so.1",
    "libzstd.so.1",
    # GL through the vendor-neutral dispatch the driver plugs into
    "libGL.so.1",
    "libGLX.so.0",
    "libOpenGL.so.0",
    "libEGL.so.1",
    "libGLdispatch.so.0",
    # The display, input and sound stack SDL2 loads at run time: X11, Wayland, the kernel's
    # graphics buffers, and the sound servers
    "libX11.so.6",
    "libXext.so.6",
    "libXcursor.so.1",
    "libXi.so.6",
    "libXfixes.so.3",
    "libXrandr.so.2",
    "libXss.so.1",
    "libxkbcommon.so.0",
    "libwayland-client.so.0",
    "libwayland-cursor.so.0",
    "libwayland-egl.so.1",
    "libdecor-0.so.0",
    "libdrm.so.2",
    "libgbm.so.1",
    "libasound.so.2",
    "libpulse.so.0",
}

# Libraries the base tarball carries beside the binary, by the name the loader asks for,
# each with where its license text comes from: the distro package that installed it, or
# a license group below.
LINUX_BUNDLED_LIBRARIES = {
    "libSDL2-2.0.so.0": "sdl2",
    "libGLEW.so.2.2": "package",
    "libjpeg.so.62": "package",
    "libpng16.so.16": "package",
    "libcrypto.so.3": "package",
    "libopencv_core.so.410": "opencv",
    "libopencv_imgproc.so.410": "opencv",
    "libopencv_imgcodecs.so.410": "opencv",
    "libopencv_calib3d.so.410": "opencv",
    "libopencv_features2d.so.410": "opencv",
    "libopencv_flann.so.410": "opencv",
    "libopencv_objdetect.so.410": "opencv",
    "libonnxruntime.so.1": "onnxruntime",
}

# What a tree set up for CUDA adds to the tarball. ONNX Runtime loads its CUDA provider
# through the small bridge library, from its own folder by name, so the bridge ships with
# the runtime. The provider library and the NVIDIA libraries it loads do not ship: the
# script fetches them, from the list, into the folder the two are run from.
LINUX_CUDA_PROVIDER = "libonnxruntime_providers_cuda.so"
LINUX_CUDA_BRIDGE = "libonnxruntime_providers_shared.so"
NVIDIA_RUNTIME_DIR = ROOT / "deps" / "nvidia-runtime"
NVIDIA_FETCH_SCRIPT = "fetch-nvidia.sh"
# The list under the name the script looks for beside itself
NVIDIA_RUNTIME_LIST = "nvidia-runtime.txt"

# What the tarball never holds, by name pattern: the provider library and NVIDIA's own
NVIDIA_FETCHED_PATTERNS = [LINUX_CUDA_PROVIDER, "libcu*.so*", "libnv*.so*"]

MAC_APP = "MikanTrack.app"
MAC_BINARY = "MikanTrack"
MAC_ICON = "MikanTrack.icns"
MAC_ENTITLEMENTS = ROOT / "src" / "mac" / "MikanTrack.entitlements"

# Where the system's own libraries and frameworks are. A library linked from anywhere else
# has to be in the bundle.
MAC_SYSTEM_PREFIXES = ("/System/Library/", "/usr/lib/")

# Libraries the bundle carries under Contents/Frameworks, by the name the loader asks for
# after @rpath/, each with its license group below.
MAC_BUNDLED_LIBRARIES = {
    "libSDL2-2.0.0.dylib": "sdl2",
    "libGLEW.2.2.dylib": "glew",
    "libopencv_core.410.dylib": "opencv",
    "libopencv_imgproc.410.dylib": "opencv",
    "libopencv_imgcodecs.410.dylib": "opencv",
    "libopencv_calib3d.410.dylib": "opencv",
    "libopencv_features2d.410.dylib": "opencv",
    "libopencv_flann.410.dylib": "opencv",
    "libopencv_objdetect.410.dylib": "opencv",
    "libonnxruntime.1.dylib": "onnxruntime",
}

# License texts per group, from under the repo root, into licenses/<group>/ in the tarball
# or in the bundle's Contents/Resources
LICENSE_GROUPS = {
    "glew": ["deps/glew/LICENSE.txt"],
    "onnxruntime": ["deps/onnxruntime/LICENSE", "deps/onnxruntime/ThirdPartyNotices.txt"],
    "opencv": ["deps/opencv/share/licenses/opencv4"],
    "sdl2": ["deps/sdl2/share/licenses/SDL2"],
}


def fail(message):
    print(f"package.py: {message}", file=sys.stderr)
    sys.exit(1)


def pinned_mikancommon_commit():
    """The MikanCommon commit the build compiles, from its FetchContent pin."""
    text = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    match = re.search(r'MikanXR/MikanCommon"\s+GIT_TAG\s+"([0-9a-f]{40})"', text)
    if not match:
        fail("no MikanCommon commit is pinned in CMakeLists.txt")
    return match.group(1)


def copy_nvidia_fetch(stage):
    """The bridge library, and MikanCommon's fetch script and list as InitialSetup.sh
    --cuda left them, which must be the ones of the commit the build compiles."""
    if not (ONNXRUNTIME_LIB_DIR / LINUX_CUDA_PROVIDER).is_file():
        fail(f"missing {ONNXRUNTIME_LIB_DIR / LINUX_CUDA_PROVIDER}: --cuda needs a tree set "
             "up with InitialSetup.sh --cuda")
    stamp = NVIDIA_RUNTIME_DIR / "COMMIT"
    fetched = stamp.read_text(encoding="utf-8").strip() if stamp.is_file() else "none"
    pinned = pinned_mikancommon_commit()
    if fetched != pinned:
        fail(f"{NVIDIA_RUNTIME_DIR} is from MikanCommon {fetched} and CMakeLists.txt pins "
             f"{pinned}. Run InitialSetup.sh --cuda again.")

    copy_into(stage, ONNXRUNTIME_LIB_DIR / LINUX_CUDA_BRIDGE, LINUX_CUDA_BRIDGE)
    copy_into(stage, NVIDIA_RUNTIME_DIR / NVIDIA_FETCH_SCRIPT, NVIDIA_FETCH_SCRIPT)
    copy_into(stage, NVIDIA_RUNTIME_DIR / "runtime.txt", NVIDIA_RUNTIME_LIST)
    (stage / NVIDIA_FETCH_SCRIPT).chmod(0o755)


def read_version():
    text = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    match = re.search(r"project\(\s*MikanTrack\s+VERSION\s+([0-9]+(?:\.[0-9]+)*)", text)
    if not match:
        fail("no project(MikanTrack VERSION ...) in CMakeLists.txt")
    return match.group(1)


def tracy_enabled(build_dir):
    """True when the tree the build folder belongs to was configured with Tracy."""
    for candidate in (build_dir, build_dir.parent):
        cache = candidate / "CMakeCache.txt"
        if cache.is_file():
            text = cache.read_text(encoding="utf-8", errors="replace")
            return re.search(r"^MIKANTRACK_TRACY:BOOL=(ON|TRUE|1)\s*$", text, re.M | re.I) is not None
    return False


def find_vc_runtime_dir():
    """The newest x64 Microsoft.VC*.CRT folder of the installed Visual Studio."""
    candidates = []
    redist = os.environ.get("VCToolsRedistDir")
    if redist:
        candidates += glob.glob(os.path.join(redist, "x64", "Microsoft.VC*.CRT"))
    if not candidates:
        vswhere = Path(os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)")) \
            / "Microsoft Visual Studio" / "Installer" / "vswhere.exe"
        if vswhere.is_file():
            result = subprocess.run(
                [str(vswhere), "-latest", "-products", "*", "-property", "installationPath"],
                capture_output=True, text=True, check=False)
            install = result.stdout.strip().splitlines()
            if install:
                candidates += glob.glob(os.path.join(
                    install[0], "VC", "Redist", "MSVC", "[0-9]*", "x64", "Microsoft.VC*.CRT"))
    if not candidates:
        return None

    def version_key(path):
        version = Path(path).parent.parent.name
        return tuple(int(part) for part in version.split(".") if part.isdigit())

    return Path(max(candidates, key=version_key))


def tracked_resources(resource_list):
    """The files under resources/ to ship: what git tracks there, or the list a file names,
    for a copy of the tree that is not a git checkout."""
    if resource_list:
        lines = Path(resource_list).read_text(encoding="utf-8").splitlines()
        files = [line.strip() for line in lines if line.strip()]
        outside = [name for name in files if not name.startswith("resources/")]
        if outside:
            fail(f"{resource_list} names files outside resources/: {outside[0]}")
    else:
        result = subprocess.run(
            ["git", "-C", str(ROOT), "ls-files", "-z", "resources"],
            capture_output=True, check=False)
        if result.returncode != 0:
            fail("git ls-files resources failed: " + result.stderr.decode(errors="replace").strip())
        files = [name for name in result.stdout.decode("utf-8").split("\0") if name]
    if not files:
        fail("no files under resources/ to package")
    return files


def copy_into(stage, source, relative):
    if not source.is_file():
        fail(f"missing {source}")
    target = stage / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, target)


def copy_common_files(stage, resource_list):
    """The models, the resources and the root files, which both platforms ship alike."""
    for model in MODELS:
        copy_into(stage, ROOT / "models" / model, Path("models") / model)
    for resource in tracked_resources(resource_list):
        copy_into(stage, ROOT / resource, resource)
    for root_file in ROOT_FILES:
        copy_into(stage, ROOT / root_file, root_file)


def new_stage(path):
    if path.exists():
        shutil.rmtree(path)
    path.mkdir(parents=True)
    return path


# ---------------------------------------------------------------- Windows

def package_windows(args, version, build_dir, out_dir):
    name = f"MikanTrack_{version}_Win64"
    stage = new_stage(out_dir / name)

    for binary in REQUIRED_BINARIES:
        copy_into(stage, build_dir / binary, binary)
    for binary in OPTIONAL_BINARIES:
        if (build_dir / binary).is_file():
            copy_into(stage, build_dir / binary, binary)
            print(f"included optional {binary}")
        elif args.require_ovrlipsync:
            fail(f"{binary} is not in {build_dir}: the build was configured without the "
                 "Oculus Lipsync SDK under deps/OVRLipSyncNative")
        else:
            print(f"optional {binary} is not in the build: left out")

    copy_common_files(stage, args.resource_list)

    if not args.no_vc_runtime:
        runtime_dir = find_vc_runtime_dir()
        if runtime_dir is None:
            fail("no VC++ runtime folder found (VCToolsRedistDir or vswhere). "
                 "Pass --no-vc-runtime to package without it.")
        runtime_dlls = sorted(runtime_dir.glob("*.dll"))
        if not runtime_dlls:
            fail(f"no DLLs in {runtime_dir}")
        for dll in runtime_dlls:
            copy_into(stage, dll, dll.name)
        print(f"included {len(runtime_dlls)} VC++ runtime DLLs from {runtime_dir}")

    zip_path = out_dir / f"{name}.zip"
    if zip_path.exists():
        zip_path.unlink()
    files = sorted(path for path in stage.rglob("*") if path.is_file())
    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as archive:
        for path in files:
            archive.write(path, path.relative_to(stage).as_posix())

    with zipfile.ZipFile(zip_path) as archive:
        names = archive.namelist()
        if "MikanTrack.exe" not in names:
            fail("MikanTrack.exe is not at the zip root")
        if archive.testzip() is not None:
            fail("the zip failed its CRC check")

    shutil.rmtree(stage)
    size_mb = zip_path.stat().st_size / (1024 * 1024)
    print(f"wrote {zip_path} ({len(names)} files, {size_mb:.1f} MB)")


# ---------------------------------------------------------------- Linux

def run_tool(command, env=None):
    """stdout of a tool, in the C locale so its output reads the same on every machine."""
    tool_env = dict(os.environ if env is None else env)
    tool_env["LC_ALL"] = "C"
    try:
        result = subprocess.run(command, capture_output=True, text=True, check=False, env=tool_env)
    except FileNotFoundError:
        fail(f"{command[0]} is not installed")
    if result.returncode != 0:
        fail(f"{' '.join(str(part) for part in command)} failed: {result.stderr.strip()}")
    return result.stdout


def read_dynamic_section(path):
    """The libraries an ELF file names as NEEDED, its run path or None when it has none, and
    the kind of entry the run path is in (RPATH or RUNPATH)."""
    needed = []
    run_path = None
    run_path_kind = None
    for line in run_tool(["readelf", "-d", "--wide", str(path)]).splitlines():
        match = re.search(r"\((NEEDED|RUNPATH|RPATH)\)\s+.*\[(.*)\]", line)
        if not match:
            continue
        if match.group(1) == "NEEDED":
            needed.append(match.group(2))
        else:
            run_path = match.group(2)
            run_path_kind = match.group(1)
    return needed, run_path, run_path_kind


def resolve_with_ldd(path, library_dir=None):
    """The path the loader resolves each library of an ELF file's closure to, or None for one
    it cannot find. library_dir is searched first, as the app's loading does for a library
    with no run path of its own."""
    env = dict(os.environ)
    if library_dir is not None:
        env["LD_LIBRARY_PATH"] = str(library_dir)
    resolved = {}
    for line in run_tool(["ldd", str(path)], env).splitlines():
        match = re.match(r"\s*(\S+)\s+=>\s+(not found|\S+)", line)
        if match:
            resolved[match.group(1)] = None if match.group(2) == "not found" else Path(match.group(2))
    return resolved


def gather_libraries(roots, bundled, library_dir=None):
    """Walks the NEEDED entries from the root files. Each library is base system, where the
    walk stops, or one of the bundled names, which is resolved and walked in turn. Anything
    else fails the packaging with its name."""
    found = {}
    pending = list(roots)
    while pending:
        path = pending.pop()
        needed, _, _ = read_dynamic_section(path)
        resolved = None
        for library in needed:
            if library in LINUX_BASE_SYSTEM or library in found:
                continue
            if library not in bundled:
                fail(f"{path.name} links {library}, which is neither base system nor in the bundle "
                     "list. Add it to LINUX_BUNDLED_LIBRARIES or LINUX_BASE_SYSTEM in tools/package.py.")
            if resolved is None:
                resolved = resolve_with_ldd(path, library_dir)
            source = resolved.get(library)
            if source is None:
                fail(f"{library}, linked by {path.name}, is not found on this machine")
            found[library] = source.resolve()
            pending.append(found[library])
    return found


def set_origin_run_paths(files):
    """Sets the run path of each file to $ORIGIN alone. CMake rewrites it in place, which
    needs no patchelf, and works on a file that already has a run path entry."""
    with tempfile.TemporaryDirectory() as scratch:
        script = Path(scratch) / "set_run_paths.cmake"
        script.write_text("".join(
            f'file(RPATH_SET FILE "{path.as_posix()}" NEW_RPATH "$ORIGIN")\n' for path in files),
            encoding="utf-8")
        run_tool(["cmake", "-P", str(script)])


def fix_run_paths(stage, binary_names):
    """Gives every file that names a run path $ORIGIN in its place, so the binary and the
    bundled libraries find each other and nothing points into the build machine.

    A run path cannot be added to a file that has none, so a library without one is left as
    it is. The binary's run path is a DT_RPATH, which the loader applies to the dependencies
    of every library that carries no run path of its own, so such a library finds the
    bundled libraries it links beside the binary."""
    rewrite = []
    report = []
    for name in binary_names:
        path = stage / name
        needed, run_path, run_path_kind = read_dynamic_section(path)
        if name == LINUX_BINARY and run_path_kind != "RPATH":
            fail(f"{name} carries its run path as {run_path_kind}, where the libraries without a "
                 "run path of their own need it as RPATH (link with --disable-new-dtags)")
        if run_path is None:
            linked_bundled = [library for library in needed if library not in LINUX_BASE_SYSTEM]
            reason = ("its bundled dependencies through the binary's run path" if linked_bundled
                      else "links base system only")
            report.append(f"  {name}: no run path, {reason}")
        elif run_path == "$ORIGIN":
            report.append(f"  {name}: {run_path_kind} $ORIGIN already")
        else:
            rewrite.append(path)
            report.append(f"  {name}: {run_path_kind} {run_path} -> $ORIGIN")
    if rewrite:
        set_origin_run_paths(rewrite)
    for path in rewrite:
        _, run_path, _ = read_dynamic_section(path)
        if run_path != "$ORIGIN":
            fail(f"{path.name} has the run path {run_path} after the rewrite")
    print("run paths:")
    for line in report:
        print(line)


def package_of(path):
    """The distro package that installed a file."""
    output = run_tool(["dpkg", "-S", str(path)])
    return output.split(":", 1)[0].strip()


def copy_licenses(stage, sources, group_of):
    """The license text of each bundled library into licenses/: the copyright file of the
    distro package for one taken from the system, the group's texts for the others."""
    groups = set()
    for library, source in sources.items():
        group = group_of[library]
        if group != "package":
            groups.add(group)
            continue
        package = package_of(source)
        copy_into(stage, Path("/usr/share/doc") / package / "copyright",
                  Path("licenses") / package / "copyright")
    copy_license_groups(stage, groups)


def copy_license_groups(stage, groups):
    """The texts of each license group into licenses/<group>/ under the stage."""
    for group in sorted(groups):
        for entry in LICENSE_GROUPS[group]:
            path = ROOT / entry
            if path.is_dir():
                texts = sorted(child for child in path.iterdir() if child.is_file())
                if not texts:
                    fail(f"no license texts in {path}")
                for text in texts:
                    copy_into(stage, text, Path("licenses") / group / text.name)
            else:
                copy_into(stage, path, Path("licenses") / group / path.name)


def write_tarball(stage, tar_path):
    """Writes what the stage holds at the root of the archive, owned by root, with the
    folders and the executables readable and runnable by all and the other files readable
    by all."""

    def normalize(info):
        info.uid = info.gid = 0
        info.uname = info.gname = "root"
        info.mode = 0o755 if info.isdir() or info.mode & 0o111 else 0o644
        return info

    if tar_path.exists():
        tar_path.unlink()
    with tarfile.open(tar_path, "w:gz", compresslevel=9) as archive:
        for entry in sorted(stage.iterdir()):
            archive.add(entry, arcname=entry.name, filter=normalize)


def check_tarball(tar_path, executables):
    with tarfile.open(tar_path) as archive:
        members = {member.name: member for member in archive.getmembers()}
    for executable in executables:
        member = members.get(executable)
        if member is None or not member.isfile():
            fail(f"{executable} is not at the root of {tar_path.name}")
        if member.mode & 0o111 != 0o111:
            fail(f"{executable} is not executable in {tar_path.name}")
    return sum(1 for member in members.values() if member.isfile())


def package_linux(args, version, build_dir, out_dir):
    name = f"MikanTrack_{version}_Linux64"
    binary = build_dir / LINUX_BINARY
    if not binary.is_file():
        fail(f"missing {binary}")

    libraries = gather_libraries([binary], LINUX_BUNDLED_LIBRARIES)
    unlinked = sorted(set(LINUX_BUNDLED_LIBRARIES) - set(libraries))
    if unlinked:
        fail(f"{unlinked[0]} is in the bundle list and the binary no longer links it. "
             "Remove it from LINUX_BUNDLED_LIBRARIES in tools/package.py.")

    stage = new_stage(out_dir / name)
    copy_into(stage, binary, LINUX_BINARY)
    copy_into(stage, LINUX_LAUNCHER, LINUX_LAUNCHER.name)
    (stage / LINUX_BINARY).chmod(0o755)
    (stage / LINUX_LAUNCHER.name).chmod(0o755)
    for library, source in sorted(libraries.items()):
        copy_into(stage, source, library)
    fix_run_paths(stage, [LINUX_BINARY] + sorted(libraries))
    copy_licenses(stage, libraries, LINUX_BUNDLED_LIBRARIES)
    copy_common_files(stage, args.resource_list)
    print(f"bundled {len(libraries)} libraries: {', '.join(sorted(libraries))}")

    executables = [LINUX_BINARY, LINUX_LAUNCHER.name]
    if args.cuda:
        copy_nvidia_fetch(stage)
        executables.append(NVIDIA_FETCH_SCRIPT)
        print(f"cuda: {LINUX_CUDA_BRIDGE}, {NVIDIA_FETCH_SCRIPT} and {NVIDIA_RUNTIME_LIST}")

    for entry in sorted(stage.iterdir()):
        if any(fnmatch.fnmatch(entry.name, pattern) for pattern in NVIDIA_FETCHED_PATTERNS):
            fail(f"{entry.name} is in the tarball, and it is a library the fetch script brings")

    tar_path = out_dir / f"{name}.tar.gz"
    write_tarball(stage, tar_path)
    shutil.rmtree(stage)
    file_count = check_tarball(tar_path, executables)
    print(f"wrote {tar_path} ({file_count} files, {tar_path.stat().st_size / (1024 * 1024):.1f} MB)")


# ---------------------------------------------------------------- macOS

def read_macho(path):
    """What a Mach-O file links, by the install names it asks the loader for, and the run
    paths it carries. A library's own install name is left out of the first list."""
    own_name = None
    lines = run_tool(["otool", "-D", str(path)]).splitlines()
    if len(lines) > 1:
        own_name = lines[1].strip()
    linked = []
    for line in run_tool(["otool", "-L", str(path)]).splitlines()[1:]:
        match = re.match(r"\s+(\S+) \(compatibility version", line)
        if match and match.group(1) != own_name:
            linked.append(match.group(1))
    run_paths = re.findall(r"cmd LC_RPATH\n\s+cmdsize \d+\n\s+path (\S+) \(offset \d+\)",
                           run_tool(["otool", "-l", str(path)]))
    return linked, run_paths


def gather_mac_libraries(binary):
    """Walks what the binary links. Each entry is the system's, where the walk stops, or an
    @rpath name from the bundle list, which is found through the run paths of the binary and
    of the file that links it and walked in turn. Anything else fails the packaging."""
    _, binary_run_paths = read_macho(binary)
    found = {}
    pending = [binary]
    while pending:
        path = pending.pop()
        linked, run_paths = read_macho(path)
        for name in linked:
            if name.startswith(MAC_SYSTEM_PREFIXES):
                continue
            library = name[len("@rpath/"):] if name.startswith("@rpath/") else None
            if library is None or library not in MAC_BUNDLED_LIBRARIES:
                fail(f"{path.name} links {name}, which is neither the system's nor in the "
                     "bundle list. Add it to MAC_BUNDLED_LIBRARIES in tools/package.py.")
            if library in found:
                continue
            for run_path in run_paths + binary_run_paths:
                candidate = Path(run_path.replace("@loader_path", str(path.parent))) / library
                if candidate.is_file():
                    found[library] = candidate.resolve()
                    pending.append(found[library])
                    break
            else:
                fail(f"{library}, linked by {path.name}, is in none of the run paths")
    return found


def set_mac_run_paths(path, run_path):
    """Replaces the run paths of a Mach-O file with the one given, or with none."""
    _, existing = read_macho(path)
    command = ["install_name_tool"]
    for old in existing:
        command += ["-delete_rpath", old]
    if run_path is not None:
        command += ["-add_rpath", run_path]
    if len(command) > 1:
        run_tool(command + [str(path)])


def check_mac_bundle(app, libraries):
    """Every file of the bundle links the system's libraries and the bundled ones alone,
    and its run paths stay inside the bundle."""
    frameworks = app / "Contents" / "Frameworks"
    for path in [app / "Contents" / "MacOS" / MAC_BINARY] + sorted(frameworks.glob("*.dylib")):
        linked, run_paths = read_macho(path)
        for name in linked:
            if name.startswith(MAC_SYSTEM_PREFIXES):
                continue
            if not name.startswith("@rpath/") or not (frameworks / name[len("@rpath/"):]).is_file():
                fail(f"{path.name} in the bundle links {name}, which the bundle does not hold")
        for run_path in run_paths:
            if not run_path.startswith(("@loader_path", "@executable_path")):
                fail(f"{path.name} in the bundle carries the run path {run_path}")
    extra = sorted(set(path.name for path in frameworks.glob("*.dylib")) - set(libraries))
    if extra:
        fail(f"{extra[0]} is in the bundle and nothing links it")


def sign_mac_bundle(app, identity):
    """Signs the bundle from the inside out: the libraries, then the bundle, which signs
    its binary and seals its resources. A Developer ID identity signs for notarization,
    with the hardened runtime, Apple's timestamp and the entitlements. Without one the
    signature is ad hoc, which is enough to run on the machine that built it and carries
    no hardened runtime: under it the loader refuses a library that no team signed."""
    release = identity != "-"
    if release and "Developer ID Application" not in identity:
        fail(f"MIKAN_CODESIGN_IDENTITY is \"{identity}\", and a release is signed with a "
             "Developer ID Application identity")
    if not MAC_ENTITLEMENTS.is_file():
        fail(f"missing {MAC_ENTITLEMENTS}")

    def sign(item, entitlements=None):
        # codesign refuses to sign over extended attributes, which a downloaded library
        # carries
        run_tool(["xattr", "-cr", str(item)])
        command = ["codesign", "--force", "--sign", identity]
        if release:
            command += ["--timestamp", "--options", "runtime"]
            if entitlements is not None:
                command += ["--entitlements", str(entitlements)]
        else:
            command += ["--timestamp=none"]
        run_tool(command + [str(item)])

    for library in sorted((app / "Contents" / "Frameworks").glob("*.dylib")):
        sign(library)
    sign(app, MAC_ENTITLEMENTS)
    run_tool(["codesign", "--verify", "--deep", "--strict", str(app)])
    print(f"signed with {'the hardened runtime as ' + identity if release else 'an ad hoc signature'}")


def notarize_mac_bundle(app, scratch):
    """Sends the signed bundle to Apple's notary service, staples the ticket it comes back
    with to the bundle, and checks that Gatekeeper accepts the result."""
    key = {}
    for name in ("MIKAN_NOTARY_KEY", "MIKAN_NOTARY_KEY_ID", "MIKAN_NOTARY_ISSUER_ID"):
        key[name] = os.environ.get(name, "")
        if not key[name]:
            fail(f"--notarize needs {name}")
    credentials = ["--key", key["MIKAN_NOTARY_KEY"], "--key-id", key["MIKAN_NOTARY_KEY_ID"],
                   "--issuer", key["MIKAN_NOTARY_ISSUER_ID"]]

    archive = Path(scratch) / "notarize.zip"
    run_tool(["ditto", "-c", "-k", "--keepParent", str(app), str(archive)])
    print("submitting to the notary service")
    result = subprocess.run(
        ["xcrun", "notarytool", "submit", str(archive), "--wait", "--output-format", "json"]
        + credentials, capture_output=True, text=True, check=False)
    submission = re.search(r'"id"\s*:\s*"([^"]+)"', result.stdout)
    status = re.search(r'"status"\s*:\s*"([^"]+)"', result.stdout)
    if not submission:
        fail("the notary service took no submission: " + (result.stdout + result.stderr).strip())
    # The service's log names each binary it refused and why, so it is printed whatever
    # the verdict
    log = subprocess.run(["xcrun", "notarytool", "log", submission.group(1)] + credentials,
                         capture_output=True, text=True, check=False)
    print(log.stdout.strip())
    if not status or status.group(1) != "Accepted":
        fail(f"the notary service answered \"{status.group(1) if status else 'nothing'}\"")

    run_tool(["xcrun", "stapler", "staple", str(app)])
    run_tool(["xcrun", "stapler", "validate", str(app)])
    run_tool(["spctl", "--assess", "--type", "execute", "--verbose=2", str(app)])
    print("notarized, stapled, and accepted by Gatekeeper")


def package_macos(args, version, build_dir, out_dir):
    name = f"MikanTrack_{version}_MacArm64"
    built_contents = build_dir / MAC_APP / "Contents"
    binary = built_contents / "MacOS" / MAC_BINARY
    if not binary.is_file():
        fail(f"missing {binary}")
    identity = os.environ.get("MIKAN_CODESIGN_IDENTITY", "-") or "-"
    if args.notarize and identity == "-":
        fail("--notarize needs MIKAN_CODESIGN_IDENTITY to name a Developer ID Application identity")

    libraries = gather_mac_libraries(binary)
    unlinked = sorted(set(MAC_BUNDLED_LIBRARIES) - set(libraries))
    if unlinked:
        fail(f"{unlinked[0]} is in the bundle list and the binary no longer links it. "
             "Remove it from MAC_BUNDLED_LIBRARIES in tools/package.py.")

    stage = new_stage(out_dir / name)
    app = stage / MAC_APP
    contents = app / "Contents"
    copy_into(contents, built_contents / "Info.plist", "Info.plist")
    copy_into(contents, binary, Path("MacOS") / MAC_BINARY)
    copy_into(contents, built_contents / "Resources" / MAC_ICON, Path("Resources") / MAC_ICON)
    (contents / "MacOS" / MAC_BINARY).chmod(0o755)
    for library, source in sorted(libraries.items()):
        copy_into(contents, source, Path("Frameworks") / library)
    copy_common_files(contents / "Resources", args.resource_list)
    copy_license_groups(contents / "Resources", set(MAC_BUNDLED_LIBRARIES.values()))

    # The binary finds the libraries in Frameworks, and a library finds the ones it links
    # beside itself. Nothing points into the build machine.
    set_mac_run_paths(contents / "MacOS" / MAC_BINARY, "@executable_path/../Frameworks")
    for library in sorted(libraries):
        linked, _ = read_macho(contents / "Frameworks" / library)
        links_bundled = any(linked_name.startswith("@rpath/") for linked_name in linked)
        set_mac_run_paths(contents / "Frameworks" / library, "@loader_path" if links_bundled else None)
    check_mac_bundle(app, libraries)
    print(f"bundled {len(libraries)} libraries: {', '.join(sorted(libraries))}")

    sign_mac_bundle(app, identity)
    with tempfile.TemporaryDirectory() as scratch:
        if args.notarize:
            notarize_mac_bundle(app, scratch)

    # ditto keeps the bundle's modes and the stapled ticket, which a plain zip writer drops
    zip_path = out_dir / f"{name}.zip"
    if zip_path.exists():
        zip_path.unlink()
    run_tool(["ditto", "-c", "-k", "--keepParent", str(app), str(zip_path)])
    with zipfile.ZipFile(zip_path) as archive:
        names = archive.namelist()
    if f"{MAC_APP}/Contents/MacOS/{MAC_BINARY}" not in names:
        fail(f"{MAC_APP} is not at the zip root")

    shutil.rmtree(stage)
    file_count = sum(1 for entry in names if not entry.endswith("/"))
    print(f"wrote {zip_path} ({file_count} files, {zip_path.stat().st_size / (1024 * 1024):.1f} MB)")


def main():
    if sys.platform == "darwin":
        host_platform = "macos"
    else:
        host_platform = "linux" if sys.platform.startswith("linux") else "windows"
    parser = argparse.ArgumentParser(description="Assemble the MikanTrack release files.")
    parser.add_argument("--platform", choices=["windows", "linux", "macos"], default=host_platform,
                        help="the platform to package for (default the one this runs on)")
    parser.add_argument("--build-dir",
                        help="folder holding the built binary or bundle (default build/Release "
                             "on Windows, build/bin on Linux and macOS)")
    parser.add_argument("--out", default="dist", help="output folder (default dist)")
    parser.add_argument("--version", help="override the version read from CMakeLists.txt")
    parser.add_argument("--allow-tracy", action="store_true",
                        help="package a build configured with MIKANTRACK_TRACY, which a release is not")
    parser.add_argument("--resource-list",
                        help="a file listing the resources/ files to ship, one per line, in place "
                             "of what git tracks, for a copy of the tree that is not a checkout")
    parser.add_argument("--no-vc-runtime", action="store_true",
                        help="Windows: leave the VC++ runtime DLLs out")
    parser.add_argument("--require-ovrlipsync", action="store_true",
                        help="Windows: fail when the build has no OVRLipSync.dll, as a release must have it")
    parser.add_argument("--cuda", action="store_true",
                        help="Linux: the release tarball, from a tree set up with --cuda, which "
                             "also holds the script that fetches the CUDA provider and the NVIDIA "
                             "libraries")
    parser.add_argument("--notarize", action="store_true",
                        help="macOS: notarize the signed bundle and staple its ticket, which "
                             "needs a Developer ID identity and the notary key in the environment")
    parser.add_argument("--print-version", action="store_true",
                        help="print the version from CMakeLists.txt and exit")
    args = parser.parse_args()

    if args.print_version:
        print(read_version())
        return

    if args.platform != host_platform:
        fail(f"packaging for {args.platform} runs on {args.platform}")
    if args.platform != "linux" and args.cuda:
        fail("--cuda is a Linux option")
    if args.platform != "windows" and (args.no_vc_runtime or args.require_ovrlipsync):
        fail("--no-vc-runtime and --require-ovrlipsync are Windows options")
    if args.platform != "macos" and args.notarize:
        fail("--notarize is a macOS option")

    default_build_dir = "build/Release" if args.platform == "windows" else "build/bin"
    build_dir = Path(args.build_dir or default_build_dir)
    if not build_dir.is_absolute():
        build_dir = ROOT / build_dir
    out_dir = Path(args.out)
    if not out_dir.is_absolute():
        out_dir = ROOT / out_dir

    version = args.version or read_version()

    if tracy_enabled(build_dir):
        if not args.allow_tracy:
            fail(f"{build_dir} was configured with MIKANTRACK_TRACY=ON. A release build is a "
                 "configure without it. Pass --allow-tracy to package it anyway.")
        print("warning: packaging a build that carries the Tracy profiler client")

    out_dir.mkdir(parents=True, exist_ok=True)

    if args.platform == "windows":
        package_windows(args, version, build_dir, out_dir)
    elif args.platform == "macos":
        package_macos(args, version, build_dir, out_dir)
    else:
        package_linux(args, version, build_dir, out_dir)


if __name__ == "__main__":
    main()
