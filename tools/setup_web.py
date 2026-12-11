#!/usr/bin/env python3
"""Fetches and builds what the web build of the tracker needs, into deps-web/.

    python tools/setup_web.py [--clean]

- deps-web/emsdk: the Emscripten SDK at the pinned version, installed and activated
- deps-web/opencv-src: the OpenCV sources at the pinned tag
- deps-web/opencv: OpenCV's core, imgproc and calib3d (with the flann and features2d
  modules calib3d needs) as static WebAssembly libraries, built with threads, SIMD
  and WebAssembly exceptions, which the tracker module is built with too
- deps-web/onnxruntime-web: the pinned onnxruntime-web release's module and its
  WebAssembly files, from the npm registry, which the inference worker loads

A step whose result is present is skipped. --clean removes deps-web/opencv and its
build tree first. The folder sits outside deps/, which the desktop setup wipes.
Needs git, cmake and ninja on the path.
"""

import argparse
import os
import shutil
import subprocess
import sys
import tarfile
import urllib.request
from pathlib import Path

EMSDK_VERSION = "5.0.6"
OPENCV_TAG = "4.10.0"
ORT_WEB_VERSION = "1.31.1"
# The module the inference worker imports: the build whose WebGPU provider is
# compiled into its WebAssembly
ORT_WEB_MODULE = "ort.webgpu.min.mjs"

ROOT = Path(__file__).resolve().parent.parent
DEPS = ROOT / "deps-web"
EMSDK = DEPS / "emsdk"
OPENCV_SRC = DEPS / "opencv-src"
OPENCV_BUILD = DEPS / "opencv-build"
OPENCV_INSTALL = DEPS / "opencv"
ORT_WEB = DEPS / "onnxruntime-web"

# The flags every object of the module carries: a threaded module's objects
# all need atomics, and the exception model has to match across them
WASM_FLAGS = "-pthread -msimd128 -fwasm-exceptions"


def run(command, cwd=None, env=None):
    print("+ " + " ".join(str(part) for part in command), flush=True)
    subprocess.run([str(part) for part in command], cwd=cwd, env=env, check=True)


def emsdk_command():
    return [EMSDK / "emsdk.bat"] if os.name == "nt" else [EMSDK / "emsdk"]


def setup_emsdk():
    if not (EMSDK / "emsdk.py").exists():
        run(["git", "clone", "--depth", "1", "https://github.com/emscripten-core/emsdk.git", EMSDK])
    version_file = EMSDK / "upstream" / "emscripten" / "emscripten-version.txt"
    if version_file.exists() and version_file.read_text().strip().strip('"') == EMSDK_VERSION:
        print(f"emsdk {EMSDK_VERSION} present")
        return
    run(emsdk_command() + ["install", EMSDK_VERSION], cwd=EMSDK)
    run(emsdk_command() + ["activate", EMSDK_VERSION], cwd=EMSDK)


def setup_opencv(clean):
    if clean:
        shutil.rmtree(OPENCV_BUILD, ignore_errors=True)
        shutil.rmtree(OPENCV_INSTALL, ignore_errors=True)
    if (OPENCV_INSTALL / "lib" / "cmake" / "opencv4" / "OpenCVConfig.cmake").exists():
        print("OpenCV for WebAssembly present")
        return
    if not (OPENCV_SRC / "CMakeLists.txt").exists():
        run(["git", "clone", "--depth", "1", "--branch", OPENCV_TAG, "https://github.com/opencv/opencv.git",
             OPENCV_SRC])

    toolchain = EMSDK / "upstream" / "emscripten" / "cmake" / "Modules" / "Platform" / "Emscripten.cmake"
    env = dict(os.environ)
    env["EMSDK"] = str(EMSDK)
    env["EM_CONFIG"] = str(EMSDK / ".emscripten")
    run([
        "cmake", "-S", OPENCV_SRC, "-B", OPENCV_BUILD, "-G", "Ninja",
        f"-DCMAKE_TOOLCHAIN_FILE={toolchain.as_posix()}",
        "-DCMAKE_BUILD_TYPE=Release",
        f"-DCMAKE_INSTALL_PREFIX={OPENCV_INSTALL.as_posix()}",
        f"-DCMAKE_C_FLAGS={WASM_FLAGS}",
        f"-DCMAKE_CXX_FLAGS={WASM_FLAGS}",
        "-DBUILD_LIST=core,imgproc,flann,features2d,calib3d",
        "-DBUILD_SHARED_LIBS=OFF",
        "-DENABLE_PIC=OFF",
        "-DCPU_BASELINE=",
        "-DCPU_DISPATCH=",
        "-DCV_ENABLE_INTRINSICS=ON",
        "-DCV_TRACE=OFF",
        "-DBUILD_opencv_apps=OFF",
        "-DBUILD_opencv_js=OFF",
        "-DBUILD_TESTS=OFF",
        "-DBUILD_PERF_TESTS=OFF",
        "-DBUILD_EXAMPLES=OFF",
        "-DBUILD_DOCS=OFF",
        "-DBUILD_JAVA=OFF",
        "-DBUILD_opencv_python2=OFF",
        "-DBUILD_opencv_python3=OFF",
        "-DBUILD_ZLIB=OFF",
        "-DBUILD_ITT=OFF",
        "-DWITH_ITT=OFF",
        "-DWITH_ADE=OFF",
        "-DWITH_PTHREADS_PF=OFF",
        "-DWITH_OPENCL=OFF",
        "-DWITH_IPP=OFF",
        "-DWITH_LAPACK=OFF",
        "-DWITH_EIGEN=OFF",
        "-DWITH_QUIRC=OFF",
        "-DWITH_PROTOBUF=OFF",
        "-DWITH_JPEG=OFF",
        "-DWITH_PNG=OFF",
        "-DWITH_TIFF=OFF",
        "-DWITH_WEBP=OFF",
        "-DWITH_OPENEXR=OFF",
        "-DWITH_OPENJPEG=OFF",
        "-DWITH_JASPER=OFF",
    ], env=env)
    run(["cmake", "--build", OPENCV_BUILD, "--target", "install"], env=env)


def setup_onnxruntime_web():
    version_file = ORT_WEB / "version.txt"
    fetched = version_file.exists() and version_file.read_text().strip() == ORT_WEB_VERSION
    if fetched and (ORT_WEB / ORT_WEB_MODULE).exists():
        print(f"onnxruntime-web {ORT_WEB_VERSION} present")
        return
    shutil.rmtree(ORT_WEB, ignore_errors=True)
    ORT_WEB.mkdir(parents=True)
    url = f"https://registry.npmjs.org/onnxruntime-web/-/onnxruntime-web-{ORT_WEB_VERSION}.tgz"
    archive = DEPS / f"onnxruntime-web-{ORT_WEB_VERSION}.tgz"
    print(f"+ fetch {url}", flush=True)
    urllib.request.urlretrieve(url, archive)
    # The one module the inference worker imports, the WebAssembly files it
    # loads from beside itself, and the license
    with tarfile.open(archive) as package:
        for member in package.getmembers():
            name = Path(member.name).name
            wanted = name == ORT_WEB_MODULE or name == "LICENSE" or (
                name.startswith("ort-wasm-simd-threaded") and name.endswith((".mjs", ".wasm")))
            if member.isfile() and wanted and Path(member.name).parent.name in ("dist", "package"):
                (ORT_WEB / name).write_bytes(package.extractfile(member).read())
    archive.unlink()
    # The npm package carries no license text
    urllib.request.urlretrieve("https://raw.githubusercontent.com/microsoft/onnxruntime/main/LICENSE",
                               ORT_WEB / "LICENSE")
    version_file.write_text(ORT_WEB_VERSION)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--clean", action="store_true", help="rebuild OpenCV from its sources")
    args = parser.parse_args()
    DEPS.mkdir(exist_ok=True)
    setup_emsdk()
    setup_opencv(args.clean)
    setup_onnxruntime_web()
    print("deps-web is ready")
    return 0


if __name__ == "__main__":
    sys.exit(main())
