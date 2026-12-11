#!/usr/bin/env python3
"""Assembles the web module's release from a built web tree.

    python tools/package_web.py --tag web-1 [--build-dir build-web]

Writes dist/MikanTrackWeb_<tag>/ and dist/MikanTrackWeb_<tag>.zip, and prints the
zip's SHA-256, which a consumer pins beside the tag. The folder is what a page
serves, same-origin and cross-origin isolated:

  mikantrack.mjs, tracker-worker.mjs, inference-worker.mjs, audio-worklet.js, test.html
                          from web/
  mikantrack_web.mjs, mikantrack_web.wasm
                          from the web build tree
  ort/                    onnxruntime-web's module and the one WebAssembly build it
                          loads, from deps-web/onnxruntime-web
  models/                 the three small models from models/ and the half-precision
                          whole-body model from deps-web/models (tools/web_models.py)
  webcam_table.json       the lens calibrations of known webcams, from
                          resources/calibration
  LICENSE                 MikanTrack's own license
  licenses/, NOTICE.md    the third-party license texts and web/NOTICE.md
  manifest.json           the tag, the source commit, and each file's size and SHA-256

The contents are an allowlist. A file that is missing stops the script.
"""

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEPS = ROOT / "deps-web"

WEB_FILES = ["mikantrack.mjs", "tracker-worker.mjs", "inference-worker.mjs", "audio-worklet.js", "test.html"]
MODULE_FILES = ["mikantrack_web.mjs", "mikantrack_web.wasm"]
# The module the inference worker imports, and the build it loads for both
# the WebGPU and the WASM provider
ORT_FILES = ["ort.webgpu.min.mjs", "ort-wasm-simd-threaded.asyncify.mjs", "ort-wasm-simd-threaded.asyncify.wasm"]
SMALL_MODELS = ["palm_detection.onnx", "hand_landmark.onnx", "person_detection.onnx"]
BODY_MODEL = "rtmw_m_256_web_fp16.onnx"


def fail(message):
    print(f"package_web: {message}", file=sys.stderr)
    sys.exit(1)


def copy_into(stage, source, relative):
    if not source.is_file():
        fail(f"missing {source}")
    target = stage / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source, target)


def sha256_of(path):
    digest = hashlib.sha256()
    with path.open("rb") as file:
        for chunk in iter(lambda: file.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--tag", required=True, help="the release's tag, such as web-1")
    parser.add_argument("--build-dir", default="build-web", help="the web build tree, under the repo root")
    args = parser.parse_args()

    build_dir = (ROOT / args.build_dir).resolve()
    name = f"MikanTrackWeb_{args.tag}"
    stage = ROOT / "dist" / name
    if stage.exists():
        shutil.rmtree(stage)
    stage.mkdir(parents=True)

    for file_name in WEB_FILES:
        copy_into(stage, ROOT / "web" / file_name, file_name)
    for file_name in MODULE_FILES:
        copy_into(stage, build_dir / file_name, file_name)
    for file_name in ORT_FILES:
        copy_into(stage, DEPS / "onnxruntime-web" / file_name, f"ort/{file_name}")
    for file_name in SMALL_MODELS:
        copy_into(stage, ROOT / "models" / file_name, f"models/{file_name}")
    copy_into(stage, DEPS / "models" / BODY_MODEL, f"models/{BODY_MODEL}")

    copy_into(stage, ROOT / "resources" / "calibration" / "webcam_table.json", "webcam_table.json")
    copy_into(
        stage,
        ROOT / "resources" / "calibration" / "webcam_table_license.txt",
        "licenses/webcam_table/webcam_table_license.txt",
    )

    copy_into(stage, ROOT / "LICENSE", "LICENSE")
    copy_into(stage, ROOT / "web" / "NOTICE.md", "NOTICE.md")
    copy_into(stage, DEPS / "opencv-src" / "LICENSE", "licenses/opencv/LICENSE")
    for text in sorted((DEPS / "opencv" / "share" / "licenses" / "opencv4").glob("*")):
        copy_into(stage, text, f"licenses/opencv/{text.name}")
    copy_into(stage, DEPS / "emsdk" / "upstream" / "emscripten" / "LICENSE", "licenses/emscripten/LICENSE")
    copy_into(stage, DEPS / "onnxruntime-web" / "LICENSE", "licenses/onnxruntime/LICENSE")

    commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    dirty = subprocess.run(["git", "status", "--porcelain"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    files = sorted(path for path in stage.rglob("*") if path.is_file())
    manifest = {
        "tag": args.tag,
        "commit": commit + ("+local-changes" if dirty else ""),
        "onnxruntimeWeb": (DEPS / "onnxruntime-web" / "version.txt").read_text().strip(),
        "bodyModel": BODY_MODEL,
        "files": {
            path.relative_to(stage).as_posix(): {"bytes": path.stat().st_size, "sha256": sha256_of(path)}
            for path in files
        },
    }
    (stage / "manifest.json").write_text(json.dumps(manifest, indent="\t") + "\n", encoding="utf-8")

    archive = ROOT / "dist" / f"{name}.zip"
    if archive.exists():
        archive.unlink()
    # The models and the WebAssembly files barely compress, and a fixed
    # date keeps the zip the same for the same contents
    with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as package:
        for path in sorted(stage.rglob("*")):
            if path.is_file():
                info = zipfile.ZipInfo(path.relative_to(stage).as_posix(), date_time=(2020, 1, 1, 0, 0, 0))
                info.compress_type = zipfile.ZIP_DEFLATED
                package.writestr(info, path.read_bytes())

    total = sum(path.stat().st_size for path in stage.rglob("*") if path.is_file())
    print(f"{stage.relative_to(ROOT).as_posix()}: {len(files) + 1} files, {total / 1048576:.1f} MB")
    print(f"{archive.relative_to(ROOT).as_posix()}: {archive.stat().st_size / 1048576:.1f} MB")
    print(f"sha256 {sha256_of(archive)}")
    if dirty:
        print("the working tree has local changes: commit before cutting a release from this folder")
    return 0


if __name__ == "__main__":
    sys.exit(main())
