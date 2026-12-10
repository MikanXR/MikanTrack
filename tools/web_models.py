#!/usr/bin/env python3
"""Makes the whole-body model the browser tracker ships, into deps-web/models/.

    python tools/web_models.py

- rtmw_m_256.onnx: RTMW-m at 256x192 (133 keypoints, 2D), the end2end.onnx of
  OpenMMLab's ONNX export, as downloaded
- rtmw_m_256_fp16.onnx: the same model with its weights at half precision and its
  inputs and outputs left as 32-bit floats, half the download

The half-precision file is checked against the original on random inputs: its
outputs may differ by at most 2 percent of their range. The check is on the values
and not on the keypoint each row picks, since noise gives rows with no peak. A file
already present is kept. Needs the onnx, onnxconverter-common, onnxruntime and numpy packages.
"""

import sys
import urllib.request
import zipfile
from pathlib import Path

RTMW_M_URL = ("https://download.openmmlab.com/mmpose/v1/projects/rtmw/onnx_sdk/"
              "rtmw-dw-l-m_simcc-cocktail14_270e-256x192_20231122.zip")

ROOT = Path(__file__).resolve().parent.parent
MODELS = ROOT / "deps-web" / "models"
FULL = MODELS / "rtmw_m_256.onnx"
HALF = MODELS / "rtmw_m_256_fp16.onnx"


def fetch_full():
    if FULL.exists():
        print(f"{FULL.name} present")
        return
    archive = MODELS / "rtmw_m.zip"
    print(f"+ fetch {RTMW_M_URL}", flush=True)
    urllib.request.urlretrieve(RTMW_M_URL, archive)
    with zipfile.ZipFile(archive) as package:
        names = [name for name in package.namelist() if name.endswith("end2end.onnx")]
        if len(names) != 1:
            raise SystemExit(f"expected one end2end.onnx in the archive, found {names}")
        FULL.write_bytes(package.read(names[0]))
    archive.unlink()


def convert_half():
    if HALF.exists():
        print(f"{HALF.name} present")
        return
    try:
        import numpy as np
        import onnx
        import onnxruntime as ort
        from onnxconverter_common import float16
    except ImportError as error:
        raise SystemExit(f"{error}: pip install onnx onnxconverter-common onnxruntime numpy")

    model = onnx.load(str(FULL))
    onnx.save(float16.convert_float_to_float16(model, keep_io_types=True), str(HALF))

    full = ort.InferenceSession(str(FULL), providers=["CPUExecutionProvider"])
    half = ort.InferenceSession(str(HALF), providers=["CPUExecutionProvider"])
    model_input = full.get_inputs()[0]
    generator = np.random.default_rng(1)
    worst = 0.0
    for _ in range(3):
        # A dimension the model leaves open (the batch) is one
        shape = [size if isinstance(size, int) else 1 for size in model_input.shape]
        sample = generator.standard_normal(shape).astype(np.float32)
        for expected, actual in zip(full.run(None, {model_input.name: sample}),
                                    half.run(None, {model_input.name: sample})):
            worst = max(worst, float(np.abs(expected - actual).max() / (expected.max() - expected.min())))
    megabytes = lambda path: round(path.stat().st_size / 1048576, 1)
    print(f"{FULL.name} {megabytes(FULL)} MB -> {HALF.name} {megabytes(HALF)} MB, "
          f"outputs differ by at most {worst * 100:.2f} percent of their range")
    if worst > 0.02:
        HALF.unlink()
        raise SystemExit("the half-precision model's outputs differ by more than 2 percent of their range")


def main():
    MODELS.mkdir(parents=True, exist_ok=True)
    fetch_full()
    convert_half()
    return 0


if __name__ == "__main__":
    sys.exit(main())
