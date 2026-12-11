#!/usr/bin/env python3
"""Makes the whole-body model the browser tracker ships, into deps-web/models/.

    python tools/web_models.py

- rtmw_m_256.onnx: RTMW-m at 256x192 (133 keypoints, 2D), the end2end.onnx of
  OpenMMLab's ONNX export, as downloaded
- rtmw_m_256_web_fp16.onnx: the same model at a batch of one, with its head's 7x7
  convolutions rewritten and its weights at half precision, its inputs and outputs
  left as 32-bit floats, half the download

The head's two 7x7 convolutions, which make the 133 keypoint channels, take most of
the model's time under onnxruntime-web's WebGPU provider. Each is rewritten as what
it computes: the 7x7 patch around every cell gathered into a row, and one matrix
multiply of the rows by the weights.

The shipped file is checked against the original on random inputs: its outputs may
differ by at most 2 percent of their range. The check is on the values and not on
the keypoint each row picks, since noise gives rows with no peak. A file already
present is kept. Needs the onnx, onnxconverter-common, onnxruntime and numpy packages.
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
HALF = MODELS / "rtmw_m_256_web_fp16.onnx"
# The kernel size of the head convolutions that are rewritten
HEAD_KERNEL = 7
# The channels a head convolution makes: one per keypoint
KEYPOINTS = 133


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


def rewrite_head(model):
    """Replaces each head convolution with a gather of its patches and a matrix multiply.

    For an input of C channels on H by W cells and K by K weights to O channels: the
    input is padded and flattened to [C, cells], a constant index gathers each
    output cell's K*K patch to [C, H*W, K*K], and the patches as rows [H*W, C*K*K]
    times the weights [C*K*K, O] plus the bias are the output, put back as [1, O, H, W].
    The model's batch becomes one.
    """
    import numpy as np
    from onnx import helper, numpy_helper, shape_inference

    batch = model.graph.input[0].type.tensor_type.shape.dim[0]
    batch.ClearField("dim_param")
    batch.dim_value = 1
    inferred = shape_inference.infer_shapes(model).graph
    shapes = {value.name: [dim.dim_value for dim in value.type.tensor_type.shape.dim]
              for value in list(inferred.value_info) + list(inferred.input)}
    initializers = {initializer.name: initializer for initializer in model.graph.initializer}

    nodes = []
    rewritten = 0
    for node in model.graph.node:
        weights = initializers.get(node.input[1]) if node.op_type == "Conv" else None
        if weights is None or list(weights.dims[2:]) != [HEAD_KERNEL, HEAD_KERNEL] or weights.dims[0] != KEYPOINTS:
            nodes.append(node)
            continue
        attributes = {attribute.name: helper.get_attribute_value(attribute) for attribute in node.attribute}
        pad = HEAD_KERNEL // 2
        plain = (attributes.get("group", 1) == 1 and list(attributes.get("strides", [1, 1])) == [1, 1] and
                 list(attributes.get("dilations", [1, 1])) == [1, 1] and list(attributes.get("pads", [])) == [pad] * 4)
        if not plain or len(node.input) != 3:
            raise SystemExit(f"{node.name}: not the plain padded convolution the rewrite is for")
        weight_values = numpy_helper.to_array(weights)
        outputs, channels = weight_values.shape[:2]
        _, _, height, width = shapes[node.input[0]]
        padded_width = width + 2 * pad
        # Per output cell, where each of its patch's cells sits in the padded, flattened input
        patch = np.array([ky * padded_width + kx for ky in range(HEAD_KERNEL) for kx in range(HEAD_KERNEL)], np.int64)
        cells = np.array([y * padded_width + x for y in range(height) for x in range(width)], np.int64)
        prefix = f"{node.name}_patches_"

        def constant(name, values):
            model.graph.initializer.append(numpy_helper.from_array(values, prefix + name))
            return prefix + name

        kernel_cells = HEAD_KERNEL * HEAD_KERNEL
        nodes += [
            helper.make_node("Pad", [node.input[0], constant("pads", np.array([0, 0, pad, pad, 0, 0, pad, pad], np.int64))],
                             [prefix + "padded"], name=prefix + "pad"),
            helper.make_node("Reshape", [prefix + "padded", constant("flat_shape", np.array([channels, -1], np.int64))],
                             [prefix + "flat"], name=prefix + "flatten"),
            helper.make_node("Gather", [prefix + "flat", constant("index", cells[:, None] + patch[None, :])],
                             [prefix + "gathered"], axis=1, name=prefix + "gather"),
            helper.make_node("Transpose", [prefix + "gathered"], [prefix + "by_cell"], perm=[1, 0, 2],
                             name=prefix + "by_cell_transpose"),
            helper.make_node("Reshape", [prefix + "by_cell",
                                         constant("row_shape", np.array([height * width, channels * kernel_cells], np.int64))],
                             [prefix + "rows"], name=prefix + "rows_reshape"),
            helper.make_node("MatMul", [prefix + "rows", constant(
                "weights", np.ascontiguousarray(weight_values.reshape(outputs, channels * kernel_cells).T))],
                             [prefix + "product"], name=prefix + "matmul"),
            helper.make_node("Add", [prefix + "product", node.input[2]], [prefix + "biased"], name=prefix + "bias"),
            helper.make_node("Transpose", [prefix + "biased"], [prefix + "by_channel"], perm=[1, 0],
                             name=prefix + "by_channel_transpose"),
            helper.make_node("Reshape", [prefix + "by_channel",
                                         constant("output_shape", np.array([1, outputs, height, width], np.int64))],
                             [node.output[0]], name=prefix + "output_reshape"),
        ]
        model.graph.initializer.remove(weights)
        rewritten += 1
    if rewritten == 0:
        raise SystemExit("no head convolution found to rewrite")
    del model.graph.node[:]
    model.graph.node.extend(nodes)
    print(f"rewrote {rewritten} head convolutions")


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
    rewrite_head(model)
    onnx.checker.check_model(model)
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
