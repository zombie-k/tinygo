#!/usr/bin/env python3
"""tools/quantize-yolo-int8.py — YOLO ONNX 静态 INT8 QDQ 量化与精度/速度对比工具。

预处理与 vision/detect/preprocess.go (FillLetterboxBGR) 100% 一致：
  等比双线性 letterbox 缩放至 imgsz×imgsz、灰边 114/255、BGR→RGB、NCHW、float32 [0,1]。
"""
from __future__ import annotations

import argparse
import os
import time
from pathlib import Path
from typing import Iterator, List, Optional, Tuple

import numpy as np


def letterbox_bgr_to_nchw(bgr: np.ndarray, dst_size: int) -> np.ndarray:
    import cv2

    h, w = bgr.shape[:2]
    scale = min(dst_size / float(w), dst_size / float(h))
    nw, nh = max(1, int(round(w * scale))), max(1, int(round(h * scale)))
    pad_x, pad_y = (dst_size - nw) // 2, (dst_size - nh) // 2
    resized = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((dst_size, dst_size, 3), 114, dtype=np.uint8)
    canvas[pad_y : pad_y + nh, pad_x : pad_x + nw] = resized
    rgb = canvas[:, :, ::-1].astype(np.float32) / 255.0
    return np.ascontiguousarray(np.transpose(rgb, (2, 0, 1))[None, ...])


def load_calibration_tensors(calib_dir: str, calib_video: str, num_calib: int, imgsz: int) -> List[np.ndarray]:
    import cv2

    tensors: List[np.ndarray] = []
    if calib_video:
        cap = cv2.VideoCapture(calib_video)
        if not cap.isOpened():
            raise RuntimeError(f"无法打开校准视频: {calib_video}")
        total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        indices = set(np.linspace(0, total - 1, min(num_calib, total), dtype=int).tolist()) if total > 0 else None
        idx = 0
        while len(tensors) < num_calib:
            ok, frame = cap.read()
            if not ok:
                break
            if indices is None or idx in indices:
                tensors.append(letterbox_bgr_to_nchw(frame, imgsz))
            idx += 1
        cap.release()
    elif calib_dir:
        exts = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}
        files = sorted(p for p in Path(calib_dir).rglob("*") if p.suffix.lower() in exts)
        if not files:
            raise RuntimeError(f"校准目录中未找到图片: {calib_dir}")
        step = max(1, len(files) // num_calib)
        for p in files[::step][:num_calib]:
            img = cv2.imread(str(p))
            if img is not None:
                tensors.append(letterbox_bgr_to_nchw(img, imgsz))
    else:
        raise ValueError("必须指定 --calib-dir 或 --calib-video")
    return tensors


def detect_model_input_info(model_path: str) -> Tuple[str, int]:
    import onnx

    inp = onnx.load(model_path).graph.input[0]
    dims = inp.type.tensor_type.shape.dim
    imgsz = int(dims[2].dim_value) if (len(dims) == 4 and dims[2].dim_value > 0) else 320
    return inp.name or "images", imgsz


def find_tail_nodes_to_exclude(model_path: str) -> List[str]:
    import onnx

    exclude: List[str] = []
    for node in onnx.load(model_path).graph.node:
        nl = node.name.lower()
        if any(k in nl for k in ("dfl", "cv2", "cv3", "/model.22/", "/model.23/", "concat", "reshape", "sigmoid", "softmax")) or node.op_type in ("Resize", "Split", "Concat", "Reshape", "Sigmoid", "Softmax"):
            if node.name:
                exclude.append(node.name)
    return list(dict.fromkeys(exclude))


def quantize_static_int8(model_path: str, output_path: str, tensors: List[np.ndarray], input_name: str) -> None:
    from onnxruntime.quantization import CalibrationDataReader, CalibrationMethod, QuantFormat, QuantType, quantize_static
    from onnxruntime.quantization.shape_inference import quant_pre_process

    class _ListReader(CalibrationDataReader):
        def __init__(self, items: List[np.ndarray], inp: str) -> None:
            self._it: Iterator[np.ndarray] = iter(items)
            self._inp = inp

        def get_next(self) -> Optional[dict]:
            nxt = next(self._it, None)
            return None if nxt is None else {self._inp: nxt}

    pre_path = str(Path(output_path).with_suffix(".prep.onnx"))
    try:
        quant_pre_process(model_path, pre_path, skip_symbolic_shape=False)
        exclude = find_tail_nodes_to_exclude(pre_path)
        quantize_static(
            model_input=pre_path,
            model_output=output_path,
            calibration_data_reader=_ListReader(tensors, input_name),
            quant_format=QuantFormat.QDQ,
            activation_type=QuantType.QUInt8,
            weight_type=QuantType.QInt8,
            per_channel=True,
            calibrate_method=CalibrationMethod.MinMax,
            op_types_to_quantize=["Conv"],
            nodes_to_exclude=exclude,
        )
    finally:
        try:
            os.remove(pre_path)
        except OSError:
            pass


def decode_top1_person(output: np.ndarray, min_score: float = 0.45) -> Optional[Tuple[float, float, float, float, float]]:
    arr = output[0]
    if arr.shape[0] > arr.shape[1]:
        arr = arr.T
    idx = int(np.argmax(arr[4]))
    sc = float(arr[4, idx])
    if sc < min_score:
        return None
    cx, cy, w, h = float(arr[0, idx]), float(arr[1, idx]), float(arr[2, idx]), float(arr[3, idx])
    return (cx - w / 2.0, cy - h / 2.0, cx + w / 2.0, cy + h / 2.0, sc)


def box_iou(a: Tuple[float, ...], b: Tuple[float, ...]) -> float:
    inter = max(0.0, min(a[2], b[2]) - max(a[0], b[0])) * max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    if inter <= 0.0:
        return 0.0
    union = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1]) + max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def benchmark_compare(fp32_path: str, int8_path: str, tensors: List[np.ndarray], threads: int = 3) -> None:
    import onnxruntime as ort

    so = ort.SessionOptions()
    so.intra_op_num_threads = threads
    so.inter_op_num_threads = 1
    s1 = ort.InferenceSession(fp32_path, sess_options=so, providers=["CPUExecutionProvider"])
    s2 = ort.InferenceSession(int8_path, sess_options=so, providers=["CPUExecutionProvider"])
    inp = s1.get_inputs()[0].name
    samples = tensors[: min(30, len(tensors))]
    if not samples:
        return
    _ = s1.run(None, {inp: samples[0]})
    _ = s2.run(None, {inp: samples[0]})
    t1, t2, ious = [], [], []
    hits1 = both = fp = 0
    for x in samples:
        t0 = time.perf_counter()
        o1 = s1.run(None, {inp: x})[0]
        t1.append((time.perf_counter() - t0) * 1000.0)
        t0 = time.perf_counter()
        o2 = s2.run(None, {inp: x})[0]
        t2.append((time.perf_counter() - t0) * 1000.0)
        b1, b2 = decode_top1_person(o1), decode_top1_person(o2)
        if b1 is not None:
            hits1 += 1
            if b2 is not None:
                both += 1
                ious.append(box_iou(b1, b2))
        elif b2 is not None:
            fp += 1
    sz1 = Path(fp32_path).stat().st_size / (1024 * 1024)
    sz2 = Path(int8_path).stat().st_size / (1024 * 1024)
    print(f"Size: {sz1:.2f}MB -> {sz2:.2f}MB | Latency: {np.mean(t1):.1f}ms -> {np.mean(t2):.1f}ms | Match: {both}/{hits1} (FP={fp}) IoU={np.mean(ious) if ious else 0.0:.3f}")


def main() -> int:
    ap = argparse.ArgumentParser(description="YOLO ONNX 静态 INT8 量化工具")
    ap.add_argument("--model", required=True)
    ap.add_argument("--output", required=True)
    ap.add_argument("--imgsz", type=int, default=0)
    ap.add_argument("--input-name", default="")
    ap.add_argument("--calib-dir", default="")
    ap.add_argument("--calib-video", default="")
    ap.add_argument("--num-calib", type=int, default=120)
    ap.add_argument("--threads", type=int, default=3)
    ap.add_argument("--benchmark", action="store_true")
    args = ap.parse_args()

    auto_name, auto_imgsz = detect_model_input_info(args.model)
    tensors = load_calibration_tensors(args.calib_dir, args.calib_video, args.num_calib + (30 if args.benchmark else 0), args.imgsz or auto_imgsz)
    calib = tensors[:-30] if (args.benchmark and len(tensors) > 30) else tensors
    ev = tensors[-30:] if (args.benchmark and len(tensors) > 30) else tensors
    quantize_static_int8(args.model, args.output, calib, args.input_name or auto_name)
    if args.benchmark:
        benchmark_compare(args.model, args.output, ev, threads=args.threads)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
