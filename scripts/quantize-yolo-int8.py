#!/usr/bin/env python3
"""
scripts/quantize-yolo-int8.py — YOLOv8n / YOLO11n ONNX 静态 INT8 量化与精度/速度对比工具

专为本项目（树莓派 4B + ONNX Runtime CPU + vision/follow）定制：
  1. 预处理与 vision/follow/yolo.go (FillInputBGR) 100% 一致：
     等比 letterbox 缩放至 imgsz×imgsz、灰边填充 114/255、BGR→RGB、NCHW、float32 [0,1]。
  2. 采用 Static INT8 QDQ (QuantFormat.QDQ, QuantType.QInt8, per_channel=True)，
     自动跳过尾部检测头（dfl/Concat/Reshape/Sigmoid 等），防止边框坐标量化漂移。
  3. 输入输出张量对外仍保持 float32 ([1,3,S,S] -> [1,84,N])，
     vision/follow Go 代码零改动即可直接加载量化后的 .onnx 文件。
  4. 内置 --benchmark 模式，自动对比 FP32 与 INT8 的：
     - 文件大小（MB 与压缩比）
     - 单帧平均推理耗时（ms 与加速比）
     - Top-1 person 框平均 IoU 与召回一致率

依赖（在你的 yolo conda 环境安装即可）：
  pip install onnx onnxruntime opencv-python numpy

用法示例：
  # 从实拍视频自动均匀抽取 120 帧校准并量化 + 对比评测
  python3 scripts/quantize-yolo-int8.py \
    --model vision/models/yolo/yolov8n-320.onnx \
    --output vision/models/yolo/yolov8n-320-int8.onnx \
    --calib-video walk_test.mp4 \
    --num-calib 120 \
    --benchmark

  # 使用图片目录校准
  python3 scripts/quantize-yolo-int8.py \
    --model vision/models/yolo/yolov8n-320.onnx \
    --output vision/models/yolo/yolov8n-320-int8.onnx \
    --calib-dir ./calib_images \
    --benchmark
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path
from typing import Iterator, List, Optional, Tuple

import numpy as np


def letterbox_bgr_to_nchw(bgr: np.ndarray, dst_size: int) -> np.ndarray:
    """与 vision/follow/yolo.go FillInputBGR 完全一致的 letterbox 双线性预处理。"""
    import cv2

    h, w = bgr.shape[:2]
    scale = min(dst_size / float(w), dst_size / float(h))
    nw = max(1, int(round(w * scale)))
    nh = max(1, int(round(h * scale)))
    pad_x = (dst_size - nw) // 2
    pad_y = (dst_size - nh) // 2

    resized = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((dst_size, dst_size, 3), 114, dtype=np.uint8)
    canvas[pad_y : pad_y + nh, pad_x : pad_x + nw] = resized

    # BGR -> RGB, HWC -> CHW, float32 [0, 1], batch=1
    rgb = canvas[:, :, ::-1].astype(np.float32) / 255.0
    nchw = np.transpose(rgb, (2, 0, 1))[None, ...]
    return np.ascontiguousarray(nchw)


def load_calibration_tensors(
    calib_dir: str, calib_video: str, num_calib: int, imgsz: int
) -> List[np.ndarray]:
    """从图片目录或视频均匀抽取校准样本并预处理为 NCHW float32 张量列表。"""
    import cv2

    tensors: List[np.ndarray] = []
    if calib_video:
        cap = cv2.VideoCapture(calib_video)
        if not cap.isOpened():
            raise RuntimeError(f"无法打开校准视频: {calib_video}")
        total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        if total > 0:
            indices = set(np.linspace(0, total - 1, min(num_calib, total), dtype=int).tolist())
            idx = 0
            while len(tensors) < num_calib:
                ok, frame = cap.read()
                if not ok:
                    break
                if idx in indices:
                    tensors.append(letterbox_bgr_to_nchw(frame, imgsz))
                idx += 1
        else:
            while len(tensors) < num_calib:
                ok, frame = cap.read()
                if not ok:
                    break
                tensors.append(letterbox_bgr_to_nchw(frame, imgsz))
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
        raise ValueError("必须指定 --calib-dir 或 --calib-video 之一作为静态量化校准集")

    if len(tensors) < 10:
        print(f"[WARN] 校准样本仅 {len(tensors)} 张，建议准备 100~200 张小车视角图片以获得更稳精度。")
    return tensors


def detect_model_input_info(model_path: str) -> Tuple[str, int]:
    """从 ONNX 模型输入张量自动读取输入名与边长 S（[1, 3, S, S]）。"""
    import onnx

    model = onnx.load(model_path)
    inp = model.graph.input[0]
    name = inp.name or "images"
    dims = inp.type.tensor_type.shape.dim
    imgsz = 320
    if len(dims) == 4 and dims[2].dim_value > 0:
        imgsz = int(dims[2].dim_value)
    return name, imgsz


def find_tail_nodes_to_exclude(model_path: str) -> List[str]:
    """
    自动查找 YOLOv8/YOLO11 尾部检测头敏感节点（含 cv2/cv3 回归与分类卷积头及 DFL/后处理），
    在量化时排除它们，避免边框坐标漂移与置信度崩塌。
    """
    import onnx

    model = onnx.load(model_path)
    exclude: List[str] = []
    sensitive_keywords = ("dfl", "cv2", "cv3", "/model.22/", "/model.23/")
    for node in model.graph.node:
        name_l = node.name.lower()
        if any(k in name_l for k in sensitive_keywords) or any(
            k in name_l for k in ("concat", "reshape", "sigmoid", "softmax")
        ):
            if node.name:
                exclude.append(node.name)
        elif node.op_type in ("Resize", "Split", "Concat", "Reshape", "Sigmoid", "Softmax"):
            if node.name:
                exclude.append(node.name)
    # 去重保序
    return list(dict.fromkeys(exclude))


def quantize_static_int8(
    model_path: str,
    output_path: str,
    tensors: List[np.ndarray],
    input_name: str,
) -> None:
    """执行 ONNX Runtime 静态 INT8 QDQ 量化（先做 shape inference 预处理）。"""
    from onnxruntime.quantization import (
        CalibrationDataReader,
        CalibrationMethod,
        QuantFormat,
        QuantType,
        quantize_static,
    )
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
        print(f"[1/3] 预处理模型（shape inference & 优化）: {model_path}")
        quant_pre_process(model_path, pre_path, skip_symbolic_shape=False)

        exclude_nodes = find_tail_nodes_to_exclude(pre_path)
        print(f"[2/3] 执行静态 INT8 QDQ 量化（校准集 {len(tensors)} 帧，排除尾部敏感节点 {len(exclude_nodes)} 个）...")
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
            nodes_to_exclude=exclude_nodes,
        )
    finally:
        try:
            os.remove(pre_path)
        except OSError:
            pass
    print(f"[3/3] 量化完成 -> {output_path}")


def decode_top1_person(output: np.ndarray, min_score: float = 0.45) -> Optional[Tuple[float, float, float, float, float]]:
    """从 [1,C,N] 或 [1,N,C] (C>=5) 中提取置信度最高的 COCO person (class 0) 框 (x1,y1,x2,y2,score)。"""
    arr = output[0]
    if arr.shape[0] > arr.shape[1]:
        arr = arr.T
    scores = arr[4]
    idx = int(np.argmax(scores))
    sc = float(scores[idx])
    if sc < min_score:
        return None
    cx, cy, w, h = float(arr[0, idx]), float(arr[1, idx]), float(arr[2, idx]), float(arr[3, idx])
    return (cx - w / 2.0, cy - h / 2.0, cx + w / 2.0, cy + h / 2.0, sc)


def box_iou(a: Tuple[float, ...], b: Tuple[float, ...]) -> float:
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    if inter <= 0.0:
        return 0.0
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


def benchmark_compare(fp32_path: str, int8_path: str, tensors: List[np.ndarray], threads: int = 3) -> None:
    """在当前 CPU 上对比 FP32 与 INT8 的体积、单帧耗时和 Top-1 person 框一致性。"""
    import onnxruntime as ort

    so = ort.SessionOptions()
    so.intra_op_num_threads = threads
    so.inter_op_num_threads = 1

    s_fp32 = ort.InferenceSession(fp32_path, sess_options=so, providers=["CPUExecutionProvider"])
    s_int8 = ort.InferenceSession(int8_path, sess_options=so, providers=["CPUExecutionProvider"])
    inp = s_fp32.get_inputs()[0].name

    if not tensors:
        print("[WARN] 无评测样本，跳过 benchmark。")
        return
    samples = tensors[: min(30, len(tensors))]
    # Warmup
    _ = s_fp32.run(None, {inp: samples[0]})
    _ = s_int8.run(None, {inp: samples[0]})

    t_fp32, t_int8, ious = [], [], []
    fp32_hits, both_hits, int8_fp = 0, 0, 0
    for x in samples:
        t0 = time.perf_counter()
        o1 = s_fp32.run(None, {inp: x})[0]
        t_fp32.append((time.perf_counter() - t0) * 1000.0)

        t0 = time.perf_counter()
        o2 = s_int8.run(None, {inp: x})[0]
        t_int8.append((time.perf_counter() - t0) * 1000.0)

        b1 = decode_top1_person(o1)
        b2 = decode_top1_person(o2)
        if b1 is not None:
            fp32_hits += 1
            if b2 is not None:
                both_hits += 1
                ious.append(box_iou(b1, b2))
        elif b2 is not None:
            int8_fp += 1

    sz1 = Path(fp32_path).stat().st_size / (1024 * 1024)
    sz2 = Path(int8_path).stat().st_size / (1024 * 1024)
    ms1 = float(np.mean(t_fp32))
    ms2 = float(np.mean(t_int8))
    mean_iou = float(np.mean(ious)) if ious else 0.0

    print("\n================ FP32 vs INT8 评测结果 ================")
    print(f"模型体积 : FP32 = {sz1:.2f} MB  ->  INT8 = {sz2:.2f} MB  (压缩 {sz1/max(sz2,1e-6):.2f}x)")
    print(f"平均耗时 : FP32 = {ms1:.1f} ms  ->  INT8 = {ms2:.1f} ms  (加速 {ms1/max(ms2,1e-6):.2f}x, threads={threads})")
    print(f"人框一致 : FP32 检出 {fp32_hits}/{len(samples)} 帧，INT8 同步检出 {both_hits}/{fp32_hits} 帧，新增误检 {int8_fp} 帧，平均 IoU = {mean_iou:.3f}")
    print("=======================================================")


def main() -> int:
    ap = argparse.ArgumentParser(description="YOLOv8n ONNX 静态 INT8 量化工具（适配 vision/follow）")
    ap.add_argument("--model", required=True, help="输入 FP32 ONNX 模型路径")
    ap.add_argument("--output", required=True, help="输出 INT8 ONNX 模型路径")
    ap.add_argument("--imgsz", type=int, default=0, help="模型输入边长（0=自动从 ONNX 输入形状读取）")
    ap.add_argument("--input-name", default="", help="ONNX 输入张量名（空=自动从 ONNX 读取）")
    ap.add_argument("--calib-dir", default="", help="校准图片目录（与 --calib-video 二选一）")
    ap.add_argument("--calib-video", default="", help="校准视频文件路径（自动均匀抽帧）")
    ap.add_argument("--num-calib", type=int, default=120, help="校准帧数量（建议 100~200）")
    ap.add_argument("--threads", type=int, default=3, help="评测线程数（与 infer_ort.go 默认 3 保持一致）")
    ap.add_argument("--benchmark", action="store_true", help="量化完成后自动对比 FP32 与 INT8 速度/IoU")
    args = ap.parse_args()

    auto_name, auto_imgsz = detect_model_input_info(args.model)
    input_name = args.input_name or auto_name
    imgsz = args.imgsz if args.imgsz > 0 else auto_imgsz

    total_need = args.num_calib + (30 if args.benchmark else 0)
    tensors = load_calibration_tensors(args.calib_dir, args.calib_video, total_need, imgsz)
    if args.benchmark and len(tensors) > 30:
        calib_tensors = tensors[:-30]
        eval_tensors = tensors[-30:]
    else:
        calib_tensors = tensors
        eval_tensors = tensors

    quantize_static_int8(args.model, args.output, calib_tensors, input_name)
    if args.benchmark:
        benchmark_compare(args.model, args.output, eval_tensors, threads=args.threads)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
