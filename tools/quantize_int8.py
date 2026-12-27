#!/usr/bin/env python3
"""将 yolov5 (0526) 模型量化为 int8，用于哨兵侧向感知等轻量化场景。

依赖：openvino + nncf（版本需匹配，本机为 OpenVINO 2024.6 + nncf 2.14）。

用法：
    python3 tools/quantize_int8.py --model assets/0526.xml \
        --video /path/to/demo.avi --frames 200 --out assets/0526_int8.xml

说明：
- 校准帧从视频按间隔抽取，预处理与 tasks/auto_aim/yolos/yolov5.cpp 完全一致：
  letterbox(左上角对齐, 其余补0) -> BGR2RGB -> /255 -> NCHW f32。
- 0526.xml 是 f16 权重，这里先反压缩到 f32 再量化（f16 起点会略损失精度）。
"""

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np
import openvino as ov
import nncf

INPUT_SIZE = (640, 640)


def letterbox(img: np.ndarray, new_shape=INPUT_SIZE) -> np.ndarray:
    """与 yolov5.cpp 一致：等比缩放、左上角对齐、其余补 0。"""
    h, w = img.shape[:2]
    scale = min(new_shape[0] / h, new_shape[1] / w)
    nh, nw = int(round(h * scale)), int(round(w * scale))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.zeros((new_shape[0], new_shape[1], 3), dtype=np.uint8)
    canvas[:nh, :nw] = resized
    return canvas


def make_transform():
    def transform_fn(item):
        # item: BGR uint8 图像
        img = letterbox(item)
        img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        img = img.astype(np.float32) / 255.0
        img = np.transpose(img, (2, 0, 1))  # HWC -> CHW
        return img[np.newaxis, ...]          # [1,3,640,640]

    return transform_fn


class VideoCalibration:
    """从视频按间隔抽帧作为校准集。"""

    def __init__(self, video_path: Path, n_frames: int):
        cap = cv2.VideoCapture(str(video_path))
        if not cap.isOpened():
            raise RuntimeError(f"无法打开视频: {video_path}")

        # MJPEG 流有时拿不到总帧数，先通读一遍收集帧
        all_frames = []
        while True:
            ret, fr = cap.read()
            if not ret:
                break
            all_frames.append(fr)
        cap.release()

        if not all_frames:
            raise RuntimeError("视频没有可读帧")

        n = min(n_frames, len(all_frames))
        idxs = np.linspace(0, len(all_frames) - 1, n).astype(int)
        self.frames = [all_frames[i] for i in idxs]
        print(f"[calib] 视频共 {len(all_frames)} 帧，抽取 {len(self.frames)} 帧校准")

    def __len__(self):
        return len(self.frames)

    def __getitem__(self, idx):
        return self.frames[idx]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="assets/0526.xml")
    ap.add_argument("--video", required=True, help="校准视频（你们自己的录像，如 demo.avi）")
    ap.add_argument("--frames", type=int, default=200)
    ap.add_argument("--out", default="assets/0526_int8.xml")
    args = ap.parse_args()

    core = ov.Core()
    print(f"[load] {args.model}")
    model = core.read_model(args.model)

    # f16 -> f32（量化基线），输入输出张量信息
    for p in model.inputs:
        print(f"[in ] {p.get_any_name()} {p.get_element_type().get_type_name()} {p.get_partial_shape()}")
    for o in model.outputs:
        print(f"[out] {o.get_any_name()} {o.get_element_type().get_type_name()} {o.get_partial_shape()}")

    # 反压缩常量权重 f16 -> f32，作为量化基线（输入 Parameter 保持 f16，与原始模型一致，
    # 部署时 PPP 的 u8->f32 之后 OpenVINO 会自动插 f32->f16 转换，无需改 C++ 代码）
    import tempfile
    import os as _os
    tmp = tempfile.mktemp(suffix=".xml")
    ov.save_model(model, tmp, compress_to_fp16=False)
    model = core.read_model(tmp)
    for f in (tmp, tmp.replace(".xml", ".bin")):
        if _os.path.exists(f):
            _os.remove(f)
    print(f"[decompress] 输入类型: {[p.get_element_type().get_type_name() for p in model.inputs]}")

    ds = VideoCalibration(Path(args.video), args.frames)
    calibration_dataset = nncf.Dataset(ds, make_transform())

    print("[quant] NNCF PTQ 量化中...")
    quantized = nncf.quantize(
        model,
        calibration_dataset,
        preset=nncf.QuantizationPreset.PERFORMANCE,
        subset_size=len(ds),
    )

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    ov.save_model(quantized, str(out))
    print(f"[done] 已保存 {out}（同目录生成 {out.with_suffix('.bin')}）")


if __name__ == "__main__":
    sys.exit(main())
