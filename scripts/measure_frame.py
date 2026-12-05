#!/usr/bin/env python3
"""
OpenFlowSim 视觉量化门禁脚本 (Gate C: Deterministic Visual Gate)

依据 docs/VISUAL_STYLE_SPEC.md 与 docs/VERIFICATION_GATE.md，对 OpenGL 离屏抓帧
PNG 执行客观底线指标校验（Gate, not Proof）。
返回退出码：0 = PASS，1 = FAIL。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
import numpy as np
from PIL import Image

# 锁定 6 色核心调色板（对齐 docs/VISUAL_STYLE_SPEC.md）
LOCKED_PALETTE_RGB = np.array(
    [
        [13, 17, 23],    # bgDeep      #0D1117
        [27, 34, 44],    # roadSurface #1B222C
        [42, 52, 65],    # gridLine    #2A3441
        [220, 227, 236], # laneMarking #DCE3EC
        [148, 163, 184], # npcVehicle  #94A3B8
        [0, 210, 255],   # egoAccent   #00D2FF
        [255, 77, 79],   # alertBrake  #FF4D4F
    ],
    dtype=np.float32,
)

BG_DEEP_RGB = LOCKED_PALETTE_RGB[0]


def measure_image(image_path: Path) -> dict:
    """计算单张渲染帧的视觉门禁指标（含 Alpha 通道完整性断言）并返回诊断报告。"""
    raw_img = Image.open(image_path)
    min_alpha = 255
    transparent_pct = 0.0
    if "A" in raw_img.getbands():
        alpha_arr = np.asarray(raw_img.getchannel("A"), dtype=np.uint8)
        min_alpha = int(alpha_arr.min())
        transparent_pct = float(np.mean(alpha_arr < 255) * 100.0)

    img = raw_img.convert("RGB")
    arr = np.asarray(img, dtype=np.float32)  # (H, W, 3)

    # 1. Rec.709 相对亮度与分位数
    luma = 0.2126 * arr[:, :, 0] + 0.7152 * arr[:, :, 1] + 0.0722 * arr[:, :, 2]
    p5_luma = float(np.percentile(luma, 5))
    p50_luma = float(np.percentile(luma, 50))
    p95_luma = float(np.percentile(luma, 95))

    # 2. 纯白过曝裁切像素占比
    clipped_white_pct = float(np.mean(np.all(arr >= 252.0, axis=-1)) * 100.0)

    # 3. 非背景像素占比（欧氏距离偏离 bgDeep > 12 视为有效渲染内容）
    bg_dist = np.linalg.norm(arr - BG_DEEP_RGB[None, None, :], axis=-1)
    non_bg_ratio = float(np.mean(bg_dist > 12.0) * 100.0)

    # 4. 刺眼报错色检测（Shader 报错品红 #FF00FF 或刺眼纯绿 #00FF00）
    r, g, b = arr[:, :, 0], arr[:, :, 1], arr[:, :, 2]
    is_magenta = (r > 220.0) & (g < 45.0) & (b > 220.0)
    is_toxic_green = (r < 45.0) & (g > 220.0) & (b < 45.0)
    toxic_color_pct = float(np.mean(is_magenta | is_toxic_green) * 100.0)

    # 5. 边缘梯度能量（防止退化为无几何细节的纯平色块）
    gx = np.abs(np.diff(luma, axis=1))
    gy = np.abs(np.diff(luma, axis=0))
    edge_energy = float(0.5 * (np.mean(gx) + np.mean(gy)))

    # 6. 与锁定调色板的最近色差均值（降采样加速，保证确定性）
    sampled = arr[::4, ::4, :].reshape(-1, 3)
    dists = np.linalg.norm(sampled[:, None, :] - LOCKED_PALETTE_RGB[None, :, :], axis=-1)
    palette_drift = float(np.mean(np.min(dists, axis=-1)))

    # 门禁判定
    failures: list[str] = []
    if min_alpha < 255:
        failures.append(f"alpha 通道存在透明像素 (min_alpha={min_alpha}, 占比 {transparent_pct:.2f}%)，会导致外部查看器合成发灰")
    if non_bg_ratio < 5.0 or non_bg_ratio > 92.0:
        failures.append(f"non_bg_ratio={non_bg_ratio:.2f}% 超出合格区间 [5.0%, 92.0%]")
    if p5_luma < 8.0:
        failures.append(f"p5_luma={p5_luma:.2f} < 8.0 (画面暗部死黑)")
    if p95_luma > 245.0:
        failures.append(f"p95_luma={p95_luma:.2f} > 245.0 (画面亮部过曝)")
    if clipped_white_pct > 3.0:
        failures.append(f"clipped_white_pct={clipped_white_pct:.2f}% > 3.0%")
    if toxic_color_pct > 1.0:
        failures.append(f"toxic_color_pct={toxic_color_pct:.2f}% > 1.0% (疑似报错品红或刺眼纯绿)")
    if edge_energy < 1.0:
        failures.append(f"edge_energy={edge_energy:.2f} < 1.0 (缺乏清晰几何边缘)")
    if palette_drift > 65.0:
        failures.append(f"palette_drift={palette_drift:.2f} > 65.0 (色调严重偏离锁定规格卡)")

    return {
        "file": str(image_path),
        "resolution": [img.width, img.height],
        "status": "PASS" if not failures else "FAIL",
        "metrics": {
            "min_alpha": min_alpha,
            "transparent_pct": round(transparent_pct, 3),
            "non_bg_ratio_pct": round(non_bg_ratio, 2),
            "p5_luma": round(p5_luma, 2),
            "p50_luma": round(p50_luma, 2),
            "p95_luma": round(p95_luma, 2),
            "clipped_white_pct": round(clipped_white_pct, 3),
            "toxic_color_pct": round(toxic_color_pct, 3),
            "edge_energy": round(edge_energy, 2),
            "palette_drift": round(palette_drift, 2),
        },
        "failures": failures,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="OpenFlowSim 视觉量化门禁校验 (Gate C)")
    parser.add_argument("images", nargs="+", type=Path, help="待检查的 PNG 渲染帧路径")
    parser.add_argument("--json", action="store_true", help="以 JSON 格式输出完整报告")
    args = parser.parse_args()

    reports = []
    all_passed = True
    for img_path in args.images:
        if not img_path.exists():
            reports.append({"file": str(img_path), "status": "FAIL", "failures": ["文件不存在"]})
            all_passed = False
            continue
        rep = measure_image(img_path)
        reports.append(rep)
        if rep["status"] != "PASS":
            all_passed = False

    if args.json:
        print(json.dumps({"passed": all_passed, "reports": reports}, ensure_ascii=False, indent=2))
    else:
        for rep in reports:
            print(f"[{rep['status']}] {rep['file']}")
            if "metrics" in rep:
                m = rep["metrics"]
                print(
                    f"  non_bg={m['non_bg_ratio_pct']}% | luma(p5/p50/p95)={m['p5_luma']}/{m['p50_luma']}/{m['p95_luma']} | "
                    f"white={m['clipped_white_pct']}% | toxic={m['toxic_color_pct']}% | "
                    f"edge={m['edge_energy']} | drift={m['palette_drift']}"
                )
            for reason in rep.get("failures", []):
                print(f"  -> 失败原因: {reason}")

    return 0 if all_passed else 1


if __name__ == "__main__":
    sys.exit(main())
