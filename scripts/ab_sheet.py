#!/usr/bin/env python3
"""
OpenFlowSim 盲测 A/B 视觉对比拼图工具 (Gate D: Blind A/B Critique)

随机打乱改前 (old) 与改后 (new) 两张同机位截图的左右顺序，生成隐藏标签的对比图
及独立答案文件 (*.key.json)，用于消除视觉调优中的自评偏见。
"""

from __future__ import annotations

import argparse
import json
import random
import sys
from pathlib import Path
from PIL import Image, ImageDraw


def build_ab_sheet(old_path: Path, new_path: Path, out_path: Path, seed: int | None) -> Path:
    img_old = Image.open(old_path).convert("RGB")
    img_new = Image.open(new_path).convert("RGB")

    # 统一高度便于并排盲测对比
    target_h = max(img_old.height, img_new.height)
    if img_old.height != target_h:
        new_w = int(img_old.width * (target_h / img_old.height))
        img_old = img_old.resize((new_w, target_h), Image.Resampling.LANCZOS)
    if img_new.height != target_h:
        new_w = int(img_new.width * (target_h / img_new.height))
        img_new = img_new.resize((new_w, target_h), Image.Resampling.LANCZOS)

    rng = random.Random(seed)
    swap = rng.choice([False, True])
    left_img, right_img = (img_new, img_old) if swap else (img_old, img_new)
    mapping = {"A_left": "new" if swap else "old", "B_right": "old" if swap else "new"}

    gap = 16
    header_h = 40
    canvas_w = left_img.width + right_img.width + gap * 3
    canvas_h = target_h + header_h + gap * 2

    canvas = Image.new("RGB", (canvas_w, canvas_h), (13, 17, 23))
    draw = ImageDraw.Draw(canvas)
    draw.text((gap + 8, 12), "Candidate A (Left)", fill=(220, 227, 236))
    draw.text((gap * 2 + left_img.width + 8, 12), "Candidate B (Right)", fill=(220, 227, 236))

    canvas.paste(left_img, (gap, header_h + gap))
    canvas.paste(right_img, (gap * 2 + left_img.width, header_h + gap))

    out_path.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out_path)

    key_path = out_path.with_suffix(".key.json")
    key_payload = {
        "sheet": str(out_path),
        "old_source": str(old_path),
        "new_source": str(new_path),
        "mapping": mapping,
    }
    key_path.write_text(json.dumps(key_payload, ensure_ascii=False, indent=2), encoding="utf-8")
    return key_path


def main() -> int:
    parser = argparse.ArgumentParser(description="生成隐藏标签的盲测 A/B 视觉对比图")
    parser.add_argument("--old", required=True, type=Path, help="修改前基线截图")
    parser.add_argument("--new", required=True, type=Path, help="修改后候选截图")
    parser.add_argument("--out", required=True, type=Path, help="输出盲测拼图 PNG 路径")
    parser.add_argument("--seed", type=int, default=None, help="可选随机种子（用于复现实验）")
    args = parser.parse_args()

    key_path = build_ab_sheet(args.old, args.new, args.out, args.seed)
    print(f"[OK] 已生成盲测对比图: {args.out}")
    print(f"[OK] 答案文件已写入（请先盲选再查看）: {key_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
