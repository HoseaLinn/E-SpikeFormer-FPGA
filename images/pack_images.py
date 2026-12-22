#!/usr/bin/env python3
"""Pack raw RGB images (JPEG/PNG) into the 200,704-byte/image 512-bit Q6 binary format
consumed by `sim/tb_ten.sv` (`weights/campaign10.bin`).
"""

from __future__ import annotations

import argparse
from pathlib import Path
import numpy as np
from PIL import Image

MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)
IMAGE_BYTES = 200_704


def pack_single_image(img_path: Path) -> bytes:
    with Image.open(img_path) as im:
        im = im.convert("RGB")
        w, h = im.size
        scale = 256.0 / float(min(h, w))
        im = im.resize((int(round(w * scale)), int(round(h * scale))), Image.Resampling.BICUBIC)
        left = (im.width - 224) // 2
        top = (im.height - 224) // 2
        im = im.crop((left, top, left + 224, top + 224))
        arr = np.asarray(im, dtype=np.float32) / 255.0

    q6 = np.clip(np.round(((arr - MEAN) / STD) * 64.0), -512, 511).astype(np.int64) & 0x3FF
    pix30 = (q6[:, :, 0] | (q6[:, :, 1] << 10) | (q6[:, :, 2] << 20)).reshape(3136, 16)
    buf = bytearray(IMAGE_BYTES)
    for rec_idx in range(3136):
        acc = 0
        row = pix30[rec_idx]
        for slot in range(16):
            acc |= int(row[slot]) << (slot * 30)
        base = rec_idx * 64
        buf[base : base + 60] = acc.to_bytes(60, byteorder="little")
    return bytes(buf)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--images-dir", type=Path, default=Path(__file__).resolve().parent)
    ap.add_argument("--out", type=Path, default=Path(__file__).resolve().parents[1] / "weights/campaign10.bin")
    args = ap.parse_args()

    imgs = sorted(p for p in args.images_dir.iterdir() if p.suffix.lower() in {".jpeg", ".jpg", ".png"})
    if not imgs:
        raise FileNotFoundError(f"No images found in {args.images_dir}")
    payload = b"".join(pack_single_image(p) for p in imgs)
    args.out.write_bytes(payload)
    print(f"Packed {len(imgs)} images ({len(payload):,} bytes) -> {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
