#!/usr/bin/env python3
"""Cross-platform ImageNet-1K validation dataset & FAT32 SD-card packer for ZCU102 E-SpikeFormer.

Supports two workflows on any Windows or Linux PC:
1. Pack raw ImageNet-1K validation JPEGs (`ILSVRC2012_val_*.JPEG` or `val/<wnid>/*.JPEG`)
   into 10-image Q6 binary chunks (`200,704 B/image` = `2,007,040 B/chunk`):
   - Ethernet streaming layout (`--mode eth`): `chunk_0000.bin .. chunk_4999.bin`
   - FAT32 SD card layout (`--mode sd`): complete SD directory with `BOOT.BIN`,
     `PAYLOAD/*.BIN`, `TOOLS/LABELS.TXT`, and `IMAGES/C0000.BIN .. C4999.BIN`
2. Stage a ready-to-copy FAT32 SD card directly from an existing Ethernet `chunks/` folder
   without re-decoding JPEGs (`--from-chunks <chunks_dir> --sd-out <sd_dir>`).
"""

from __future__ import annotations

import argparse
import concurrent.futures
import math
import os
import shutil
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
WEIGHTS_DIR = REPO_ROOT / "weights"
BITSTREAM_DIR = REPO_ROOT / "bitstream"

IMAGE_BYTES = 200_704  # 3,136 x 64-byte DDR records
PER_CHUNK_DEFAULT = 10
IMAGE_EXTS = {".jpeg", ".jpg", ".png", ".bmp"}

SD_PAYLOAD_MAP = [
    ("stem_weight.bin", "STEM_W.BIN"),
    ("stem_bias.bin", "STEM_B.BIN"),
    ("conv_weight.bin", "CONV_W.BIN"),
    ("conv_bias.bin", "CONV_B.BIN"),
    ("tf_weight.bin", "TF_W.BIN"),
    ("tf_bias.bin", "TF_B.BIN"),
    ("bpc.bin", "BPC.BIN"),
]


def discover_val_images(val_root: Path) -> list[Path]:
    """Return sorted ImageNet-1K validation images from flat or WNID-subfolder layout."""
    subdirs = sorted(d for d in val_root.iterdir() if d.is_dir())
    if subdirs and any(d.name.startswith("n0") for d in subdirs):
        # Standard PyTorch ImageFolder `val/<wnid>/ILSVRC2012_val_XXXXXXXX.JPEG`
        all_imgs = [p for d in subdirs for p in d.iterdir() if p.is_file() and p.suffix.lower() in IMAGE_EXTS]
        # Sort by ILSVRC2012_val_XXXXXXXX filename so sequence 0..49999 matches weights/labels.txt
        all_imgs.sort(key=lambda p: p.name)
        return all_imgs
    flat = sorted(
        (p for p in val_root.iterdir() if p.is_file() and p.suffix.lower() in IMAGE_EXTS),
        key=lambda p: p.name,
    )
    return flat


def pack_single_image_python(img_path_str: str) -> bytes:
    """Preprocess and pack one RGB image into the exact 200,704-byte 512-bit Q6 DDR layout."""
    import numpy as np
    from PIL import Image

    mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
    std = np.array([0.229, 0.224, 0.225], dtype=np.float32)

    with Image.open(img_path_str) as im:
        im = im.convert("RGB")
        w, h = im.size
        scale = 256.0 / float(min(h, w))
        new_h = int(math.floor(h * scale + 0.5))
        new_w = int(math.floor(w * scale + 0.5))
        resample = getattr(Image, "Resampling", Image).BICUBIC
        im = im.resize((new_w, new_h), resample=resample)
        left = (new_w - 224) // 2
        top = (new_h - 224) // 2
        im = im.crop((left, top, left + 224, top + 224))
        arr = np.asarray(im, dtype=np.float32) / 255.0

    norm = (arr - mean) / std
    scaled = np.where(norm >= 0, np.floor(norm * 64.0 + 0.5), np.ceil(norm * 64.0 - 0.5))
    q6 = np.clip(scaled, -512, 511).astype(np.int64) & 0x3FF  # shape (224, 224, 3)

    # Pack 16 pixels (480 bits = 60 bytes) + 4 zero bytes into each of 3,136 64-byte records
    pix30 = (q6[:, :, 0] | (q6[:, :, 1] << 10) | (q6[:, :, 2] << 20)).reshape(3136, 16)
    rec_bytes = bytearray(IMAGE_BYTES)
    for rec_idx in range(3136):
        row = pix30[rec_idx]
        acc = 0
        for slot in range(16):
            acc |= int(row[slot]) << (slot * 30)
        base = rec_idx * 64
        rec_bytes[base : base + 60] = acc.to_bytes(60, byteorder="little")
    return bytes(rec_bytes)


def stage_sd_static_assets(sd_root: Path) -> None:
    """Copy BOOT.BIN, PAYLOAD/*.BIN, and TOOLS/LABELS.TXT into SD card root directory."""
    (sd_root / "PAYLOAD").mkdir(parents=True, exist_ok=True)
    (sd_root / "TOOLS").mkdir(parents=True, exist_ok=True)
    (sd_root / "IMAGES").mkdir(parents=True, exist_ok=True)

    boot_bin = BITSTREAM_DIR / "BOOT.BIN"
    if boot_bin.is_file():
        shutil.copy2(boot_bin, sd_root / "BOOT.BIN")
    for src_name, dst_name in SD_PAYLOAD_MAP:
        shutil.copy2(WEIGHTS_DIR / src_name, sd_root / "PAYLOAD" / dst_name)
    shutil.copy2(WEIGHTS_DIR / "labels.txt", sd_root / "TOOLS/LABELS.TXT")


def convert_existing_chunks_to_sd(chunks_dir: Path, sd_root: Path, max_images: int) -> None:
    bins = sorted(
        p for p in chunks_dir.iterdir()
        if p.is_file() and p.suffix.lower() == ".bin" and p.stat().st_size == PER_CHUNK_DEFAULT * IMAGE_BYTES
    )
    need_chunks = (max_images + PER_CHUNK_DEFAULT - 1) // PER_CHUNK_DEFAULT
    if len(bins) < need_chunks:
        raise RuntimeError(f"Found {len(bins)} 10-image chunk files in {chunks_dir}, need {need_chunks}")
    stage_sd_static_assets(sd_root)
    for idx in range(need_chunks):
        shutil.copy2(bins[idx], sd_root / "IMAGES" / f"C{idx:04d}.BIN")
        if (idx + 1) % 500 == 0 or (idx + 1) == need_chunks:
            print(f"  Copied {idx + 1:>4d}/{need_chunks} SD chunks -> {sd_root / 'IMAGES'}", flush=True)


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Pack ImageNet-1K validation images for ZCU102 Gigabit Ethernet streaming or FAT32 SD card"
    )
    ap.add_argument("--imagenet-val", type=Path, default=None, help="Directory containing ImageNet-1K validation JPEGs")
    ap.add_argument("--from-chunks", type=Path, default=None, help="Existing packed chunks/ directory to populate SD card")
    ap.add_argument("--mode", choices=["eth", "sd", "both"], default="eth", help="Target layout: eth, sd, or both")
    ap.add_argument(
        "--out-dir",
        type=Path,
        default=REPO_ROOT / "local_datasets/imagenet50k_chunks",
        help="Output directory for Ethernet chunks (default: local_datasets/imagenet50k_chunks)",
    )
    ap.add_argument(
        "--sd-out",
        type=Path,
        default=REPO_ROOT / "local_datasets/sd_card_fat32",
        help="Output directory for FAT32 SD card root (default: local_datasets/sd_card_fat32)",
    )
    ap.add_argument("--images", type=int, default=50000, help="Number of images to pack (default: 50000)")
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 4) // 2), help="Parallel worker processes")
    ap.add_argument(
        "--backend",
        choices=["auto", "matlab", "python"],
        default="auto",
        help="Preprocessing backend: matlab (bit-exact MATLAB imresize) or python (Pillow+NumPy)",
    )
    args = ap.parse_args()

    if args.from_chunks is not None:
        print(f"Staging FAT32 SD card layout at {args.sd_out} from {args.from_chunks} ...", flush=True)
        convert_existing_chunks_to_sd(args.from_chunks.resolve(), args.sd_out.resolve(), args.images)
        print(f"SD card directory ready: {args.sd_out.resolve()}", flush=True)
        return 0

    if args.imagenet_val is None or not args.imagenet_val.is_dir():
        raise FileNotFoundError("Pass --imagenet-val <ImageNet_val_dir> (or --from-chunks <chunks_dir>).")

    imgs = discover_val_images(args.imagenet_val.resolve())
    if len(imgs) < args.images:
        raise RuntimeError(f"Found {len(imgs)} images under {args.imagenet_val}, fewer than --images {args.images}")
    imgs = imgs[: args.images]

    use_matlab = (args.backend == "matlab") or (args.backend == "auto" and shutil.which("matlab") is not None)
    write_eth = args.mode in ("eth", "both")
    write_sd = args.mode in ("sd", "both")

    if write_eth:
        args.out_dir.mkdir(parents=True, exist_ok=True)
    if write_sd:
        stage_sd_static_assets(args.sd_out)

    total_chunks = (len(imgs) + PER_CHUNK_DEFAULT - 1) // PER_CHUNK_DEFAULT
    backend_name = "MATLAB exact imresize" if use_matlab else "Python Pillow+NumPy"
    print(f"Packing {len(imgs):,} images ({total_chunks:,} chunks) using [{backend_name}] ...", flush=True)

    if use_matlab:
        m_dir = Path(__file__).resolve().parent.as_posix()
        for c_idx in range(total_chunks):
            batch = imgs[c_idx * PER_CHUNK_DEFAULT : (c_idx + 1) * PER_CHUNK_DEFAULT]
            out_eth = args.out_dir / f"chunk_{c_idx:04d}.bin"
            out_sd = args.sd_out / "IMAGES" / f"C{c_idx:04d}.BIN"
            if write_eth and out_eth.is_file() and out_eth.stat().st_size == len(batch) * IMAGE_BYTES:
                if write_sd and not out_sd.is_file():
                    shutil.copy2(out_eth, out_sd)
                continue
            tmp_bins = []
            m_cmds = [f"addpath('{m_dir}');"]
            for j, im_p in enumerate(batch):
                tb = (args.out_dir if write_eth else args.sd_out) / f".tmp_{c_idx}_{j}.bin"
                tmp_bins.append(tb)
                m_cmds.append(f"v5_pack_preprocessed_image('{im_p.as_posix()}', '{tb.as_posix()}');")
            subprocess.run(["matlab", "-batch", " ".join(m_cmds)], check=True, stdout=subprocess.DEVNULL)
            blob = b"".join(tb.read_bytes() for tb in tmp_bins)
            for tb in tmp_bins:
                tb.unlink(missing_ok=True)
            if len(batch) < PER_CHUNK_DEFAULT:
                blob += bytes((PER_CHUNK_DEFAULT - len(batch)) * IMAGE_BYTES)
            if write_eth:
                out_eth.write_bytes(blob)
            if write_sd:
                out_sd.write_bytes(blob)
            if (c_idx + 1) % 100 == 0 or (c_idx + 1) == total_chunks:
                print(f"  [{c_idx + 1:>4d}/{total_chunks}] packed ({(c_idx + 1) * len(batch):,} images)", flush=True)
    else:
        with concurrent.futures.ProcessPoolExecutor(max_workers=args.workers) as pool:
            for b0 in range(0, total_chunks, 20):
                b1 = min(total_chunks, b0 + 20)
                slice_imgs = [str(p) for p in imgs[b0 * PER_CHUNK_DEFAULT : b1 * PER_CHUNK_DEFAULT]]
                packed_list = list(pool.map(pack_single_image_python, slice_imgs, chunksize=10))
                for c_idx in range(b0, b1):
                    loc0 = (c_idx - b0) * PER_CHUNK_DEFAULT
                    part = packed_list[loc0 : loc0 + PER_CHUNK_DEFAULT]
                    blob = b"".join(part)
                    if len(part) < PER_CHUNK_DEFAULT:
                        blob += bytes((PER_CHUNK_DEFAULT - len(part)) * IMAGE_BYTES)
                    if write_eth:
                        (args.out_dir / f"chunk_{c_idx:04d}.bin").write_bytes(blob)
                    if write_sd:
                        (args.sd_out / "IMAGES" / f"C{c_idx:04d}.BIN").write_bytes(blob)
                print(f"  [{b1:>4d}/{total_chunks}] packed ({min(len(imgs), b1 * PER_CHUNK_DEFAULT):,} images)", flush=True)

    print("Dataset packing complete.", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
