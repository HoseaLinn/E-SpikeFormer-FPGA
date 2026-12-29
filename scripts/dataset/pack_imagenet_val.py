#!/usr/bin/env python3
"""Cross-platform ImageNet-1K validation dataset & FAT32 SD-card packer for ZCU102 E-SpikeFormer.

Supports Windows and Linux hosts with any ImageNet-1K directory layout:
  1. Standard PyTorch / ImageFolder layout: `<dir>/val/<wnid>/ILSVRC2012_val_*.JPEG`
     (you may pass either `<dir>` or `<dir>/val`)
  2. Official ILSVRC2012 flat validation layout: `<dir>/ILSVRC2012_val_00000001..00050000.JPEG`
     (automatically reordered via `weights/val_canonical_ids.txt` to match `weights/labels.txt`)
  3. Re-staging an existing packed Ethernet chunks directory (10-image, 1,000-image, or monolithic
     `.bin` files) directly into a ready-to-copy FAT32 SD-card tree (`--from-chunks`).

Outputs 10-image Q6 binary chunks (`200,704 B/image` = `2,007,040 B/chunk`; ~9.35 GiB for 50,000 images):
  - Ethernet streaming layout (`--mode eth`): `<out-dir>/chunk_0000.bin .. chunk_4999.bin`
  - FAT32 SD card layout (`--mode sd`): `<sd-out>/BOOT.BIN`, `PAYLOAD/*.BIN`, `TOOLS/LABELS.TXT`,
    and `IMAGES/C0000.BIN .. C4999.BIN`
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
WEIGHTS_DIR = REPO_ROOT / "weights"
BITSTREAM_DIR = REPO_ROOT / "bitstream"
CLASS_INDEX_JSON = WEIGHTS_DIR / "imagenet_class_index.json"
CANONICAL_IDS_TXT = WEIGHTS_DIR / "val_canonical_ids.txt"

IMAGE_BYTES = 200_704  # 3,136 x 64-byte DDR records
PER_CHUNK_DEFAULT = 10
IMAGE_EXTS = {".jpeg", ".jpg", ".png", ".bmp"}
WNID_RE = re.compile(r"^n\d{8}$")
VAL_ID_RE = re.compile(r"^ILSVRC2012_val_0*(\d+)$", re.IGNORECASE)

SD_PAYLOAD_MAP = [
    ("stem_weight.bin", "STEM_W.BIN"),
    ("stem_bias.bin", "STEM_B.BIN"),
    ("conv_weight.bin", "CONV_W.BIN"),
    ("conv_bias.bin", "CONV_B.BIN"),
    ("tf_weight.bin", "TF_W.BIN"),
    ("tf_bias.bin", "TF_B.BIN"),
    ("bpc.bin", "BPC.BIN"),
    ("tf_stream.bin", "TF_STRM.BIN"),
    ("conv_table.bin", "CONV_TBL.BIN"),
]


def load_wnid_order() -> list[str]:
    """Return the canonical 1,000 ImageNet-1K WNIDs ordered by class index 0..999."""
    if not CLASS_INDEX_JSON.is_file():
        return []
    raw = json.loads(CLASS_INDEX_JSON.read_text(encoding="utf-8"))
    return [raw[str(i)][0] for i in range(len(raw))]


def load_canonical_val_ids() -> list[int]:
    """Return the 50,000 1-based ILSVRC2012_val IDs ordered to match `weights/labels.txt`."""
    if not CANONICAL_IDS_TXT.is_file():
        return []
    return [int(ln.strip()) for ln in CANONICAL_IDS_TXT.read_text(encoding="utf-8").splitlines() if ln.strip()]


def _has_wnid_subdirs(path: Path) -> bool:
    return any(d.is_dir() and WNID_RE.match(d.name) for d in path.iterdir())


def _has_direct_images(path: Path) -> bool:
    return any(p.is_file() and p.suffix.lower() in IMAGE_EXTS for p in path.iterdir())


def resolve_val_root(val_root: Path) -> Path:
    """Accept either `<ImageNet>/val` directly or its parent `<ImageNet>` root directory."""
    if _has_wnid_subdirs(val_root) or _has_direct_images(val_root):
        return val_root
    for sub in ("val", "ILSVRC2012_img_val", "validation", "imagenet_val"):
        cand = val_root / sub
        if cand.is_dir() and (_has_wnid_subdirs(cand) or _has_direct_images(cand)):
            print(f"[INFO] Auto-detected validation directory: {cand}", flush=True)
            return cand
    return val_root


def discover_val_images(val_root: Path) -> tuple[list[Path], str]:
    """Return `(ordered_image_paths, layout_desc)` aligned to `weights/labels.txt`."""
    resolved = resolve_val_root(val_root)
    subdirs = [d for d in resolved.iterdir() if d.is_dir()]
    wnid_dirs = {d.name: d for d in subdirs if WNID_RE.match(d.name)}

    # Layout 1: Standard PyTorch ImageFolder `val/<wnid>/ILSVRC2012_val_*.JPEG`
    if wnid_dirs:
        canonical_wnids = load_wnid_order()
        ordered_wnids: list[str] = [w for w in canonical_wnids if w in wnid_dirs]
        seen = set(ordered_wnids)
        extras = sorted(w for w in wnid_dirs if w not in seen)
        ordered_wnids.extend(extras)

        all_imgs: list[Path] = []
        for wnid in ordered_wnids:
            d = wnid_dirs[wnid]
            cls_imgs = sorted(
                (p for p in d.iterdir() if p.is_file() and p.suffix.lower() in IMAGE_EXTS),
                key=lambda p: p.name,
            )
            all_imgs.extend(cls_imgs)

        # Cross-verify against weights/val_canonical_ids.txt when full 50k validation set is present
        canonical_ids = load_canonical_val_ids()
        if canonical_ids and len(all_imgs) == len(canonical_ids):
            parsed_ids = []
            for p in all_imgs:
                m = VAL_ID_RE.match(p.stem)
                if not m:
                    parsed_ids = []
                    break
                parsed_ids.append(int(m.group(1)))
            if parsed_ids:
                matches = sum(a == b for a, b in zip(parsed_ids, canonical_ids))
                if matches != len(canonical_ids):
                    raise RuntimeError(
                        f"WNID subfolder order mismatch vs weights/val_canonical_ids.txt "
                        f"({matches}/{len(canonical_ids)} matched); check {resolved} for missing/extra images."
                    )
                return all_imgs, f"WNID subfolders ({len(ordered_wnids)} classes, verified 50,000/50,000 canonical order)"

        return all_imgs, f"WNID subfolders ({len(ordered_wnids)} classes)"

    # Layout 2 & 3: Flat image directory
    flat = sorted(
        (p for p in resolved.iterdir() if p.is_file() and p.suffix.lower() in IMAGE_EXTS),
        key=lambda p: p.name,
    )
    if not flat:
        return [], "empty"

    # Layout 2: Official raw ILSVRC2012 flat validation directory (`ILSVRC2012_val_00000001..00050000.JPEG`)
    id_to_path: dict[int, Path] = {}
    for p in flat:
        m = VAL_ID_RE.match(p.stem)
        if m:
            id_to_path[int(m.group(1))] = p

    canonical_ids = load_canonical_val_ids()
    if id_to_path and canonical_ids and len(id_to_path) >= len(flat) * 0.9:
        ordered = [id_to_path[cid] for cid in canonical_ids if cid in id_to_path]
        if len(ordered) == len(canonical_ids):
            return ordered, "Flat ILSVRC2012_val_*.JPEG (auto-reordered 50,000/50,000 to canonical weights/labels.txt order)"
        print(
            f"[WARN] Found {len(ordered):,}/{len(canonical_ids):,} ILSVRC2012_val images in {resolved}; "
            "partial flat sets will NOT align index-for-index with weights/labels.txt.",
            file=sys.stderr,
            flush=True,
        )
        return ordered, f"Partial flat ILSVRC2012_val_*.JPEG ({len(ordered):,} images)"

    # Layout 3: Custom non-ImageNet images
    print(
        "[WARN] Images do not follow ImageNet WNID subfolder or ILSVRC2012_val_* naming; "
        "packing in alphabetical filename order (ground-truth accuracy requires matching labels).",
        file=sys.stderr,
        flush=True,
    )
    return flat, f"Custom flat directory ({len(flat):,} images)"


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
        arr = np.asarray(im, dtype=np.float32) / np.float32(255.0)

    norm = ((arr - mean) / std).astype(np.float64)
    scaled = np.where(norm >= 0, np.floor(norm * 64.0 + 0.5), np.ceil(norm * 64.0 - 0.5))
    q6 = np.clip(scaled, -512, 511).astype(np.int64) & 0x3FF  # shape (224, 224, 3)

    # Pack 16 RGB pixels (16 x 30 = 480 bits = 15 u32 words) + 1 zero u32 pad word = 64 B/record
    pix30 = (q6[:, :, 0] | (q6[:, :, 1] << 10) | (q6[:, :, 2] << 20)).astype(np.uint32).reshape(3136, 16)
    words = np.zeros((3136, 16), dtype=np.uint32)
    for slot in range(16):
        bit_pos = slot * 30
        w_idx = bit_pos >> 5
        b_off = bit_pos & 31
        col = pix30[:, slot]
        words[:, w_idx] |= col << np.uint32(b_off)
        if b_off > 2:
            words[:, w_idx + 1] |= col >> np.uint32(32 - b_off)
    return words.astype("<u4", copy=False).tobytes()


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


def _discover_packed_bins(chunks_dir: Path) -> list[tuple[Path, int]]:
    if chunks_dir.is_file():
        sz = chunks_dir.stat().st_size
        if sz >= IMAGE_BYTES and sz % IMAGE_BYTES == 0:
            return [(chunks_dir, sz // IMAGE_BYTES)]
        raise RuntimeError(f"File size ({sz} B) is not a multiple of {IMAGE_BYTES} B: {chunks_dir}")

    bins = sorted(
        p
        for p in chunks_dir.rglob("*")
        if p.is_file()
        and p.suffix.lower() == ".bin"
        and p.stat().st_size >= IMAGE_BYTES
        and p.stat().st_size % IMAGE_BYTES == 0
    )
    return [(p, p.stat().st_size // IMAGE_BYTES) for p in bins]


def convert_existing_chunks_to_sd(chunks_dir: Path, sd_root: Path, max_images: int, overwrite: bool = False) -> None:
    """Convert any packed `.bin` chunk layout (10-img, 1000-img, or single file) into FAT32 SD 10-img chunks."""
    entries = _discover_packed_bins(chunks_dir)
    avail = sum(cnt for _, cnt in entries)
    if avail < max_images:
        raise RuntimeError(
            f"Found only {avail:,} packed images ({len(entries)} files) under {chunks_dir}, need {max_images:,}."
        )
    stage_sd_static_assets(sd_root)
    need_chunks = (max_images + PER_CHUNK_DEFAULT - 1) // PER_CHUNK_DEFAULT
    chunk_bytes = PER_CHUNK_DEFAULT * IMAGE_BYTES

    # Fast path: source files are already 10-image chunks
    if all(cnt == PER_CHUNK_DEFAULT for _, cnt in entries[:need_chunks]) and len(entries) >= need_chunks:
        for idx in range(need_chunks):
            dst = sd_root / "IMAGES" / f"C{idx:04d}.BIN"
            if not overwrite and dst.is_file() and dst.stat().st_size == chunk_bytes:
                continue
            shutil.copy2(entries[idx][0], dst)
            if (idx + 1) % 500 == 0 or (idx + 1) == need_chunks:
                print(f"  Copied {idx + 1:>4d}/{need_chunks} SD chunks -> {sd_root / 'IMAGES'}", flush=True)
        return

    # General streaming slicer: supports 1,000-image chunks (e.g. images_000000_000999.bin) or arbitrary sizes
    buf = bytearray()
    c_idx = 0
    emitted_imgs = 0
    for src_path, _cnt in entries:
        if c_idx >= need_chunks:
            break
        with src_path.open("rb") as fh:
            while c_idx < need_chunks:
                need = chunk_bytes - len(buf)
                piece = fh.read(need)
                if not piece:
                    break
                buf.extend(piece)
                if len(buf) == chunk_bytes:
                    dst = sd_root / "IMAGES" / f"C{c_idx:04d}.BIN"
                    if overwrite or not (dst.is_file() and dst.stat().st_size == chunk_bytes):
                        dst.write_bytes(buf)
                    buf.clear()
                    c_idx += 1
                    emitted_imgs += PER_CHUNK_DEFAULT
                    if c_idx % 500 == 0 or c_idx == need_chunks:
                        print(f"  Staged {c_idx:>4d}/{need_chunks} SD chunks ({emitted_imgs:,} images) -> {sd_root / 'IMAGES'}", flush=True)
    if buf and c_idx < need_chunks:
        if len(buf) < chunk_bytes:
            buf.extend(bytes(chunk_bytes - len(buf)))
        (sd_root / "IMAGES" / f"C{c_idx:04d}.BIN").write_bytes(buf)


def _pack_with_matlab_batched(
    imgs: list[Path],
    out_dir: Path,
    sd_out: Path,
    write_eth: bool,
    write_sd: bool,
    overwrite: bool,
) -> None:
    """Pack images using a single batched MATLAB session (handles CMYK images cleanly via Pillow pre-conversion)."""
    if shutil.which("matlab") is None:
        raise FileNotFoundError("MATLAB executable not found on PATH; use `--backend python` instead.")

    total_chunks = (len(imgs) + PER_CHUNK_DEFAULT - 1) // PER_CHUNK_DEFAULT
    chunk_bytes = PER_CHUNK_DEFAULT * IMAGE_BYTES

    pending_chunks: list[int] = []
    for c_idx in range(total_chunks):
        out_eth = out_dir / f"chunk_{c_idx:04d}.bin"
        out_sd = sd_out / "IMAGES" / f"C{c_idx:04d}.BIN"
        eth_ok = (not write_eth) or (not overwrite and out_eth.is_file() and out_eth.stat().st_size == chunk_bytes)
        sd_ok = (not write_sd) or (not overwrite and out_sd.is_file() and out_sd.stat().st_size == chunk_bytes)
        if eth_ok and sd_ok:
            continue
        if write_eth and write_sd and not overwrite and out_eth.is_file() and out_eth.stat().st_size == chunk_bytes and not sd_ok:
            shutil.copy2(out_eth, out_sd)
            continue
        pending_chunks.append(c_idx)

    if not pending_chunks:
        print(f"All {total_chunks:,} chunks already exist; nothing to pack (use --overwrite to rebuild).", flush=True)
        return

    with tempfile.TemporaryDirectory(prefix="spk_matlab_pack_") as tmp_str:
        tmp_dir = Path(tmp_str)
        # Pre-convert any CMYK images (e.g. ILSVRC2012_val_00019877.JPEG) to temporary RGB PNG so MATLAB imread succeeds
        try:
            from PIL import Image
            has_pil = True
        except ImportError:
            has_pil = False

        cmyk_converted = 0
        manifest_rows: list[str] = ["chunk_idx,slot_idx,source_path"]
        for c_idx in pending_chunks:
            batch = imgs[c_idx * PER_CHUNK_DEFAULT : (c_idx + 1) * PER_CHUNK_DEFAULT]
            for slot_idx, im_p in enumerate(batch):
                src_p = im_p
                if has_pil:
                    try:
                        with Image.open(im_p) as im:
                            if im.mode == "CMYK":
                                rgb_png = tmp_dir / f"cmyk_{c_idx}_{slot_idx}.png"
                                im.convert("RGB").save(rgb_png)
                                src_p = rgb_png
                                cmyk_converted += 1
                    except Exception:
                        pass
                manifest_rows.append(f'{c_idx},{slot_idx},"{src_p.as_posix()}"')

        if cmyk_converted:
            print(f"[INFO] Pre-converted {cmyk_converted} CMYK JPEG(s) to RGB PNG for MATLAB compatibility.", flush=True)

        manifest_csv = tmp_dir / "pack_manifest.csv"
        manifest_csv.write_text("\n".join(manifest_rows) + "\n", encoding="utf-8")

        m_dir = Path(__file__).resolve().parent.as_posix()
        driver_m = tmp_dir / "run_pack_batch.m"
        driver_m.write_text(
            f"""addpath('{m_dir}');
T = readtable('{manifest_csv.as_posix()}', 'TextType', 'string');
c_ids = unique(T.chunk_idx, 'stable');
n_chunks = numel(c_ids);
write_eth = {1 if write_eth else 0};
write_sd  = {1 if write_sd else 0};
eth_dir   = '{out_dir.as_posix()}';
sd_dir    = '{(sd_out / "IMAGES").as_posix()}';
per_chunk = {PER_CHUNK_DEFAULT};
img_bytes = {IMAGE_BYTES};
for k = 1:n_chunks
    cid = c_ids(k);
    sub = T(T.chunk_idx == cid, :);
    sub = sortrows(sub, 'slot_idx');
    buf = zeros(per_chunk * img_bytes, 1, 'uint8');
    for j = 1:height(sub)
        [~, payload] = v5_pack_preprocessed_image(sub.source_path(j), "");
        base = (j - 1) * img_bytes;
        buf(base + 1 : base + img_bytes) = payload;
    end
    if write_eth
        fp = fopen(sprintf('%s/chunk_%04d.bin', eth_dir, cid), 'w', 'ieee-le');
        fwrite(fp, buf, 'uint8');
        fclose(fp);
    end
    if write_sd
        fp = fopen(sprintf('%s/C%04d.BIN', sd_dir, cid), 'w', 'ieee-le');
        fwrite(fp, buf, 'uint8');
        fclose(fp);
    end
    if mod(k, 100) == 0 || k == n_chunks
        fprintf('  [%4d/%d] MATLAB packed chunk_%04d.bin\\n', k, n_chunks, cid);
    end
end
""",
            encoding="utf-8",
        )
        print(
            f"Launching single batched MATLAB session for {len(pending_chunks):,} chunks "
            f"({len(pending_chunks) * PER_CHUNK_DEFAULT:,} images)...",
            flush=True,
        )
        subprocess.run(["matlab", "-batch", f"run('{driver_m.as_posix()}');"], check=True)


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Pack ImageNet-1K validation images for ZCU102 Gigabit Ethernet streaming or FAT32 SD card"
    )
    ap.add_argument(
        "--imagenet-val",
        type=Path,
        default=None,
        help="Path to ImageNet-1K validation directory (supports `<dir>/val/<wnid>/*.JPEG`, `<dir>` containing `val/`, or flat `ILSVRC2012_val_*.JPEG`)",
    )
    ap.add_argument(
        "--from-chunks",
        type=Path,
        default=None,
        help="Existing packed chunks directory (or `.bin` file) to populate a FAT32 SD card tree without re-decoding JPEGs",
    )
    ap.add_argument(
        "--mode",
        choices=["eth", "sd", "both"],
        default="eth",
        help="Target output layout: eth (1GbE chunks), sd (FAT32 SD card root), or both (default: eth)",
    )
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
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 4) // 2), help="Parallel worker processes (python backend)")
    ap.add_argument(
        "--backend",
        choices=["python", "matlab"],
        default="python",
        help="Preprocessing backend: python (fast Pillow+NumPy, default, ~74.0%% Top-1) or matlab (single-session bit-exact MATLAB imresize for Golden SHA-256)",
    )
    ap.add_argument("--overwrite", action="store_true", help="Overwrite already-packed chunk files instead of resuming")
    args = ap.parse_args()

    if args.from_chunks is not None:
        src = args.from_chunks.resolve()
        dst = args.sd_out.resolve()
        print(f"Staging FAT32 SD card layout at {dst} from {src} ...", flush=True)
        convert_existing_chunks_to_sd(src, dst, args.images, overwrite=args.overwrite)
        print(f"SD card directory ready: {dst}", flush=True)
        print("Next step: copy the contents of that folder to your FAT32 SD card root, insert into ZCU102 J100, and run `python run_sd.py`.", flush=True)
        return 0

    if args.imagenet_val is None or not args.imagenet_val.is_dir():
        raise FileNotFoundError(
            "Pass --imagenet-val <ImageNet_val_dir> (or --from-chunks <packed_chunks_dir>).\n"
            "Example: python scripts/dataset/pack_imagenet_val.py --imagenet-val /path/to/ImageNet/val --mode eth"
        )

    imgs, layout_desc = discover_val_images(args.imagenet_val.resolve())
    if len(imgs) < args.images:
        raise RuntimeError(
            f"Found only {len(imgs):,} images under {args.imagenet_val} ({layout_desc}), fewer than --images {args.images:,}."
        )
    imgs = imgs[: args.images]
    print(f"[INFO] Discovered {len(imgs):,} images: {layout_desc}", flush=True)

    write_eth = args.mode in ("eth", "both")
    write_sd = args.mode in ("sd", "both")
    out_dir = args.out_dir.resolve()
    sd_out = args.sd_out.resolve()

    if write_eth:
        out_dir.mkdir(parents=True, exist_ok=True)
    if write_sd:
        stage_sd_static_assets(sd_out)

    total_chunks = (len(imgs) + PER_CHUNK_DEFAULT - 1) // PER_CHUNK_DEFAULT
    chunk_bytes = PER_CHUNK_DEFAULT * IMAGE_BYTES

    if args.backend == "matlab":
        print(f"Packing {len(imgs):,} images ({total_chunks:,} chunks) using [MATLAB batched exact imresize] ...", flush=True)
        _pack_with_matlab_batched(imgs, out_dir, sd_out, write_eth, write_sd, args.overwrite)
    else:
        try:
            import numpy as _np  # noqa: F401
            from PIL import Image as _Image  # noqa: F401
        except ImportError as exc:
            raise ImportError(
                f"Missing Python dependency ({exc}); run `pip install -r requirements.txt` first."
            ) from exc

        print(
            f"Packing {len(imgs):,} images ({total_chunks:,} chunks, ~{len(imgs) * IMAGE_BYTES / (1024**3):.2f} GiB/layout) "
            f"using [Python Pillow+NumPy, workers={args.workers}] ...",
            flush=True,
        )
        pending_chunks: list[int] = []
        skipped = 0
        for c_idx in range(total_chunks):
            out_eth = out_dir / f"chunk_{c_idx:04d}.bin"
            out_sd = sd_out / "IMAGES" / f"C{c_idx:04d}.BIN"
            eth_ok = (not write_eth) or (not args.overwrite and out_eth.is_file() and out_eth.stat().st_size == chunk_bytes)
            sd_ok = (not write_sd) or (not args.overwrite and out_sd.is_file() and out_sd.stat().st_size == chunk_bytes)
            if eth_ok and sd_ok:
                skipped += 1
                continue
            if write_eth and write_sd and not args.overwrite and out_eth.is_file() and out_eth.stat().st_size == chunk_bytes and not sd_ok:
                shutil.copy2(out_eth, out_sd)
                skipped += 1
                continue
            pending_chunks.append(c_idx)

        if skipped:
            print(f"[INFO] Resuming: skipped {skipped:,}/{total_chunks:,} already-packed chunks.", flush=True)

        if pending_chunks:
            with concurrent.futures.ProcessPoolExecutor(max_workers=args.workers) as pool:
                for b0 in range(0, len(pending_chunks), 20):
                    batch_cids = pending_chunks[b0 : b0 + 20]
                    slice_imgs: list[str] = []
                    counts: list[int] = []
                    for c_idx in batch_cids:
                        sub = imgs[c_idx * PER_CHUNK_DEFAULT : (c_idx + 1) * PER_CHUNK_DEFAULT]
                        slice_imgs.extend(str(p) for p in sub)
                        counts.append(len(sub))
                    packed_list = list(pool.map(pack_single_image_python, slice_imgs, chunksize=10))
                    pos = 0
                    for c_idx, cnt in zip(batch_cids, counts):
                        part = packed_list[pos : pos + cnt]
                        pos += cnt
                        blob = b"".join(part)
                        if cnt < PER_CHUNK_DEFAULT:
                            blob += bytes((PER_CHUNK_DEFAULT - cnt) * IMAGE_BYTES)
                        if write_eth:
                            (out_dir / f"chunk_{c_idx:04d}.bin").write_bytes(blob)
                        if write_sd:
                            (sd_out / "IMAGES" / f"C{c_idx:04d}.BIN").write_bytes(blob)
                    done_chunks = skipped + b0 + len(batch_cids)
                    print(
                        f"  [{done_chunks:>4d}/{total_chunks}] packed ({min(len(imgs), done_chunks * PER_CHUNK_DEFAULT):,} images)",
                        flush=True,
                    )

    print("\nDataset packing complete.", flush=True)
    default_eth = (REPO_ROOT / "local_datasets/imagenet50k_chunks").resolve()
    if write_eth:
        if out_dir == default_eth:
            print("  Next (1GbE mode): python run_eth.py", flush=True)
        else:
            print(f'  Next (1GbE mode): python run_eth.py --dataset-dir "{out_dir}"', flush=True)
    if write_sd:
        print(
            f'  Next (SD mode)  : copy all files inside "{sd_out}" to your FAT32 SD card root, '
            "insert into ZCU102 J100, and run `python run_sd.py`.",
            flush=True,
        )
    if args.backend == "python":
        print(
            "  Note            : Python Pillow bicubic achieves ~74.0% Top-1; for 100% byte-exact Golden SHA-256 "
            "against MATLAB-packed inputs, re-pack with `--backend matlab`.",
            flush=True,
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
