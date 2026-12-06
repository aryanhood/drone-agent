"""Download VisDrone2019-DET-val and freeze a deterministic 36-image evaluation manifest.

Dataset License: CC BY-NC-SA 3.0 (non-commercial research and educational use only).
Raw images stay in git-ignored `data/visdrone/`; only metadata + ground truth is saved to
`eval/visdrone_subset_36.json`.
"""

from __future__ import annotations

import json
import zipfile
from pathlib import Path
from typing import Any

import httpx
from PIL import Image, ImageStat

VISDRONE_VAL_URL = "https://github.com/ultralytics/assets/releases/download/v0.0.0/VisDrone2019-DET-val.zip"
VISDRONE_LICENSE = "CC BY-NC-SA 3.0 (non-commercial research and educational use only)"

# Official VisDrone object_category IDs:
# 0=ignored, 1=pedestrian, 2=people, 3=bicycle, 4=car, 5=van, 6=truck,
# 7=tricycle, 8=awning-tricycle, 9=bus, 10=motor, 11=others
_PEOPLE_CATS = {1, 2}
_VEHICLE_CATS = {4, 5, 6, 9}
_TWO_WHEELER_CATS = {3, 7, 8, 10}


def parse_visdrone_annotation(ann_path: Path) -> dict[str, int]:
    """Parse one VisDrone .txt annotation file into operational count groups."""
    people = 0
    vehicles = 0
    two_wheelers = 0

    for line in ann_path.read_text(encoding="utf-8").splitlines():
        parts = [p.strip() for p in line.split(",") if p.strip()]
        if len(parts) < 6:
            continue
        score = int(parts[4])
        cat = int(parts[5])
        if score == 0 or cat in (0, 11):
            continue
        if cat in _PEOPLE_CATS:
            people += 1
        elif cat in _VEHICLE_CATS:
            vehicles += 1
        elif cat in _TWO_WHEELER_CATS:
            two_wheelers += 1

    return {
        "people": people,
        "vehicles": vehicles,
        "two_wheelers": two_wheelers,
        "total_objects": people + vehicles + two_wheelers,
    }


def compute_mean_brightness(image_path: Path) -> float:
    """Compute grayscale mean brightness in [0, 255]."""
    with Image.open(image_path) as img:
        gray = img.convert("L")
        return round(float(ImageStat.Stat(gray).mean[0]), 2)


def ensure_visdrone_extracted(data_dir: Path = Path("data/visdrone")) -> tuple[Path, int]:
    """Download and extract VisDrone2019-DET-val.zip if not already present."""
    data_dir.mkdir(parents=True, exist_ok=True)
    zip_path = data_dir / "VisDrone2019-DET-val.zip"
    extract_root = data_dir / "VisDrone2019-DET-val"

    if not zip_path.exists():
        print(f"[VisDrone] Downloading {VISDRONE_VAL_URL} ...")
        with httpx.stream("GET", VISDRONE_VAL_URL, follow_redirects=True, timeout=180.0) as resp:
            resp.raise_for_status()
            with zip_path.open("wb") as fh:
                for chunk in resp.iter_bytes(chunk_size=1024 * 1024):
                    fh.write(chunk)

    size_bytes = zip_path.stat().st_size
    if not (extract_root / "images").exists():
        print(f"[VisDrone] Extracting {zip_path} ({size_bytes} bytes) ...")
        with zipfile.ZipFile(zip_path, "r") as zf:
            zf.extractall(data_dir)
    return extract_root, size_bytes


def build_subset(
    extract_root: Path,
    size_bytes: int,
    *,
    per_slice: int = 9,
    resize_max_dim: int = 1024,
) -> dict[str, Any]:
    """Deterministically select 36 images (9 per slice) across brightness & crowd density."""
    images_dir = extract_root / "images"
    ann_dir = extract_root / "annotations"

    records: list[dict[str, Any]] = []
    for img_path in sorted(images_dir.glob("*.jpg")):
        ann_path = ann_dir / f"{img_path.stem}.txt"
        if not ann_path.exists():
            continue
        gt = parse_visdrone_annotation(ann_path)
        brightness = compute_mean_brightness(img_path)
        records.append(
            {
                "image_name": img_path.name,
                "brightness": brightness,
                "ground_truth": gt,
            }
        )

    if len(records) < per_slice * 4:
        raise RuntimeError(f"Expected >= {per_slice * 4} VisDrone images, found {len(records)}.")

    # Sort by brightness: darkest 30% = "darker", brightest 50% = "bright"
    by_bright = sorted(records, key=lambda r: (r["brightness"], r["image_name"]))
    n = len(by_bright)
    darker_pool = by_bright[: max(per_slice * 2, int(n * 0.30))]
    bright_pool = by_bright[int(n * 0.50) :]

    def _split_density(pool: list[dict[str, Any]], prefix: str) -> list[dict[str, Any]]:
        by_count = sorted(pool, key=lambda r: (r["ground_truth"]["total_objects"], r["image_name"]))
        mid = len(by_count) // 2
        sparse_pick = by_count[:per_slice]
        crowded_pick = by_count[max(mid, len(by_count) - per_slice) :]
        out: list[dict[str, Any]] = []
        for item in sparse_pick:
            out.append({**item, "slice": f"{prefix}_sparse"})
        for item in crowded_pick:
            out.append({**item, "slice": f"{prefix}_crowded"})
        return out

    selected = _split_density(bright_pool, "bright") + _split_density(darker_pool, "darker")
    slice_counts: dict[str, int] = {}
    for row in selected:
        slice_counts[row["slice"]] = slice_counts.get(row["slice"], 0) + 1

    return {
        "dataset": "VisDrone2019-DET-val",
        "license": VISDRONE_LICENSE,
        "source_url": VISDRONE_VAL_URL,
        "download_size_bytes": size_bytes,
        "download_size_mb": round(size_bytes / (1024 * 1024), 2),
        "total_val_images_scanned": len(records),
        "resize_max_dim": resize_max_dim,
        "images_dir": str(images_dir.as_posix()),
        "slice_counts": slice_counts,
        "images": selected,
    }


def main() -> int:
    extract_root, size_bytes = ensure_visdrone_extracted()
    manifest = build_subset(extract_root, size_bytes, per_slice=9, resize_max_dim=1024)
    out_path = Path("eval/visdrone_subset_36.json")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(
        f"[VisDrone] Wrote {out_path} | images={len(manifest['images'])} "
        f"| download={manifest['download_size_mb']} MB ({size_bytes} bytes) "
        f"| slices={manifest['slice_counts']}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
