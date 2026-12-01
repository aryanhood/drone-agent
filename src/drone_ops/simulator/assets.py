"""Deterministic generator for realistic 960x540 aerial EO/thermal inspection frames."""

from __future__ import annotations

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter


def _base_industrial_yard(seed: int, dark_mode: bool = False) -> Image.Image:
    """Create a realistic top-down / oblique aerial industrial yard canvas."""
    rng = np.random.default_rng(seed)
    w, h = 960, 540
    # Subtle textured asphalt / gravel background
    base_val = 34 if dark_mode else 58
    noise = rng.normal(loc=base_val, scale=6.0, size=(h, w, 1)).clip(15, 95).astype(np.uint8)
    rgb = np.repeat(noise, 3, axis=2)
    # Slight cool slate tint
    rgb[:, :, 2] = np.clip(rgb[:, :, 2].astype(np.int16) + 8, 0, 255).astype(np.uint8)
    img = Image.fromarray(rgb, mode="RGB")
    draw = ImageDraw.Draw(img)

    # Access road & yard lane markings
    road_col = (44, 48, 54) if dark_mode else (72, 76, 82)
    draw.rectangle([0, 340, 960, 440], fill=road_col)
    for x in range(20, 940, 64):
        draw.rectangle([x, 388, x + 32, 392], fill=(135, 130, 105))

    # Perimeter fence line + posts
    fence_col = (105, 112, 120)
    draw.line([(0, 145), (960, 145)], fill=fence_col, width=3)
    for x in range(0, 960, 48):
        draw.rectangle([x - 2, 138, x + 2, 152], fill=(140, 148, 156))

    # Industrial storage tanks / buildings
    draw.rectangle([80, 190, 270, 310], fill=(64, 70, 78), outline=(105, 112, 120), width=2)
    draw.ellipse([330, 180, 455, 305], fill=(78, 84, 92), outline=(120, 128, 136), width=2)
    draw.ellipse([345, 195, 440, 290], fill=(66, 72, 80), outline=(95, 102, 110), width=1)
    draw.rectangle([710, 175, 890, 295], fill=(58, 64, 72), outline=(98, 104, 112), width=2)

    # Subtle HUD corner brackets (EO/IR telemetry feel)
    hud = (130, 138, 145)
    for (cx, cy, dx, dy) in [
        (24, 24, 22, 22),
        (w - 24, 24, -22, 22),
        (24, h - 24, 22, -22),
        (w - 24, h - 24, -22, -22),
    ]:
        draw.line([(cx, cy), (cx + dx, cy)], fill=hud, width=2)
        draw.line([(cx, cy), (cx, cy + dy)], fill=hud, width=2)
    return img


def _draw_north_gate_intruder(path: Path) -> None:
    img = _base_industrial_yard(seed=101, dark_mode=True)
    draw = ImageDraw.Draw(img)

    # Guard shack + gate opening
    draw.rectangle([500, 112, 600, 165], fill=(76, 82, 90), outline=(135, 142, 150), width=2)
    draw.line([(470, 145), (530, 92)], fill=(195, 110, 48), width=4)  # Open barrier arm

    # Unauthorized warm thermal pickup truck + person silhouette inside North Gate
    # Warm thermal-orange / amber signature so both VLM & offline CV localize cleanly
    draw.rounded_rectangle([545, 218, 675, 292], radius=10, fill=(232, 108, 42), outline=(255, 195, 120), width=3)
    draw.rectangle([558, 228, 608, 282], fill=(248, 168, 72))  # Warm engine hood
    draw.ellipse([688, 250, 714, 276], fill=(252, 132, 54), outline=(255, 220, 160), width=2)  # Person heat signature

    img.save(path, format="PNG")


def _draw_steam_vent_artifact(path: Path) -> None:
    img = _base_industrial_yard(seed=202, dark_mode=False)
    draw = ImageDraw.Draw(img)

    # Refinery pipe manifold at Sector B
    for y in (215, 232, 249):
        draw.rectangle([475, y, 705, y + 9], fill=(118, 126, 134), outline=(152, 160, 168), width=1)
    draw.rectangle([568, 198, 594, 272], fill=(140, 146, 154), outline=(180, 188, 194), width=2)

    # Bright white/warm steam plume venting from pressure valve (classic false positive!)
    plume = Image.new("RGBA", img.size, (0, 0, 0, 0))
    pdraw = ImageDraw.Draw(plume)
    blobs = [
        (540, 165, 645, 240, (248, 248, 248, 250)),
        (565, 130, 685, 220, (245, 246, 248, 245)),
        (600, 100, 725, 195, (240, 242, 245, 235)),
        (558, 182, 616, 230, (255, 230, 200, 240)),
    ]
    for x1, y1, x2, y2, col in blobs:
        pdraw.ellipse([x1, y1, x2, y2], fill=col)
    plume = plume.filter(ImageFilter.GaussianBlur(radius=4))

    merged = Image.alpha_composite(img.convert("RGBA"), plume).convert("RGB")
    merged.save(path, format="PNG")


def _draw_low_vis_glare(path: Path) -> None:
    img = _base_industrial_yard(seed=303, dark_mode=False)
    # Heavy atmospheric haze + direct low-angle sun glare bloom washing out >35% of frame
    arr = np.asarray(img, dtype=np.float32)
    h, w, _ = arr.shape
    yy, xx = np.mgrid[0:h, 0:w]
    cx, cy = w * 0.50, h * 0.45
    dist = np.sqrt(((xx - cx) / 360.0) ** 2 + ((yy - cy) / 260.0) ** 2)
    glare = np.clip(1.0 - dist, 0.0, 1.0) ** 0.85

    # Wash contrast down + add bright clipped glare bloom
    hazed = arr * 0.30 + 165.0
    hazed[:, :, 0] += glare * 195.0
    hazed[:, :, 1] += glare * 188.0
    hazed[:, :, 2] += glare * 165.0
    clipped = np.clip(hazed, 0, 255).astype(np.uint8)
    out = Image.fromarray(clipped, mode="RGB").filter(ImageFilter.GaussianBlur(radius=2.5))
    out.save(path, format="PNG")


def _draw_clear_perimeter(path: Path) -> None:
    img = _base_industrial_yard(seed=404, dark_mode=False)
    draw = ImageDraw.Draw(img)
    # Clean solar array rows in West yard, crisp and empty
    for row in range(3):
        for col in range(4):
            x = 490 + col * 52
            y = 195 + row * 38
            draw.rectangle([x, y, x + 42, y + 26], fill=(42, 68, 96), outline=(88, 122, 156), width=1)
    img.save(path, format="PNG")


FRAME_BUILDERS = {
    "north_gate_intruder.png": _draw_north_gate_intruder,
    "steam_vent_artifact.png": _draw_steam_vent_artifact,
    "low_vis_glare.png": _draw_low_vis_glare,
    "clear_perimeter.png": _draw_clear_perimeter,
}


def ensure_sample_frames(frames_dir: Path, force: bool = False) -> dict[str, Path]:
    """Ensure all 4 aerial inspection PNGs exist on disk; return filename -> Path mapping."""
    frames_dir.mkdir(parents=True, exist_ok=True)
    paths: dict[str, Path] = {}
    for filename, builder in FRAME_BUILDERS.items():
        target = frames_dir / filename
        if force or not target.exists():
            builder(target)
        paths[filename] = target
    return paths
