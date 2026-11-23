#!/usr/bin/env python3
"""preview_photogrammetry.py: compare RGB captures and sparse clouds in one view.

Author: Gustavo Ferreira Dias
Date:   Nov 22, 2026
"""

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
import pycolmap


def project_cloud(path, camera, camera_to_world):
    """Render a world-frame cloud through the selected calibrated camera.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Draw visible projected points from far to near on a neutral canvas.
    @param path - colored PLY in simulator world coordinates
    @param camera - pinhole parameters and resolution from the capture
    @param camera_to_world - optical camera pose at capture
    @return RGB preview at the original sensor resolution
    """
    cloud = pycolmap.Reconstruction()
    cloud.import_PLY(path)
    samples = list(cloud.points3D.values())
    width, height = camera["width"], camera["height"]
    panel = Image.new("RGB", (width, height), "#243143")
    if not samples:
        return panel
    xyz = np.array([p.xyz for p in samples])
    color = np.array([p.color for p in samples])
    local = (xyz - camera_to_world[:3, 3]) @ camera_to_world[:3, :3]
    visible = local[:, 2] > 0
    local, color = local[visible], color[visible]
    fx, fy, cx, cy = camera["params"]
    pixels = local[:, :2] / local[:, 2, None] * (fx, fy) + (cx, cy)
    inside = ((pixels >= 0) & (pixels < (width, height))).all(axis=1)
    order = np.argsort(-local[inside, 2])
    draw = ImageDraw.Draw(panel)
    for (x, y), rgb in zip(pixels[inside][order], color[inside][order]):
        # A one-pixel radius makes sparse samples visible in the preview.
        draw.ellipse((x - 1, y - 1, x + 1, y + 1), fill=tuple(map(int, rgb)))
    return panel


def main():
    """Save a four-panel preview beside the reconstructed point clouds.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Use an observed viewpoint and identical projection for all panels.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("reconstruction", type=Path)
    parser.add_argument("--frame", type=int, default=0, help="zero-based capture index")
    args = parser.parse_args()
    data = json.loads(args.dataset.read_text())
    if not 0 <= args.frame < len(data["frames"]):
        parser.error("frame index outside dataset")
    frame = data["frames"][args.frame]
    camera = data["camera"]
    pose = np.asarray(frame["camera_to_world"])
    with Image.open(args.dataset.parent / frame["image"]) as photo:
        panels = [("RGB capture", photo.convert("RGB"))]
    for stem, title in (("images_only", "Images only (aligned)"),
                        ("exact_poses", "Exact poses"), ("noisy_poses", "Noisy poses")):
        panels.append((title, project_cloud(args.reconstruction / f"{stem}.ply",
                                            camera, pose)))
    width, height = panels[0][1].size
    # Header and font sizes scale with the input width for legibility.
    header = max(24, width // 14)
    sheet = Image.new("RGB", (2 * width, 2 * (height + header)), "white")
    draw = ImageDraw.Draw(sheet)
    font = ImageFont.load_default(size=header // 2)
    for index, (title, panel) in enumerate(panels):
        x = (index % 2) * width
        y = (index // 2) * (height + header)
        sheet.paste(panel, (x, y + header))
        draw.text((x + 8, y + header // 5), title, fill="#172033", font=font)
    sheet.save(args.reconstruction / "preview.png")


if __name__ == "__main__":
    main()
