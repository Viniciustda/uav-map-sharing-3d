"""Draw synchronized overhead, camera and voxel views of a recorded field run.

Author: Gustavo Ferreira Dias
Date:   Nov 24, 2026
"""

from __future__ import annotations

from functools import lru_cache
from itertools import product
from math import ceil, floor, pi, sin, tan

import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageOps


# Fixed presentation raster, palette and typography use 720p screen pixels.
WIDTH, HEIGHT = 1280, 720
BACKGROUND = "#FFFFFF"
GRID = "#DADADA"
FREE = "#CEE3E0"
TEXT = "#000000"
COLORS = {1: "#008C9E", 2: "#DC7B25", 3: "#8561C7"}
MASK_COLORS = {1: COLORS[1], 2: COLORS[2], 4: COLORS[3]}
SHARED = "#53656B"


@lru_cache
def font(size, bold=False):
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Select the existing presentation typeface with a portable fallback.
    @param size - text height in output pixels
    @param bold - select bold face
    @return Pillow font
    """
    for family in ("Lato", "DejaVuSans"):
        name = ("-Bold" if bold else ("-Regular" if family == "Lato" else ""))
        try:
            return ImageFont.truetype(f"{family}{name}.ttf", size)
        except OSError:
            continue
    return ImageFont.load_default(size=size)


def text(draw, xy, value, size, bold=False, anchor="lt"):
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Draw one fixed-position label in the video layout.
    @param draw - Pillow drawing context
    @param xy - pixel anchor
    @param value - text to display
    @param size - font size in pixels
    @param bold - request bold face
    @param anchor - Pillow text anchor
    """
    draw.text(xy, value, font=font(size, bold), fill=TEXT, anchor=anchor)


def project_xy(points, bounds, size, padding):
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Project XY world coordinates using equal metric scale in both axes.
    @param points - world points in meters
    @param bounds - fixed lower and upper scene coordinates
    @param size - image width and height
    @param padding - fixed viewport margin in pixels
    @return projected pixel coordinates and pixels per meter
    """
    extent = bounds[1, :2] - bounds[0, :2]
    scale = min((np.asarray(size) - 2 * padding) / extent)
    center = np.mean(bounds[:, :2], axis=0)
    xy = np.asarray(points, dtype=float)[..., :2]
    return (xy - center) * (scale, -scale) + np.asarray(size) / 2, scale


def overhead_field(replay, capture, identifier=None, merged=None):
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Paint observed columns, current returns and recorded body tracks.
    @param replay - synchronized evidence and world bounds
    @param capture - current camera and LiDAR record
    @param identifier - a single local source or the combined receiver view
    @param merged - accepted source mask for each voxel in the receiver map
    @return map image including its metric scale and current UAV positions
    """
    inset = identifier is not None
    size = (253, 151) if inset else (652, 414)
    padding = 5 if inset else 22
    stage = Image.new("RGB", size, BACKGROUND)
    draw = ImageDraw.Draw(stage)
    bounds = replay.bounds
    sources = [identifier] if inset else list(replay.sources)
    _, scale = project_xy(bounds, bounds, size, padding)
    if not inset:
        for axis in (0, 1):
            ticks = range(ceil(bounds[0, axis]), floor(bounds[1, axis]) + 1)
            for value in ticks:
                line = bounds.copy()
                line[:, axis] = value
                coords, _ = project_xy(line, bounds, size, padding)
                draw.line(list(map(tuple, coords)), fill=GRID)
    edge = replay.edge
    # Compose at voxel resolution, then expand columns by nearest neighbor.
    low = np.floor(bounds[0, :2] / edge).astype(int)
    high = np.ceil(bounds[1, :2] / edge).astype(int)
    shape = tuple(high - low)
    tiles = np.zeros((shape[1], shape[0], 4), dtype=np.uint8)
    occupied = merged if not inset else {
        cell: 1 << (identifier - 1)
        for cell in replay.sources[identifier].occupied
    }
    free_color = (*bytes.fromhex(FREE[1:]), 225)
    for source in sources:
        cells = replay.sources[source].free
        if not inset:
            cells = cells.difference(occupied)
        if cells:
            xy = np.asarray(list(cells))[:, :2] - low
            inside = np.all((xy >= 0) & (xy < shape), axis=1)
            px, py = xy[inside].T
            tiles[-1 - py, px] = free_color
    heights = {}
    for (x, y, z), mask in occupied.items():
        if not (z > 0 and low[0] <= x < high[0] and low[1] <= y < high[1]):
            continue
        previous = heights.get((x, y))
        if previous is None or z > previous[0]:
            heights[(x, y)] = z, mask
    for (x, y), (_, mask) in heights.items():
        color = MASK_COLORS.get(mask, SHARED)
        tiles[-1 - y + low[1], x - low[0]] = (*bytes.fromhex(color[1:]), 255)
    xy0, _ = project_xy((low[0] * edge, high[1] * edge), bounds, size, padding)
    xy1, _ = project_xy((high[0] * edge, low[1] * edge), bounds, size, padding)
    start, stop = np.rint((xy0, xy1)).astype(int)
    overlay = Image.fromarray(tiles).resize(
        tuple(stop - start), Image.Resampling.NEAREST
    )
    stage.paste(overlay, tuple(start), overlay)

    if not inset:
        for vehicle in replay.mission["drones"]:
            goal, _ = project_xy(vehicle["body_goal"], bounds, size, padding)
            x, y = goal
            color = COLORS[vehicle["uav_id"]]
            draw.line([(x, y - 6), (x + 6, y), (x, y + 6),
                       (x - 6, y), (x, y - 6)], fill=color, width=2)
    for uav in capture["uavs"]:
        source = uav["uav_id"]
        if source not in sources:
            continue
        color = COLORS[source]
        if not inset and uav["rays"]:
            rays, _ = project_xy(uav["rays"], bounds, size, padding)
            ray_layer = ImageDraw.Draw(stage, "RGBA")
            for a, b in rays:
                ray_layer.line([tuple(a), tuple(b)],
                               fill=(*bytes.fromhex(color[1:]), 140), width=1)
        trail = replay.sources[source].track
        track, _ = project_xy(trail, bounds, size, padding)
        if len(track) > 1:
            draw.line(list(map(tuple, track)), fill=color,
                      width=2 if inset else 3)
        x, y = track[-1]
        radius = 3 if inset else 8
        draw.ellipse((x - radius, y - radius, x + radius, y + radius),
                     fill=color if inset else BACKGROUND, outline=color,
                     width=1 if inset else 2)
        if not inset:
            draw.text((x, y), str(source), font=font(10, True),
                      fill=TEXT, anchor="mm")
    if not inset:
        y = size[1] - 15
        draw.line((19, y, 19 + scale, y), fill=TEXT, width=3)
        text(draw, (19, size[1] - 33), "1 m", 13)
        text(draw, (size[0] - 17, size[1] - 19), "X →     Y ↑",
             16, True, "rm")
    return stage


def camera_field(replay, capture, size):
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Overlay measured rays using the native vision sensor intrinsics.
    @param replay - camera calibration and file locations
    @param capture - synchronized camera image, body poses and scan returns
    @param size - destination rectangle dimensions
    @return letterboxed camera image with projected observations
    """
    calibration = replay.camera
    matrix = np.asarray(calibration["matrix"]).reshape(3, 4)
    with Image.open(replay.capture / capture["camera"]) as source:
        image = source.convert("RGB")
    width, height = image.size
    if (width, height) != (calibration["width"], calibration["height"]):
        raise ValueError("Camera image dimensions disagree with calibration")
    focal = max(width, height) / (2 * tan(calibration["angle"] / 2))
    draw = ImageDraw.Draw(image, "RGBA")
    bodies = []
    for uav in capture["uavs"]:
        color = bytes.fromhex(COLORS[uav["uav_id"]][1:])
        for pair in uav["rays"]:
            camera = (np.asarray(pair) - matrix[:, 3]) @ matrix[:, :3]
            if np.any(camera[:, 2] <= 0):
                continue
            plane = camera[:, :2] / camera[:, 2:]
            xy = (width / 2, height / 2) - focal * plane
            draw.line(list(map(tuple, xy)), fill=(*color, 180), width=2)
        point = (np.asarray(uav["position"]) - matrix[:, 3]) @ matrix[:, :3]
        if point[2] > 0:
            x, y = (width / 2, height / 2) - focal * point[:2] / point[2]
            bodies.append((x, y))
            draw.ellipse((x - 8, y - 8, x + 8, y + 8),
                         outline=(*color, 255), width=2)
            draw.rounded_rectangle((x + 7, y - 24, x + 33, y - 4),
                                   radius=4, fill=BACKGROUND,
                                   outline=(*color, 255), width=2)
            draw.text((x + 20, y - 14), f"{uav['uav_id']}", fill=TEXT,
                      font=font(16, True), anchor="mm")
    if bodies:
        # A gentle editorial crop retains every body with a 15% camera margin.
        positions = np.asarray(bodies)
        extent = np.array(image.size)
        phase = capture["seconds"] / replay.end
        zoom = min(1 + 0.75 * sin(pi * phase) ** 2,
                   min(extent / (np.ptp(positions, axis=0) + 0.15 * extent)))
        window = np.rint(extent / max(1.0, zoom)).astype(int)
        center = (positions.min(axis=0) + positions.max(axis=0)) / 2
        corner = np.clip(np.rint(center - window / 2), 0, extent - window)
        image = image.crop(tuple(np.concatenate((corner, corner + window))))
    return ImageOps.pad(image, size, Image.Resampling.LANCZOS, color=BACKGROUND)


def volume_field(replay, capture, masks, size):
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Draw occupied cells at metric scale in a fixed orthographic view.
    @param replay - current synchronized recording
    @param capture - UAV body positions
    @param masks - accepted sources per occupied voxel at UAV 1
    @param size - image width and height
    @return depth-ordered shaded voxel projection
    """
    lower, upper = replay.bounds
    # The orthographic view shares its orientation with the simulator camera.
    optical = np.asarray(replay.camera["matrix"]).reshape(3, 4)
    projection = -optical[:, :2]
    depth = -optical[:, 2]
    corners = np.array(list(product(*zip(lower, upper))))
    plane = corners @ projection
    scale = min((np.asarray(size) - 46) / np.ptp(plane, axis=0))
    center = (plane.min(axis=0) + plane.max(axis=0)) / 2
    shift = np.asarray(size) / 2 - center * scale
    matrix = projection * scale
    stage = Image.new("RGB", size, BACKGROUND)
    draw = ImageDraw.Draw(stage)
    for axis in (0, 1):
        for value in range(ceil(lower[axis]), floor(upper[axis]) + 1):
            line = np.stack([lower, upper]).copy()
            line[:, axis] = value
            line[:, 2] = 0
            draw.line(list(map(tuple, line @ matrix + shift)), fill=GRID)
    edge = replay.edge
    cells = [(cell, mask) for cell, mask in masks.items() if cell[2] > 0]
    if cells:
        indices = np.asarray([cell for cell, _ in cells])
        bits = np.array([mask for _, mask in cells])
        centers = (indices + 0.5) * edge
        inside = np.all((centers >= lower) & (centers <= upper), axis=1)
        centers, bits = centers[inside], bits[inside]
        order = np.argsort(centers @ depth)
        projected = centers @ matrix + shift
        # Reflect the positive-axis cube faces toward the recorded camera.
        corners = np.array([
            [(1, -1, -1), (1, 1, -1), (1, 1, 1), (1, -1, 1)],
            [(-1, 1, -1), (1, 1, -1), (1, 1, 1), (-1, 1, 1)],
            [(-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)],
        ])
        camera_side = np.where(depth < 0, -1, 1)
        faces = (corners * camera_side * (edge / 2)) @ matrix
        palette = {}
        for bit in set(bits):
            color = MASK_COLORS.get(bit, SHARED)
            rgb = np.array(list(bytes.fromhex(color[1:])))
            palette[bit] = [
                tuple((rgb * shade).astype(int)) for shade in (0.63, 0.78, 1)
            ]
        for index in order:
            colors = palette[bits[index]]
            for polygon, color in zip(faces + projected[index], colors):
                draw.polygon(list(map(tuple, polygon)), fill=color)
    for uav in capture["uavs"]:
        source = uav["uav_id"]
        trace = np.asarray(replay.sources[source].track) @ matrix + shift
        if len(trace) > 1:
            draw.line(list(map(tuple, trace)), fill=COLORS[source], width=2)
        x, y = trace[-1]
        draw.ellipse((x - 4, y - 4, x + 4, y + 4), fill=COLORS[source],
                     outline=BACKGROUND)
    origin = lower.copy()
    origin[2] = 0
    axes = np.stack([origin] * 3) + np.eye(3)
    start = origin @ matrix + shift
    label_offsets = [(3, -1), (8, 2), (-8, -9)]
    for end, name, offset in zip(axes @ matrix + shift, "XYZ", label_offsets):
        draw.line([tuple(start), tuple(end)], fill=TEXT, width=2)
        text(draw, tuple(end + offset), name, 13, True)
    return stage
