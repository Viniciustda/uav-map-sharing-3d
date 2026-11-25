#!/usr/bin/env python3
"""Render the field mission's synchronized overhead and CoppeliaSim movies.

Author: Gustavo Ferreira Dias
Date:   Nov 24, 2026
"""

from __future__ import annotations

import argparse
from math import ceil, isfinite
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from PIL import Image, ImageDraw

from media.mapping_replay import MappingReplay
from media.mapping_views import (
    BACKGROUND, COLORS, FREE, GRID, HEIGHT, SHARED, TEXT, WIDTH,
    camera_field, font, overhead_field, text, volume_field,
)


def legend(draw, start, items):
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Place color keys next to their labels using actual text lengths.
    @param draw - Pillow drawing context
    @param start - initial pixel anchor
    @param items - list of swatch colors and labels
    """
    x, y = start
    for color, label in items:
        swatch = (x, y + 2, x + 13, y + 15)
        draw.rounded_rectangle(swatch, radius=3, fill=color)
        text(draw, (x + 21, y), label, 17)
        x += 42 + draw.textlength(label, font=font(17))


def frame(replay, capture, event, name, speed):
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Compose one labeled presentation frame at the measured timestamp.
    @param replay - current local evidence and mission geometry
    @param capture - current simulator image and measured returns
    @param event - current map publication
    @param name - output video stem
    @param speed - playback speed relative to simulation time
    @return a 16-to-9 RGB frame
    """
    image = Image.new("RGB", (WIDTH, HEIGHT), BACKGROUND)
    draw = ImageDraw.Draw(image)
    overhead = name == "overhead_mapping"
    title = ("Como cada drone constrói seu mapa" if overhead
             else "Dos retornos do LiDAR ao mapa 3D compartilhado")
    text(draw, (34, 24), title, 38, bold=True)
    edge = f"{replay.edge:.3f}".replace(".", ",")
    subtitle = (f"ESTAÇÃO DE CAMPO   /   TROCA DIRETA   /   ALINHAMENTO EXATO"
                f"   /   VOXELS DE {edge} m")
    text(draw, (35, 73), subtitle, 17, True)
    seconds = capture["seconds"]
    clock = f"{seconds:05.2f}".replace(".", ",")
    rate = f"{speed:g}".replace(".", ",")
    text(draw, (1245, 30), f"{clock} s", 32, True, "rt")
    text(draw, (1245, 72), f"TEMPO DE MISSÃO   ·   VÍDEO A {rate}×", 15,
         True, "rt")
    draw.line((34, 106, 1246, 106), fill=GRID, width=2)
    masks = replay.receiver_cells()
    source_key = [(color, f"Drone {source}")
                  for source, color in COLORS.items()]
    source_key.append((SHARED, "Várias fontes"))
    if overhead:
        text(draw, (34, 126), "Mapa combinado no drone 1", 24, bold=True)
        text(draw, (714, 129), "Mapas locais e trocas entre drones",
             22, bold=True)
        field = overhead_field(replay, capture, merged=masks)
        image.paste(field, (34, 171))
        for index, source in enumerate(sorted(replay.sources)):
            x = 714 + (index % 2) * 276
            y = 174 + (index // 2) * 203
            text(draw, (x, y), f"Drone {source}", 18, True)
            count = len(replay.sources[source].occupied)
            text(draw, (x + 252, y + 1), f"{count} ocupados", 16,
                 anchor="rt")
            image.paste(overhead_field(replay, capture, source), (x, y + 29))
        text(draw, (990, 377), "O que o drone 1 recebeu", 18, bold=True)
        inbound = (item for item in event["transfers"]
                   if item["receiver_id"] == 1)
        for row, receipt in enumerate(inbound):
            source = receipt["sender_id"]
            y = 424 + row * 63
            text(draw, (990, y), f"Drone {source}  →  Drone 1",
                 18, True)
            received = (f"Versão {receipt['version']}  ·  "
                        f"{receipt['occupied_voxels']} ocupados")
            text(draw, (990, y + 26), received, 15)
        legend(draw, (35, 602), [(FREE, "Livre na coluna"), *source_key])
        note = "Losango = destino    /    traço fino = retorno do LiDAR"
        text(draw, (1245, 602), note, 16, anchor="rt")
        caption = ("Em cada coluna, a cor indica o voxel ocupado mais alto "
                   "acima da camada do solo.")
    else:
        text(draw, (34, 126), "Câmera do CoppeliaSim", 24, bold=True)
        text(draw, (661, 126), "Voxels ocupados no drone 1", 24, bold=True)
        field_size = (588, 350)
        image.paste(camera_field(replay, capture, field_size), (34, 175))
        volume = volume_field(replay, capture, masks, field_size)
        image.paste(volume, (660, 175))
        text(draw, (34, 545), "Linhas coloridas mostram feixes com retorno.",
             19)
        text(draw, (34, 573), "Aproximação digital sobre a câmera fixa.",
             15)
        count = f"{len(masks)} voxels ocupados, incluindo o solo."
        text(draw, (661, 548), count, 19)
        legend(draw, (34, 600), source_key)
        caption = ("O drone 1 combina suas observações com as dos colegas. "
                   "A vista 3D oculta a camada do solo.")
    draw.line((34, 637, 1246, 637), fill=GRID, width=2)
    version = event["version"]
    text(draw, (34, 654), f"Versão {version}", 20, True)
    if seconds == replay.end:
        vehicles = replay.mission["drones"]
        arrivals = sum(uav["status"] == "arrived" for uav in vehicles)
        contacts = sum(uav["collided"] for uav in vehicles)
        caption = (f"Última troca. Chegadas no voo: {arrivals}/{len(vehicles)}"
                   f"   ·   Drones com contato: {contacts}"
                   f"   ·   Mapa do drone 1: {len(masks)} voxels ocupados.")
    text(draw, (186, 656), caption, 17)
    receipts = len(event["transfers"])
    footer = f"{receipts} entregas entre drones nesta troca"
    text(draw, (1245, 683), footer, 15, anchor="rt")
    fraction = min(1.0, seconds / replay.end)
    draw.line((35, 694, 891, 694), fill=GRID, width=3)
    draw.line((35, 694, 35 + 856 * fraction, 694), fill=TEXT, width=3)
    return image


def render(directory, output, name, speed, fps, hold):
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Encode measured states at a common playback rate and save a poster.
    @param directory - input recording directory
    @param output - directory for verified results
    @param name - output movie and poster stem
    @param speed - simulated seconds per video second
    @param fps - output frames per second
    @param hold - seconds to hold the last recorded publication
    """
    replay = MappingReplay(directory)
    output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output) as temporary:
        movie = Path(temporary) / f"{name}.mp4"
        poster = Path(temporary) / f"{name}.png"
        # 720p H.264 with two encoder threads is the offline slide convention.
        command = ["ffmpeg", "-nostdin", "-v", "error", "-f", "rawvideo",
                   "-pix_fmt", "rgb24", "-s", f"{WIDTH}x{HEIGHT}",
                   "-r", str(fps), "-i", "-", "-an", "-c:v", "libx264",
                   "-threads", "2", "-preset", "fast", "-crf", "19",
                   "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                   str(movie)]
        encoder = subprocess.Popen(command, stdin=subprocess.PIPE)
        try:
            written = 0
            previous = None
            best_weight = -1.0
            best_picture = None
            for capture, event in replay:
                target = ceil(capture["seconds"] / speed * fps - 1e-8)
                while previous is not None and written < target:
                    encoder.stdin.write(previous)
                    written += 1
                picture = frame(replay, capture, event, name, speed)
                previous = picture.tobytes()
                # Prefer all active scanners near the middle of the flight.
                phase = capture["seconds"] / replay.end
                active = sum(bool(uav["rays"]) for uav in capture["uavs"])
                weight = active + 1 - abs(phase - 0.5)
                if weight > best_weight:
                    best_picture = picture
                    best_weight = weight
            best_picture.save(poster)
            for _ in range(max(1, round(fps * hold))):
                encoder.stdin.write(previous)
            encoder.stdin.close()
            if encoder.wait() != 0:
                raise RuntimeError("ffmpeg could not encode the video")
        finally:
            if encoder.poll() is None:
                encoder.kill()
                encoder.wait()
        movie.replace(output / movie.name)
        poster.replace(output / poster.name)


def main():
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Render at 24 fps and real time, with a two-second final hold.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--fps", type=int, default=24)
    parser.add_argument("--hold", type=float, default=2.0)
    args = parser.parse_args()
    if (args.fps <= 0 or not isfinite(args.speed) or args.speed <= 0
            or not isfinite(args.hold) or args.hold < 0):
        parser.error("speed and fps must be positive, hold nonnegative")
    for name in ("overhead_mapping", "simulator_mapping"):
        render(args.recording, args.output, name, args.speed,
               args.fps, args.hold)


if __name__ == "__main__":
    main()
