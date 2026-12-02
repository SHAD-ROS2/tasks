"""Generate a small, explicitly synthetic CPU teaching fixture with Pillow."""

import argparse
import json
import math
from pathlib import Path

from PIL import Image


def render(folder):
    folder.mkdir(parents=True, exist_ok=True)
    width, height = 512, 320
    theta = -0.45
    cosine, sine = math.cos(theta), math.sin(theta)
    albedo = bytearray()
    labels = bytearray()
    for row in range(height):
        for col in range(width):
            # Top view in metres. Only the cylindrical forearm is annotated.
            x = (col - 115) / 1050
            y = (145 - row) / 1050
            along, across = x * cosine + y * sine, -x * sine + y * cosine
            radius = math.hypot(x, y)
            on_arm = 0 <= along <= 0.30 and abs(across) <= 0.025
            in_support = -0.052 <= x <= 0.052 and -0.055 <= y <= 0.055
            grid = (round(x * 1050) % 35 == 0) or (round(y * 1050) % 35 == 0)
            color = (139, 151, 156) if grid else (159, 170, 172)
            if in_support:
                color = (58, 76, 82)
            if radius <= 0.038:
                color = (82, 102, 110)
            if on_arm:
                nz = math.sqrt(max(0.0, 1 - (across / 0.025) ** 2))
                shade = 0.38 + 0.62 * max(0, 0.88 * nz + 0.32 * across / 0.025)
                band = 0.75 if 0.275 < along < 0.285 else 1.0
                color = tuple(int(v * shade * band) for v in (238, 140, 62))
            albedo.extend(color)
            labels.append(255 if on_arm else 0)

    mask = Image.frombytes("L", (width, height), bytes(labels))
    rgb = Image.frombytes("RGB", (width, height), bytes(albedo))
    for label, illumination in (("bright", 1.0), ("dim", 0.40)):
        rgb.point(lambda v: round(v * illumination)).save(folder / f"{label}-rgb.png")
        mask.save(folder / f"{label}-mask.png")

    manifest = {
        "source": "CPU teaching fixture (analytic orthographic projection)",
        "frame_id": "teaching_camera",
        "width": width,
        "height": height,
        "frames": [{"condition": tag, "rgb": f"{tag}-rgb.png", "mask": f"{tag}-mask.png"}
                   for tag in ("bright", "dim")],
    }
    (folder / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    render(parser.parse_args().folder)
