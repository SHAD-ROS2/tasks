"""Measure the effect of lighting on two labeled camera frames."""

import argparse
import json
from pathlib import Path
from struct import iter_unpack

from PIL import Image, ImageStat


def check(folder, threshold):
    manifest = json.loads((folder / "manifest.json").read_text())
    frames = {row["condition"]: row for row in manifest["frames"]}
    masks = []
    means = []
    print(f"Источник: {manifest['source']}")
    print("Свет    Пикселей руки    Яркость на руке    IoU порогового детектора")
    for condition in ("bright", "dim"):
        row = frames[condition]
        rgb = Image.open(folder / row["rgb"]).convert("RGB")
        mask = Image.open(folder / row["mask"]).convert("L")
        if rgb.size != mask.size or list(rgb.size) != [manifest["width"], manifest["height"]]:
            raise ValueError(f"{condition}: inconsistent resolution")
        truth = mask.tobytes()
        values = set(truth)
        if values != {0, 255}:
            raise ValueError(f"{condition}: expected a binary mask containing background and forearm")
        pixels = iter_unpack("BBB", rgb.tobytes())
        pred = [r >= threshold and r > 1.3 * g and r > 1.3 * b for r, g, b in pixels]
        intersection = sum(bool(t) and p for t, p in zip(truth, pred))
        union = sum(bool(t) or p for t, p in zip(truth, pred))
        mean = ImageStat.Stat(rgb.convert("L"), mask=mask).mean[0]
        print(f"{condition:<7} {sum(bool(v) for v in truth):>10} {mean:>18.1f} {intersection/union:>23.3f}")
        masks.append(truth)
        means.append(mean)
    intersection = sum(bool(a) and bool(b) for a, b in zip(*masks))
    union = sum(bool(a) or bool(b) for a, b in zip(*masks))
    print(f"IoU двух эталонных масок: {intersection / union:.4f}")
    print(f"Средняя яркость руки (bright − dim): {means[0] - means[1]:.1f} на шкале 0–255")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--threshold", type=int, default=130, choices=range(256), metavar="0..255")
    args = parser.parse_args()
    check(args.folder, args.threshold)
