#!/usr/bin/env python3
"""Generate a synthetic mirror scene for software checks, not field evaluation."""
import argparse
from pathlib import Path
import cv2
import numpy as np


def make_scene():
    rng = np.random.default_rng(19)
    upper = np.full((190, 640, 3), 150, dtype=np.uint8)
    for _ in range(180):
        x, y = int(rng.integers(15, 625)), int(rng.integers(15, 175))
        radius = int(rng.integers(3, 13))
        color = tuple(int(v) for v in rng.integers(15, 240, size=3))
        cv2.circle(upper, (x, y), radius, color, int(rng.choice([-1, 1, 2])))
        cv2.line(upper, (x, y), (min(x + 18, 639), min(y + 9, 189)), color, 2)
    lower = np.clip(upper[::-1].astype(float) * 0.7 + 18.0, 0, 255).astype(np.uint8)
    return np.vstack([upper, lower])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", default="data/synthetic_mirror.png")
    args = parser.parse_args()
    path = Path(args.output)
    path.parent.mkdir(parents=True, exist_ok=True)
    ok, encoded = cv2.imencode(".png", make_scene())
    if not ok:
        raise RuntimeError("Could not encode synthetic scene")
    encoded.tofile(str(path))
    print("Synthetic software-check image:", path)


if __name__ == "__main__":
    main()
