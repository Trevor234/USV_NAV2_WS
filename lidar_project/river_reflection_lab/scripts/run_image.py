#!/usr/bin/env python3
"""Run the monocular baseline on one saved RGB image."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np
from river_reflection.core import analyze, load_config, save_result


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--config", default=str(root / "config/default.yaml"))
    args = parser.parse_args()
    image = cv2.imdecode(np.fromfile(args.image, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        parser.error("Could not decode input image")
    result = analyze(image, load_config(args.config)["matching"])
    result["stats"]["input_image"] = str(Path(args.image).resolve())
    save_result(args.output_dir, image, result)
    print(json.dumps(result["stats"], indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
