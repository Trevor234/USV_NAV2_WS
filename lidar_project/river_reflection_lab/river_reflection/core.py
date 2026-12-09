"""SIFT mirror candidates and homogeneous vanishing-point RANSAC.

This is an exploratory monocular baseline, not the complete Meier pipeline.
Point labels are intentionally a/b: geometry alone does not establish semantics.
"""
import csv
import json
import time
from pathlib import Path

import cv2
import numpy as np
import yaml


DEFAULTS = {
    "nfeatures": 2000,
    "contrast_threshold": 0.004,
    "ratio_threshold": 0.8,
    "min_pair_distance_px": 20.0,
    "deduplicate_grid_px": 3.0,
    "max_candidates": 600,
    "ransac_iterations": 500,
    "angle_threshold_deg": 1.0,
    "min_inliers": 8,
    "seed": 7,
    "draw_limit": 120,
}


def load_config(path):
    with open(path, encoding="utf-8") as stream:
        cfg = yaml.safe_load(stream) or {}
    settings = dict(DEFAULTS)
    settings.update(cfg.get("matching", {}))
    cfg["matching"] = settings
    return cfg


def line_errors(lines, midpoints, vp):
    """Unsigned angle between pair line and midpoint-to-VP line.

    Homogeneous VP coordinates include points at infinity without division by z.
    """
    rays = np.cross(np.broadcast_to(vp, midpoints.shape), midpoints)
    norm = np.linalg.norm(rays[:, :2], axis=1)
    cosine = np.abs(np.sum(lines[:, :2] * rays[:, :2], axis=1))
    cosine = np.divide(cosine, norm, out=np.zeros_like(cosine), where=norm > 1e-12)
    return np.degrees(np.arccos(np.clip(cosine, 0.0, 1.0)))


def fit_vanishing_point(pairs, width, height, iterations=500, threshold_deg=1.0,
                        min_inliers=8, seed=7):
    count = len(pairs)
    empty = np.zeros(count, dtype=bool)
    if count < 2:
        return None, empty, np.full(count, 90.0)
    scale = float(max(width, height))
    center = np.array([width / 2.0, height / 2.0])
    a = np.array([p["a"] for p in pairs], dtype=float)
    b = np.array([p["b"] for p in pairs], dtype=float)
    a_h = np.column_stack(((a - center) / scale, np.ones(count)))
    b_h = np.column_stack(((b - center) / scale, np.ones(count)))
    lines = np.cross(a_h, b_h)
    lengths = np.linalg.norm(lines[:, :2], axis=1)
    if np.any(lengths <= 1e-12):
        raise ValueError("Degenerate zero-length pair")
    lines /= lengths[:, None]
    midpoints = (a_h + b_h) / 2.0
    rng = np.random.default_rng(seed)
    best = None
    best_mask = empty
    best_key = (0, float("-inf"))
    for _ in range(int(iterations)):
        i, j = rng.choice(count, size=2, replace=False)
        vp = np.cross(lines[i], lines[j])
        length = np.linalg.norm(vp)
        if length < 1e-12:
            continue
        vp /= length
        errors = line_errors(lines, midpoints, vp)
        mask = errors <= threshold_deg
        key = (int(mask.sum()), -float(np.median(errors[mask])) if mask.any() else -90.0)
        if key > best_key:
            best_key, best, best_mask = key, vp, mask
    if best is None:
        return None, empty, np.full(count, 90.0)
    if best_mask.sum() >= 3:
        _, _, vh = np.linalg.svd(lines[best_mask], full_matrices=False)
        refined = vh[-1]
        refined /= np.linalg.norm(refined)
        errors = line_errors(lines, midpoints, refined)
        mask = errors <= threshold_deg
        key = (int(mask.sum()), -float(np.median(errors[mask])) if mask.any() else -90.0)
        if key >= best_key:
            best, best_mask = refined, mask
    errors = line_errors(lines, midpoints, best)
    if int(best_mask.sum()) < int(min_inliers):
        return None, empty, errors
    # Undo the centered isotropic image normalization, retaining homogeneous form.
    pixel_vp = np.array([scale * best[0] + center[0] * best[2],
                         scale * best[1] + center[1] * best[2], best[2]])
    pixel_vp /= np.linalg.norm(pixel_vp)
    return pixel_vp, best_mask, errors


def analyze(image, settings=None):
    options = dict(DEFAULTS)
    options.update(settings or {})
    if not hasattr(cv2, "SIFT_create"):
        raise RuntimeError("OpenCV lacks SIFT_create; install the documented OpenCV wheel")
    if image is None or image.dtype != np.uint8 or image.ndim not in (2, 3):
        raise ValueError("Expected a nonempty uint8 grayscale or BGR image")
    if image.ndim == 3 and image.shape[2] != 3:
        raise ValueError("Expected three BGR channels")
    if image.size == 0:
        raise ValueError("Empty image")
    ratio_limit = float(options["ratio_threshold"])
    if not 0 < ratio_limit < 1:
        raise ValueError("ratio_threshold must be between 0 and 1")
    if float(options["deduplicate_grid_px"]) <= 0:
        raise ValueError("deduplicate_grid_px must be positive")
    if int(options["max_candidates"]) < 2 or int(options["ransac_iterations"]) < 1:
        raise ValueError("Need max_candidates >= 2 and ransac_iterations >= 1")
    start = time.perf_counter()
    gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    height, width = gray.shape
    sift = cv2.SIFT_create(nfeatures=int(options["nfeatures"]),
                           contrastThreshold=float(options["contrast_threshold"]))
    original_kp, original_desc = sift.detectAndCompute(gray, None)
    mirror_kp, mirror_desc = sift.detectAndCompute(cv2.flip(gray, 0), None)
    proposals = []
    if original_desc is not None and mirror_desc is not None and len(mirror_desc) >= 2:
        matches = cv2.BFMatcher(cv2.NORM_L2).knnMatch(original_desc, mirror_desc, k=2)
        for neighbors in matches:
            if len(neighbors) != 2:
                continue
            first, second = neighbors
            if second.distance <= 1e-12:
                continue  # Repeated descriptors do not establish a unique correspondence.
            ratio = first.distance / second.distance
            if ratio >= ratio_limit:
                continue
            a = original_kp[first.queryIdx].pt
            mx, my = mirror_kp[first.trainIdx].pt
            b = (mx, height - 1.0 - my)
            if np.linalg.norm(np.array(a) - np.array(b)) < float(options["min_pair_distance_px"]):
                continue
            a, b = sorted((a, b), key=lambda p: (p[1], p[0]))
            proposals.append({"a": list(a), "b": list(b), "ratio": float(ratio),
                              "descriptor_distance": float(first.distance)})
    proposals.sort(key=lambda p: (p["ratio"], p["descriptor_distance"]))
    seen = set()
    pairs = []
    grid = float(options["deduplicate_grid_px"])
    for proposal in proposals:
        key = tuple(int(round(x / grid)) for point in (proposal["a"], proposal["b"]) for x in point)
        if key in seen:
            continue
        seen.add(key)
        pairs.append(proposal)
        if len(pairs) >= int(options["max_candidates"]):
            break
    vp, mask, errors = fit_vanishing_point(
        pairs, width, height, iterations=int(options["ransac_iterations"]),
        threshold_deg=float(options["angle_threshold_deg"]),
        min_inliers=int(options["min_inliers"]), seed=int(options["seed"]))
    for pair, accepted, error in zip(pairs, mask, errors):
        pair["geometric_inlier"] = bool(accepted)
        pair["angle_error_deg"] = float(error)
    stats = {
        "width": width, "height": height,
        "keypoints_original": len(original_kp), "keypoints_mirrored": len(mirror_kp),
        "candidate_count": len(pairs), "geometric_inlier_count": int(mask.sum()),
        "vanishing_point_homogeneous": None if vp is None else vp.tolist(),
        "geometric_model_found": vp is not None,
        "processing_ms": (time.perf_counter() - start) * 1000.0,
        "scope": "monocular_mirror_candidates_not_semantic_truth",
        "settings": options,
    }
    return {"pairs": pairs, "stats": stats}


def draw_result(image, result):
    canvas = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR) if image.ndim == 2 else image.copy()
    pairs = sorted(result["pairs"], key=lambda p: not p["geometric_inlier"])
    limit = int(result["stats"]["settings"]["draw_limit"])
    for pair in pairs[:limit]:
        a = tuple(int(round(v)) for v in pair["a"])
        b = tuple(int(round(v)) for v in pair["b"])
        color = (0, 210, 0) if pair["geometric_inlier"] else (0, 180, 255)
        cv2.line(canvas, a, b, color, 1, cv2.LINE_AA)
        cv2.circle(canvas, a, 3, color, -1)
        cv2.circle(canvas, b, 3, color, -1)
    stats = result["stats"]
    caption = "Candidates {} | geometry inliers {} | {:.0f} ms".format(
        stats["candidate_count"], stats["geometric_inlier_count"], stats["processing_ms"])
    cv2.putText(canvas, caption, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(canvas, caption, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                (255, 255, 255), 1, cv2.LINE_AA)
    return canvas


def save_result(directory, image, result):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / "result.json").open("w", encoding="utf-8") as stream:
        json.dump(result["stats"], stream, indent=2, ensure_ascii=False, allow_nan=False)
    with (directory / "candidates.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["pair_id", "a_u", "a_v", "b_u", "b_v", "ratio",
                         "descriptor_distance", "angle_error_deg", "geometric_inlier"])
        for i, pair in enumerate(result["pairs"]):
            writer.writerow([i, *pair["a"], *pair["b"], pair["ratio"],
                             pair["descriptor_distance"], pair["angle_error_deg"],
                             int(pair["geometric_inlier"])])
    ok, encoded = cv2.imencode(".png", draw_result(image, result))
    if not ok:
        raise RuntimeError("Failed to encode visualization")
    encoded.tofile(str(directory / "matches.png"))
