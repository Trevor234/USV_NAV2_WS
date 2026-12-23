#!/usr/bin/env python3
"""Generate sparse Nav2 JSON v1 missions from the lake-trial route assets.

Inputs:
  - docs/lake_trials/source_assets/routes_manifest.json
    (15 routes with 0.1 m reference_enu CSV files)
  - docs/lake_trials/source_assets/reference_enu/*_ref01m.csv
  - src/usv_nav2_bringup/missions/lake_trials/fences/
    {大湖围栏.plan,小湖围栏.plan}

Outputs:
  - json/<ROUTE_ID>.json (mission schema v1)
  - nav2_routes_manifest.json (metrics + SHA-256 for every generated mission)

Python 3 standard library only.
"""

import bisect
import csv
import hashlib
import json
import math
import pathlib
import sys

EARTH_RADIUS_M = 6378137.0
DEG_TO_RAD = 0.01745329251994329577  # matches mission.cpp degrees_to_radians
CURVATURE_EPS = 1e-4
CURVATURE_HYSTERESIS_ROWS = 10
MIN_ANCHOR_GAP_M = 4.0
MAX_STEP_M = 3.85
MIN_HOLD_RADIUS_M = 2.5
MAX_GEOFENCE_RADIUS_M = 250.0
MAX_PAYLOAD_BYTES = 65536
MAX_WAYPOINTS = 200

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
BASE_DIR = REPO_ROOT / "src" / "usv_nav2_bringup" / "missions" / "lake_trials"
SOURCE_DIR = REPO_ROOT / "docs" / "lake_trials" / "source_assets"
MANIFEST_PATH = SOURCE_DIR / "routes_manifest.json"
FENCE_FILES = {
    "大湖": BASE_DIR / "fences" / "大湖围栏.plan",
    "小湖": BASE_DIR / "fences" / "小湖围栏.plan",
}


def project_enu(lat, lon, lat0, lon0):
    """Exact ENU projection matching mission.cpp project() with R=6378137.0."""
    east = (
        math.remainder(lon - lon0, 360.0)
        * DEG_TO_RAD
        * EARTH_RADIUS_M
        * math.cos(lat0 * DEG_TO_RAD)
    )
    north = (lat - lat0) * DEG_TO_RAD * EARTH_RADIUS_M
    return east, north


def load_fence_polygon(path, lat0, lon0):
    plan = json.loads(path.read_text(encoding="utf-8"))
    polygon = plan["geoFence"]["polygons"][0]["polygon"]
    return [project_enu(float(lat), float(lon), lat0, lon0) for lat, lon in polygon]


def point_in_polygon(x, y, polygon):
    inside = False
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            x_intersect = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_intersect:
                inside = not inside
    return inside


def point_to_segment_distance(px, py, x1, y1, x2, y2):
    dx = x2 - x1
    dy = y2 - y1
    denom = dx * dx + dy * dy
    if denom == 0.0:
        return math.hypot(px - x1, py - y1)
    t = ((px - x1) * dx + (py - y1) * dy) / denom
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def point_to_polygon_edge_distance(x, y, polygon):
    n = len(polygon)
    return min(
        point_to_segment_distance(
            x, y,
            polygon[i][0], polygon[i][1],
            polygon[(i + 1) % n][0], polygon[(i + 1) % n][1],
        )
        for i in range(n)
    )


def load_reference_csv(path):
    rows = []
    with path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append({
                "s": float(row["s_m"]),
                "east": float(row["east_m"]),
                "north": float(row["north_m"]),
                "lat": float(row["lat_deg"]),
                "lon": float(row["lon_deg"]),
                "psi": float(row["psi_rad"]),
                "kappa": float(row["kappa_inv_m"]),
            })
    if len(rows) < 2:
        raise RuntimeError(f"reference CSV has too few rows: {path}")
    return rows


def nearest_csv_index(rows, target_s):
    s_values = [row["s"] for row in rows]
    pos = bisect.bisect_left(s_values, target_s)
    candidates = []
    if pos < len(rows):
        candidates.append(pos)
    if pos > 0:
        candidates.append(pos - 1)
    if pos + 1 < len(rows):
        candidates.append(pos + 1)
    return min(candidates, key=lambda i: (abs(s_values[i] - target_s), i))


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def curvature_state(kappa):
    if abs(kappa) < CURVATURE_EPS:
        return 0
    return 1 if kappa > 0.0 else -1


def detect_curvature_transitions(rows):
    """Transition row indices with >10-row (about 1 m) state stability."""
    states = [curvature_state(row["kappa"]) for row in rows]
    transitions = []
    stable_state = states[0]
    candidate_state = None
    candidate_start = 0
    candidate_count = 0

    for i in range(1, len(states)):
        state = states[i]
        if state == stable_state:
            candidate_state = None
            candidate_count = 0
            continue
        if candidate_state == state:
            candidate_count += 1
        else:
            candidate_state = state
            candidate_start = i
            candidate_count = 1
        if candidate_count > CURVATURE_HYSTERESIS_ROWS:
            transitions.append(candidate_start)
            stable_state = state
            candidate_state = None
            candidate_count = 0
    return transitions


def canonical_route_id(base_id, direction):
    if base_id in ("B1", "B2", "B3"):
        if direction == "正向":
            return f"{base_id}_fwd"
        if direction == "反向":
            return f"{base_id}_rev"
        raise RuntimeError(f"unexpected B1-B3 direction: {base_id} {direction}")
    if base_id in ("B4", "B5", "B6", "B7", "B8", "S1", "S2", "S3", "S4"):
        return base_id
    raise RuntimeError(f"unexpected route id/direction: {base_id} {direction}")


def default_speed_for(route_id):
    if route_id.startswith(("B4", "B5", "B6", "B7", "B8")):
        return 0.80
    return 0.70


def select_waypoint_indices(rows, score_range):
    mandatory_targets = [0.0, float(score_range[0]), float(score_range[1]), rows[-1]["s"]]
    mandatory = [nearest_csv_index(rows, target) for target in mandatory_targets]
    if len(set(mandatory)) != len(mandatory):
        raise RuntimeError(f"duplicate mandatory anchor indices: {mandatory} / {mandatory_targets}")

    mandatory_s = [rows[i]["s"] for i in mandatory]
    transitions = detect_curvature_transitions(rows)
    kept_transitions = []
    for idx in transitions:
        s_val = rows[idx]["s"]
        if all(abs(s_val - ms) >= MIN_ANCHOR_GAP_M for ms in mandatory_s):
            if idx not in kept_transitions:
                kept_transitions.append(idx)

    base_anchors = sorted(set(mandatory + kept_transitions))
    if not base_anchors or base_anchors[0] != 0:
        raise RuntimeError("start anchor missing")
    if base_anchors[-1] != len(rows) - 1:
        raise RuntimeError("end anchor missing")

    final_indices = [base_anchors[0]]
    for i0, i1 in zip(base_anchors, base_anchors[1:]):
        if i1 <= i0:
            raise RuntimeError(f"anchors not strictly increasing: {i0}, {i1}")
        ds = rows[i1]["s"] - rows[i0]["s"]
        dtheta = sum(
            abs(wrap_angle(rows[k + 1]["psi"] - rows[k]["psi"]))
            for k in range(i0, i1)
        )
        max_abs_kappa = max(abs(rows[k]["kappa"]) for k in range(i0, i1 + 1))

        if dtheta < 0.05 and max_abs_kappa < CURVATURE_EPS:
            n = math.ceil(ds / 20.0) if ds > 20.0 else 1
        else:
            n = max(
                1,
                math.ceil(dtheta / math.radians(40.0)),
                math.ceil(ds / 8.5),
            )
            n = min(n, max(1, int(ds // 3.9)))

        # Choose the largest n <= formula n whose resulting chords (not just
        # arc lengths) satisfy the >= 3.85 m Euclidean step requirement. On a
        # tight R=5 m arc, 45 deg chords are 3.827 m, so n backs off to 3.
        interval_indices = [i0, i1]
        while n >= 1:
            internal = []
            if n > 1:
                prev_idx = i0
                for j in range(1, n):
                    target_s = rows[i0]["s"] + ds * j / n
                    if prev_idx + 1 >= i1:
                        break
                    best = min(
                        range(prev_idx + 1, i1),
                        key=lambda k: (abs(rows[k]["s"] - target_s), k),
                    )
                    internal.append(best)
                    prev_idx = best
            interval_indices = [i0] + internal + [i1]
            min_chord = min(
                math.hypot(
                    rows[b]["east"] - rows[a]["east"],
                    rows[b]["north"] - rows[a]["north"],
                )
                for a, b in zip(interval_indices, interval_indices[1:])
            )
            if min_chord >= MAX_STEP_M or n == 1:
                break
            n -= 1
        final_indices.extend(interval_indices[1:])

    # Ensure mandatory anchors survived and order is strictly increasing.
    for m in mandatory:
        if m not in final_indices:
            raise RuntimeError(f"mandatory anchor {m} missing after resampling")
    if any(b <= a for a, b in zip(final_indices, final_indices[1:])):
        raise RuntimeError("waypoint indices are not strictly increasing")
    return mandatory, kept_transitions, final_indices


def write_json_bytes(path, document):
    text = json.dumps(document, ensure_ascii=False, indent=2) + "\n"
    raw = text.encode("utf-8")
    path.write_bytes(raw)
    return raw


def main():
    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    origin = manifest["enu_origin_wgs84"]
    lat0 = float(origin["lat0"])
    lon0 = float(origin["lon0"])
    if abs(float(origin["earth_radius_m"]) - EARTH_RADIUS_M) > 1e-9:
        raise RuntimeError("manifest earth_radius_m mismatch")

    big_home_lat, big_home_lon = manifest["big_lake_staging_home_wgs84"]
    small_home_lat, small_home_lon = manifest["small_lake_staging_home_wgs84"]
    big_home_xy = project_enu(big_home_lat, big_home_lon, lat0, lon0)
    small_home_xy = project_enu(small_home_lat, small_home_lon, lat0, lon0)
    homes = {
        "big": (float(big_home_lat), float(big_home_lon), big_home_xy),
        "small": (float(small_home_lat), float(small_home_lon), small_home_xy),
    }
    lake_home = {
        "大湖": (float(big_home_lat), float(big_home_lon)),
        "小湖": (float(small_home_lat), float(small_home_lon)),
    }
    fences = {
        lake: load_fence_polygon(path, lat0, lon0)
        for lake, path in FENCE_FILES.items()
    }

    json_dir = BASE_DIR / "json"
    json_dir.mkdir(parents=True, exist_ok=True)
    summary = []
    total_routes = len(manifest["routes"])

    for seq, route in enumerate(manifest["routes"], start=1):
        route_id = canonical_route_id(route["id"], route["direction"])
        speed = default_speed_for(route_id)
        lake = route["lake"]
        if lake not in fences or lake not in lake_home:
            raise RuntimeError(f"unknown lake for route {route_id}: {lake}")

        csv_path = SOURCE_DIR / route["ref_csv"]
        rows = load_reference_csv(csv_path)
        mandatory, transitions, indices = select_waypoint_indices(
            rows, route["score_s_range_m"]
        )

        waypoints = []
        projected = []
        for wp_id, row_idx in enumerate(indices, start=1):
            row = rows[row_idx]
            heading_deg = round((90.0 - math.degrees(row["psi"])) % 360.0, 3)
            if heading_deg >= 360.0:
                heading_deg = 0.0
            waypoints.append({
                "id": wp_id,
                "lat": row["lat"],
                "lon": row["lon"],
                "mode": "normal",
                "heading_deg": heading_deg,
            })
            projected.append(project_enu(row["lat"], row["lon"], lat0, lon0))

        # Verify every consecutive waypoint pair Euclidean distance >= 3.85 m.
        # S2's mandatory score-end -> route-end exit leg is 3.5 m in the source
        # route itself; both endpoints are mandatory, so it cannot be split
        # without dropping a mandatory anchor. Record and continue for that
        # exact mandatory-anchor case; all other short steps stay fatal.
        mandatory_set = set(mandatory)
        steps = [
            math.hypot(b[0] - a[0], b[1] - a[1])
            for a, b in zip(projected, projected[1:])
        ]
        if not steps:
            raise RuntimeError(f"{route_id}: fewer than two waypoints")
        for k, step in enumerate(steps, start=1):
            if step < MAX_STEP_M:
                a_idx = indices[k - 1]
                b_idx = indices[k]
                if (a_idx in mandatory_set and b_idx in mandatory_set and
                        rows[b_idx]["s"] - rows[a_idx]["s"] < MAX_STEP_M):
                    print(
                        f"  WARNING {route_id}: mandatory anchor leg {k} is "
                        f"{step:.4f} m (< {MAX_STEP_M} m) in source geometry"
                    )
                else:
                    raise RuntimeError(
                        f"{route_id}: waypoint step {k} too short: {step:.4f} m < {MAX_STEP_M} m"
                    )

        # Verify fence containment (strictly inside) and home distance limits.
        polygon = fences[lake]
        shore_distances = []
        max_big_home = 0.0
        max_small_home = 0.0
        for wp_id, (x, y) in enumerate(projected, start=1):
            if not point_in_polygon(x, y, polygon):
                raise RuntimeError(f"{route_id}: waypoint {wp_id} outside {lake} fence")
            edge_dist = point_to_polygon_edge_distance(x, y, polygon)
            if edge_dist <= 0.0:
                raise RuntimeError(f"{route_id}: waypoint {wp_id} on/outside fence boundary")
            shore_distances.append(edge_dist)

            big_dist = math.hypot(x - homes["big"][2][0], y - homes["big"][2][1])
            small_dist = math.hypot(x - homes["small"][2][0], y - homes["small"][2][1])
            if not (big_dist < MAX_GEOFENCE_RADIUS_M):
                raise RuntimeError(
                    f"{route_id}: waypoint {wp_id} {big_dist:.3f} m from big home >= 250 m"
                )
            if not (small_dist < MAX_GEOFENCE_RADIUS_M):
                raise RuntimeError(
                    f"{route_id}: waypoint {wp_id} {small_dist:.3f} m from small home >= 250 m"
                )
            max_big_home = max(max_big_home, big_dist)
            max_small_home = max(max_small_home, small_dist)

        if len(waypoints) > MAX_WAYPOINTS:
            raise RuntimeError(
                f"{route_id}: waypoint count {len(waypoints)} > {MAX_WAYPOINTS}"
            )

        mission = {
            "type": "mission",
            "version": 1,
            "mission_id": f"lake-20261215-{route_id}",
            "seq": seq,
            "auto_start": False,
            "default_speed_mps": speed,
            "default_hold_type": "station_keep",
            "default_hold_radius_m": MIN_HOLD_RADIUS_M,
            "default_nav_profile": "standard",
            "repeat_count": 1,
            "loop_mode": "none",
            "on_complete": "hold",
            "rtl_target": {
                "lat": lake_home[lake][0],
                "lon": lake_home[lake][1],
            },
            "waypoints": waypoints,
        }

        json_path = json_dir / f"{route_id}.json"
        raw = json.dumps(mission, ensure_ascii=False, indent=2).encode("utf-8") + b"\n"
        if len(raw) >= MAX_PAYLOAD_BYTES:
            raise RuntimeError(
                f"{route_id}: JSON payload {len(raw)} bytes >= {MAX_PAYLOAD_BYTES}"
            )
        json_path.write_bytes(raw)

        summary.append({
            "route_id": route_id,
            "json_file": f"json/{route_id}.json",
            "plan_file": route["plan_file"],
            "ref_csv": route["ref_csv"],
            "lake": lake,
            "direction": route["direction"],
            "desc": route["desc"],
            "anchor_count": len(waypoints),
            "total_length_m": route["total_length_m"],
            "min_radius_m": route["min_radius_m"],
            "default_speed_mps": speed,
            "min_step_m": round(min(steps), 3),
            "max_step_m": round(max(steps), 3),
            "min_shore_clearance_m": round(min(shore_distances), 3),
            "max_dist_from_big_home_m": round(max_big_home, 3),
            "max_dist_from_small_home_m": round(max_small_home, 3),
            "json_bytes": len(raw),
            "sha256": hashlib.sha256(raw).hexdigest(),
        })

        mode_info = (
            f"mandatory={len(mandatory)} transitions={len(transitions)} "
            f"anchors={len(waypoints)}"
        )
        print(f"  {route_id:<7} seq={seq:>2} {mode_info}")

    if len(summary) != 15:
        raise RuntimeError(f"expected 15 routes, got {len(summary)}")

    output_manifest = {
        "generated_by": "scripts/generate_lake_trial_missions.py",
        "mission_date": "20261215",
        "route_count": len(summary),
        "routes": summary,
    }
    manifest_out_bytes = (
        json.dumps(output_manifest, ensure_ascii=False, indent=2) + "\n"
    ).encode("utf-8")
    (BASE_DIR / "nav2_routes_manifest.json").write_bytes(manifest_out_bytes)

    header = (
        f"{'route_id':<7} {'lake':<5} {'dir':<5} {'anchors':>7} {'len_m':>8} "
        f"{'minR_m':>6} {'v_mps':>5} {'minStep':>7} {'maxStep':>7} "
        f"{'minShore':>8} {'maxBig':>7} {'maxSmall':>8} {'bytes':>6} {'sha256':<16}"
    )
    print("\n" + header)
    print("-" * len(header))
    for item in summary:
        min_r = "inf" if item["min_radius_m"] is None else f"{item['min_radius_m']:.1f}"
        print(
            f"{item['route_id']:<7} {item['lake']:<5} {item['direction']:<5} "
            f"{item['anchor_count']:>7} {item['total_length_m']:>8.2f} "
            f"{min_r:>6} {item['default_speed_mps']:>5.2f} "
            f"{item['min_step_m']:>7.3f} {item['max_step_m']:>7.3f} "
            f"{item['min_shore_clearance_m']:>8.3f} "
            f"{item['max_dist_from_big_home_m']:>7.3f} "
            f"{item['max_dist_from_small_home_m']:>8.3f} "
            f"{item['json_bytes']:>6} {item['sha256'][:16]}"
        )
    print(
        f"\nWrote {len(summary)} mission JSON files and nav2_routes_manifest.json under "
        f"{BASE_DIR.relative_to(REPO_ROOT)}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
