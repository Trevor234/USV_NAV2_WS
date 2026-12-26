#!/usr/bin/env python3
"""Export frozen C++ weight headers for the Nav2-hydro M=64 GP and PPO policy."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import yaml

DT_S = 0.2
RK4_SUBSTEPS = 4
EXPECTED_NAV2_HYDRO_SHA256 = "88830a20fda2d4dc014a261188d67689b874448f962ba9616acb23373e3e2e95"
EXPECTED_PPO_POLICY_SHA256 = "a6ee02135779e33705fc0248497a1c2fa5ed14832315ad4e3a04197a25dc20da"
EXPECTED_Z2_SWAPPED = ((41, 42, 1), (42, 41, 1))
EXPECTED_Z2_NEGATED = (
    1, 2, 5, 8, 10, 11, 14, 15, 18, 19, 22, 23, 26, 27, 30, 31,
    34, 35, 38, 39, 49, 50, 52, 53, 54, 55, 56, 67, 70, 75,
)

HYDRO_KEYS = (
    "mass", "Iz", "xg", "d_thruster",
    "Xu_dot", "Yv_dot", "Yr_dot", "Nv_dot", "Nr_dot",
    "Xu", "Yv", "Yr", "Nv", "Nr",
    "Xuu", "Yvv", "Yrr", "Nvv", "Nrr",
)
VEHICLE_HYDRO_KEYS = ("mass", "Iz", "xg", "d_thruster")
HYDRODYNAMICS_KEYS = tuple(k for k in HYDRO_KEYS if k not in VEHICLE_HYDRO_KEYS)

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_GP_SNAPSHOT = Path(
    "/home/trevor/.gemini/antigravity/brain/"
    "558f7d05-406d-46e3-8f40-6c2404c1b245/scratch/r1_m0_gp/gp_snapshot.json"
)
DEFAULT_POLICY_JSON = Path(
    "/home/trevor/scheme_a/worktrees/usv_scheme_a_v10_routeb_wt/build/rl_models_v10_routeb/"
    "route_b_pure_4d_v10_3_tier2_s101/best_pareto/route_b_policy.json"
)
DEFAULT_VEHICLE_PARAMS = REPO_ROOT / "src/usv_nav2_bringup/config/usv_vehicle_params.yaml"
DEFAULT_DATASET_NPZ = Path(
    "/home/trevor/MPC/03_方案A_研发全周期产物库/08_后续研发与新批次产物/"
    "scheme_A_gp_ppo_20261117_work/full/dataset_mismatch/dataset.npz"
)
DEFAULT_GP_HEADER = (
    REPO_ROOT
    / "src/usv_nmpc_controller/include/usv_nmpc_controller/generated/gp_residual_weights.hpp"
)
DEFAULT_PPO_HEADER = (
    REPO_ROOT
    / "src/usv_nmpc_controller/include/usv_nmpc_controller/generated/ppo_policy_weights.hpp"
)


def f17(value: Any) -> str:
    v = float(value)
    if not math.isfinite(v):
        raise ValueError(f"cannot emit non-finite double: {v!r}")
    if v == 0.0:
        v = 0.0
    text = format(v, ".17g")
    if float(text) != v:
        raise ValueError(f"%.17g round-trip failed for {v!r}: {text!r}")
    return text


def load_nav2_hydro(yaml_path: Path) -> dict[str, float]:
    doc = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    if not isinstance(doc, dict) or "vehicle" not in doc or "hydrodynamics" not in doc:
        raise ValueError(f"invalid vehicle params YAML: {yaml_path}")
    vehicle = doc["vehicle"]
    hydro = doc["hydrodynamics"]
    values: dict[str, float] = {}
    for key in VEHICLE_HYDRO_KEYS:
        values[key] = float(vehicle[key])
    for key in HYDRODYNAMICS_KEYS:
        values[key] = float(hydro[key])
    for key in HYDRO_KEYS:
        if not math.isfinite(values[key]):
            raise ValueError(f"non-finite Nav2 hydro parameter {key}={values[key]!r}")
    return {key: values[key] for key in HYDRO_KEYS}


def canonical_hydro_sha256(hydro: dict[str, float]) -> str:
    payload = {
        "hydro": {key: float(hydro[key]) for key in HYDRO_KEYS},
        "dt_s": float(DT_S),
        "rk4_substeps": int(RK4_SUBSTEPS),
    }
    raw = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(raw).hexdigest()


def emit_1d(name: str, values: Any, per_line: int = 10) -> str:
    formatted = [f17(v) for v in values]
    lines = [f"inline constexpr double {name}[{len(formatted)}] = {{"]
    for idx in range(0, len(formatted), per_line):
        lines.append("  " + ", ".join(formatted[idx : idx + per_line]) + ",")
    lines.append("};")
    return "\n".join(lines)


def emit_2d(name: str, rows: Any, per_line: int | None = None) -> str:
    row_lists = [list(row) for row in rows]
    lines = [f"inline constexpr double {name}[{len(row_lists)}][{len(row_lists[0])}] = {{"]
    for row in row_lists:
        formatted = [f17(v) for v in row]
        if per_line is None or per_line >= len(formatted):
            lines.append("  {" + ", ".join(formatted) + "},")
        else:
            lines.append("  {")
            for idx in range(0, len(formatted), per_line):
                lines.append("    " + ", ".join(formatted[idx : idx + per_line]) + ",")
            lines.append("  },")
    lines.append("};")
    return "\n".join(lines)


def emit_nominal_hydro_struct(hydro: dict[str, float]) -> str:
    lines = ["struct GpNominalHydro", "{"]
    for key in HYDRO_KEYS:
        lines.append(f"  double {key};")
    lines.append("};")
    lines.append("")
    lines.append("inline constexpr GpNominalHydro kGpNominalHydro = {")
    for key in HYDRO_KEYS:
        lines.append(f"  {f17(hydro[key])},  // {key}")
    lines.append("};")
    return "\n".join(lines)


def build_gp_header(snapshot: dict[str, Any], hydro: dict[str, float], hydro_sha: str) -> tuple[str, dict[str, Any]]:
    snapshot_sha = str(snapshot["snapshot_sha256"])
    if len(snapshot_sha) != 64 or any(ch not in "0123456789abcdef" for ch in snapshot_sha):
        raise ValueError(f"invalid snapshot_sha256: {snapshot_sha!r}")
    if str(snapshot.get("nominal_model_hash")) != hydro_sha:
        raise ValueError(
            f"snapshot nominal_model_hash {snapshot.get('nominal_model_hash')!r} != Nav2 hydro sha {hydro_sha!r}"
        )

    x_mean = np.asarray([float(v) for v in snapshot["x_mean"]], dtype=np.float64)
    x_std = np.asarray([float(v) for v in snapshot["x_std"]], dtype=np.float64)
    feature_min = [float(v) for v in snapshot["envelope"]["feature_min"]]
    feature_max = [float(v) for v in snapshot["envelope"]["feature_max"]]
    ood_max = float(snapshot["envelope"]["ood_max_nearest_std_dist"])
    clip_bounds = [[float(v) for v in row] for row in snapshot["residual_clip_bounds"]]
    if len(x_mean) != 5 or len(x_std) != 5 or len(feature_min) != 5 or len(feature_max) != 5:
        raise ValueError("GP feature dimension mismatch; expected 5")
    if any(v <= 0.0 for v in x_std):
        raise ValueError("GP x_std entries must be positive")
    if len(clip_bounds) != 3 or any(len(row) != 2 for row in clip_bounds):
        raise ValueError("GP residual_clip_bounds must have shape [3][2]")

    channels = snapshot["channels"]
    if len(channels) != 3:
        raise ValueError(f"expected 3 GP channels, got {len(channels)}")

    output_scale: list[float] = []
    inv_lengthscales_sq: list[list[float]] = []
    z_m_std_all: list[list[list[float]]] = []
    alpha_all: list[list[float]] = []
    for idx, ch in enumerate(channels):
        if int(ch["M"]) != 64:
            raise ValueError(f"channel {idx} has M={ch['M']}, expected 64")
        signal_std = float(ch["signal_std"])
        output_scale.append(signal_std * signal_std)
        lengthscales = [float(v) for v in ch["lengthscales"]]
        if len(lengthscales) != 5:
            raise ValueError(f"channel {idx} lengthscales length != 5")
        inv_l2: list[float] = []
        for value in lengthscales:
            effective_l = max(value, 1e-6)
            inv_l2.append(1.0 / (effective_l * effective_l))
        inv_lengthscales_sq.append(inv_l2)
        z_m = [[float(v) for v in row] for row in ch["Z_m_std"]]
        if len(z_m) != 64 or any(len(row) != 5 for row in z_m):
            raise ValueError(f"channel {idx} Z_m_std shape != [64][5]")
        alpha = [float(v) for v in ch["alpha_mu_phys"]]
        if len(alpha) != 64:
            raise ValueError(f"channel {idx} alpha_mu_phys length != 64")
        z_m_std_all.append(z_m)
        alpha_all.append(alpha)

    channel_blocks: list[str] = []
    channel_names = ("u", "v", "r")
    for idx, name in enumerate(channel_names):
        lines = [f"  {{  // channel {idx}: {name}"]
        lines.append(f"    {f17(output_scale[idx])},  // output_scale = signal_std^2")
        lines.append("    {")
        lines.append("      " + ", ".join(f17(v) for v in inv_lengthscales_sq[idx]) + ",")
        lines.append("    },  // inv_lengthscales_sq")
        lines.append("    {")
        for row in z_m_std_all[idx]:
            lines.append("      {" + ", ".join(f17(v) for v in row) + "},")
        lines.append("    },  // Z_m_std")
        lines.append("    {")
        alpha_fmt = [f17(v) for v in alpha_all[idx]]
        for start in range(0, len(alpha_fmt), 8):
            lines.append("      " + ", ".join(alpha_fmt[start : start + 8]) + ",")
        lines.append("    },  // alpha_mu_phys")
        lines.append("  },")
        channel_blocks.append("\n".join(lines))

    parts = [
        "#ifndef USV_NMPC_CONTROLLER_GENERATED_GP_RESIDUAL_WEIGHTS_HPP_",
        "#define USV_NMPC_CONTROLLER_GENERATED_GP_RESIDUAL_WEIGHTS_HPP_",
        "",
        "// Auto-generated by src/usv_nmpc_controller/scripts/export_weight_headers.py.",
        "// Do not edit manually.",
        "//",
        "// Exact mean prediction (matching gp_predictor.cpp predict_raw):",
        "//   z_std[d] = (z[d] - kGpXMean[d]) / kGpXStd[d]",
        "//   mu[c] = sum_{m=0}^{63} (kGpOutputScale[c] *",
        "//           exp(-0.5 * sum_{d=0}^{4} (z_std[d] - kGpZMStd[c][m][d])^2 * kGpInvLengthscalesSq[c][d]))",
        "//           * kGpAlphaMuPhys[c][m]",
        "// where kGpOutputScale[c] = signal_std[c]^2 and channel order is [0]=u, [1]=v, [2]=r.",
        "",
        "namespace usv_nmpc_controller::generated",
        "{",
        "",
        f'inline constexpr char kGpSnapshotSha256[] = "{snapshot_sha}";',
        f'inline constexpr char kGpNominalHydroSha256[] = "{hydro_sha}";',
        "",
        emit_nominal_hydro_struct(hydro),
        "",
        "inline constexpr int kGpNumInducing = 64;",
        "inline constexpr int kGpInputDim = 5;",
        "inline constexpr int kGpOutputDim = 3;",
        "",
        emit_1d("kGpXMean", x_mean, per_line=5),
        "",
        emit_1d("kGpXStd", x_std, per_line=5),
        "",
        emit_1d("kGpFeatureMin", feature_min, per_line=5),
        "",
        emit_1d("kGpFeatureMax", feature_max, per_line=5),
        "",
        f"inline constexpr double kGpOodMaxNearestStdDist = {f17(ood_max)};",
        "",
        emit_2d("kGpClipBounds", clip_bounds),
        "",
        "struct GpChannelWeights",
        "{",
        "  double output_scale;",
        "  double inv_lengthscales_sq[kGpInputDim];",
        "  double Z_m_std[kGpNumInducing][kGpInputDim];",
        "  double alpha_mu_phys[kGpNumInducing];",
        "};",
        "",
        "inline constexpr GpChannelWeights kGpChannels[kGpOutputDim] = {",
        "\n".join(channel_blocks),
        "};",
        "",
        "}  // namespace usv_nmpc_controller::generated",
        "",
        "#endif  // USV_NMPC_CONTROLLER_GENERATED_GP_RESIDUAL_WEIGHTS_HPP_",
        "",
    ]
    header = "\n".join(parts)
    tables = {
        "output_scale": output_scale,
        "inv_lengthscales_sq": inv_lengthscales_sq,
        "z_m_std": z_m_std_all,
        "alpha_mu_phys": alpha_all,
    }
    return header, tables


def verify_z2_perm_mat(policy: dict[str, Any]) -> tuple[list[tuple[int, int, int]], list[int]]:
    z2 = np.asarray(policy["z2_perm_mat"], dtype=np.float64)
    if z2.shape != (80, 80):
        raise ValueError(f"z2_perm_mat shape {z2.shape} != (80, 80)")
    if not np.all(np.isin(z2, (-1.0, 0.0, 1.0))):
        raise ValueError("z2_perm_mat contains entries outside {-1, 0, 1}")
    if not np.all(np.sum(np.abs(z2), axis=1) == 1.0) or not np.all(np.sum(np.abs(z2), axis=0) == 1.0):
        raise ValueError("z2_perm_mat is not a signed permutation matrix")
    if not np.array_equal(z2 @ z2, np.eye(80, dtype=np.float64)):
        raise ValueError("z2_perm_mat is not an involution")

    swapped: list[tuple[int, int, int]] = []
    negated: list[int] = []
    positive_diag: list[int] = []
    for row, col in np.argwhere(z2 != 0.0):
        r, c, value = int(row), int(col), int(z2[row, col])
        if r == c:
            if value == -1:
                negated.append(r)
            elif value == 1:
                positive_diag.append(r)
            else:
                raise ValueError(f"invalid diagonal z2 entry at {r}: {value}")
        else:
            swapped.append((r, c, value))
    swapped_sorted = sorted(swapped)
    negated_sorted = sorted(negated)
    if tuple(swapped_sorted) != EXPECTED_Z2_SWAPPED:
        raise ValueError(f"unexpected z2 swapped pair: {swapped_sorted}")
    if tuple(negated_sorted) != EXPECTED_Z2_NEGATED:
        raise ValueError(f"unexpected z2 negated indices: {negated_sorted}")
    if len(positive_diag) != 48:
        raise ValueError(f"unexpected positive diagonal count: {len(positive_diag)}")
    return swapped_sorted, negated_sorted


def build_ppo_header(policy: dict[str, Any], policy_sha: str) -> str:
    if int(policy["obs_dim"]) != 80 or int(policy["action_dim"]) != 4:
        raise ValueError("unexpected PPO obs_dim/action_dim")
    obs_mean = [float(v) for v in policy["obs_mean"]]
    obs_var = [float(v) for v in policy["obs_var"]]
    if len(obs_mean) != 80 or len(obs_var) != 80:
        raise ValueError("unexpected PPO obs_mean/obs_var length")
    if any(v < 0.0 for v in obs_var):
        raise ValueError("negative PPO obs_var")
    clip_obs = float(policy["clip_obs"])
    epsilon = float(policy["epsilon"])

    layers = policy["actor_layers"]
    if len(layers) != 3:
        raise ValueError(f"expected 3 PPO actor layers, got {len(layers)}")
    w0 = [[float(v) for v in row] for row in layers[0]["weight"]]
    b0 = [float(v) for v in layers[0]["bias"]]
    w1 = [[float(v) for v in row] for row in layers[1]["weight"]]
    b1 = [float(v) for v in layers[1]["bias"]]
    w2 = [[float(v) for v in row] for row in layers[2]["weight"]]
    b2 = [float(v) for v in layers[2]["bias"]]
    if len(w0) != 64 or any(len(row) != 80 for row in w0) or len(b0) != 64:
        raise ValueError("unexpected W0/b0 shape")
    if len(w1) != 64 or any(len(row) != 64 for row in w1) or len(b1) != 64:
        raise ValueError("unexpected W1/b1 shape")
    if len(w2) != 4 or any(len(row) != 64 for row in w2) or len(b2) != 4:
        raise ValueError("unexpected W2/b2 shape")

    swapped, negated = verify_z2_perm_mat(policy)
    negated_text = ", ".join(str(v) for v in negated)
    swap_text = ", ".join(f"({r}, {c}, {v:+d})" for r, c, v in swapped)

    parts = [
        "#ifndef USV_NMPC_CONTROLLER_GENERATED_PPO_POLICY_WEIGHTS_HPP_",
        "#define USV_NMPC_CONTROLLER_GENERATED_PPO_POLICY_WEIGHTS_HPP_",
        "",
        "// Auto-generated by src/usv_nmpc_controller/scripts/export_weight_headers.py.",
        "// Do not edit manually.",
        "//",
        "// z2_perm_mat structure (80 x 80 matrix intentionally not emitted):",
        f"//   verified signed permutation involution; swapped entries (0-based, sign +1): {swap_text}",
        f"//   negated indices (0-based, sign -1): {negated_text}",
        "//   all remaining indices are identity entries with sign +1.",
        "",
        "namespace usv_nmpc_controller::generated",
        "{",
        "",
        f'inline constexpr char kPpoPolicySha256[] = "{policy_sha}";',
        "inline constexpr int kPpoObsDim = 80;",
        "inline constexpr int kPpoHiddenDim = 64;",
        "inline constexpr int kPpoActionDim = 4;",
        "",
        emit_1d("kPpoObsMean", obs_mean, per_line=10),
        "",
        emit_1d("kPpoObsVar", obs_var, per_line=10),
        "",
        f"inline constexpr double kPpoClipObs = {f17(clip_obs)};",
        f"inline constexpr double kPpoEpsilon = {f17(epsilon)};",
        "",
        emit_2d("kPpoW0", w0, per_line=10),
        "",
        emit_1d("kPpoB0", b0, per_line=10),
        "",
        emit_2d("kPpoW1", w1, per_line=10),
        "",
        emit_1d("kPpoB1", b1, per_line=10),
        "",
        emit_2d("kPpoW2", w2, per_line=10),
        "",
        emit_1d("kPpoB2", b2, per_line=10),
        "",
        "}  // namespace usv_nmpc_controller::generated",
        "",
        "#endif  // USV_NMPC_CONTROLLER_GENERATED_PPO_POLICY_WEIGHTS_HPP_",
        "",
    ]
    return "\n".join(parts)


def python_reference_means(Z: np.ndarray, snapshot: dict[str, Any]) -> np.ndarray:
    x_mean = np.asarray([float(v) for v in snapshot["x_mean"]], dtype=np.float64)
    x_std = np.asarray([float(v) for v in snapshot["x_std"]], dtype=np.float64)
    Z_std = (Z - x_mean[None, :]) / x_std[None, :]
    means = np.empty((Z.shape[0], 3), dtype=np.float64)
    for c, ch in enumerate(snapshot["channels"]):
        z_m = [[float(v) for v in row] for row in ch["Z_m_std"]]
        inv_l2 = []
        for value in ch["lengthscales"]:
            effective_l = max(float(value), 1e-6)
            inv_l2.append(1.0 / (effective_l * effective_l))
        signal_std_sq = float(ch["signal_std"]) ** 2
        alpha = [float(v) for v in ch["alpha_mu_phys"]]
        for q in range(Z.shape[0]):
            z = Z_std[q]
            mu = 0.0
            for m in range(64):
                ard_d2 = 0.0
                for d in range(5):
                    dz = z[d] - z_m[m][d]
                    ard_d2 += dz * dz * inv_l2[d]
                mu += (signal_std_sq * math.exp(-0.5 * ard_d2)) * alpha[m]
            means[q, c] = mu
    return means


def header_formula_means(Z: np.ndarray, snapshot: dict[str, Any], tables: dict[str, Any]) -> np.ndarray:
    x_mean = np.asarray([float(f17(v)) for v in snapshot["x_mean"]], dtype=np.float64)
    x_std = np.asarray([float(f17(v)) for v in snapshot["x_std"]], dtype=np.float64)
    Z_std = (Z - x_mean[None, :]) / x_std[None, :]
    means = np.empty((Z.shape[0], 3), dtype=np.float64)
    for c in range(3):
        scale = float(f17(tables["output_scale"][c]))
        inv_l2 = [float(f17(v)) for v in tables["inv_lengthscales_sq"][c]]
        z_m = [[float(f17(v)) for v in row] for row in tables["z_m_std"][c]]
        alpha = [float(f17(v)) for v in tables["alpha_mu_phys"][c]]
        for q in range(Z.shape[0]):
            z = Z_std[q]
            mu = 0.0
            for m in range(64):
                ard_d2 = 0.0
                for d in range(5):
                    dz = z[d] - z_m[m][d]
                    ard_d2 += dz * dz * inv_l2[d]
                mu += (scale * math.exp(-0.5 * ard_d2)) * alpha[m]
            means[q, c] = mu
    return means


def symmetrize_z2_means(means: np.ndarray, reflected: np.ndarray) -> np.ndarray:
    out = np.empty_like(means)
    out[:, 0] = 0.5 * (means[:, 0] + reflected[:, 0])
    out[:, 1] = 0.5 * (means[:, 1] - reflected[:, 1])
    out[:, 2] = 0.5 * (means[:, 2] - reflected[:, 2])
    return out


def load_test_points(dataset_npz: Path, snapshot: dict[str, Any], count: int = 10) -> tuple[np.ndarray, str]:
    if dataset_npz.is_file():
        with np.load(dataset_npz, allow_pickle=False) as npz:
            Z = np.asarray(npz["Z"], dtype=np.float64)
            indices = np.arange(Z.shape[0])
            if "splits" in npz.files:
                cal = np.flatnonzero(np.asarray(npz["splits"]) == "calibration")
                if cal.size >= count:
                    indices = cal
            return Z[indices[:count]].copy(), f"{dataset_npz} calibration[:10]"
    x_mean = np.asarray(snapshot["x_mean"], dtype=np.float64)
    x_std = np.asarray(snapshot["x_std"], dtype=np.float64)
    rng = np.random.default_rng(0)
    Z = x_mean[None, :] + x_std[None, :] * rng.normal(0.0, 0.5, size=(count, 5))
    return Z, "deterministic fallback points"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gp-snapshot", type=Path, default=DEFAULT_GP_SNAPSHOT)
    parser.add_argument("--policy-json", type=Path, default=DEFAULT_POLICY_JSON)
    parser.add_argument("--vehicle-params", type=Path, default=DEFAULT_VEHICLE_PARAMS)
    parser.add_argument("--dataset-npz", type=Path, default=DEFAULT_DATASET_NPZ)
    parser.add_argument("--gp-header", type=Path, default=DEFAULT_GP_HEADER)
    parser.add_argument("--ppo-header", type=Path, default=DEFAULT_PPO_HEADER)
    args = parser.parse_args(argv)

    hydro = load_nav2_hydro(args.vehicle_params.resolve())
    hydro_sha = canonical_hydro_sha256(hydro)
    if hydro_sha != EXPECTED_NAV2_HYDRO_SHA256:
        raise RuntimeError(
            f"Nav2 hydro canonical SHA-256 mismatch: {hydro_sha} != {EXPECTED_NAV2_HYDRO_SHA256}"
        )
    snapshot = json.loads(args.gp_snapshot.resolve().read_text(encoding="utf-8"))
    gp_header, gp_tables = build_gp_header(snapshot, hydro, hydro_sha)
    args.gp_header.parent.mkdir(parents=True, exist_ok=True)
    args.gp_header.write_text(gp_header, encoding="utf-8")

    policy_bytes = args.policy_json.resolve().read_bytes()
    policy_sha = hashlib.sha256(policy_bytes).hexdigest()
    if policy_sha != EXPECTED_PPO_POLICY_SHA256:
        raise RuntimeError(
            f"PPO policy SHA-256 mismatch: {policy_sha} != {EXPECTED_PPO_POLICY_SHA256}"
        )
    policy = json.loads(policy_bytes.decode("utf-8"))
    ppo_header = build_ppo_header(policy, policy_sha)
    args.ppo_header.parent.mkdir(parents=True, exist_ok=True)
    args.ppo_header.write_text(ppo_header, encoding="utf-8")

    print(f"Nav2 hydro canonical SHA-256: {hydro_sha}")
    print(f"GP snapshot SHA-256: {snapshot['snapshot_sha256']}")
    print(f"PPO policy SHA-256: {policy_sha}")
    print(f"Generated {args.gp_header}: {args.gp_header.stat().st_size} bytes")
    print(f"Generated {args.ppo_header}: {args.ppo_header.stat().st_size} bytes")

    Z_test, test_source = load_test_points(args.dataset_npz.resolve(), snapshot, 10)
    ref_raw = python_reference_means(Z_test, snapshot)
    hdr_raw = header_formula_means(Z_test, snapshot, gp_tables)
    raw_diff = float(np.max(np.abs(ref_raw - hdr_raw)))

    mirror = Z_test.copy()
    mirror[:, 1] = -mirror[:, 1]
    mirror[:, 2] = -mirror[:, 2]
    mirror[:, 3] = Z_test[:, 4]
    mirror[:, 4] = Z_test[:, 3]
    ref_z2 = symmetrize_z2_means(ref_raw, python_reference_means(mirror, snapshot))
    hdr_z2 = symmetrize_z2_means(hdr_raw, header_formula_means(mirror, snapshot, gp_tables))
    z2_diff = float(np.max(np.abs(ref_z2 - hdr_z2)))

    print(f"Python mean parity on 10 test points ({test_source}, gp_predictor.cpp accumulation order):")
    print(f"  raw mean max abs diff: {raw_diff:.3e}")
    print(f"  z2-symmetrized mean max abs diff: {z2_diff:.3e}")
    if raw_diff > 1e-14 or z2_diff > 1e-14:
        raise RuntimeError(f"GP mean parity failed: raw={raw_diff}, z2={z2_diff}")
    print("  parity <= 1e-14: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
