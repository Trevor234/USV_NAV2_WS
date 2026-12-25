#!/usr/bin/env python3
"""Relabel Scheme A velocity residuals to Nav2 hydrodynamics and retrain the sparse GP."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import shlex
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

DT_S = 0.2
RK4_SUBSTEPS = 4
EXPECTED_NAV2_HYDRO_SHA256 = "88830a20fda2d4dc014a261188d67689b874448f962ba9616acb23373e3e2e95"

HYDRO_KEYS = (
    "mass", "Iz", "xg", "d_thruster",
    "Xu_dot", "Yv_dot", "Yr_dot", "Nv_dot", "Nr_dot",
    "Xu", "Yv", "Yr", "Nv", "Nr",
    "Xuu", "Yvv", "Yrr", "Nvv", "Nrr",
)
VEHICLE_HYDRO_KEYS = ("mass", "Iz", "xg", "d_thruster")
HYDRODYNAMICS_KEYS = tuple(k for k in HYDRO_KEYS if k not in VEHICLE_HYDRO_KEYS)

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_DATASET_DIR = Path(
    "/home/trevor/MPC/03_方案A_研发全周期产物库/08_后续研发与新批次产物/"
    "scheme_A_gp_ppo_20261117_work/full/dataset_mismatch"
)
DEFAULT_VEHICLE_PARAMS = REPO_ROOT / "src/usv_nav2_bringup/config/usv_vehicle_params.yaml"
DEFAULT_TRAIN_SCRIPT = Path(
    "/home/trevor/scheme_a/worktrees/usv_scheme_a_v10_routeb_wt/"
    "research/scheme_a/learning/train_residual_gp.py"
)
DEFAULT_OUT_DIR = Path(
    "/home/trevor/.gemini/antigravity/brain/"
    "558f7d05-406d-46e3-8f40-6c2404c1b245/scratch/r1_m0_gp"
)


@dataclass(frozen=True)
class HydroParams:
    mass: float
    Iz: float
    xg: float
    d_thruster: float
    Xu_dot: float
    Yv_dot: float
    Yr_dot: float
    Nv_dot: float
    Nr_dot: float
    Xu: float
    Yv: float
    Yr: float
    Nv: float
    Nr: float
    Xuu: float
    Yvv: float
    Yrr: float
    Nvv: float
    Nrr: float

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "HydroParams":
        missing = [k for k in HYDRO_KEYS if k not in data]
        if missing:
            raise KeyError(f"hydro dictionary missing keys: {missing}")
        vals = {k: float(data[k]) for k in HYDRO_KEYS}
        for key, value in vals.items():
            if not math.isfinite(value):
                raise ValueError(f"non-finite hydro parameter {key}={value!r}")
        return cls(**vals)

    def to_dict(self) -> dict[str, float]:
        return {k: float(getattr(self, k)) for k in HYDRO_KEYS}

    def canonical_sha256(self, dt_s: float = DT_S, rk4_substeps: int = RK4_SUBSTEPS) -> str:
        payload = {
            "hydro": self.to_dict(),
            "dt_s": float(dt_s),
            "rk4_substeps": int(rk4_substeps),
        }
        raw = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
        return hashlib.sha256(raw).hexdigest()


def wrap_angle(psi: float) -> float:
    return math.atan2(math.sin(psi), math.cos(psi))


def fossen_continuous_ode(state: np.ndarray, control: np.ndarray, p: HydroParams) -> np.ndarray:
    psi_s = float(state[2])
    u_s, v_s, r_s = float(state[3]), float(state[4]), float(state[5])
    t_l, t_r = float(control[0]), float(control[1])

    m11 = p.mass - p.Xu_dot
    m22 = p.mass - p.Yv_dot
    m23 = p.mass * p.xg - p.Yr_dot
    m32 = p.mass * p.xg - p.Nv_dot
    m33 = p.Iz - p.Nr_dot

    M = np.array([
        [m11, 0.0, 0.0],
        [0.0, m22, m23],
        [0.0, m32, m33],
    ], dtype=np.float64)

    c13 = -m22 * v_s - m23 * r_s
    c23 = m11 * u_s
    C = np.array([
        [0.0, 0.0, c13],
        [0.0, 0.0, c23],
        [-c13, -c23, 0.0],
    ], dtype=np.float64)

    d00 = -p.Xu - p.Xuu * abs(u_s)
    d11 = -p.Yv - p.Yvv * abs(v_s)
    d12 = -p.Yr - p.Yrr * abs(r_s)
    d21 = -p.Nv - p.Nvv * abs(v_s)
    d22 = -p.Nr - p.Nrr * abs(r_s)
    D = np.array([
        [d00, 0.0, 0.0],
        [0.0, d11, d12],
        [0.0, d21, d22],
    ], dtype=np.float64)

    tau = np.array([t_l + t_r, 0.0, p.d_thruster * (t_r - t_l)], dtype=np.float64)
    nu = np.array([u_s, v_s, r_s], dtype=np.float64)

    cos_psi = math.cos(psi_s)
    sin_psi = math.sin(psi_s)
    eta_dot = np.array([
        cos_psi * u_s - sin_psi * v_s,
        sin_psi * u_s + cos_psi * v_s,
        r_s,
    ], dtype=np.float64)
    rhs_nu = np.linalg.solve(M, tau - C @ nu - D @ nu)
    return np.concatenate([eta_dot, rhs_nu])


def fossen_rk4_step(
    state: np.ndarray,
    control: np.ndarray,
    p: HydroParams,
    dt_s: float = DT_S,
    rk4_substeps: int = RK4_SUBSTEPS,
) -> np.ndarray:
    x = np.asarray(state, dtype=np.float64).copy()
    u = np.asarray(control, dtype=np.float64)
    h = float(dt_s) / float(rk4_substeps)
    for _ in range(rk4_substeps):
        k1 = fossen_continuous_ode(x, u, p)
        k2 = fossen_continuous_ode(x + 0.5 * h * k1, u, p)
        k3 = fossen_continuous_ode(x + 0.5 * h * k2, u, p)
        k4 = fossen_continuous_ode(x + h * k3, u, p)
        x = x + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
    x[2] = wrap_angle(float(x[2]))
    return x


def load_nav2_hydro(yaml_path: Path) -> HydroParams:
    doc = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    if not isinstance(doc, dict) or "vehicle" not in doc or "hydrodynamics" not in doc:
        raise ValueError(f"invalid vehicle params YAML: {yaml_path}")
    vehicle = doc["vehicle"]
    hydro = doc["hydrodynamics"]
    raw: dict[str, Any] = {}
    for key in VEHICLE_HYDRO_KEYS:
        raw[key] = vehicle[key]
    for key in HYDRODYNAMICS_KEYS:
        raw[key] = hydro[key]
    return HydroParams.from_dict(raw)


def relabel_dataset(
    dataset_dir: Path,
    nav2_hydro: HydroParams,
    nav2_sha: str,
) -> dict[str, Any]:
    npz_path = dataset_dir / "dataset.npz"
    contract_path = dataset_dir / "dataset_contract.json"
    contract = json.loads(contract_path.read_text(encoding="utf-8"))
    old_hydro = HydroParams.from_dict(contract["controller_nominal_hydro"])
    old_sha = old_hydro.canonical_sha256()
    declared_old_sha = str(contract["controller_nominal_hydro_sha256"])
    if old_sha != declared_old_sha:
        raise RuntimeError(
            f"old hydro canonical hash mismatch: computed={old_sha} declared={declared_old_sha}"
        )

    with np.load(npz_path, allow_pickle=False) as npz:
        arrays = {key: npz[key] for key in npz.files}
    Z = np.asarray(arrays["Z"], dtype=np.float64)
    Y_old = np.asarray(arrays["Y"], dtype=np.float64)
    X_start = np.asarray(arrays["X_start"], dtype=np.float64)
    X_end = np.asarray(arrays["X_end"], dtype=np.float64)
    X_nom_next_old = np.asarray(arrays["X_nom_next"], dtype=np.float64)

    n_samples = Z.shape[0]
    rk4_old = np.empty((n_samples, 6), dtype=np.float64)
    rk4_nav2 = np.empty((n_samples, 6), dtype=np.float64)
    for idx in range(n_samples):
        x0 = X_start[idx]
        control = Z[idx, 3:5]
        rk4_old[idx] = fossen_rk4_step(x0, control, old_hydro, DT_S, RK4_SUBSTEPS)
        rk4_nav2[idx] = fossen_rk4_step(x0, control, nav2_hydro, DT_S, RK4_SUBSTEPS)

    old_nom_err = float(np.max(np.abs(rk4_old - X_nom_next_old)))
    if old_nom_err > 1e-12:
        raise RuntimeError(f"old-hydro RK4 does not reproduce dataset X_nom_next: max|err|={old_nom_err}")

    Y_nav2 = Y_old + (rk4_old[:, 3:6] - rk4_nav2[:, 3:6])
    y_consistency_err = float(np.max(np.abs(Y_nav2 - (X_end[:, 3:6] - rk4_nav2[:, 3:6]))))
    if y_consistency_err > 1e-12:
        raise RuntimeError(f"relabeled residual consistency check failed: max|err|={y_consistency_err}")

    arrays["Y"] = Y_nav2
    arrays["X_nom_next"] = rk4_nav2

    return {
        "arrays": arrays,
        "contract": contract,
        "old_sha": old_sha,
        "old_nom_err": old_nom_err,
        "y_consistency_err": y_consistency_err,
        "Y_old": Y_old,
        "Y_nav2": Y_nav2,
    }


def save_relabeled_dataset(
    relabeled_dir: Path,
    arrays: dict[str, np.ndarray],
    contract: dict[str, Any],
    nav2_hydro: HydroParams,
    nav2_sha: str,
) -> None:
    relabeled_dir.mkdir(parents=True, exist_ok=True)
    np.savez(relabeled_dir / "dataset.npz", **arrays)
    updated_contract = dict(contract)
    updated_contract["controller_nominal_hydro"] = nav2_hydro.to_dict()
    updated_contract["controller_nominal_hydro_sha256"] = nav2_sha
    (relabeled_dir / "dataset_contract.json").write_text(
        json.dumps(updated_contract, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )


def run_trainer(
    train_script: Path,
    dataset_dir: Path,
    out_dir: Path,
    seed: int,
    force_m: int,
) -> None:
    cmd = [
        sys.executable,
        str(train_script),
        "--dataset", str(dataset_dir),
        "--out", str(out_dir),
        "--symmetrize-z2",
        "--force-m", str(force_m),
        "--seed", str(seed),
    ]
    print("Invoking:", " ".join(shlex.quote(part) for part in cmd), flush=True)
    env = os.environ.copy()
    env.setdefault("PYTHONDONTWRITEBYTECODE", "1")
    subprocess.run(cmd, check=True, env=env)


def extract_calibration(summary: dict[str, Any]) -> tuple[str, dict[str, Any]]:
    selected_m = int(summary.get("selected_M", 64))
    sparse = summary.get("sparse_calibration", {})
    key = f"M{selected_m}"
    if key not in sparse:
        if "M64" in sparse:
            key = "M64"
        elif sparse:
            key = next(iter(sparse))
        else:
            raise KeyError("train summary has no sparse_calibration metrics")
    return key, sparse[key]


def summarize_metrics(metrics: dict[str, Any]) -> dict[str, Any]:
    rmse_pc = [float(v) for v in metrics["rmse_per_channel"]]
    mae_pc = [float(v) for v in metrics["mae_per_channel"]]
    cov_pc = [float(v) for v in metrics["coverage95_per_channel"]]
    mae_mean = float(metrics["mae_mean"]) if "mae_mean" in metrics else float(np.mean(mae_pc))
    return {
        "rmse_mean": float(metrics["rmse_mean"]),
        "rmse_pc": rmse_pc,
        "mae_mean": mae_mean,
        "mae_pc": mae_pc,
        "coverage95_mean": float(metrics["coverage95_mean"]),
        "coverage95_pc": cov_pc,
    }


def print_comparison(
    original_path: Path,
    original_key: str,
    original_metrics: dict[str, Any],
    retrained_path: Path,
    retrained_key: str,
    retrained_metrics: dict[str, Any],
) -> None:
    def row(values: list[float]) -> str:
        return "[" + ", ".join(f"{v:.8g}" for v in values) + "]"

    print("\n=== Calibration comparison (RMSE / MAE / Coverage95) ===")
    print(f"original  [{original_key}] {original_path}")
    print(f"retrained [{retrained_key}] {retrained_path}")
    print(f"{'metric':<22}{'original':>14}{'retrained':>14}{'delta':>14}")
    for label, key, mean_key in (
        ("RMSE mean", "rmse_pc", "rmse_mean"),
        ("MAE mean", "mae_pc", "mae_mean"),
        ("Coverage95 mean", "coverage95_pc", "coverage95_mean"),
    ):
        orig_mean = float(original_metrics[mean_key])
        new_mean = float(retrained_metrics[mean_key])
        print(f"{label:<22}{orig_mean:>14.8g}{new_mean:>14.8g}{new_mean - orig_mean:>14.8g}")
        print(f"  {label} [u,v,r] original : {row(original_metrics[key])}")
        print(f"  {label} [u,v,r] retrained: {row(retrained_metrics[key])}")
        print(
            "  delta [u,v,r]          : "
            + row([n - o for n, o in zip(retrained_metrics[key], original_metrics[key])])
        )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset-dir", type=Path, default=DEFAULT_DATASET_DIR)
    parser.add_argument("--vehicle-params", type=Path, default=DEFAULT_VEHICLE_PARAMS)
    parser.add_argument("--train-script", type=Path, default=DEFAULT_TRAIN_SCRIPT)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT_DIR)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--force-m", type=int, default=64)
    parser.add_argument("--baseline-summary", type=Path, default=None)
    args = parser.parse_args(argv)

    dataset_dir = args.dataset_dir.resolve()
    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    nav2_hydro = load_nav2_hydro(args.vehicle_params.resolve())
    nav2_sha = nav2_hydro.canonical_sha256(DT_S, RK4_SUBSTEPS)
    if nav2_sha != EXPECTED_NAV2_HYDRO_SHA256:
        raise RuntimeError(
            f"Nav2 hydro canonical SHA-256 mismatch: computed={nav2_sha} "
            f"expected={EXPECTED_NAV2_HYDRO_SHA256}"
        )
    print(f"Nav2 hydro canonical SHA-256 verified: {nav2_sha}")

    relabeled_dir = out_dir / "relabeled_dataset_nav2_hydro"
    payload = relabel_dataset(dataset_dir, nav2_hydro, nav2_sha)
    arrays = payload["arrays"]
    contract = payload["contract"]
    print(f"Old hydro canonical SHA-256: {payload['old_sha']}")
    print(f"Old-hydro X_nom_next max|err|: {payload['old_nom_err']:.3e}")
    print(f"Relabeled Y consistency max|err|: {payload['y_consistency_err']:.3e}")
    y_old = payload["Y_old"]
    y_nav2 = payload["Y_nav2"]
    print(
        "Residual scale mean|Y| old -> nav2: "
        f"{np.mean(np.abs(y_old), axis=0).tolist()} -> {np.mean(np.abs(y_nav2), axis=0).tolist()}"
    )
    save_relabeled_dataset(relabeled_dir, arrays, contract, nav2_hydro, nav2_sha)
    print(f"Saved relabeled dataset to: {relabeled_dir}")

    run_trainer(args.train_script.resolve(), relabeled_dir, out_dir, args.seed, args.force_m)

    summary_path = out_dir / "train_summary.json"
    snapshot_path = out_dir / "gp_snapshot.json"
    retrained_summary = json.loads(summary_path.read_text(encoding="utf-8"))
    snapshot = json.loads(snapshot_path.read_text(encoding="utf-8"))
    if str(snapshot.get("nominal_model_hash")) != nav2_sha:
        raise RuntimeError(
            f"snapshot nominal_model_hash mismatch: {snapshot.get('nominal_model_hash')} != {nav2_sha}"
        )
    print(f"Retrained GP snapshot: {snapshot_path} sha256={snapshot.get('snapshot_sha256')}")

    baseline_summary_path = args.baseline_summary
    if baseline_summary_path is None:
        baseline_dir = out_dir / "gp_original_baseline"
        baseline_summary_path = baseline_dir / "train_summary.json"
        if not baseline_summary_path.is_file():
            run_trainer(args.train_script.resolve(), dataset_dir, baseline_dir, args.seed, args.force_m)
    else:
        baseline_summary_path = baseline_summary_path.resolve()

    original_summary = json.loads(baseline_summary_path.read_text(encoding="utf-8"))
    original_key, original_cal = extract_calibration(original_summary)
    retrained_key, retrained_cal = extract_calibration(retrained_summary)
    print_comparison(
        baseline_summary_path,
        original_key,
        summarize_metrics(original_cal),
        summary_path,
        retrained_key,
        summarize_metrics(retrained_cal),
    )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
