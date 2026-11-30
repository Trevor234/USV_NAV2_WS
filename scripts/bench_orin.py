"""Run installed USV benchmarks and produce Orin acceptance evidence."""

import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import statistics
import subprocess
import sys
import threading
import time

MODELS = ("lag_diffdrive", "fossen_3dof")
BATCHES = (1024, 2048, 4096, 8192)
BATCH, STEPS, POINTS, WARMUP = 4096, 40, 100_000, 20
MPPI_P95, MPPI_P99, FILTER_P95 = 8.0, 15.0, 2.0
THERMAL_SECONDS, ORIN_TRIP_C = 1800, 99.0
CLOCK_MIN_RATIO, LATENCY_MAX_RATIO = 0.90, 1.20
MIN_GPU_LOAD_PERCENT, MIN_WINDOW_SAMPLES = 50, 3
MEMORY_LIMIT_GIB, KIB_PER_GIB = 3.5, 1024**2
SOC_ZONE = re.compile(r"^(?:m?cpu|gpu|soc[0-2]?|cv[0-2])(?:[-_]therm(?:al)?)?$", re.I)
TEGRA_TEMP = re.compile(r"\b([\w-]+)@(-?\d+(?:\.\d+)?)C\b")
GR3D = re.compile(r"\bGR3D_FREQ\s+(\d+)%(?:@\s*(\[[\d,\s]+\]|\d+))?")


def read_text(path):
    try:
        return path.read_text(encoding="utf-8").strip()
    except OSError:
        return ""


class Telemetry:
    def __init__(self, output):
        self.output = output
        self.started = time.monotonic()
        self.zones = [(path, read_text(path / "type"))
                      for path in sorted(Path("/sys/class/thermal").glob("thermal_zone*"))]
        gpu_freq_candidates = (
            sorted(Path("/sys/class/devfreq").glob("*gpu*/cur_freq"))
            + sorted(Path("/sys/devices").glob("platform/**/*.gpu/devfreq/*/cur_freq"))
        )
        self.gpu_freq_paths = []
        seen = set()
        for path in gpu_freq_candidates:
            try:
                resolved = path.resolve(strict=True)
            except (OSError, RuntimeError):
                continue
            if resolved not in seen and os.access(resolved, os.R_OK):
                self.gpu_freq_paths.append(resolved)
                seen.add(resolved)
        self.samples = []
        self.tegra = []
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.process = None

    def __enter__(self):
        self.system_log = (self.output / "system_samples.jsonl").open("w", encoding="utf-8")
        self.sample()
        self.sampler = threading.Thread(target=self.collect_system)
        self.sampler.start()
        exe = shutil.which("tegrastats")
        if exe:
            try:
                self.process = subprocess.Popen(
                    [exe, "--interval", "1000"], stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT, text=True, errors="replace",
                    start_new_session=True,
                )
            except OSError as error:
                print(f"tegrastats 启动失败，使用系统采样：{error}", file=sys.stderr)
            else:
                self.reader = threading.Thread(target=self.collect_tegra)
                self.reader.start()
        return self

    def elapsed(self):
        return time.monotonic() - self.started

    def read_gpu_devfreq_mhz(self):
        frequencies = []
        for path in self.gpu_freq_paths:
            try:
                mhz = int(read_text(path)) / 1e6
            except ValueError:
                continue
            if mhz > 0:
                frequencies.append(mhz)
        return frequencies

    def sample(self):
        with self.lock:
            memory = {}
            for line in read_text(Path("/proc/meminfo")).splitlines():
                name, _, value = line.partition(":")
                if name in ("MemTotal", "MemAvailable", "SwapTotal", "SwapFree"):
                    memory[name] = int(value.split()[0])
            used = None
            if {"MemTotal", "MemAvailable"} <= memory.keys():
                used = memory["MemTotal"] - memory["MemAvailable"]
            temperatures = {}
            for path, name in self.zones:
                value = read_text(path / "temp")
                if re.fullmatch(r"-?\d+", value):
                    temperatures[f"{path.name}/{name}"] = int(value) / 1000
            sample = {"elapsed_s": self.elapsed(), "mem_used_kib": used,
                      "meminfo_kib": memory, "temperature_c": temperatures,
                      "gpu_mhz": self.read_gpu_devfreq_mhz()}
            self.samples.append(sample)
            self.system_log.write(json.dumps(sample) + "\n")
            self.system_log.flush()
        return sample

    def collect_system(self):
        while not self.stop.wait(1):
            self.sample()

    def collect_tegra(self):
        with self.process.stdout as stream, (self.output / "tegrastats.log").open(
            "w", encoding="utf-8", buffering=1
        ) as log:
            for line in stream:
                elapsed = self.elapsed()
                log.write(f"{elapsed:.3f}\t{line}")
                clocks = GR3D.search(line)
                gpu_mhz = ([int(v) for v in re.findall(r"\d+", clocks[2])]
                           if clocks and clocks[2] else self.read_gpu_devfreq_mhz())
                self.tegra.append({
                    "elapsed_s": elapsed,
                    "gpu_load_percent": int(clocks[1]) if clocks else None,
                    "gpu_mhz": gpu_mhz,
                    "temperature_c": {name: float(v) for name, v in TEGRA_TEMP.findall(line)},
                })

    def __exit__(self, *_):
        if self.process:
            self.process.terminate()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.reader.join()
        self.stop.set()
        self.sampler.join()
        self.sample()
        self.system_log.close()


def benchmark_command(root, package, executable):
    install = root / "install"
    for prefix in (install / package, install):
        candidate = prefix / "lib" / package / executable
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)
    raise FileNotFoundError(f"工作空间未安装 {package}/{executable}")


def measure(command, options, output, telemetry, expected, backend, iterations):
    started = telemetry.elapsed()
    error_log = output.with_suffix(".stderr.log")
    with error_log.open("w", encoding="utf-8") as errors:
        process = subprocess.Popen(
            [command, *options, "--backend", backend, "--iters", str(iterations),
             "--json-out", str(output)],
            stdout=subprocess.DEVNULL, stderr=errors, start_new_session=True,
        )
        # wait4 captures peak RSS even for runs shorter than one telemetry interval.
        try:
            _, status, usage = os.wait4(process.pid, 0)
        except KeyboardInterrupt:
            process.kill()
            process.wait()
            raise
        process.returncode = os.waitstatus_to_exitcode(status)
    ended = telemetry.elapsed()
    if process.returncode:
        raise RuntimeError(f"{output.name} 退出码 {process.returncode}：{read_text(error_log)}")
    if error_log.stat().st_size == 0:
        error_log.unlink()
    result = json.loads(output.read_text(encoding="utf-8"))
    rows = result if isinstance(result, list) else [result]
    if len(rows) != len(expected):
        raise ValueError(f"{output.name} 返回了错误的结果行数")
    for row, config in zip(rows, expected):
        if not isinstance(row, dict) or any(row.get(k) != v for k, v in config.items()):
            raise ValueError(f"{output.name} 实测配置与请求不符")
        if (row.get("backend") not in ("cpu", "cuda") or backend not in ("auto", row["backend"])
                or row.get("iters") != iterations or row.get("warmup") != WARMUP):
            raise ValueError(f"{output.name} 后端、预热或迭代次数与请求不符")
        for metric in ("mean_ms", "p50_ms", "p95_ms", "p99_ms"):
            value = row.get(metric)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{output.name} {metric} 无效")
    return {"json_file": output.name, "start_s": started, "end_s": ended,
            "wall_s": ended - started, "peak_rss_kib": usage.ru_maxrss, "results": rows}


def measure_mppi(command, model, batches, backend, iters, path, telemetry):
    return measure(
        command, ["--model", model, "--batch-sizes", ",".join(map(str, batches)),
                  "--time-steps", str(STEPS), "--warmup", str(WARMUP)],
        path, telemetry, [{"motion_model": model, "batch_size": batch, "time_steps": STEPS}
                          for batch in batches], backend, iters,
    )


def measure_filter(command, backend, iters, path, telemetry):
    # bench_water_filter has 20 hardcoded warmup iterations and no --warmup option.
    return measure(command, ["--points", str(POINTS)], path, telemetry,
                   [{"points": POINTS}], backend, iters)


def steady_state(mppi, water, output, telemetry, args, run):
    estimates = {MODELS[0]: 0.005, MODELS[1]: 0.005, "water_filter": 0.001}
    for segment in run["sweep"] + run["filter"][:1]:
        for row in segment["results"]:
            if row.get("batch_size", BATCH) == BATCH:
                estimates[row.get("motion_model", "water_filter")] = row["mean_ms"] / 1000
    start = run["steady_start_s"]
    deadline = start + args.duration_sec
    for cycle in range(1, sys.maxsize):
        for index, workload in enumerate((*MODELS, "water_filter")):
            remaining = deadline - telemetry.elapsed()
            if remaining <= 0 and cycle > 1:
                return
            budget = min(1.5, max(0.05, remaining / (3 - index)))
            minimum = 20 if args.backend == "cpu" else 100
            iters = max(minimum, min(4000, int(budget / estimates[workload]) - WARMUP))
            path = output / f"steady_{cycle:04d}_{workload}.json"
            if workload == "water_filter":
                segment = measure_filter(water, args.backend, iters, path, telemetry)
            else:
                segment = measure_mppi(mppi, workload, (BATCH,), args.backend,
                                       iters, path, telemetry)
            estimates[workload] = segment["results"][0]["mean_ms"] / 1000
            run["steady"].append(segment)
        if cycle == 1 or cycle % 30 == 0:
            print(f"稳态已运行 {telemetry.elapsed() - start:.1f} 秒，完成 {cycle} 轮", flush=True)
        if telemetry.elapsed() >= deadline:
            return


def temperature_evidence(telemetry, start, end):
    limits = {}
    for path, name in telemetry.zones:
        if not SOC_ZONE.fullmatch(name):
            continue
        trip = ORIN_TRIP_C
        for kind in path.glob("trip_point_*_type"):
            if read_text(kind) in ("passive", "hot"):
                value = read_text(kind.with_name(kind.name.removesuffix("_type") + "_temp"))
                if value.isdigit() and int(value) > 0:
                    trip = min(trip, int(value) / 1000)
        limits[f"{path.name}/{name}"] = trip
    evidence = {}
    window = 0.2 * (end - start)
    for sample in telemetry.samples + telemetry.tegra:
        if not start <= sample["elapsed_s"] <= end:
            continue
        for sensor, value in sample["temperature_c"].items():
            if SOC_ZONE.fullmatch(sensor.split("/")[-1]) and value > 0:
                entry = evidence.setdefault(
                    sensor, {"max_c": value, "limit_c": limits.get(sensor, ORIN_TRIP_C),
                             "samples": 0, "first_samples": 0, "last_samples": 0}
                )
                entry["max_c"] = max(entry["max_c"], value)
                entry["samples"] += 1
                entry["first_samples"] += sample["elapsed_s"] <= start + window
                entry["last_samples"] += sample["elapsed_s"] >= end - window
    return evidence


def window_medians(rows, start, end, time_key, value):
    window = 0.2 * (end - start)
    first = [value(row) for row in rows if start <= row[time_key] <= start + window]
    last = [value(row) for row in rows if end - window <= row[time_key] <= end]
    first_median = statistics.median(first) if first else None
    last_median = statistics.median(last) if last else None
    enough = min(len(first), len(last)) >= MIN_WINDOW_SAMPLES
    return {"first_samples": len(first), "last_samples": len(last),
            "first": first_median, "last": last_median,
            "ratio": last_median / first_median if enough and first_median else None}


def gate(status, detail):
    return {"status": status, "detail": detail}


def thermal_gate(run, telemetry, steady_mppi, backends):
    start = run.get("steady_start_s", telemetry.elapsed())
    end = run.get("steady_end_s", start)
    run["steady_actual_sec"] = end - start
    temps = temperature_evidence(telemetry, start, end)
    loaded = [row for row in telemetry.tegra
              if row["gpu_mhz"] and min(row["gpu_mhz"]) > 0
              and row["gpu_load_percent"] is not None
              and row["gpu_load_percent"] >= MIN_GPU_LOAD_PERCENT]
    clock = window_medians(loaded, start, end, "elapsed_s", lambda row: min(row["gpu_mhz"]))
    latency = {
        model: {key: window_medians(
            [seg for seg in steady_mppi if seg["results"][0]["motion_model"] == model],
            start, end, "start_s", lambda seg: seg["results"][0][key])
            for key in ("p95_ms", "p99_ms")}
        for model in MODELS
    }
    latency_metrics = [metric for model in latency.values() for metric in model.values()]
    coverage = {
        group: {window: max(
            (sensor[window] for name, sensor in temps.items()
             if re.match(pattern, name.split("/")[-1], re.I)), default=0)
            for window in ("first_samples", "last_samples")}
        for group, pattern in (("cpu", "m?cpu"), ("gpu", "gpu"), ("soc", "soc"))
    }
    run["thermal"] = {"temperature_by_sensor": temps, "core_sensor_sample_counts": coverage,
                      "tegra_lines": len(telemetry.tegra), "gpu_mhz": clock,
                      "mppi_latency_ms": latency}
    if "error" not in run and backends == {"cpu"}:
        return gate("N/A", "CPU 冒烟不验证 Orin 热节流")
    if any(sensor["max_c"] >= sensor["limit_c"] for sensor in temps.values()):
        return gate("FAIL", "SoC 传感器触及节流温度")
    if clock["ratio"] is not None and clock["ratio"] < CLOCK_MIN_RATIO:
        return gate("FAIL", "有载 GPU 频率末段中位数下降超过 10%")
    if any(metric["ratio"] is not None and metric["ratio"] > LATENCY_MAX_RATIO
           for metric in latency_metrics):
        return gate("FAIL", "至少一种模型的末段 p95/p99 中位数上升超过 20%")
    if ("error" in run or backends != {"cuda"} or end - start < THERMAL_SECONDS
            or any(count < MIN_WINDOW_SAMPLES for group in coverage.values() for count in group.values())
            or clock["ratio"] is None
            or any(metric["ratio"] is None for metric in latency_metrics)):
        return gate("INCONCLUSIVE", "需要至少 1800 秒 CUDA 稳态和完整温度、频率及延迟窗口")
    return gate("PASS", "采样温度低于节流阈值，末段有载频率及延迟满足变化上限")


def evaluate(run, telemetry):
    measured = run["sweep"] + run["filter"] + run["steady"]
    steady_mppi = [seg for seg in run["steady"] if "motion_model" in seg["results"][0]]
    steady_filter = [seg for seg in run["steady"] if "points" in seg["results"][0]]
    initial = [row for seg in run["sweep"] for row in seg["results"] if row["batch_size"] == BATCH]
    evaluated = initial + [seg["results"][0] for seg in steady_mppi]
    primary = run["sweep"] + run["filter"][:1] + run["steady"]
    backends = {row["backend"] for segment in primary for row in segment["results"]}
    run["observed_backends"] = sorted(backends)
    valid = "error" not in run
    failures = sum(row["p95_ms"] >= MPPI_P95 or row["p99_ms"] >= MPPI_P99 for row in evaluated)
    if failures:
        mppi = gate("FAIL", f"{failures}/{len(evaluated)} 条 K=4096 结果达到或超过延迟门限")
    elif not valid or {row["motion_model"] for row in initial} != set(MODELS) or (
        {seg["results"][0]["motion_model"] for seg in steady_mppi} != set(MODELS)
    ):
        mppi = gate("INCONCLUSIVE", "初扫或稳态的两种模型数据不完整")
    else:
        mppi = gate("PASS", f"{len(evaluated)} 条 K=4096 结果全部低于延迟门限")

    cuda_filter = [seg["results"][0] for seg in run["filter"] + steady_filter
                   if seg["results"][0]["backend"] == "cuda"]
    if any(row["p95_ms"] >= FILTER_P95 for row in cuda_filter):
        water = gate("FAIL", "至少一段 CUDA 点云滤波 p95 ≥ 2.0 ms")
    elif valid and backends == {"cuda"} and cuda_filter and steady_filter:
        water = gate("PASS", f"{len(cuda_filter)} 条 CUDA 滤波结果 p95 < 2.0 ms")
    elif valid and backends == {"cpu"}:
        water = gate("N/A", "本次滤波未运行 CUDA")
    else:
        water = gate("INCONCLUSIVE", "缺少完整 CUDA 滤波结果")

    thermal = thermal_gate(run, telemetry, steady_mppi, backends)
    samples = [row["mem_used_kib"] for row in telemetry.samples if row["mem_used_kib"] is not None]
    baseline = telemetry.samples[0]["mem_used_kib"]
    peak = max(samples, default=None)
    run["memory_kib"] = {
        "system_total": telemetry.samples[0]["meminfo_kib"].get("MemTotal"),
        "system_baseline_used": baseline,
        "system_steady_baseline_used": run.get("steady_baseline_mem_used_kib"),
        "system_peak_used": peak,
        "system_peak_increase": peak - baseline if peak is not None and baseline is not None else None,
        "benchmark_peak_process_rss": max((seg["peak_rss_kib"] for seg in measured), default=None),
        "system_samples": len(samples),
    }
    if peak is not None and peak >= MEMORY_LIMIT_GIB * KIB_PER_GIB:
        memory = gate("FAIL", "整机 MemUsed 峰值 ≥ 3.5 GiB")
    elif not valid or len(samples) < 2 or baseline is None:
        memory = gate("INCONCLUSIVE", "系统内存采样不完整")
    else:
        memory = gate("PASS", "整机 MemUsed 采样峰值 < 3.5 GiB")
    run["gates"] = {"mppi_latency": mppi, "water_filter_cuda": water,
                    "thermal": thermal, "system_memory": memory}
    run["orin_qualified"] = backends == {"cuda"} and all(
        item["status"] == "PASS" for item in run["gates"].values()
    )


def number(value, digits=3):
    return f"{value:.{digits}f}" if value is not None else "无数据"


def markdown(run, json_dir):
    selected = ", ".join(run["observed_backends"]) or "无"
    result = "通过" if run["orin_qualified"] else "未通过验收"
    lines = [
        "# Milestone 4 Orin 基准报告", "",
        f"- UTC 开始时间 {run['started_utc']}",
        f"- 主机架构 {run['architecture']}，请求后端 {run['requested_backend']}，实测 {selected}",
        f"- 稳态计划 {run['duration_sec']} 秒，实际 {run['steady_actual_sec']:.2f} 秒",
        f"- Orin 验收结论 **{result}**",
        f"- 原始数据与 summary.json 位于 {json_dir}", "",
        "| 门禁 | 判定 | 依据 |", "| --- | --- | --- |",
    ]
    names = ("MPPI p95 < 8 ms 且 p99 < 15 ms", "CUDA 100000 点滤波 p95 < 2 ms",
             "热节流", "整机 MemUsed < 3.5 GiB")
    for name, item in zip(names, run["gates"].values()):
        lines.append(f"| {name} | {item['status']} | {item['detail']} |")
    if "error" in run:
        lines += ["", f"测量中断：{run['error'].replace(chr(10), ' ')}"]
    lines += ["", "## 初扫和点云对照", "",
              "| 负载 | 后端 | K / 点数 | p50 ms | p95 ms | p99 ms |",
              "| --- | --- | ---: | ---: | ---: | ---: |"]
    for segment in run["sweep"] + run["filter"]:
        for row in segment["results"]:
            lines.append(
                f"| {row.get('motion_model', 'water_filter')} | {row['backend']} | "
                f"{row.get('batch_size', row.get('points'))} | {row['p50_ms']:.3f} | "
                f"{row['p95_ms']:.3f} | {row['p99_ms']:.3f} |"
            )
    if run["skip_sweep"]:
        lines += ["", "已跳过 MPPI 初扫。"]
    lines += ["", "## 稳态分段", "",
              "连续交替运行两种 MPPI 模型和点云过滤。各段分位数保存在原始 JSON 与汇总中。"
              "下表的最大值取自各段分位数。", "",
              "| 负载 | 分段数 | p50 中位数 ms | 最大 p95 ms | 最大 p99 ms |",
              "| --- | ---: | ---: | ---: | ---: |"]
    for workload in (*MODELS, "water_filter"):
        rows = [seg["results"][0] for seg in run["steady"]
                if seg["results"][0].get("motion_model", "water_filter") == workload]
        if rows:
            lines.append(f"| {workload} | {len(rows)} | "
                         f"{statistics.median(row['p50_ms'] for row in rows):.3f} | "
                         f"{max(row['p95_ms'] for row in rows):.3f} | "
                         f"{max(row['p99_ms'] for row in rows):.3f} |")
    lines += ["", "## 温度、频率和整机内存", ""]
    thermal = run["thermal"]
    peak_temp = max((s["max_c"] for s in thermal["temperature_by_sensor"].values()), default=None)
    clock = thermal["gpu_mhz"]
    lines.append(f"- SoC 传感器最高温度 {number(peak_temp, 1)} °C。")
    lines.append(f"- 有载 GPU 首段、末段频率中位数分别为 "
                 f"{number(clock['first'], 1)} 和 {number(clock['last'], 1)} MHz。")
    lines.append(f"- tegrastats 采集 {thermal['tegra_lines']} 行，"
                 f"/proc/meminfo 采集 {run['memory_kib']['system_samples']} 条有效记录。")
    if thermal["temperature_by_sensor"]:
        sensor, evidence = min(thermal["temperature_by_sensor"].items(),
                               key=lambda entry: entry[1]["limit_c"] - entry[1]["max_c"])
        lines.append(f"- 最接近节流阈值的传感器 {sensor}，峰值 {evidence['max_c']:.1f} °C，"
                     f"阈值 {evidence['limit_c']:.1f} °C。")
    for model, metrics in thermal["mppi_latency_ms"].items():
        if all(metric["ratio"] is not None for metric in metrics.values()):
            changes = [100 * (metric["ratio"] - 1) for metric in metrics.values()]
            lines.append(f"- {model} 末段 p95、p99 中位数变化 {changes[0]:+.1f}%、{changes[1]:+.1f}%。")
    lines += ["", "| 指标 | GiB |", "| --- | ---: |"]
    for key, label in (
        ("system_total", "系统可见物理内存"), ("system_baseline_used", "压测前整机 MemUsed"),
        ("system_steady_baseline_used", "稳态开始前整机 MemUsed"), ("system_peak_used", "整机 MemUsed 峰值"),
        ("system_peak_increase", "整机 MemUsed 峰值增量"), ("benchmark_peak_process_rss", "压测子进程峰值 RSS"),
    ):
        value = run["memory_kib"][key]
        lines.append(f"| {label} | {number(value / KIB_PER_GIB if value is not None else None)} |")
    lines += ["", "整机 MemUsed 取 MemTotal − MemAvailable，含桌面和其他服务。RSS 为单个压测子进程"
              "的最大值，Jetson 共享 GPU 内存可能仅体现在整机采样中。", ""]
    return "\n".join(lines)


def main(root, raw_args):
    now = datetime.now(timezone.utc)
    parser = argparse.ArgumentParser(description="USV CUDA/CPU 基准与稳态压测")
    parser.add_argument("--duration-sec", type=int, default=THERMAL_SECONDS,
                        help="稳态目标秒数，默认 1800")
    parser.add_argument("--backend", choices=("auto", "cuda", "cpu"), default="cuda")
    parser.add_argument("--report-out", type=Path, default=root / "docs/m4_orin_benchmark.md")
    parser.add_argument("--json-dir", type=Path)
    parser.add_argument("--skip-sweep", action="store_true")
    args = parser.parse_args(raw_args)
    if args.duration_sec <= 0:
        parser.error("--duration-sec 必须为正整数")

    default_dir = root / "log/m4_bench" / now.strftime("%Y%m%dT%H%M%S.%fZ")
    output = (args.json_dir or default_dir).resolve()
    output.mkdir(parents=True, exist_ok=True)
    if any(output.iterdir()):
        parser.error(f"JSON 输出目录必须为空：{output}")
    report = args.report_out.resolve()
    if report == output or (report.parent == output and report.suffix != ".md"):
        parser.error("在 JSON 数据目录中写入报告时请使用 .md 文件名")
    run = {
        "schema_version": 1, "started_utc": now.isoformat(), "architecture": os.uname().machine,
        "requested_backend": args.backend, "duration_sec": args.duration_sec,
        "skip_sweep": args.skip_sweep, "sweep": [], "filter": [], "steady": [],
    }
    print(f"JSON 数据目录 {output}", flush=True)
    with Telemetry(output) as telemetry:
        try:
            mppi = benchmark_command(root, "usv_mppi_cuda", "bench_mppi_cuda")
            water = benchmark_command(root, "usv_perception", "bench_water_filter")
            if not args.skip_sweep:
                for model in MODELS:
                    print(f"初扫 {model}", flush=True)
                    run["sweep"].append(measure_mppi(mppi, model, BATCHES, args.backend, 200,
                                                     output / f"sweep_{model}.json", telemetry))
            print("点云滤波 100000 点", flush=True)
            run["filter"].append(measure_filter(water, args.backend, 200,
                                               output / "water_filter.json", telemetry))
            if run["filter"][0]["results"][0]["backend"] == "cuda":
                run["filter"].append(measure_filter(water, "cpu", 200,
                                                   output / "water_filter_cpu.json", telemetry))
            run["steady_baseline_mem_used_kib"] = telemetry.sample()["mem_used_kib"]
            run["steady_start_s"] = telemetry.elapsed()
            try:
                steady_state(mppi, water, output, telemetry, args, run)
            finally:
                run["steady_end_s"] = telemetry.elapsed()
        except (OSError, ValueError, RuntimeError, KeyboardInterrupt) as error:
            run["error"] = str(error) or "收到中断信号"
            print(run["error"], file=sys.stderr)
    evaluate(run, telemetry)
    (output / "summary.json").write_text(json.dumps(run, ensure_ascii=False, indent=2) + "\n",
                                         encoding="utf-8")
    report.parent.mkdir(parents=True, exist_ok=True)
    report.write_text(markdown(run, output), encoding="utf-8")
    print(f"报告 {report}")
    if "error" in run:
        return 1
    if args.backend == "cpu" or (args.backend == "auto" and run["observed_backends"] == ["cpu"]):
        return 0
    return 0 if run["orin_qualified"] else 2


if __name__ == "__main__":
    def interrupt_on_term(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt_on_term)
    sys.exit(main(Path(sys.argv[1]), sys.argv[2:]))
