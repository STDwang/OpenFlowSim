#!/usr/bin/env python3
"""Run a versioned experiment manifest through OFS_ScenarioRunner."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import locale
import math
import os
import re
import subprocess
import sys
import time
from pathlib import Path
from typing import Any


EXIT_SUCCESS = 0
EXIT_ARGUMENTS = 2
EXIT_RUNTIME = 3
EXIT_CRITERIA_FAILED = 4
EXIT_INCONCLUSIVE = 5

EXPECTED_RUN_EXIT_CODES = {
    "UNASSESSED": EXIT_SUCCESS,
    "PASS": EXIT_SUCCESS,
    "FAIL": EXIT_CRITERIA_FAILED,
    "INCONCLUSIVE": EXIT_INCONCLUSIVE,
}

RUN_OPTIONS = {
    "step_dt_sec": "--step-dt",
    "max_collisions": "--max-collisions",
    "min_ttc_sec": "--min-ttc-sec",
    "max_decel_mps2": "--max-decel-mps2",
    "max_jerk_mps3": "--max-jerk-mps3",
}


class BatchInputError(ValueError):
    """Raised when an experiment manifest or invocation is invalid."""


def _is_finite_number(value: Any) -> bool:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _validate_manifest(path: Path) -> tuple[dict[str, Any], str, bytes]:
    try:
        raw_manifest = path.read_bytes()
    except OSError as exc:
        raise BatchInputError(f"无法读取实验清单: {path} ({exc})") from exc

    try:
        manifest = json.loads(raw_manifest.decode("utf-8-sig"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise BatchInputError(f"实验清单不是有效 UTF-8 JSON: {path} ({exc})") from exc

    if not isinstance(manifest, dict):
        raise BatchInputError("实验清单顶层必须是 JSON 对象")
    if set(manifest) - {"schema_version", "name", "runs"}:
        unknown = sorted(set(manifest) - {"schema_version", "name", "runs"})
        raise BatchInputError(f"实验清单包含未知字段: {', '.join(unknown)}")
    schema_version = manifest.get("schema_version")
    if not isinstance(schema_version, int) or isinstance(schema_version, bool) or schema_version != 1:
        raise BatchInputError("schema_version 必须为整数 1")
    name = manifest.get("name", path.stem)
    if not isinstance(name, str) or not name.strip():
        raise BatchInputError("name 必须是非空字符串")
    runs = manifest.get("runs")
    if not isinstance(runs, list) or not runs:
        raise BatchInputError("runs 必须是至少包含一项的数组")

    seen_ids: set[str] = set()
    validated_runs: list[dict[str, Any]] = []
    for index, run in enumerate(runs, start=1):
        label = f"runs[{index - 1}]"
        if not isinstance(run, dict):
            raise BatchInputError(f"{label} 必须是 JSON 对象")
        allowed = {"id", "scenario", *RUN_OPTIONS.keys()}
        unknown = set(run) - allowed
        if unknown:
            raise BatchInputError(f"{label} 包含未知字段: {', '.join(sorted(unknown))}")

        run_id = run.get("id")
        if not isinstance(run_id, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,63}", run_id):
            raise BatchInputError(f"{label}.id 必须匹配 [A-Za-z0-9][A-Za-z0-9._-]{{0,63}}")
        if run_id in seen_ids:
            raise BatchInputError(f"实验 run id 重复: {run_id}")
        seen_ids.add(run_id)

        scenario = run.get("scenario")
        if not isinstance(scenario, str) or not scenario.strip():
            raise BatchInputError(f"{label}.scenario 必须是非空路径字符串")
        scenario_path = Path(scenario)
        if not scenario_path.is_absolute():
            scenario_path = path.parent / scenario_path

        normalized: dict[str, Any] = {
            "id": run_id,
            "scenario": str(scenario_path.resolve()),
        }
        for key in RUN_OPTIONS:
            if key not in run:
                continue
            value = run[key]
            if key == "max_collisions":
                if isinstance(value, bool) or not isinstance(value, int) or value < 0 or value > 0xFFFFFFFF:
                    raise BatchInputError(f"{label}.{key} 必须是非负 32 位整数")
            elif not _is_finite_number(value) or value < 0:
                raise BatchInputError(f"{label}.{key} 必须是非负有限数值")
            elif key == "step_dt_sec" and value <= 1e-4:
                raise BatchInputError(f"{label}.step_dt_sec 必须大于 0.0001")
            normalized[key] = value
        validated_runs.append(normalized)

    return {
        "schema_version": 1,
        "name": name.strip(),
        "runs": validated_runs,
    }, hashlib.sha256(raw_manifest).hexdigest(), raw_manifest


def _write_text(path: Path, content: str) -> None:
    temporary_path = path.with_name(path.name + ".tmp")
    temporary_path.write_text(content, encoding="utf-8", newline="")
    os.replace(temporary_path, path)


def _write_bytes(path: Path, content: bytes) -> None:
    temporary_path = path.with_name(path.name + ".tmp")
    temporary_path.write_bytes(content)
    os.replace(temporary_path, path)


def _write_json(path: Path, value: dict[str, Any]) -> None:
    _write_text(path, json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n")


def _write_summary_csv(path: Path, runs: list[dict[str, Any]]) -> None:
    temporary_path = path.with_name(path.name + ".tmp")
    with temporary_path.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(
            output,
            fieldnames=[
                "run_index",
                "run_id",
                "scenario",
                "status",
                "verdict",
                "exit_code",
                "wall_time_sec",
                "average_step_cost_ms",
                "output_dir",
                "error",
            ],
        )
        writer.writeheader()
        for run in runs:
            writer.writerow(
                {
                    "run_index": run["run_index"],
                    "run_id": run["run_id"],
                    "scenario": run["scenario"],
                    "status": run["status"],
                    "verdict": run["verdict"],
                    "exit_code": run["exit_code"],
                    "wall_time_sec": f"{run['wall_time_sec']:.6f}",
                    "average_step_cost_ms": run["average_step_cost_ms"],
                    "output_dir": run["output_dir"],
                    "error": run["error"],
                }
            )
    os.replace(temporary_path, path)


def _build_command(runner: Path, run: dict[str, Any], run_output: Path) -> list[str]:
    command = [
        str(runner),
        "--scenario",
        run["scenario"],
        "--out",
        str(run_output),
    ]
    for key, option in RUN_OPTIONS.items():
        if key in run:
            command.extend((option, str(run[key])))
    return command


def _decode_process_output(value: bytes) -> str:
    try:
        return value.decode("utf-8")
    except UnicodeDecodeError:
        return value.decode(locale.getpreferredencoding(False), errors="replace")


def _run_one(runner: Path, run: dict[str, Any], output_root: Path, index: int) -> dict[str, Any]:
    run_folder = Path("runs") / f"{index:04d}-{run['id']}"
    run_output = output_root / run_folder
    run_output.mkdir(parents=True)

    started = time.monotonic()
    process: subprocess.CompletedProcess[bytes] | None = None
    launch_error = ""
    try:
        process = subprocess.run(
            _build_command(runner, run, run_output),
            check=False,
            capture_output=True,
        )
    except OSError as exc:
        launch_error = f"无法启动场景运行器: {exc}"
    wall_time_sec = time.monotonic() - started

    stdout = _decode_process_output(process.stdout) if process is not None else ""
    stderr = _decode_process_output(process.stderr) if process is not None else launch_error
    _write_text(run_output / "runner.stdout.log", stdout)
    _write_text(run_output / "runner.stderr.log", stderr)

    record: dict[str, Any] = {
        "run_index": index,
        "run_id": run["id"],
        "scenario": run["scenario"],
        "status": "ERROR",
        "verdict": "ERROR",
        "exit_code": process.returncode if process is not None else EXIT_RUNTIME,
        "wall_time_sec": wall_time_sec,
        "average_step_cost_ms": None,
        "output_dir": run_folder.as_posix(),
        "run_manifest": None,
        "stdout_log": (run_folder / "runner.stdout.log").as_posix(),
        "stderr_log": (run_folder / "runner.stderr.log").as_posix(),
        "configuration": run,
        "error": "",
    }

    run_manifest_path = run_output / "run.json"
    if process is None:
        record["error"] = launch_error
    elif not run_manifest_path.is_file():
        record["error"] = stderr.strip() or f"运行器未生成 run.json (退出码 {process.returncode})"
    else:
        try:
            run_manifest = json.loads(run_manifest_path.read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
            record["error"] = f"无法读取运行清单: {exc}"
        else:
            if isinstance(run_manifest, dict):
                verdict = run_manifest.get("verdict")
            else:
                verdict = None
                record["error"] = "运行清单顶层不是 JSON 对象"

            if isinstance(run_manifest, dict):
                run_status = run_manifest.get("run_status")
                expected_exit = EXPECTED_RUN_EXIT_CODES.get(verdict)
                if (
                    not isinstance(run_manifest.get("schema_version"), int)
                    or isinstance(run_manifest.get("schema_version"), bool)
                    or run_manifest.get("schema_version") != 1
                    or run_status != "COMPLETED"
                ):
                    record["error"] = "运行清单版本或 run_status 无效"
                elif expected_exit is None:
                    record["error"] = f"运行清单包含未知 verdict: {verdict}"
                elif process.returncode != expected_exit:
                    record["error"] = (
                        f"退出码与运行判定不匹配: exit={process.returncode}, verdict={verdict}"
                    )
                else:
                    performance = run_manifest.get("performance")
                    if not isinstance(performance, dict):
                        record["error"] = "运行清单 performance 字段无效"
                    else:
                        average_cost = performance.get("average_step_cost_ms")
                        if average_cost is not None and not _is_finite_number(average_cost):
                            record["error"] = "运行清单 average_step_cost_ms 不是有限数值"
                        else:
                            record["status"] = "COMPLETED"
                            record["verdict"] = verdict
                            record["exit_code"] = process.returncode
                            record["average_step_cost_ms"] = average_cost
                            record["run_manifest"] = (run_folder / "run.json").as_posix()

    if record["status"] == "ERROR" and not record["error"]:
        record["error"] = stderr.strip() or stdout.strip() or "未知运行器错误"
    if len(record["error"]) > 1000:
        record["error"] = record["error"][:1000] + "... [truncated]"
    return record


def _overall_verdict(runs: list[dict[str, Any]]) -> str:
    verdicts = {run["verdict"] for run in runs}
    if "FAIL" in verdicts:
        return "FAIL"
    if "INCONCLUSIVE" in verdicts or "ERROR" in verdicts:
        return "INCONCLUSIVE"
    if "UNASSESSED" in verdicts:
        return "UNASSESSED"
    return "PASS"


def _overall_exit_code(runs: list[dict[str, Any]]) -> int:
    if any(run["status"] == "ERROR" for run in runs):
        return EXIT_RUNTIME
    if any(run["verdict"] == "FAIL" for run in runs):
        return EXIT_CRITERIA_FAILED
    if any(run["verdict"] == "INCONCLUSIVE" for run in runs):
        return EXIT_INCONCLUSIVE
    return EXIT_SUCCESS


def _prepare_output_directory(path: Path) -> Path:
    output_root = path.resolve()
    if output_root.exists():
        if not output_root.is_dir():
            raise BatchInputError(f"输出路径不是目录: {output_root}")
        if any(output_root.iterdir()):
            raise BatchInputError(f"为避免覆盖已有数据，输出目录必须为空: {output_root}")
    else:
        try:
            output_root.mkdir(parents=True)
        except OSError as exc:
            raise BatchInputError(f"无法创建输出目录: {output_root} ({exc})") from exc
    return output_root


def main() -> int:
    parser = argparse.ArgumentParser(description="Run an OpenFlowSim experiment batch serially")
    parser.add_argument("--runner", required=True, type=Path, help="OFS_ScenarioRunner executable")
    parser.add_argument("--manifest", required=True, type=Path, help="Version 1 experiment JSON")
    parser.add_argument("--out", required=True, type=Path, help="New or empty batch output directory")
    args = parser.parse_args()

    try:
        manifest_path = args.manifest.resolve(strict=True)
        runner = args.runner.resolve(strict=True)
        if not manifest_path.is_file():
            raise BatchInputError(f"实验清单不是普通文件: {manifest_path}")
        if not runner.is_file():
            raise BatchInputError(f"场景运行器不是普通文件: {runner}")
        manifest, manifest_sha256, raw_manifest = _validate_manifest(manifest_path)
        output_root = _prepare_output_directory(args.out)
    except (BatchInputError, OSError) as exc:
        print(f"[BATCH ARGUMENT ERROR] {exc}", file=sys.stderr)
        return EXIT_ARGUMENTS

    try:
        _write_bytes(output_root / "experiment_manifest.json", raw_manifest)
        (output_root / "runs").mkdir()
        results: list[dict[str, Any]] = []
        for index, run in enumerate(manifest["runs"], start=1):
            result = _run_one(runner, run, output_root, index)
            results.append(result)
            print(
                f"[{result['verdict']}] {result['run_id']} "
                f"({index}/{len(manifest['runs'])})",
                flush=True,
            )

        overall_verdict = _overall_verdict(results)
        has_errors = any(run["status"] == "ERROR" for run in results)
        summary = {
            "schema_version": 1,
            "experiment_name": manifest["name"],
            "status": "COMPLETED_WITH_ERRORS" if has_errors else "COMPLETED",
            "overall_verdict": overall_verdict,
            "manifest_path": str(manifest_path),
            "manifest_sha256": manifest_sha256,
            "run_count": len(results),
            "completed_count": sum(run["status"] == "COMPLETED" for run in results),
            "error_count": sum(run["status"] == "ERROR" for run in results),
            "runs": results,
        }
        _write_json(output_root / "experiment_summary.json", summary)
        _write_summary_csv(output_root / "experiment_summary.csv", results)
    except OSError as exc:
        print(f"[BATCH ERROR] 写入批次结果失败: {exc}", file=sys.stderr)
        return EXIT_RUNTIME

    print(
        f"Experiment completed: {manifest['name']} | verdict={overall_verdict} "
        f"| runs={len(results)} | output={output_root}",
        flush=True,
    )
    return _overall_exit_code(results)


if __name__ == "__main__":
    raise SystemExit(main())
