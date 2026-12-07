#!/usr/bin/env python3
"""Integration checks for experiment batch orchestration."""

from __future__ import annotations

import argparse
import csv
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory


def invoke(script: Path, runner: Path, manifest: Path, output: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [
            os.fspath(Path(sys.executable)),
            os.fspath(script),
            "--runner",
            os.fspath(runner),
            "--manifest",
            os.fspath(manifest),
            "--out",
            os.fspath(output),
        ],
        check=False,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--batch-script", required=True, type=Path)
    parser.add_argument("--runner", required=True, type=Path)
    parser.add_argument("--scenario", required=True, type=Path)
    args = parser.parse_args()

    scenario_path = args.scenario.resolve()
    with TemporaryDirectory(prefix="ofs-experiment-batch-", dir=scenario_path.parent) as temp:
        root = Path(temp)
        manifest = root / "experiment.json"
        shutil.copyfile(scenario_path, root / scenario_path.name)
        relative_scenario = scenario_path.name
        manifest.write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "name": "integration-batch",
                    "runs": [
                        {
                            "id": "failing-case",
                            "scenario": relative_scenario,
                            "max_collisions": 0,
                            "min_ttc_sec": 100,
                        },
                        {
                            "id": "passing-case",
                            "scenario": relative_scenario,
                            "step_dt_sec": 0.02,
                            "max_collisions": 0,
                            "min_ttc_sec": 0,
                        },
                    ],
                },
                indent=2,
            ),
            encoding="utf-8",
        )

        output = root / "batch-output"
        result = invoke(args.batch_script, args.runner, manifest, output)
        summary = json.loads((output / "experiment_summary.json").read_text(encoding="utf-8"))
        assert result.returncode == 4, (
            f"returncode={result.returncode}\nstdout={result.stdout}\nstderr={result.stderr}\n"
            f"summary={json.dumps(summary, ensure_ascii=False)}"
        )
        assert summary["schema_version"] == 1
        assert summary["status"] == "COMPLETED"
        assert summary["overall_verdict"] == "FAIL"
        assert summary["run_count"] == 2
        assert summary["completed_count"] == 2
        assert summary["error_count"] == 0
        assert [run["verdict"] for run in summary["runs"]] == ["FAIL", "PASS"]
        assert all(run["status"] == "COMPLETED" for run in summary["runs"])
        assert summary["manifest_sha256"]
        assert (output / "experiment_manifest.json").read_bytes() == manifest.read_bytes()

        for run in summary["runs"]:
            run_dir = output / run["output_dir"]
            assert (run_dir / "run.json").is_file()
            assert (run_dir / "ego_trace.csv").is_file()
            assert (run_dir / "runner.stdout.log").is_file()
            assert (run_dir / "runner.stderr.log").is_file()

        with (output / "experiment_summary.csv").open(newline="", encoding="utf-8") as file:
            rows = list(csv.DictReader(file))
        assert len(rows) == 2
        assert [row["verdict"] for row in rows] == ["FAIL", "PASS"]

        runtime_manifest = root / "runtime-error.json"
        runtime_manifest.write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "name": "continue-after-runtime-error",
                    "runs": [
                        {
                            "id": "missing-scenario",
                            "scenario": "missing.xosc",
                        },
                        {
                            "id": "valid-after-error",
                            "scenario": relative_scenario,
                            "max_collisions": 0,
                            "min_ttc_sec": 0,
                        },
                    ],
                }
            ),
            encoding="utf-8",
        )
        runtime_output = root / "runtime-output"
        runtime_result = invoke(args.batch_script, args.runner, runtime_manifest, runtime_output)
        assert runtime_result.returncode == 3, runtime_result.stderr + runtime_result.stdout
        runtime_summary = json.loads(
            (runtime_output / "experiment_summary.json").read_text(encoding="utf-8")
        )
        assert runtime_summary["status"] == "COMPLETED_WITH_ERRORS"
        assert runtime_summary["overall_verdict"] == "INCONCLUSIVE"
        assert runtime_summary["error_count"] == 1
        assert [run["status"] for run in runtime_summary["runs"]] == ["ERROR", "COMPLETED"]

        invalid_manifest = root / "invalid.json"
        invalid_manifest.write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "runs": [
                        {"id": "../escape", "scenario": relative_scenario},
                    ],
                }
            ),
            encoding="utf-8",
        )
        invalid_output = root / "invalid-output"
        invalid_result = invoke(args.batch_script, args.runner, invalid_manifest, invalid_output)
        assert invalid_result.returncode == 2
        assert not invalid_output.exists()

        non_empty_output = root / "existing-output"
        non_empty_output.mkdir()
        (non_empty_output / "keep.txt").write_text("existing", encoding="utf-8")
        overwrite_result = invoke(args.batch_script, args.runner, manifest, non_empty_output)
        assert overwrite_result.returncode == 2
        assert (non_empty_output / "keep.txt").read_text(encoding="utf-8") == "existing"

    print("[PASS] Experiment batch integration tests passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
