#!/usr/bin/env python3
"""Integration checks for deterministic scenario-run artifacts."""

from __future__ import annotations

import argparse
import csv
import json
import shutil
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory


def run(runner: Path, scenario: Path, output: Path, *options: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [str(runner), "--scenario", str(scenario), "--out", str(output), *options],
        check=False,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--runner", required=True, type=Path)
    parser.add_argument("--scenario", required=True, type=Path)
    parser.add_argument("--aeb-scenario", required=True, type=Path)
    parser.add_argument("--road-network", required=True, type=Path)
    args = parser.parse_args()

    with TemporaryDirectory(prefix="ofs-runner-") as temp:
        root = Path(temp)
        first = root / "first"
        second = root / "second"
        assessed = root / "assessed"

        first_result = run(args.runner, args.scenario, first)
        assert first_result.returncode == 0, first_result.stderr
        second_result = run(args.runner, args.scenario, second)
        assert second_result.returncode == 0, second_result.stderr

        manifest = json.loads((first / "run.json").read_text(encoding="utf-8"))
        assert manifest["schema_version"] == 1
        assert manifest["run_status"] == "COMPLETED"
        assert manifest["verdict"] == "UNASSESSED"
        assert manifest["criteria"]["configured"] is False
        assert manifest["inputs"]["scenario_fingerprint"].startswith("fnv1a64:")
        assert manifest["inputs"]["road_network_fingerprint"].startswith("fnv1a64:")
        assert manifest["simulation"]["step_count"] > 0

        trace_path = first / manifest["trace_file"]
        with trace_path.open(newline="", encoding="utf-8") as trace_file:
            rows = list(csv.DictReader(trace_file))
        assert len(rows) == manifest["simulation"]["step_count"]
        assert rows[0]["ego_present"] == "true"
        assert rows[0]["step_index"] == "1"
        assert (first / "ego_trace.csv").read_bytes() == (second / "ego_trace.csv").read_bytes()

        aeb_output = root / "aeb"
        aeb_result = run(args.runner, args.aeb_scenario, aeb_output)
        assert aeb_result.returncode == 0, aeb_result.stderr
        aeb_manifest = json.loads((aeb_output / "run.json").read_text(encoding="utf-8"))
        assert aeb_manifest["run_status"] == "COMPLETED"
        assert aeb_manifest["verdict"] == "UNASSESSED"
        assert aeb_manifest["simulation"]["step_count"] > 0

        scenario_dir = root / "relative" / "scenarios"
        map_dir = root / "relative" / "maps"
        scenario_dir.mkdir(parents=True)
        map_dir.mkdir(parents=True)
        relative_scenario = scenario_dir / "relative_map.xosc"
        scenario_text = args.scenario.read_text(encoding="utf-8")
        scenario_text = scenario_text.replace(
            "assets/maps/e6mini.xodr",
            "../maps/e6mini.xodr",
        )
        relative_scenario.write_text(scenario_text, encoding="utf-8")
        shutil.copyfile(args.road_network, map_dir / "e6mini.xodr")
        relative_result = run(args.runner, relative_scenario, root / "relative_map")
        assert relative_result.returncode == 0, relative_result.stderr
        relative_manifest = json.loads(
            (root / "relative_map" / "run.json").read_text(encoding="utf-8")
        )
        assert relative_manifest["inputs"]["road_network_path"].endswith("e6mini.xodr")

        assessed_result = run(
            args.runner,
            args.scenario,
            assessed,
            "--max-collisions",
            "0",
            "--min-ttc-sec",
            "0",
        )
        assert assessed_result.returncode == 0, assessed_result.stderr
        assessed_manifest = json.loads((assessed / "run.json").read_text(encoding="utf-8"))
        assert assessed_manifest["verdict"] == "PASS"
        assert assessed_manifest["criteria"]["configured"] is True

        failed = root / "failed"
        failed_result = run(
            args.runner,
            args.scenario,
            failed,
            "--max-collisions",
            "0",
            "--min-ttc-sec",
            "100",
        )
        assert failed_result.returncode == 4, failed_result.stderr
        failed_manifest = json.loads((failed / "run.json").read_text(encoding="utf-8"))
        assert failed_manifest["verdict"] == "FAIL"

        invalid_result = run(args.runner, args.scenario, root / "invalid", "--step-dt", "nan")
        assert invalid_result.returncode == 2

    print("[PASS] ScenarioRunner artifact integration tests passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
