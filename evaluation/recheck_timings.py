"""Check run-order effects and the full-GTSAM threading configuration."""
import argparse
import csv
import json
import os
from pathlib import Path
import statistics
import subprocess

repository = Path(__file__).resolve().parent.parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--build-dir", type=Path, default=repository / "build-evaluation")
parser.add_argument("--output-dir", type=Path, default=repository / "build-evaluation" / "results")
arguments = parser.parse_args()
root = arguments.output_dir
trials = [
    ("default_2", ("native", "minimal", "full", "classic"), None),
    ("default_3", ("minimal", "classic", "native", "full"), None),
    ("single_thread", ("full", "native"), "1"),
]
for trial, backends, threads in trials:
    for backend in backends:
        print(trial, backend, flush=True)
        directory = root / trial / backend
        directory.mkdir(parents=True, exist_ok=True)
        environment = os.environ.copy()
        if threads:
            environment["AUDIT_TBB_THREADS"] = threads
        with directory.with_suffix(".csv").open("w") as output:
            subprocess.run([str((arguments.build_dir / f"{backend}_audit").resolve()), str(directory)],
                           stdout=output, env=environment, check=True)

summary = {}
for trial in ("default_1", "default_2", "default_3", "single_thread"):
    for backend in ("classic", "full", "minimal", "native"):
        path = (root / f"{backend}.csv" if trial == "default_1"
                else root / trial / f"{backend}.csv")
        if not path.exists():
            continue
        rows = list(csv.DictReader(path.open()))
        for scenario in dict.fromkeys(row["scenario"] for row in rows):
            group = [row for row in rows if row["scenario"] == scenario]
            result = {
                "median_solve_ms": statistics.median(float(row["solve_ms"]) for row in group),
                "median_total_ms": statistics.median(float(row["solve_ms"]) + float(row["build_ms"]) for row in group),
                "iterations": sorted({int(row["iterations"]) for row in group}),
                "final_error": float(group[0]["final_error"]),
            }
            summary.setdefault(scenario, {}).setdefault(backend, {})[trial] = result
(root / "timing_rechecks.json").write_text(json.dumps(summary, indent=2) + "\n")
for scenario, backends in summary.items():
    print(scenario, flush=True)
    for backend, trials in backends.items():
        print(backend, {trial: round(result["median_solve_ms"], 3)
                        for trial, result in trials.items()}, flush=True)
