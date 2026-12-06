"""Run the audit drivers sequentially so their timings do not compete."""
import argparse
import csv
import json
from pathlib import Path
import statistics
import subprocess

repository = Path(__file__).resolve().parent.parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--build-dir", type=Path, default=repository / "build-evaluation")
parser.add_argument("--output-dir", type=Path, default=repository / "build-evaluation" / "results")
parser.add_argument("--original-benchmark", type=Path,
                    help="Also run the original comparison executable three times")
arguments = parser.parse_args()
audit_directory = arguments.output_dir
audit_directory.mkdir(parents=True, exist_ok=True)
if arguments.original_benchmark:
    for repeat in (1, 2, 3):
        print(f"Original benchmark pass {repeat}", flush=True)
        with (audit_directory / f"original_benchmark_{repeat}.txt").open("w") as output:
            subprocess.run([str(arguments.original_benchmark.resolve())], stdout=output, check=True)

summary = {}
for backend in ("classic", "full", "minimal", "native"):
    print(f"Audit backend: {backend}", flush=True)
    state_directory = audit_directory / backend
    state_directory.mkdir(parents=True, exist_ok=True)
    csv_path = audit_directory / f"{backend}.csv"
    with csv_path.open("w") as output:
        subprocess.run(
            [str((arguments.build_dir / f"{backend}_audit").resolve()), str(state_directory)],
            stdout=output,
            check=True,
        )
    rows = list(csv.DictReader(csv_path.open()))
    summary[backend] = {}
    for scenario in dict.fromkeys(row["scenario"] for row in rows):
        group = [row for row in rows if row["scenario"] == scenario]
        summary[backend][scenario] = {
            "solve_min_ms": min(float(row["solve_ms"]) for row in group),
            "solve_median_ms": statistics.median(float(row["solve_ms"]) for row in group),
            "build_median_ms": statistics.median(float(row["build_ms"]) for row in group),
            "iterations": sorted({int(row["iterations"]) for row in group}),
            "initial_error": float(group[0]["initial_error"]),
            "final_error": float(group[0]["final_error"]),
        }

comparisons = {}
for reference_backend, test_backend in (("classic", "full"), ("full", "minimal"), ("full", "native")):
    pair = f"{reference_backend}_vs_{test_backend}"
    comparisons[pair] = {}
    for scenario in summary[reference_backend]:
        if test_backend == "native" and not scenario.startswith("linear_"):
            continue
        states = []
        for backend in (reference_backend, test_backend):
            path = audit_directory / backend / f"{scenario}_state.csv"
            states.append({int(key): [float(value) for value in values.split()]
                           for key, values in csv.reader(path.open())})
        if states[0].keys() != states[1].keys():
            raise RuntimeError(f"State keys differ for {pair} {scenario}")
        comparisons[pair][scenario] = max(
            abs(first - second)
            for key in states[0]
            for first, second in zip(states[0][key], states[1][key], strict=True)
        )

(audit_directory / "summary.json").write_text(json.dumps({"timings": summary, "max_state_difference": comparisons}, indent=2) + "\n")
for scenario in summary["classic"]:
    print(scenario, flush=True)
    for backend in summary:
        result = summary[backend][scenario]
        print(f"  {backend:8s} median={result['solve_median_ms']:.3f}ms "
              f"iterations={result['iterations']} error={result['final_error']:.10g}", flush=True)
print("Maximum state differences:", json.dumps(comparisons, indent=2), flush=True)
