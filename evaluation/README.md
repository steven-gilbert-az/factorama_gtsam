# Evaluation tools

These are the additional drivers and scripts used to audit the original
three-way comparison. Full GTSAM and classic Factorama are external dependencies;
neither checkout is included in this repository. Obtain and build them separately.
The full-GTSAM bridge build must use the same GTSAM installation as this harness.

`audit_benchmark.cpp` is retained from the audit. It builds four executables:

- `classic_audit`: classic Factorama's sparse optimizer.
- `full_audit`: the bridge with externally installed full GTSAM.
- `minimal_audit`: the bridge with the bundled GTSAM subset.
- `native_audit`: native factors from externally installed full GTSAM.

The linear problems have 10, 100, and 1,000 landmarks and run one Gauss–Newton
step. All four approaches solve the same objective in those cases. The SLAM
problems run both ten forced outer calls and normal stopping with a maximum of
100 iterations. Each scenario has one warm-up and seven measured runs. Timed
solves include bridge translation and optimizer construction. Graph construction
is recorded separately. Python runners execute the backends sequentially.

The native SLAM formulation differs from Factorama's; its state and objective
are not compared for equality. Default stopping tolerances also differ between
classic Factorama and GTSAM. The reported GTSAM LM iteration count records
accepted updates and can be below the number of forced outer calls. See the
main README for the measurement and anchoring differences.

## Build

First build the bundled and full bridge configurations as shown in the main
README, producing `build/` and `build-full/`. Build an external classic Factorama
checkout as a static library. The reference checkout used in the audit was
`steven-gilbert-az/factorama` at `fca054c`.

From this repository's root, assuming classic Factorama is at `../factorama`
and its library is at `../factorama/build/libfactorama.a`:

```sh
cmake -S evaluation -B build-evaluation -DCMAKE_BUILD_TYPE=Release -DFACTORAMA_CLASSIC_SOURCE_DIR=../factorama
cmake --build build-evaluation -j 2
python3 evaluation/run_audit.py
python3 evaluation/recheck_timings.py
```

Python 3.10 or newer is required; no Python packages need to be installed.
Override library locations with the CMake cache paths
`FACTORAMA_BUNDLED_BUILD_DIR`, `FACTORAMA_FULL_BUILD_DIR`, and
`FACTORAMA_CLASSIC_BUILD_DIR` if the builds are elsewhere. Both Python scripts
accept `--build-dir` and `--output-dir` overrides.

`run_audit.py` writes raw timings, variable-state snapshots, and `summary.json`
under `build-evaluation/results/`. It compares classic versus bridged solutions,
full versus bundled GTSAM, and native versus bridged linear solutions. These are
reported differences, not automatic accuracy thresholds. Pass
`--original-benchmark build-comparison/benchmark` to also run the original
comparison executable three times.

`recheck_timings.py` repeats the measurements with two other backend orders and
limits TBB to one thread for a final full/native comparison. It writes
`timing_rechecks.json`. The C++ drivers honor `AUDIT_TBB_THREADS` in full and
native modes. Leave that environment variable unset for the default-threading
baseline. The threading check requires a full GTSAM installation built with TBB.

## Exploratory checks

```sh
./build-evaluation/audit_checks
```

This is a diagnostic executable and is deliberately not registered in CTest.
Two assertions currently fail: rotation inverse-retract round trips and the
reported objective's omission of constant-only factors. The Jacobian checks
pass. A nonzero exit status from this diagnostic is expected until those
limitations are addressed; the bridge's regular unit test suites remain separate.

## Saved results

`reference_results/` contains the original three benchmark outputs and the audit
summaries from the local GCC 11.4 Release builds. `summary.json` records objective
values and solution differences; `timing_rechecks.json` records the repeated
timing batches. Each `default_*` batch uses seven measured runs per scenario.
The original benchmark reports minimum times from ten runs instead.

These are synthetic workloads with fixed seeds and machine-dependent timings.
The saved data records the experiment and does not establish a general ranking
of the solvers. Rerun the tools on the graphs and hardware of interest.
