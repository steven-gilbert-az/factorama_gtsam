#!/usr/bin/env python3
"""Grow the minimal GTSAM header set from nothing, driven by the compiler.

Rather than copying GTSAM wholesale and deleting what turns out to be unused,
this starts with an empty tree and repeatedly asks the compiler what is missing.
Every file that lands in gtsam_minimal/ is therefore one that some retained file
explicitly asked for -- the set is minimal by construction, with no pruning pass
and no guesswork about what the optimizers actually reach.

Usage:  python3 gtsam_minimal/tools/collect_headers.py
Run from the repository root. Re-runnable: existing files are left alone, so it
picks up where a previous run stopped.
"""

import os
import shutil
import subprocess
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC_ROOT = os.path.join(REPO_ROOT, "gtsam")            # upstream checkout, never modified
DST_ROOT = os.path.join(REPO_ROOT, "gtsam_minimal")    # the subset we are building
PROBE = os.path.join(DST_ROOT, "tools", "probe.cpp")

# The entire GTSAM surface the Factorama bridge touches. Everything else should
# arrive only because one of these transitively needs it.
ROOTS = [
    "gtsam/nonlinear/NonlinearFactorGraph.h",
    "gtsam/nonlinear/Values.h",
    "gtsam/nonlinear/CustomFactor.h",
    "gtsam/nonlinear/GaussNewtonOptimizer.h",
    "gtsam/nonlinear/LevenbergMarquardtOptimizer.h",
    "gtsam/nonlinear/DoglegOptimizer.h",
    "gtsam/nonlinear/Marginals.h",
    "gtsam/linear/NoiseModel.h",
]

# These two use Boost unconditionally -- upstream avoids them by never compiling
# them. If anything we keep ever asks for one, that is a real problem needing a
# workaround, so fail loudly rather than pulling Boost in silently.
BOOST_TRAPS = {"gtsam/inference/graph.h", "gtsam/inference/graph-inl.h"}

MAX_ROUNDS = 2000

# We cannot rely on "No such file or directory": GTSAM is installed system-wide,
# so every include resolves against the installed copy and the probe compiles
# even with an empty subset. Instead compile with -H, which reports every header
# actually opened, and treat any gtsam header resolving outside gtsam_minimal/
# as one still to pull in.
#
# Our config.h wins over the installed one because -I is searched before the
# system paths, so the include tree measured here is the no-Boost, no-TBB one.
#
# These we supply ourselves and must never be overwritten from upstream.
OURS = {"gtsam/config.h", "gtsam/dllexport.h"}


def eigen_include_flags():
    """Locate the system Eigen (we deliberately do not bundle a copy)."""
    try:
        out = subprocess.run(
            ["pkg-config", "--cflags", "eigen3"],
            capture_output=True, text=True, check=True,
        ).stdout.split()
        if out:
            return out
    except Exception:
        pass
    for candidate in ("/usr/include/eigen3", "/usr/local/include/eigen3"):
        if os.path.isdir(candidate):
            return ["-I" + candidate]
    sys.exit("Could not find Eigen 3. Install it or set the path in this script.")


def write_probe():
    """The probe is hand-written (tools/probe.cpp) and must not be regenerated.

    It used to be generated here as a bare list of #includes. That was the flaw
    that let prune_includes.py delete the -inl.h / -inst.h template bodies: a
    probe that only includes headers never instantiates anything, so the
    compiler cannot notice the bodies are gone. The real probe uses the API.
    """
    if not os.path.isfile(PROBE):
        sys.exit("Missing %s -- the hand-written probe is required." % PROBE)


def compile_probe(eigen_flags):
    return subprocess.run(
        ["g++", "-std=c++17", "-fsyntax-only", "-H", "-I", DST_ROOT] + eigen_flags + [PROBE],
        capture_output=True, text=True,
    )


def foreign_gtsam_headers(stderr):
    """Every gtsam header the compiler opened from outside gtsam_minimal/.

    -H prints one line per header opened, indented with dots to show depth:
        . /usr/local/include/gtsam/nonlinear/NonlinearFactorGraph.h
        .. /usr/local/include/gtsam/inference/FactorGraph.h
    Returns include-relative paths, e.g. "gtsam/inference/FactorGraph.h".
    """
    found = []
    for line in stderr.splitlines():
        if not line.startswith("."):
            continue
        path = line.lstrip(". ").strip()
        if "/gtsam/" not in path or path.startswith(DST_ROOT):
            continue
        rel = path[path.index("/gtsam/") + 1:]
        if rel not in OURS and rel not in found:
            found.append(rel)
    return found


def copy_in(rel_path):
    """Copy one upstream file into the subset, preserving its path."""
    src = os.path.join(SRC_ROOT, rel_path)
    if not os.path.isfile(src):
        return False
    dst = os.path.join(DST_ROOT, rel_path)
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    shutil.copy2(src, dst)
    return True


def main():
    eigen_flags = eigen_include_flags()
    write_probe()

    added = []
    for round_number in range(MAX_ROUNDS):
        result = compile_probe(eigen_flags)
        missing = foreign_gtsam_headers(result.stderr)

        if not missing:
            print("\nNo more missing headers after %d rounds." % round_number)
            print("Copied %d headers into gtsam_minimal/." % len(added))
            if result.returncode != 0:
                print("\nCompile still fails for another reason:\n")
                print(result.stderr[-4000:])
                return 1
            print("Probe compiles clean.")
            break

        for name in missing:
            if name in BOOST_TRAPS:
                sys.exit("STOP: something requires %s, which needs Boost "
                         "unconditionally. Needs a workaround." % name)
            if not copy_in(name):
                sys.exit("STOP: %s was requested but does not exist upstream." % name)
            added.append(name)
            print("  + %s" % name)
    else:
        return 1

    with open(os.path.join(DST_ROOT, "tools", "headers.txt"), "w") as f:
        for name in sorted(added):
            f.write(name + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
