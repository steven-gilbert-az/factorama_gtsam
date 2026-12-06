#!/usr/bin/env python3
"""Pass B: delete #include lines the subset does not actually need.

collect_headers.py produced a set that is minimal given GTSAM's include lines as
written. But a file we need often includes something only for a feature we never
use -- Values.h reaching into the hybrid and discrete solvers, Ordering.h into
METIS, NonlinearOptimizerParams.h into the iterative solvers. Those includes are
the reason unrelated files got dragged into the port at all.

So: remove one `#include <gtsam/...>` line, rebuild, and keep the removal if it
still compiles. Then sweep away any header nothing includes any more.

Note this is measured against the frozen config.h. An include that only matters
when TBB or Boost is switched on will compile out and therefore be deleted --
correct for this subset, which is not meant to be reconfigured.

Usage:  python3 gtsam_minimal/tools/prune_includes.py
Run from the repository root, after collect_headers.py.
"""

import os
import subprocess
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DST_ROOT = os.path.join(REPO_ROOT, "gtsam_minimal")
PROBE = os.path.join(DST_ROOT, "tools", "probe.cpp")

# Written by hand, not copied from upstream -- never touch them.
OURS = {"gtsam/config.h", "gtsam/dllexport.h"}


def eigen_include_flags():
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
    sys.exit("Could not find Eigen 3.")


EIGEN_FLAGS = eigen_include_flags()


def probe_compiles():
    """True if the full bridge surface still compiles against the subset.

    -nostdinc is not usable here, so guard against silently falling back to a
    system-installed GTSAM: if any gtsam header resolves outside the subset, the
    removal broke something and merely looked fine.
    """
    result = subprocess.run(
        ["g++", "-std=c++17", "-fsyntax-only", "-H", "-I", DST_ROOT] + EIGEN_FLAGS + [PROBE],
        capture_output=True, text=True,
    )
    if result.returncode != 0:
        return False
    for line in result.stderr.splitlines():
        if not line.startswith("."):
            continue
        path = line.lstrip(". ").strip()
        if "/gtsam/" in path and not path.startswith(DST_ROOT):
            return False
    return True


def subset_headers():
    """Every header currently in the subset, as include-relative paths."""
    headers = []
    for dirpath, _, filenames in os.walk(os.path.join(DST_ROOT, "gtsam")):
        for name in filenames:
            if name.endswith((".h", ".hpp")):
                full = os.path.join(dirpath, name)
                rel = os.path.relpath(full, DST_ROOT)
                if rel not in OURS:
                    headers.append(rel)
    return sorted(headers)


def prune_file(rel):
    """Try removing each gtsam include in one file. Returns how many went."""
    path = os.path.join(DST_ROOT, rel)
    with open(path) as f:
        original = f.readlines()

    kept = list(original)
    removed = 0
    index = 0
    while index < len(kept):
        line = kept[index]
        stripped = line.strip()
        if not (stripped.startswith("#include") and "<gtsam/" in stripped):
            index += 1
            continue

        trial = kept[:index] + kept[index + 1:]
        with open(path, "w") as f:
            f.writelines(trial)

        if probe_compiles():
            kept = trial
            removed += 1
            print("    - %s" % stripped)
            # do not advance: the next line shifted into this slot
        else:
            with open(path, "w") as f:
                f.writelines(kept)
            index += 1

    with open(path, "w") as f:
        f.writelines(kept)
    return removed


def sweep_orphans():
    """Delete headers nothing reaches any more."""
    result = subprocess.run(
        ["g++", "-std=c++17", "-fsyntax-only", "-H", "-I", DST_ROOT] + EIGEN_FLAGS + [PROBE],
        capture_output=True, text=True,
    )
    reached = set()
    for line in result.stderr.splitlines():
        if line.startswith("."):
            path = line.lstrip(". ").strip()
            if path.startswith(DST_ROOT):
                reached.add(os.path.relpath(path, DST_ROOT))

    orphans = [h for h in subset_headers() if h not in reached]
    for rel in orphans:
        os.remove(os.path.join(DST_ROOT, rel))
        print("  x %s" % rel)
    return orphans


def main():
    if not probe_compiles():
        sys.exit("Probe does not compile before pruning. Fix that first.")

    total_removed = 0
    for rel in subset_headers():
        if not os.path.exists(os.path.join(DST_ROOT, rel)):
            continue  # removed as an orphan by an earlier round
        print("%s" % rel)
        total_removed += prune_file(rel)

    print("\nRemoved %d include lines." % total_removed)
    print("Sweeping headers nothing includes any more:")
    orphans = sweep_orphans()

    remaining = subset_headers()
    print("\n%d include lines removed, %d headers deleted, %d headers remain."
          % (total_removed, len(orphans), len(remaining)))

    with open(os.path.join(DST_ROOT, "tools", "headers.txt"), "w") as f:
        for rel in remaining:
            f.write(rel + "\n")
    return 0 if probe_compiles() else 1


if __name__ == "__main__":
    sys.exit(main())
