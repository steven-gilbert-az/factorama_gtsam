#!/usr/bin/env python3
"""Roll every collected header back to its pristine upstream contents.

prune_includes.py removed 209 include lines, but its gate was -fsyntax-only on a
probe that merely *included* the API. That gate is too weak in two ways:

  1. C++ does not instantiate a template until something uses it, so deleting
     the -inl.h / -inst.h files holding template bodies looked harmless and
     would have failed at link time.
  2. An include can look removable purely because another header pulled it in
     first. The header then compiles in that one arrangement and breaks in any
     other -- it is no longer self-contained.

Only 16 of the 209 removals actually eliminated a file, and most of those were
case 1. Removing an include that does not eliminate a file buys nothing and
costs robustness, so the whole pass is reverted here.

Files deleted by the prune are not restored directly: re-running
collect_headers.py afterwards pulls back exactly those the compiler still asks
for, which keeps the set compiler-derived rather than hand-maintained.

Usage:  python3 gtsam_minimal/tools/restore_headers.py
"""

import filecmp
import os
import shutil
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC_ROOT = os.path.join(REPO_ROOT, "gtsam")
DST_ROOT = os.path.join(REPO_ROOT, "gtsam_minimal")

# Hand-written, not copied from upstream -- must never be overwritten.
OURS = {"gtsam/config.h", "gtsam/dllexport.h"}


def main():
    restored = []
    missing_upstream = []

    for dirpath, _, filenames in os.walk(os.path.join(DST_ROOT, "gtsam")):
        for name in filenames:
            full = os.path.join(dirpath, name)
            rel = os.path.relpath(full, DST_ROOT)
            if rel in OURS:
                continue

            upstream = os.path.join(SRC_ROOT, rel)
            if not os.path.isfile(upstream):
                missing_upstream.append(rel)
                continue

            if not filecmp.cmp(full, upstream, shallow=False):
                shutil.copy2(upstream, full)
                restored.append(rel)

    for rel in restored:
        print("  restored %s" % rel)
    for rel in missing_upstream:
        print("  WARNING no upstream original for %s" % rel)

    print("\nRestored %d headers to pristine upstream." % len(restored))
    print("Now re-run collect_headers.py to pull back anything the prune deleted.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
