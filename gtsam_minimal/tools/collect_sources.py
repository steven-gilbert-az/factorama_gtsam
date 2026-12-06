#!/usr/bin/env python3
"""Build the subset and report what looks unused. NEVER deletes anything.

THIS SCRIPT NEVER DELETES FILES IN gtsam_minimal/gtsam/.

That rule exists because earlier versions had three separate delete paths, and
each one destroyed work before being noticed:
  * the unused-source sweep parsed `ld -t`, matched nothing, concluded all 80
    sources were unused, and removed every one of them;
  * the orphan-header sweep then removed 86 headers those sources had reached;
  * the compile step deleted any source that failed to compile, which took out
    GaussianFactorGraph.cpp and four other load-bearing files and made the
    resulting link errors look like unrelated bugs.

A file failing to compile means something needs fixing, not that the file is
unwanted; and a parse yielding nothing is indistinguishable from nothing being
needed. Neither is a safe basis for rm. So the script writes candidate lists to
tools/unused_sources.txt and tools/unused_headers.txt, and a human reviews and
deletes. The single exception is the build artifact tools/build/*.a, which is
regenerated every run and lives outside the subset.

What it does: copy any missing candidate source, compile everything, link the
probe, and report which archive members the linker actually used.

An earlier version tried to map each undefined symbol back to the file defining
it. That was unnecessary work: linking against a static archive already pulls in
only the members needed, and `ld -t` reports exactly which. So the job is just
to hand the linker a reasonable candidate set and delete what it ignores.

Candidates are the .cpp files of the five modules the optimizers live in, minus
those whose names make clear they are a different feature (incremental solving,
graduated non-convexity, expression graphs, fixed-lag smoothing, CUDA). Nothing
subtle is being decided by that list -- anything wrongly kept is deleted by the
linker pass anyway; it only spares us compiling files that cannot build in this
configuration.

Usage:  python3 gtsam_minimal/tools/collect_sources.py
Run from the repository root.
"""

import os
import re
import shutil
import subprocess
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC_ROOT = os.path.join(REPO_ROOT, "gtsam")
DST_ROOT = os.path.join(REPO_ROOT, "gtsam_minimal")
PROBE = os.path.join(DST_ROOT, "tools", "probe.cpp")
BUILD = os.path.join(DST_ROOT, "tools", "build")

MODULES = ["base", "inference", "linear", "nonlinear", "symbolic"]

# COLAMD picks the variable elimination order; not optional, since the default
# ordering for GaussianFactorGraph is Ordering::Colamd, the path LM takes.
THIRDPARTY = [
    os.path.join("gtsam", "3rdparty", "CCOLAMD", "Include"),
    os.path.join("gtsam", "3rdparty", "CCOLAMD", "Source"),
    os.path.join("gtsam", "3rdparty", "SuiteSparse_config"),
]
SKIP_DIRS = {"MATLAB", "Demo", "Doc", "Tcov", "Test", "tests", "doc", "cuda"}

# Different features, not the batch optimizers. Substring match on the filename.
EXCLUDE = [
    "ISAM", "Gnc", "Expression", "FixedLagSmoother", "Wnoa",
    "Marginalization", "AntiFactor", "Cholmod", "SparseEigen",
]

MISSING_RE = re.compile(r"fatal error:\s*(gtsam/[^:]+):\s*No such file or directory")


def eigen_include_flags():
    try:
        out = subprocess.run(["pkg-config", "--cflags", "eigen3"],
                             capture_output=True, text=True, check=True).stdout.split()
        if out:
            return out
    except Exception:
        pass
    for candidate in ("/usr/include/eigen3", "/usr/local/include/eigen3"):
        if os.path.isdir(candidate):
            return ["-I" + candidate]
    sys.exit("Could not find Eigen 3.")


EIGEN_FLAGS = eigen_include_flags()
CCOLAMD_INC = [
    "-I" + os.path.join(DST_ROOT, "gtsam", "3rdparty", "CCOLAMD", "Include"),
    "-I" + os.path.join(DST_ROOT, "gtsam", "3rdparty", "SuiteSparse_config"),
]


def copy_in(rel):
    src = os.path.join(SRC_ROOT, rel)
    if not os.path.isfile(src):
        return False
    dst = os.path.join(DST_ROOT, rel)
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    shutil.copy2(src, dst)
    return True


def copy_thirdparty():
    """Copy any third-party file that is missing, file by file.

    Deliberately not a directory-level check: the destination directory can
    exist while its contents are gone, which is exactly what happened when the
    prune sweep deleted the CCOLAMD sources out from under it.
    """
    for rel in THIRDPARTY:
        src_dir = os.path.join(SRC_ROOT, rel)
        if not os.path.isdir(src_dir):
            continue
        for dirpath, dirnames, filenames in os.walk(src_dir):
            dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS]
            for name in filenames:
                file_rel = os.path.relpath(os.path.join(dirpath, name), SRC_ROOT)
                if not os.path.isfile(os.path.join(DST_ROOT, file_rel)):
                    copy_in(file_rel)

    # Directories like CCOLAMD/MATLAB are not part of the library. They used to
    # be deleted here; this script now deletes nothing, so they are reported for
    # review instead. See "This script never deletes" at the top of the file.
    for dirpath, dirnames, _ in os.walk(os.path.join(DST_ROOT, "gtsam", "3rdparty")):
        for name in list(dirnames):
            if name in SKIP_DIRS:
                print("  ? third-party dir not part of the library: %s"
                      % os.path.relpath(os.path.join(dirpath, name), DST_ROOT))
                dirnames.remove(name)


def candidate_sources():
    chosen = []
    for module in MODULES:
        for dirpath, dirnames, filenames in os.walk(os.path.join(SRC_ROOT, "gtsam", module)):
            dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS]
            for name in filenames:
                if not name.endswith(".cpp"):
                    continue
                if any(token in name for token in EXCLUDE):
                    continue
                chosen.append(os.path.relpath(os.path.join(dirpath, name), SRC_ROOT))
    return sorted(chosen)


def local_sources():
    sources = []
    for dirpath, dirnames, filenames in os.walk(os.path.join(DST_ROOT, "gtsam")):
        dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS]
        for name in filenames:
            if name.endswith((".cpp", ".c")):
                sources.append(os.path.join(dirpath, name))
    return sorted(sources)


def object_path(source):
    return os.path.join(BUILD, os.path.relpath(source, DST_ROOT).replace(os.sep, "_") + ".o")


def compile_one(source):
    """Compile, pulling in whatever headers it needs.

    -H lists every header opened; a gtsam header resolving outside the subset
    means we are silently using the installed GTSAM, so copy it in and retry.
    """
    obj = object_path(source)
    if source.endswith(".c"):
        # CCOLAMD's symbols are renamed to gtsam_ccolamd* by CCOLAMDSymbols.h,
        # which Ordering.cpp includes before pulling in ccolamd.h. The C sources
        # must be compiled with the same renaming or they define the unprefixed
        # names and the link fails.
        compiler = ["gcc", "-include", os.path.join(
            DST_ROOT, "gtsam", "inference", "internal", "CCOLAMDSymbols.h")]
    else:
        compiler = ["g++", "-std=c++17", "-H"]
    result = None
    for _ in range(200):
        result = subprocess.run(
            compiler + ["-O0", "-c", source, "-o", obj, "-I", DST_ROOT]
            + CCOLAMD_INC + EIGEN_FLAGS,
            capture_output=True, text=True,
        )
        wanted = [m.group(1) for m in MISSING_RE.finditer(result.stderr)]
        for line in result.stderr.splitlines():
            if line.startswith("."):
                path = line.lstrip(". ").strip()
                if "/gtsam/" in path and not path.startswith(DST_ROOT):
                    rel = path[path.index("/gtsam/") + 1:]
                    if rel not in wanted:
                        wanted.append(rel)
        wanted = [w for w in wanted if not os.path.isfile(os.path.join(DST_ROOT, w))]
        if not wanted:
            return obj, result
        if not all(copy_in(w) for w in wanted):
            return obj, result
    return obj, result


def headers_opened(stderr):
    opened = set()
    for line in stderr.splitlines():
        if line.startswith("."):
            path = line.lstrip(". ").strip()
            if path.startswith(DST_ROOT):
                opened.add(os.path.relpath(path, DST_ROOT))
    return opened


def main():
    copy_thirdparty()

    # Restore any candidate source that is missing, without touching files that
    # are already here -- those carry hand edits. reset_collected() is never
    # called any more: it restored pristine upstream files and would undo every
    # feature rip.
    restored = 0
    for rel in candidate_sources():
        if not os.path.isfile(os.path.join(DST_ROOT, rel)):
            copy_in(rel)
            restored += 1
    if restored:
        print("Restored %d missing source(s) from upstream." % restored)

    sources = local_sources()
    print("Compiling %d sources (this takes a while)..." % len(sources))
    objects, dropped = [], []
    for source in sources:
        obj, result = compile_one(source)
        if result.returncode == 0:
            objects.append(obj)
        else:
            # Record only -- never delete. A source failing to compile means
            # something needs fixing, NOT that the source is unwanted. Deleting
            # here removed GaussianFactorGraph.cpp and four other load-bearing
            # files, and the resulting link errors looked like separate bugs.
            dropped.append((source, result.stderr))

    if dropped:
        print("\n%d source(s) failed to compile (NOT deleted -- fix them):" % len(dropped))
        for source, stderr in dropped:
            print("\n--- %s" % os.path.relpath(source, DST_ROOT))
            errors = [l for l in stderr.splitlines() if "error:" in l]
            for line in errors[:6]:
                print("    %s" % line.strip())

    archive = os.path.join(BUILD, "libgtsam_minimal.a")
    if os.path.exists(archive):
        os.remove(archive)
    subprocess.run(["ar", "rcs", archive] + objects, check=True)

    print("\nLinking probe against the archive...")
    result = subprocess.run(
        ["g++", "-std=c++17", "-O0", PROBE, "-o", os.path.join(BUILD, "probe"),
         "-I", DST_ROOT] + EIGEN_FLAGS + [archive, "-Wl,-t"],
        capture_output=True, text=True,
    )
    if result.returncode != 0:
        print("\nLink failed:\n")
        print(result.stderr[-5000:])
        return 1

    used = set()
    for line in (result.stdout + result.stderr).splitlines():
        if ".a(" in line and line.rstrip().endswith(")"):
            used.add(line[line.index(".a(") + 3:line.rindex(")")])

    unused = [s for s in local_sources() if os.path.basename(object_path(s)) not in used]

    # REPORT ONLY -- never delete. This sweep once parsed `ld -t` output, failed
    # to match anything, concluded all 80 sources were unused, and deleted every
    # one of them. A parse that silently yields the empty set must not be wired
    # to an irreversible rm. Deletion is now a deliberate, reviewed step.
    if not used:
        print("WARNING: parsed no archive members from the linker output.")
        print("         Treating the unused list as unreliable; deleting nothing.")
        unused = []

    print("Linker used %d object(s); %d source(s) look unused." % (len(used), len(unused)))
    with open(os.path.join(DST_ROOT, "tools", "unused_sources.txt"), "w") as f:
        for source in unused:
            f.write(os.path.relpath(source, DST_ROOT) + "\n")
            print("  ? %s" % os.path.relpath(source, DST_ROOT))

    # Headers reached only by sources we just deleted are now dead too.
    reached = set()
    for source in local_sources():
        _, compiled = compile_one(source)
        reached |= headers_opened(compiled.stderr)
    _, probed = compile_one(PROBE)
    reached |= headers_opened(probed.stderr)

    orphans = []
    for dirpath, dirnames, filenames in os.walk(os.path.join(DST_ROOT, "gtsam")):
        dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS or d == "3rdparty"]
        for name in filenames:
            if not name.endswith(".h") or "3rdparty" in dirpath:
                continue
            rel = os.path.relpath(os.path.join(dirpath, name), DST_ROOT)
            if rel not in reached and rel not in ("gtsam/config.h", "gtsam/dllexport.h"):
                orphans.append(rel)

    # Report only, for the same reason as above: this list is derived from which
    # sources happened to compile, so a bad build makes it wildly wrong.
    with open(os.path.join(DST_ROOT, "tools", "unused_headers.txt"), "w") as f:
        for rel in orphans:
            f.write(rel + "\n")
    print("%d header(s) look unreachable (listed in tools/unused_headers.txt)."
          % len(orphans))

    remaining_sources = local_sources()
    with open(os.path.join(DST_ROOT, "tools", "sources.txt"), "w") as f:
        for source in remaining_sources:
            f.write(os.path.relpath(source, DST_ROOT) + "\n")

    print("\nSubset: %d sources, %d headers." % (len(remaining_sources), len(reached)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
