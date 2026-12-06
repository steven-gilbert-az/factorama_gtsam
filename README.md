# Factorama with a GTSAM backend

An experimental adapter that runs GTSAM's batch optimizers on Factorama variables
and factors. Variables keep their own state; the adapter constructs GTSAM's value
container internally and writes the solution back onto the variables.

The repository includes a modified, trimmed GTSAM 4.3a2 under `gtsam_minimal/`.
The default build uses this copy and does not require an installed GTSAM, Boost,
TBB, or METIS. It supports Gauss–Newton, Levenberg–Marquardt, Dogleg, and marginal
covariance. Eigen is an external dependency.

## Build and test

Requirements: a C++17 compiler, CMake 3.16 or newer, Eigen 3.4 or newer, and
Catch2 3. Install these dependencies so CMake can find their package files.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 2
ctest --test-dir build --output-on-failure
```

This builds seven test cases against the bundled backend. The tests cover
reference solutions, covariance, the three optimizers, and a small SLAM problem.

To use an installed full GTSAM 4.3a2 and run the native-GTSAM comparison tests:

```sh
cmake -S . -B build-full -DCMAKE_BUILD_TYPE=Release -DFACTORAMA_USE_GTSAM_MINIMAL=OFF
cmake --build build-full -j 2
ctest --test-dir build-full --output-on-failure
```

The full build has eleven test cases and a `profile_bridge` executable. Its
dependencies and threading behavior follow the installed GTSAM configuration.

## Comparison benchmark

The optional three-way benchmark also requires a separate classic Factorama
checkout. The reference used during development is
[`steven-gilbert-az/factorama`](https://github.com/steven-gilbert-az/factorama),
commit `fca054c`. Set its source directory when configuring the full backend:

```sh
cmake -S . -B build-comparison -DCMAKE_BUILD_TYPE=Release -DFACTORAMA_USE_GTSAM_MINIMAL=OFF -DFACTORAMA_CLASSIC_SOURCE_DIR=../factorama
cmake --build build-comparison --target benchmark -j 2
./build-comparison/benchmark
```

The benchmark compares classic Factorama, Factorama with GTSAM, and native GTSAM.
The native SLAM problem uses projection residuals and a tight prior on pose 0;
the Factorama problems use unit-bearing residuals and hold pose 0 at its initial
value. These are different objectives. The fixed-iteration timings also include
work after convergence, so they should not be interpreted as a general ranking
of solver speed or solution quality.

## Layout

- `src/factorama/`: the retained Factorama variable and factor definitions.
- `src/factorama_gtsam/`: the manifold adapter and optimizer bridge.
- `gtsam_minimal/`: modified GTSAM sources and the required ordering code.
- `tests/`: Catch2 tests.
- `benchmark/`: problem generators and timing drivers.
- `evaluation/`: the audit harness, evaluation runners, exploratory checks, and
  saved result summaries. See [evaluation/README.md](evaluation/README.md) for
  reproducing the matching-problem and threading comparisons.

## Scope and limitations

This is a proof of concept, not a complete replacement for classic Factorama.
The graph container is smaller, IDs remain explicit, and only a subset of the
Factorama factors and variables is retained. Python bindings, robust kernels,
and incremental solvers are not included.

The adapter's `localCoordinates()` is vector subtraction and does not implement
a rotation-correct inverse update. Its forward update delegates to the original
Factorama variable. Reported objectives omit factors whose variables are all
constant. Marginal covariance reconstructs GTSAM's marginalization object on
each call.

The files in `gtsam_minimal/tools/` are historical maintenance tools, not build
requirements. They expect a full upstream checkout at `gtsam/` in this repository.
Do not run the include-pruning or header-restoration tools on the retained subset:
they can remove template definitions or overwrite the edits that make the subset
independent of full GTSAM. The normal CMake build and bridge tests are the
acceptance checks for the bundled code.

## Licensing

Factorama and the bridge are provided under the MIT license in `LICENSE.txt`.
The bundled GTSAM subset and CCOLAMD retain their own BSD licenses and copyright
notices. See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for the license files,
source provenance, and the scope of the GTSAM modifications.
