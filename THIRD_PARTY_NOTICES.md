# Third-party notices

The MIT license in `LICENSE.txt` applies to Factorama and the adapter code. It
does not replace the licenses of the bundled components listed below. Source
copyright notices and license headers are retained in their original files.

## GTSAM

- Source: [borglab/gtsam](https://github.com/borglab/gtsam).
- Version: 4.3a2, based on the development checkout at commit
  `8be5fe667ccf6b2c37593eeb8965917fd560db38`.
- Location: `gtsam_minimal/gtsam/`, excluding its `3rdparty/` directory.
- License: BSD 3-clause, reproduced without alteration in
  [`gtsam_minimal/LICENSE.BSD`](gtsam_minimal/LICENSE.BSD).
- The upstream license overview and acknowledgments are retained as
  `gtsam_minimal/LICENSE` and `gtsam_minimal/THANKS.md`.

This is a modified subset, not an unmodified GTSAM release. It retains batch
nonlinear optimization, custom factors, dynamic manifold values, sparse
elimination, and marginal covariance. The configuration disables Boost
features, serialization, TBB, and METIS. Code for native geometry types,
hybrid/discrete values, graph visualization, expression helpers, and optional
iterative/CHOLMOD solvers was removed where it pulled additional dependencies
into the subset. Include dependencies were adjusted accordingly. The intended
API is documented in `gtsam_minimal/USED_API.md`.

The upstream `LICENSE` overview also describes dependencies of full GTSAM,
including Eigen, METIS, and Spectra. Those libraries are not vendored here;
the default build finds Eigen externally.

## CCOLAMD

- Copyright (C) 2005–2016, University of Florida.
- Authors: Timothy A. Davis, Sivasankaran Rajamanickam, and Stefan Larimore.
- Version: 2.9.6, supplied with the upstream GTSAM checkout.
- Location: `gtsam_minimal/gtsam/3rdparty/CCOLAMD/`.
- License: BSD 3-clause, reproduced without alteration in
  [`gtsam_minimal/gtsam/3rdparty/CCOLAMD/Doc/License.txt`](gtsam_minimal/gtsam/3rdparty/CCOLAMD/Doc/License.txt).

The build prefixes CCOLAMD's public symbols using GTSAM's
`CCOLAMDSymbols.h` to avoid collisions with another SuiteSparse installation.

## SuiteSparse_config

- Author: Timothy A. Davis.
- Location: `gtsam_minimal/gtsam/3rdparty/SuiteSparse_config/`.
- The retained source headers state that no licensing restrictions apply.
- The upstream notice is reproduced in
  [`gtsam_minimal/gtsam/3rdparty/SuiteSparse_config/README.txt`](gtsam_minimal/gtsam/3rdparty/SuiteSparse_config/README.txt).

Eigen and Catch2 are external dependencies. When the full GTSAM backend is
selected, its additional dependencies are supplied by that installation.
