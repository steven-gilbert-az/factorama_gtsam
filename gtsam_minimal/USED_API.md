# The GTSAM surface Factorama actually uses

Derived by reading `factorama_gtsam/src/factorama_gtsam/` — the bridge is the
only consumer, so this is the whole contract. Anything not on this list is a
candidate for deletion, and **any GTSAM native variable or value type appearing
in the subset is a bug**: the bridge deliberately stores Factorama variables in
a custom manifold so that no `Point2`/`Point3`/`Pose3`/`Rot3` ever exists.

## Used

**Containers** (`gtsam_optimizer.cpp`)
- `NonlinearFactorGraph` — default construction, `emplace_shared<CustomFactor>`, `error(Values)`
- `Values` — default construction, `insert(Key, T)`, `atRef<T>(Key)`
- `Key`, `KeyVector`

**Factors**
- `CustomFactor(noise, keys, errorFunction)` — the *only* factor type ever built
- `CustomErrorFunction`, `OptionalJacobianVector`
- `noiseModel::Unit::Create(n)` — the *only* noise model; Factorama whitens its
  own residuals, so the weight is already baked in

**Optimizers** — all three, same API
- `GaussNewtonParams` / `GaussNewtonOptimizer`
- `LevenbergMarquardtParams` / `LevenbergMarquardtOptimizer`
- `DoglegParams` / `DoglegOptimizer`
- Params: `setMaxIterations`, `setVerbosity`, `setRelativeErrorTol`,
  `setAbsoluteErrorTol`, `setErrorTol`
- Optimizer: `optimize()`, `iterations()`

**Covariance**
- `Marginals(graph, values)`, `marginalCovariance(Key)`

**Manifold traits** (`factorama_manifold.hpp`)
- `gtsam::traits<T>` specialization over `gtsam::internal::Manifold<T>`
- Requires only `dim()`, `retract()`, `localCoordinates()`, `print()`, `equals()`
- Headers: `base/Manifold.h`, `base/Testable.h`

## Deliberately NOT used

Listed because each one, if found in the subset, points at an include leak
rather than a real need.

| Not used | Why it might still appear |
|---|---|
| every geometry type (`Point2/3`, `Pose2/3`, `Rot2/3`, `Unit3`) | graphviz node positions; `NonlinearFactorGraph.h` includes `Point2.h` |
| `PriorFactor`, `BetweenFactor`, `NoiseModelFactorN` | the `addPrior()` convenience method on the graph |
| `HybridValues`, `DiscreteValues` | uniform `error(const HybridValues&)` on the factor base class |
| robust loss functions (Huber, Cauchy, GemanMcClure, ...) | `NoiseModel.h` includes `LossFunctions.h` |
| iterative solvers (`SubgraphSolver`, PCG, `ConjugateGradient`) | `iterativeParams` field on `NonlinearOptimizerParams` |
| Cholmod / SuiteSparse solver | a `LinearSolverType` option in `NonlinearOptimizer::solve` |
| METIS ordering | `OrderingType::METIS`; we always take COLAMD |
| graphviz / dot output | `NonlinearFactorGraph::dot`, `GraphvizFormatting` |
| ISAM / ISAM2, fixed-lag smoothing, GNC, expressions | separate features entirely |
| serialization | compiled out by `GTSAM_ENABLE_BOOST_SERIALIZATION 0` |

Note the tests in `factorama_gtsam/tests/` use `Point3`, `PriorFactor` and
`BetweenFactor`, but only to build a *native GTSAM reference* to compare
against. That comparison runs against full GTSAM, never against this subset.

## Required despite not being in the API

- **COLAMD** — `GaussianFactorGraph`'s default ordering is `Ordering::Colamd`,
  which is the path Levenberg-Marquardt takes. Its symbols are renamed to
  `gtsam_ccolamd*` by `inference/internal/CCOLAMDSymbols.h`, so the C sources
  must be compiled with that header force-included or the link fails.
