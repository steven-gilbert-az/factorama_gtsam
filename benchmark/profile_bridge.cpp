#include <cstring>

#include <gtsam/nonlinear/GaussNewtonOptimizer.h>

#include "benchmark/problem_generator.hpp"
#include "benchmark/gtsam_native_problem.hpp"
#include "factorama_gtsam/gtsam_optimizer.hpp"

using namespace factorama_gtsam;
using namespace factorama_gtsam::bench;

// Driver for callgrind. Args: [n] [iters] [native]
//   ./profile_bridge 400 20          -> bridge (Factorama -> GTSAM)
//   ./profile_bridge 400 20 native   -> native GTSAM
int main(int argc, char **argv)
{
    int n = (argc > 1) ? std::atoi(argv[1]) : 1000;
    int iters = (argc > 2) ? std::atoi(argv[2]) : 15;
    bool native = (argc > 3) && std::strcmp(argv[3], "native") == 0;

    ProblemConfig cfg;
    cfg.num_landmarks = n;
    cfg.num_factors = 2 * n;
    cfg.seed = 42;
    ProblemData data = generate_problem(cfg);

    if (native) {
        GtsamNativeProblem np = build_gtsam_native(data);
        gtsam::GaussNewtonParams params;
        params.setMaxIterations(iters);
        params.setRelativeErrorTol(0.0);
        params.setAbsoluteErrorTol(0.0);
        gtsam::GaussNewtonOptimizer(np.graph, np.values, params).optimize();
    } else {
        FactoramaProblem fp = build_factorama(data);
        GtsamOptimizerSettings gs;
        gs.method = GtsamMethod::GaussNewton;
        gs.max_iterations = iters;
        gs.force_iterations = true;
        GtsamOptimizer opt;
        opt.setup(fp.graph, gs);
        opt.optimize();
    }
    return 0;
}
