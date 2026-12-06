#include <catch2/catch_test_macros.hpp>

#include <algorithm>

#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/geometry/Point3.h>

#include "benchmark/problem_generator.hpp"
#include "benchmark/gtsam_native_problem.hpp"
#include "factorama_gtsam/gtsam_optimizer.hpp"

using namespace factorama_gtsam;
using namespace factorama_gtsam::bench;

namespace
{
    // Solve one landmark problem two ways -- through the Factorama bridge and with hand-built native
    // GTSAM factors -- and confirm they land on the same optimum. The problem is purely linear, so
    // Gauss-Newton is exact.
    void check_bridge_matches_native(const ProblemConfig& cfg, double tol)
    {
        ProblemData data = generate_problem(cfg);

        GtsamNativeProblem native = build_gtsam_native(data);
        gtsam::GaussNewtonParams gp;
        gp.setMaxIterations(50);
        gtsam::Values native_result = gtsam::GaussNewtonOptimizer(native.graph, native.values, gp).optimize();

        FactoramaProblem fp = build_factorama(data);
        GtsamOptimizerSettings gs;
        gs.method = GtsamMethod::GaussNewton;
        gs.max_iterations = 50;
        GtsamOptimizer bridge;
        bridge.setup(fp.graph, gs);
        bridge.optimize();

        for (int i = 0; i < cfg.num_landmarks; ++i) {
            Eigen::Vector3d reference = native_result.at<gtsam::Point3>(gtsam::Key(i));
            Eigen::Vector3d bridged = fp.landmarks[i]->pos_W();
            INFO("landmark " << i);
            REQUIRE((bridged - reference).norm() < tol);
        }
    }
} // namespace

TEST_CASE("bridge matches native GTSAM (small)", "[bridge]")
{
    ProblemConfig cfg;
    cfg.num_landmarks = 10;
    cfg.num_factors = 20;
    cfg.seed = 1;
    check_bridge_matches_native(cfg, 1e-6);
}

TEST_CASE("bridge matches native GTSAM (larger)", "[bridge]")
{
    ProblemConfig cfg;
    cfg.num_landmarks = 100;
    cfg.num_factors = 200;
    cfg.seed = 7;
    check_bridge_matches_native(cfg, 1e-5);
}

TEST_CASE("covariance matches native GTSAM", "[covariance]")
{
    ProblemConfig cfg;
    cfg.num_landmarks = 10;
    cfg.num_factors = 20;
    cfg.seed = 3;

    ProblemData data = generate_problem(cfg);

    // Native reference: the same problem with hand-built GTSAM factors, optimized and then
    // marginalized. Marginals runs a full elimination, so comparing values here -- not just
    // shape -- is what actually exercises the Bayes-tree machinery behind covariance().
    GtsamNativeProblem native = build_gtsam_native(data);
    gtsam::LevenbergMarquardtParams np;
    gtsam::Values native_result =
        gtsam::LevenbergMarquardtOptimizer(native.graph, native.values, np).optimize();
    gtsam::Marginals native_marginals(native.graph, native_result);

    FactoramaProblem fp = build_factorama(data);
    GtsamOptimizer opt;
    opt.setup(fp.graph, GtsamOptimizerSettings{});
    opt.optimize();

    for (int i = 0; i < cfg.num_landmarks; ++i) {
        Eigen::MatrixXd cov = opt.covariance(*fp.landmarks[i]);
        Eigen::MatrixXd reference = native_marginals.marginalCovariance(gtsam::Key(i));

        INFO("landmark " << i);
        REQUIRE(cov.rows() == 3);
        REQUIRE(cov.cols() == 3);
        REQUIRE(cov.allFinite());

        // Symmetric and positive-definite on the diagonal: cheap checks that catch a
        // grossly broken elimination before the value comparison reports a vague mismatch.
        REQUIRE((cov - cov.transpose()).cwiseAbs().maxCoeff() < 1e-9);
        REQUIRE(cov.diagonal().minCoeff() > 0.0);

        // Scale-relative: covariance magnitude follows the problem's sigmas, so a fixed
        // absolute tolerance would be meaningless.
        const double scale = std::max(1.0, reference.cwiseAbs().maxCoeff());
        REQUIRE((cov - reference).cwiseAbs().maxCoeff() < 1e-6 * scale);
    }
}
