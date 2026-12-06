#include <catch2/catch_test_macros.hpp>

#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>

#include "benchmark/gtsam_native_slam_problem.hpp"

using namespace factorama_gtsam::bench;

TEST_CASE("native GTSAM SLAM problem optimizes", "[slam][native]")
{
    SlamProblemConfig config{"test", 4, 5, 2, 0.01, 0.05, 0.02, 0.05, 0.01, 321};
    SlamProblemData data = GenerateSlamProblem(config);
    GtsamNativeSlamProblem problem = BuildGtsamNativeSlam(data);

    REQUIRE(problem.graph.size() == 1 + 3 + 10);
    REQUIRE(problem.values.size() == 4 + 5);

    gtsam::LevenbergMarquardtParams params;
    params.setMaxIterations(10);
    const gtsam::Values result = gtsam::LevenbergMarquardtOptimizer(problem.graph, problem.values, params).optimize();
    REQUIRE(std::isfinite(problem.graph.error(result)));
    REQUIRE(GtsamNativeResultHasPositiveDepth(data, result));
}
