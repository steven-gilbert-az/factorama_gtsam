#include <catch2/catch_test_macros.hpp>

#include "benchmark/slam_factorama_problem.hpp"
#include "factorama/generic_variable.hpp"
#include "factorama/pose_between_factors.hpp"
#include "factorama/rotation_variable.hpp"
#include "factorama_gtsam/gtsam_optimizer.hpp"

using namespace factorama_gtsam;
using namespace factorama_gtsam::bench;

TEST_CASE("SLAM problem generation is deterministic and connected", "[slam]")
{
    SlamProblemConfig config{"test", 4, 5, 2, 0.01, 0.05, 0.02, 0.15, 0.02, 123};
    SlamProblemData first = GenerateSlamProblem(config);
    SlamProblemData second = GenerateSlamProblem(config);

    REQUIRE(first.poses.size() == 4);
    REQUIRE(first.landmarks.size() == 5);
    REQUIRE(first.between_factors.size() == 3);
    REQUIRE(first.bearing_factors.size() == 10);
    REQUIRE(DefaultSlamProblems().size() == 3);
    REQUIRE(first.poses[2].initial_pos_W.isApprox(second.poses[2].initial_pos_W));
    REQUIRE(first.landmarks[4].truth_pos_W.isApprox(second.landmarks[4].truth_pos_W));
    REQUIRE((first.poses[2].initial_pos_W - first.poses[2].truth_pos_W).norm() > 0.0);
    REQUIRE((first.landmarks[4].initial_pos_W - first.landmarks[4].truth_pos_W).norm() > 0.0);

    const SlamBearingSpec& bearing = first.bearing_factors.front();
    const Eigen::Vector3d truth_bearing_C =
        first.poses[bearing.pose].truth_dcm_CW *
        (first.landmarks[bearing.landmark].truth_pos_W - first.poses[bearing.pose].truth_pos_W).normalized();
    REQUIRE((bearing.bearing_C - truth_bearing_C).norm() > 0.0);

    const SlamBetweenSpec& noisy_between = first.between_factors.front();
    const Eigen::Vector3d truth_translation_A = first.poses[noisy_between.pose_a].truth_dcm_CW *
                                                (first.poses[noisy_between.pose_b].truth_pos_W -
                                                 first.poses[noisy_between.pose_a].truth_pos_W);
    REQUIRE((noisy_between.translation_A - truth_translation_A).norm() > 0.0);

    SlamFactoramaProblem problem = BuildFactoramaSlam(first);
    REQUIRE(problem.poses.front()->is_constant());
    REQUIRE(problem.graph->get_all_variables().size() == 4 + 5 + 2 * 3);
    REQUIRE(problem.graph->get_all_factors().size() == 2 * 3 + 10);

    for(const auto& factor : problem.factors) {
        REQUIRE(factor->compute_residual().allFinite());
    }

    const SlamBetweenSpec& between = first.between_factors.front();
    const SlamPoseSpec& pose_a_spec = first.poses[between.pose_a];
    const SlamPoseSpec& pose_b_spec = first.poses[between.pose_b];
    factorama::PoseVariable pose_a(0, pose_a_spec.truth_pos_W, pose_a_spec.truth_dcm_CW);
    factorama::PoseVariable pose_b(1, pose_b_spec.truth_pos_W, pose_b_spec.truth_dcm_CW);
    const Eigen::Vector3d translation_A =
        pose_a_spec.truth_dcm_CW * (pose_b_spec.truth_pos_W - pose_a_spec.truth_pos_W);
    const Eigen::Matrix3d dcm_A_B = pose_a_spec.truth_dcm_CW * pose_b_spec.truth_dcm_CW.transpose();
    factorama::GenericVariable translation(2, translation_A);
    translation.set_constant(true);
    factorama::PosePositionBetweenFactor position_factor(0, &pose_a, &pose_b, &translation, 1.0, true);
    REQUIRE(position_factor.compute_residual().norm() < 1e-12);
    std::vector<Eigen::MatrixXd> position_jacobians;
    position_factor.compute_jacobians(position_jacobians);
    REQUIRE(position_jacobians[0].rows() == 3);
    REQUIRE(position_jacobians[0].cols() == 6);
    REQUIRE(position_jacobians[1].rows() == 3);
    REQUIRE(position_jacobians[1].cols() == 6);
    REQUIRE(position_jacobians[2].size() == 0);

    factorama::RotationVariable rotation(3, dcm_A_B);
    rotation.set_constant(true);
    factorama::PoseOrientationBetweenFactor orientation_factor(1, &pose_a, &pose_b, &rotation, 1.0);
    REQUIRE(orientation_factor.compute_residual().norm() < 1e-12);
    std::vector<Eigen::MatrixXd> orientation_jacobians;
    orientation_factor.compute_jacobians(orientation_jacobians);
    REQUIRE(orientation_jacobians[0].rows() == 3);
    REQUIRE(orientation_jacobians[0].cols() == 6);
    REQUIRE(orientation_jacobians[1].rows() == 3);
    REQUIRE(orientation_jacobians[1].cols() == 6);
    REQUIRE(orientation_jacobians[2].size() == 0);

    SlamProblemConfig invalid = config;
    invalid.observations_per_landmark = 1;
    REQUIRE_THROWS(GenerateSlamProblem(invalid));
}

TEST_CASE("SLAM problem runs through the GTSAM bridge", "[slam][bridge]")
{
    SlamProblemConfig config{"test", 4, 5, 2, 0.01, 0.05, 0.02, 0.05, 0.01, 321};
    SlamFactoramaProblem problem = BuildFactoramaSlam(GenerateSlamProblem(config));
    const Eigen::VectorXd anchor = problem.poses.front()->value();

    GtsamOptimizerSettings settings;
    settings.method = GtsamMethod::GaussNewton;
    settings.max_iterations = 10;
    GtsamOptimizer optimizer;
    optimizer.setup(problem.graph, settings);
    optimizer.optimize();

    REQUIRE(std::isfinite(optimizer.initial_error()));
    REQUIRE(std::isfinite(optimizer.final_error()));
    REQUIRE(problem.poses.front()->value().isApprox(anchor));
}
