#include <catch2/catch_test_macros.hpp>
#include <iostream>
#include "factorama_gtsam/factorama_manifold.hpp"
#include "factorama_gtsam/gtsam_optimizer.hpp"
#include "factorama/pose_variable.hpp"
#include "factorama/pose_between_factors.hpp"
#include "factorama/bearing_observation_factor.hpp"
#include "factorama/landmark_variable.hpp"
#include "factorama/generic_variable.hpp"
#include "factorama/generic_prior_factor.hpp"

TEST_CASE("AUDIT : Manifold retract preserves its source and delegates increments") {
    auto pose = std::make_shared<factorama::PoseVariable>(0, Eigen::Vector3d(1, 2, 3),
        factorama::ExpMapSO3(Eigen::Vector3d(0.4, -0.3, 0.2)));
    const Eigen::VectorXd original = pose->value();
    Eigen::VectorXd increment(6);
    increment << 0.1, 0.2, -0.1, 0.1, -0.05, 0.08;
    factorama_gtsam::FactoramaManifold manifold(pose);
    auto expected = pose->clone();
    expected->apply_increment(increment);
    auto retracted = manifold.retract(increment);
    REQUIRE(retracted.var->value().isApprox(expected->value(), 1e-12));
    REQUIRE(pose->value().isApprox(original, 1e-12));
    const double inverse_error = (manifold.localCoordinates(retracted) - increment).norm();
    std::cout << "pose inverse-retract error: " << inverse_error << '\n';
    CHECK(inverse_error < 1e-10);
}

TEST_CASE("AUDIT : Factor Jacobians agree with increments at nonidentity rotations") {
    factorama::PoseVariable first(0, Eigen::Vector3d(1, 2, 3),
        factorama::ExpMapSO3(Eigen::Vector3d(0.4, -0.3, 0.2)));
    factorama::PoseVariable second(1, Eigen::Vector3d(2, -1, 4),
        factorama::ExpMapSO3(Eigen::Vector3d(-0.3, 0.1, 0.5)));
    factorama::GenericVariable translation(2, Eigen::Vector3d(0.2, 0.5, 0.1));
    factorama::RotationVariable rotation(3, factorama::ExpMapSO3(Eigen::Vector3d(0.1, -0.2, 0.3)));
    factorama::LandmarkVariable landmark(4, Eigen::Vector3d(5, 6, 10));
    factorama::PosePositionBetweenFactor position_factor(0, &first, &second, &translation, 0.3, true);
    factorama::PoseOrientationBetweenFactor orientation_factor(1, &first, &second, &rotation, 0.3);
    factorama::BearingObservationFactor bearing_factor(2, &first, &landmark, Eigen::Vector3d(0.1, 0.2, 1).normalized(), 0.01);
    for(auto *factor : std::vector<factorama::Factor *>{&position_factor, &orientation_factor, &bearing_factor}) {
        std::vector<Eigen::MatrixXd> analytical;
        factor->compute_jacobians(analytical);
        auto variables = factor->variables();
        for(size_t i = 0; i < variables.size(); ++i) {
            auto *variable = variables[i];
            const Eigen::VectorXd original = variable->value();
            Eigen::MatrixXd numerical(factor->residual_size(), variable->size());
            for(int column = 0; column < variable->size(); ++column) {
                Eigen::VectorXd increment = Eigen::VectorXd::Zero(variable->size());
                increment(column) = 1e-6;
                variable->set_value_from_vector(original);
                variable->apply_increment(increment);
                const Eigen::VectorXd plus = factor->compute_residual();
                variable->set_value_from_vector(original);
                variable->apply_increment(-increment);
                numerical.col(column) = (plus - factor->compute_residual()) / 2e-6;
            }
            variable->set_value_from_vector(original);
            const double error = (numerical - analytical[i]).cwiseAbs().maxCoeff();
            INFO(factor->name() << " variable " << i << " Jacobian error " << error);
            CHECK(error < 1e-6);
        }
    }
}

TEST_CASE("AUDIT : Constant-only factors contribute to reported objective") {
    auto graph = std::make_shared<factorama::FactorGraph>();
    auto fixed = std::make_shared<factorama::LandmarkVariable>(0, Eigen::Vector3d(1, 2, 3));
    fixed->set_constant(true);
    auto active = std::make_shared<factorama::LandmarkVariable>(1, Eigen::Vector3d(4, 5, 6));
    graph->add_variable(fixed);
    graph->add_variable(active);
    auto fixed_prior = std::make_shared<factorama::GenericPriorFactor>(0, fixed.get(), Eigen::Vector3d::Zero(), 1.0);
    auto active_prior = std::make_shared<factorama::GenericPriorFactor>(1, active.get(), Eigen::Vector3d::Zero(), 1.0);
    graph->add_factor(fixed_prior);
    graph->add_factor(active_prior);
    factorama_gtsam::GtsamOptimizer optimizer;
    optimizer.setup(graph, {});
    optimizer.optimize();
    const double actual_error = 0.5 * (fixed_prior->compute_residual().squaredNorm() + active_prior->compute_residual().squaredNorm());
    std::cout << "reported objective: " << optimizer.final_error() << ", actual objective: " << actual_error << '\n';
    CHECK(std::abs(optimizer.final_error() - actual_error) < 1e-9);
}
