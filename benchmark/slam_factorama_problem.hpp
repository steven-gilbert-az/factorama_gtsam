#pragma once

#include <memory>
#include <vector>

#include "benchmark/slam_problem_generator.hpp"
#include "factorama/bearing_observation_factor.hpp"
#include "factorama/factor_graph.hpp"
#include "factorama/generic_variable.hpp"
#include "factorama/landmark_variable.hpp"
#include "factorama/pose_between_factors.hpp"
#include "factorama/pose_variable.hpp"
#include "factorama/rotation_variable.hpp"

namespace factorama_gtsam
{
    namespace bench
    {
        struct SlamFactoramaProblem
        {
            std::shared_ptr<factorama::FactorGraph> graph;
            std::vector<std::shared_ptr<factorama::PoseVariable>> poses;
            std::vector<std::shared_ptr<factorama::LandmarkVariable>> landmarks;
            std::vector<std::shared_ptr<factorama::Variable>> measurement_holders;
            std::vector<std::shared_ptr<factorama::Factor>> factors;
        };

        inline SlamFactoramaProblem BuildFactoramaSlam(const SlamProblemData& data)
        {
            SlamFactoramaProblem problem;
            problem.graph = std::make_shared<factorama::FactorGraph>();

            for(size_t i = 0; i < data.poses.size(); ++i) {
                const SlamPoseSpec& spec = data.poses[i];
                auto pose = std::make_shared<factorama::PoseVariable>(static_cast<int>(i), spec.initial_pos_W,
                                                                       spec.initial_dcm_CW);
                if(i == 0) {
                    pose->set_constant(true);
                }
                problem.poses.push_back(pose);
                problem.graph->add_variable(pose);
            }

            const int landmark_id_base = static_cast<int>(data.poses.size());
            for(size_t i = 0; i < data.landmarks.size(); ++i) {
                auto landmark = std::make_shared<factorama::LandmarkVariable>(landmark_id_base + static_cast<int>(i),
                                                                               data.landmarks[i].initial_pos_W);
                problem.landmarks.push_back(landmark);
                problem.graph->add_variable(landmark);
            }

            int factor_id = 0;
            int measurement_id = landmark_id_base + static_cast<int>(data.landmarks.size());
            for(const SlamBetweenSpec& between : data.between_factors) {
                auto translation = std::make_shared<factorama::GenericVariable>(measurement_id++, between.translation_A);
                translation->set_constant(true);
                problem.measurement_holders.push_back(translation);
                problem.graph->add_variable(translation);

                auto position_factor = std::make_shared<factorama::PosePositionBetweenFactor>(
                    factor_id++, problem.poses[between.pose_a].get(), problem.poses[between.pose_b].get(),
                    translation.get(), data.config.position_between_sigma, true);
                problem.factors.push_back(position_factor);
                problem.graph->add_factor(position_factor);

                auto rotation = std::make_shared<factorama::RotationVariable>(measurement_id++, between.dcm_A_B);
                rotation->set_constant(true);
                problem.measurement_holders.push_back(rotation);
                problem.graph->add_variable(rotation);

                auto orientation_factor = std::make_shared<factorama::PoseOrientationBetweenFactor>(
                    factor_id++, problem.poses[between.pose_a].get(), problem.poses[between.pose_b].get(),
                    rotation.get(), data.config.rotation_between_sigma);
                problem.factors.push_back(orientation_factor);
                problem.graph->add_factor(orientation_factor);
            }

            for(const SlamBearingSpec& bearing : data.bearing_factors) {
                auto factor = std::make_shared<factorama::BearingObservationFactor>(
                    factor_id++, problem.poses[bearing.pose].get(), problem.landmarks[bearing.landmark].get(),
                    bearing.bearing_C, data.config.bearing_sigma);
                problem.factors.push_back(factor);
                problem.graph->add_factor(factor);
            }

            return problem;
        }
    } // namespace bench
} // namespace factorama_gtsam
