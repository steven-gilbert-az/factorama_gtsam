#pragma once
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/geometry/Point3.h>

#include "benchmark/problem_generator.hpp"

namespace factorama_gtsam
{
    namespace bench
    {
        /// A hand-built native GTSAM version of the SAME problem: Point3 values, PriorFactor and
        /// BetweenFactor with proper isotropic noise models (Point3 == Vector3, so its between op is
        /// b - a, matching Factorama's GenericBetweenFactor).
        struct GtsamNativeProblem
        {
            gtsam::NonlinearFactorGraph graph;
            gtsam::Values values;
        };

        inline GtsamNativeProblem build_gtsam_native(const ProblemData& data)
        {
            GtsamNativeProblem problem;

            for (size_t i = 0; i < data.initial.size(); ++i) {
                problem.values.insert(gtsam::Key(i), gtsam::Point3(data.initial[i]));
            }

            for (const auto& p : data.priors) {
                auto noise = gtsam::noiseModel::Isotropic::Sigma(3, p.sigma);
                problem.graph.emplace_shared<gtsam::PriorFactor<gtsam::Point3>>(
                    gtsam::Key(p.landmark), gtsam::Point3(p.value), noise);
            }

            for (const auto& b : data.betweens) {
                auto noise = gtsam::noiseModel::Isotropic::Sigma(3, b.sigma);
                problem.graph.emplace_shared<gtsam::BetweenFactor<gtsam::Point3>>(
                    gtsam::Key(b.a), gtsam::Key(b.b), gtsam::Point3(b.measured), noise);
            }

            return problem;
        }
    } // namespace bench
} // namespace factorama_gtsam
