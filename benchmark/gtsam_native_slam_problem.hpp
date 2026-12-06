#pragma once

#include <memory>

#include <gtsam/geometry/Cal3_S2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/ProjectionFactor.h>

#include "benchmark/slam_problem_generator.hpp"

namespace factorama_gtsam
{
    namespace bench
    {
        struct GtsamNativeSlamProblem
        {
            gtsam::NonlinearFactorGraph graph;
            gtsam::Values values;
        };

        inline gtsam::Pose3 ToGtsamPose(const SlamPoseSpec& pose, bool initial)
        {
            const Eigen::Matrix3d& dcm_CW = initial ? pose.initial_dcm_CW : pose.truth_dcm_CW;
            const Eigen::Vector3d& pos_W = initial ? pose.initial_pos_W : pose.truth_pos_W;
            return gtsam::Pose3(gtsam::Rot3(dcm_CW.transpose()), gtsam::Point3(pos_W));
        }

        inline GtsamNativeSlamProblem BuildGtsamNativeSlam(const SlamProblemData& data)
        {
            GtsamNativeSlamProblem problem;
            const int landmark_id_base = static_cast<int>(data.poses.size());

            for(size_t i = 0; i < data.poses.size(); ++i) {
                problem.values.insert(gtsam::Key(i), ToGtsamPose(data.poses[i], true));
            }
            for(size_t i = 0; i < data.landmarks.size(); ++i) {
                problem.values.insert(gtsam::Key(landmark_id_base + i), gtsam::Point3(data.landmarks[i].initial_pos_W));
            }

            gtsam::Vector6 anchor_sigmas;
            anchor_sigmas << 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6;
            problem.graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
                gtsam::Key(0), ToGtsamPose(data.poses.front(), false), gtsam::noiseModel::Diagonal::Sigmas(anchor_sigmas));

            gtsam::Vector6 between_sigmas;
            between_sigmas << data.config.rotation_between_sigma, data.config.rotation_between_sigma,
                data.config.rotation_between_sigma, data.config.position_between_sigma,
                data.config.position_between_sigma, data.config.position_between_sigma;
            const auto between_noise = gtsam::noiseModel::Diagonal::Sigmas(between_sigmas);
            for(const SlamBetweenSpec& between : data.between_factors) {
                const gtsam::Pose3 measurement(gtsam::Rot3(between.dcm_A_B), gtsam::Point3(between.translation_A));
                problem.graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
                    gtsam::Key(between.pose_a), gtsam::Key(between.pose_b), measurement, between_noise);
            }

            const auto calibration = std::make_shared<gtsam::Cal3_S2>(1.0, 1.0, 0.0, 0.0, 0.0);
            const auto bearing_noise = gtsam::noiseModel::Isotropic::Sigma(2, data.config.bearing_sigma);
            for(const SlamBearingSpec& bearing : data.bearing_factors) {
                const gtsam::Point2 measurement(bearing.bearing_C.x() / bearing.bearing_C.z(),
                                                bearing.bearing_C.y() / bearing.bearing_C.z());
                problem.graph.emplace_shared<gtsam::GenericProjectionFactor<gtsam::Pose3, gtsam::Point3, gtsam::Cal3_S2>>(
                    measurement, bearing_noise, gtsam::Key(bearing.pose),
                    gtsam::Key(landmark_id_base + bearing.landmark), calibration);
            }

            return problem;
        }

        inline bool GtsamNativeResultHasPositiveDepth(const SlamProblemData& data, const gtsam::Values& values)
        {
            const int landmark_id_base = static_cast<int>(data.poses.size());
            for(const SlamBearingSpec& bearing : data.bearing_factors) {
                const gtsam::Pose3& pose = values.at<gtsam::Pose3>(gtsam::Key(bearing.pose));
                const gtsam::Point3& landmark = values.at<gtsam::Point3>(gtsam::Key(landmark_id_base + bearing.landmark));
                if(pose.transformTo(landmark).z() <= 0.0) {
                    return false;
                }
            }
            return true;
        }
    } // namespace bench
} // namespace factorama_gtsam
