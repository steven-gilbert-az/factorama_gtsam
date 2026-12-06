#pragma once

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace factorama_gtsam
{
    namespace bench
    {
        struct SlamProblemConfig
        {
            std::string name;
            int num_poses = 0;
            int num_landmarks = 0;
            int observations_per_landmark = 0;
            double bearing_sigma = 0.01;
            double position_between_sigma = 0.05;
            double rotation_between_sigma = 0.02;
            double initial_position_sigma = 0.15;
            double initial_rotation_sigma = 0.02;
            unsigned seed = 42;
        };

        struct SlamPoseSpec
        {
            Eigen::Vector3d truth_pos_W;
            Eigen::Matrix3d truth_dcm_CW;
            Eigen::Vector3d initial_pos_W;
            Eigen::Matrix3d initial_dcm_CW;
        };

        struct SlamLandmarkSpec
        {
            Eigen::Vector3d truth_pos_W;
            Eigen::Vector3d initial_pos_W;
        };

        struct SlamBetweenSpec
        {
            int pose_a;
            int pose_b;
            Eigen::Vector3d translation_A;
            Eigen::Matrix3d dcm_A_B;
        };

        struct SlamBearingSpec
        {
            int pose;
            int landmark;
            Eigen::Vector3d bearing_C;
        };

        struct SlamProblemData
        {
            SlamProblemConfig config;
            std::vector<SlamPoseSpec> poses;
            std::vector<SlamLandmarkSpec> landmarks;
            std::vector<SlamBetweenSpec> between_factors;
            std::vector<SlamBearingSpec> bearing_factors;
        };

        inline Eigen::Matrix3d RotationFromVector(const Eigen::Vector3d& rotation)
        {
            const double angle = rotation.norm();
            if(angle == 0.0) {
                return Eigen::Matrix3d::Identity();
            }
            return Eigen::AngleAxisd(angle, rotation / angle).toRotationMatrix();
        }

        inline SlamProblemData GenerateSlamProblem(const SlamProblemConfig& config)
        {
            if(config.num_poses < 2 || config.num_landmarks < 1 || config.observations_per_landmark < 2 ||
               config.observations_per_landmark > config.num_poses) {
                throw std::runtime_error("SLAM benchmark requires at least two poses and observations per landmark");
            }

            std::mt19937 rng(config.seed);
            std::normal_distribution<double> normal(0.0, 1.0);
            std::uniform_real_distribution<double> landmark_x(-2.0, 1.5 * (config.num_poses - 1) + 2.0);
            std::uniform_real_distribution<double> landmark_y(-3.0, 3.0);
            std::uniform_real_distribution<double> landmark_z(6.0, 10.0);

            auto noise = [&](double sigma) -> Eigen::Vector3d {
                return Eigen::Vector3d(normal(rng), normal(rng), normal(rng)) * sigma;
            };

            SlamProblemData data;
            data.config = config;
            data.poses.reserve(config.num_poses);
            data.landmarks.reserve(config.num_landmarks);
            data.between_factors.reserve(config.num_poses - 1);
            data.bearing_factors.reserve(config.num_landmarks * config.observations_per_landmark);

            for(int i = 0; i < config.num_poses; ++i) {
                SlamPoseSpec pose;
                pose.truth_pos_W = Eigen::Vector3d(1.5 * i, 0.25 * std::sin(0.4 * i), 0.0);
                pose.truth_dcm_CW = Eigen::Matrix3d::Identity();
                pose.initial_pos_W = pose.truth_pos_W + noise(config.initial_position_sigma);
                pose.initial_dcm_CW = RotationFromVector(noise(config.initial_rotation_sigma)) * pose.truth_dcm_CW;
                data.poses.push_back(pose);
            }

            for(int i = 0; i < config.num_landmarks; ++i) {
                SlamLandmarkSpec landmark;
                landmark.truth_pos_W = Eigen::Vector3d(landmark_x(rng), landmark_y(rng), landmark_z(rng));
                landmark.initial_pos_W = landmark.truth_pos_W + noise(config.initial_position_sigma);
                data.landmarks.push_back(landmark);
            }

            for(int i = 0; i + 1 < config.num_poses; ++i) {
                const SlamPoseSpec& pose_a = data.poses[i];
                const SlamPoseSpec& pose_b = data.poses[i + 1];
                const Eigen::Vector3d translation_A =
                    pose_a.truth_dcm_CW * (pose_b.truth_pos_W - pose_a.truth_pos_W);
                const Eigen::Matrix3d dcm_A_B = pose_a.truth_dcm_CW * pose_b.truth_dcm_CW.transpose();
                data.between_factors.push_back(
                    {i, i + 1, translation_A + noise(config.position_between_sigma),
                     RotationFromVector(noise(config.rotation_between_sigma)) * dcm_A_B});
            }

            const int observation_stride = std::max(1, config.num_poses / config.observations_per_landmark);
            for(int landmark = 0; landmark < config.num_landmarks; ++landmark) {
                for(int observation = 0; observation < config.observations_per_landmark; ++observation) {
                    const int pose = (landmark * 2 + observation * observation_stride) % config.num_poses;
                    const Eigen::Vector3d delta_W = data.landmarks[landmark].truth_pos_W - data.poses[pose].truth_pos_W;
                    const Eigen::Vector3d bearing_C = data.poses[pose].truth_dcm_CW * delta_W.normalized();
                    data.bearing_factors.push_back(
                        {pose, landmark, (bearing_C + noise(config.bearing_sigma)).normalized()});
                }
            }

            return data;
        }

        inline std::vector<SlamProblemConfig> DefaultSlamProblems()
        {
            return {
                {"small", 8, 30, 3, 0.001, 0.05, 0.02, 0.15, 0.02, 11},
                {"medium", 30, 150, 4, 0.001, 0.05, 0.02, 0.15, 0.02, 22},
                {"large", 100, 600, 4, 0.001, 0.05, 0.02, 0.15, 0.02, 33},
            };
        }
    } // namespace bench
} // namespace factorama_gtsam
