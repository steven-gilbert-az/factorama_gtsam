#pragma once
#include <memory>
#include <random>
#include <vector>
#include <Eigen/Core>

#include "factorama/factor_graph.hpp"
#include "factorama/landmark_variable.hpp"
#include "factorama/generic_variable.hpp"
#include "factorama/generic_prior_factor.hpp"
#include "factorama/generic_between_factor.hpp"

namespace factorama_gtsam
{
    namespace bench
    {
        /// Knobs for a synthetic landmarks + priors + between-factors problem.
        struct ProblemConfig
        {
            int num_landmarks = 10;
            int num_factors = 20; // total priors + between factors
            double prior_sigma = 0.5;
            double between_sigma = 0.3;
            double init_perturb = 1.0; // std-dev of the initial-guess error vs. truth
            unsigned seed = 42;
        };

        /// One absolute measurement of a landmark.
        struct PriorSpec
        {
            int landmark;
            Eigen::Vector3d value;
            double sigma;
        };

        /// One relative measurement (value ~= truth[b] - truth[a]).
        struct BetweenSpec
        {
            int a;
            int b;
            Eigen::Vector3d measured;
            double sigma;
        };

        /// Pure problem data -- both the Factorama and native-GTSAM graphs are built from this,
        /// guaranteeing the three techniques solve the identical numerical problem.
        struct ProblemData
        {
            std::vector<Eigen::Vector3d> truth;
            std::vector<Eigen::Vector3d> initial;
            std::vector<PriorSpec> priors;
            std::vector<BetweenSpec> betweens;
        };

        inline ProblemData generate_problem(const ProblemConfig& cfg)
        {
            std::mt19937 rng(cfg.seed);
            std::normal_distribution<double> unit_normal(0.0, 1.0);
            std::uniform_int_distribution<int> pick(0, cfg.num_landmarks - 1);

            auto noise_vec = [&](double sigma) -> Eigen::Vector3d {
                return Eigen::Vector3d(unit_normal(rng), unit_normal(rng), unit_normal(rng)) * sigma;
            };

            ProblemData data;
            data.truth.reserve(cfg.num_landmarks);
            data.initial.reserve(cfg.num_landmarks);
            for (int i = 0; i < cfg.num_landmarks; ++i) {
                Eigen::Vector3d t(unit_normal(rng), unit_normal(rng), unit_normal(rng));
                t *= 5.0;
                data.truth.push_back(t);
                data.initial.push_back(t + noise_vec(cfg.init_perturb));
            }

            // Anchor prior on landmark 0 (fixes the gauge).
            data.priors.push_back({0, data.truth[0] + noise_vec(cfg.prior_sigma), cfg.prior_sigma});

            // Chain of between-factors keeps the graph connected.
            int chain = std::min(cfg.num_landmarks - 1, cfg.num_factors - 1);
            for (int i = 0; i < chain; ++i) {
                Eigen::Vector3d measured = (data.truth[i + 1] - data.truth[i]) + noise_vec(cfg.between_sigma);
                data.betweens.push_back({i, i + 1, measured, cfg.between_sigma});
            }

            // Fill the remaining factors, alternating extra priors and random between-factors.
            int have = static_cast<int>(data.priors.size() + data.betweens.size());
            int k = 0;
            while (have < cfg.num_factors) {
                if (k % 2 == 0) {
                    int idx = (k / 2) % cfg.num_landmarks;
                    data.priors.push_back({idx, data.truth[idx] + noise_vec(cfg.prior_sigma), cfg.prior_sigma});
                } else {
                    int a = pick(rng);
                    int b = pick(rng);
                    if (a == b) {
                        b = (b + 1) % cfg.num_landmarks;
                    }
                    Eigen::Vector3d measured = (data.truth[b] - data.truth[a]) + noise_vec(cfg.between_sigma);
                    data.betweens.push_back({a, b, measured, cfg.between_sigma});
                }
                ++have;
                ++k;
            }

            return data;
        }

        /// A built Factorama problem. Owns every variable/factor so raw pointers stay valid.
        struct FactoramaProblem
        {
            std::shared_ptr<factorama::FactorGraph> graph;
            std::vector<std::shared_ptr<factorama::LandmarkVariable>> landmarks;
            std::vector<std::shared_ptr<factorama::Variable>> measurement_holders;
            std::vector<std::shared_ptr<factorama::Factor>> factors;
        };

        inline FactoramaProblem build_factorama(const ProblemData& data)
        {
            FactoramaProblem problem;
            problem.graph = std::make_shared<factorama::FactorGraph>();

            for (size_t i = 0; i < data.initial.size(); ++i) {
                auto landmark = std::make_shared<factorama::LandmarkVariable>(static_cast<int>(i), data.initial[i]);
                problem.landmarks.push_back(landmark);
                problem.graph->add_variable(landmark);
            }

            int factor_id = 0;
            int holder_id = 1000000; // constant measurement holders live outside the landmark id space

            for (const auto& p : data.priors) {
                auto factor = std::make_shared<factorama::GenericPriorFactor>(
                    factor_id++, problem.landmarks[p.landmark].get(), p.value, p.sigma);
                problem.factors.push_back(factor);
                problem.graph->add_factor(factor);
            }

            for (const auto& b : data.betweens) {
                auto measured = std::make_shared<factorama::GenericVariable>(holder_id++, b.measured);
                measured->set_constant(true);
                problem.measurement_holders.push_back(measured);
                // Register constant measurement holders too; Factorama expects every variable a
                // factor references to be in the graph (constants get a dim-0 placement).
                problem.graph->add_variable(measured);

                auto factor = std::make_shared<factorama::GenericBetweenFactor>(
                    factor_id++, problem.landmarks[b.a].get(), problem.landmarks[b.b].get(), measured.get(), b.sigma);
                problem.factors.push_back(factor);
                problem.graph->add_factor(factor);
            }

            return problem;
        }
    } // namespace bench
} // namespace factorama_gtsam
