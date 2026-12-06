#include "factorama_gtsam/gtsam_optimizer.hpp"
#include "factorama_gtsam/factorama_manifold.hpp"

#include <stdexcept>
#include <vector>

#include <gtsam/nonlinear/CustomFactor.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/DoglegOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/linear/NoiseModel.h>

namespace factorama_gtsam
{
    namespace
    {
        /// Build the error callback for one Factorama factor.
        ///
        /// The callback reads the factor's variables out of the passed Values (the current
        /// linearization point), writes them onto the Factorama variables, then reuses the
        /// factor's existing compute_residual / compute_jacobians. Because each callback syncs
        /// its own variables immediately before computing, the shared-variable writes are safe.
        gtsam::CustomErrorFunction make_error_function(factorama::Factor *factor)
        {
            // `scratch` persists across linearizations, so compute_jacobians reuses its buffers.
            return [factor, scratch = std::vector<Eigen::MatrixXd>{}](
                       const gtsam::CustomFactor&, const gtsam::Values& x,
                       gtsam::OptionalJacobianVector H) mutable -> gtsam::Vector {
                const auto& vars = factor->variables();
                for (auto *var : vars) {
                    if (var->is_constant()) {
                        continue;
                    }
                    // atRef: no copy, and in release it's a static_cast (no cross-library RTTI).
                    const auto& m = x.atRef<FactoramaManifold>(gtsam::Key(var->id()));
                    var->set_value_from_vector(m.var->value());
                }

                if (H) {
                    factor->compute_jacobians(scratch);

                    // The Jacobian vector is pre-sized to keys.size(); fill in key order,
                    // which is the order of the non-constant variables in variables().
                    std::vector<gtsam::Matrix>& Hout = H->get();
                    size_t key_index = 0;
                    for (size_t i = 0; i < vars.size(); ++i) {
                        if (vars[i]->is_constant()) {
                            continue;
                        }
                        Hout[key_index++] = scratch[i];
                    }
                }

                return factor->compute_residual();
            };
        }

        template <typename ParamsT>
        void apply_common_params(ParamsT& params, const GtsamOptimizerSettings& settings)
        {
            params.setMaxIterations(settings.max_iterations);
            if (settings.verbose) {
                params.setVerbosity("ERROR");
            }
            if (settings.force_iterations) {
                params.setRelativeErrorTol(0.0);
                params.setAbsoluteErrorTol(0.0);
                params.setErrorTol(0.0);
            }
        }
    } // namespace

    void GtsamOptimizer::setup(std::shared_ptr<factorama::FactorGraph> graph_ptr,
                               const GtsamOptimizerSettings& settings)
    {
        graph_ = graph_ptr;
        settings_ = settings;
    }

    void GtsamOptimizer::optimize()
    {
        if (!graph_) {
            throw std::runtime_error("[GtsamOptimizer] No factor graph set.");
        }

        // 1. Build Values: one FactoramaManifold per non-constant variable, keyed by id().
        gtsam::Values values;
        for (const auto& var : graph_->get_all_variables()) {
            if (var->is_constant()) {
                continue;
            }
            values.insert(gtsam::Key(var->id()), FactoramaManifold(var->clone()));
        }

        // 2. Build the graph: one CustomFactor per Factorama factor. Factorama already whitens
        //    (weight baked into residual/Jacobian) -> Unit noise.
        gtsam_graph_ = gtsam::NonlinearFactorGraph();
        for (const auto& factor : graph_->get_all_factors()) {
            gtsam::KeyVector keys;
            for (auto *var : factor->variables()) {
                if (!var->is_constant()) {
                    keys.push_back(gtsam::Key(var->id()));
                }
            }
            if (keys.empty()) {
                continue;
            }
            auto noise = gtsam::noiseModel::Unit::Create(factor->residual_size());
            gtsam_graph_.emplace_shared<gtsam::CustomFactor>(noise, keys, make_error_function(factor.get()));
        }

        initial_error_ = gtsam_graph_.error(values);

        // 3. Run the selected optimizer.
        switch (settings_.method) {
        case GtsamMethod::GaussNewton: {
            gtsam::GaussNewtonParams params;
            apply_common_params(params, settings_);
            gtsam::GaussNewtonOptimizer optimizer(gtsam_graph_, values, params);
            if(settings_.force_iterations) {
                for(int iteration = 0; iteration < settings_.max_iterations; ++iteration) {
                    optimizer.iterate();
                }
                result_ = optimizer.values();
            } else {
                result_ = optimizer.optimize();
            }
            iterations_ = static_cast<int>(optimizer.iterations());
            break;
        }
        case GtsamMethod::LevenbergMarquardt: {
            gtsam::LevenbergMarquardtParams params;
            apply_common_params(params, settings_);
            gtsam::LevenbergMarquardtOptimizer optimizer(gtsam_graph_, values, params);
            if(settings_.force_iterations) {
                for(int iteration = 0; iteration < settings_.max_iterations; ++iteration) {
                    optimizer.iterate();
                }
                result_ = optimizer.values();
            } else {
                result_ = optimizer.optimize();
            }
            iterations_ = static_cast<int>(optimizer.iterations());
            break;
        }
        case GtsamMethod::Dogleg: {
            gtsam::DoglegParams params;
            apply_common_params(params, settings_);
            gtsam::DoglegOptimizer optimizer(gtsam_graph_, values, params);
            if(settings_.force_iterations) {
                for(int iteration = 0; iteration < settings_.max_iterations; ++iteration) {
                    optimizer.iterate();
                }
                result_ = optimizer.values();
            } else {
                result_ = optimizer.optimize();
            }
            iterations_ = static_cast<int>(optimizer.iterations());
            break;
        }
        }

        final_error_ = gtsam_graph_.error(result_);

        // 4. Write the solution back onto the user's Factorama variables.
        for (const auto& var : graph_->get_all_variables()) {
            if (var->is_constant()) {
                continue;
            }
            const auto& m = result_.atRef<FactoramaManifold>(gtsam::Key(var->id()));
            var->set_value_from_vector(m.var->value());
        }
    }

    Eigen::MatrixXd GtsamOptimizer::covariance(const factorama::Variable& variable) const
    {
        gtsam::Marginals marginals(gtsam_graph_, result_);
        return marginals.marginalCovariance(gtsam::Key(variable.id()));
    }
} // namespace factorama_gtsam
