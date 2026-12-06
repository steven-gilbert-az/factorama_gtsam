#pragma once
#include <memory>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include "factorama/factor_graph.hpp"

namespace factorama_gtsam
{
    /// Which GTSAM backend to run. All three are drop-in via the same setup()/optimize() API.
    enum class GtsamMethod
    {
        GaussNewton,
        LevenbergMarquardt,
        Dogleg
    };

    /**
     * @brief Settings for the GTSAM-backed optimizer.
     *
     * Mirrors the spirit of factorama::OptimizerSettings, but only the knobs the bridge needs.
     */
    struct GtsamOptimizerSettings
    {
        GtsamMethod method = GtsamMethod::LevenbergMarquardt;

        /// Maximum iterations. With force_iterations = true this is also the *exact* count.
        int max_iterations = 100;

        /// If true, disable all early-stopping tolerances so the optimizer runs the full
        /// max_iterations (useful for apples-to-apples benchmarking).
        bool force_iterations = false;

        bool verbose = false;
    };

    /**
     * @brief Drives a Factorama FactorGraph with a GTSAM nonlinear optimizer (Option A bridge).
     *
     * The GTSAM NonlinearFactorGraph + Values are built, run, and discarded entirely inside
     * optimize(); the results are written back onto the Factorama variables. Users never see a
     * gtsam::Values -- they build a FactorGraph and read the answer off their variables, exactly
     * as with factorama::SparseOptimizer.
     *
     * @code
     * GtsamOptimizer opt;
     * opt.setup(graph_ptr, settings);
     * opt.optimize();               // Factorama variables now hold the solution
     * @endcode
     */
    class GtsamOptimizer
    {
    public:
        GtsamOptimizer() = default;

        void setup(std::shared_ptr<factorama::FactorGraph> graph_ptr, const GtsamOptimizerSettings& settings);

        /// Build the GTSAM problem, optimize, and write results back into the Factorama variables.
        void optimize();

        /// Marginal covariance of a (non-constant) variable at the solution. Call after optimize().
        Eigen::MatrixXd covariance(const factorama::Variable& variable) const;

        double initial_error() const { return initial_error_; }
        double final_error() const { return final_error_; }
        int iterations() const { return iterations_; }

    private:
        std::shared_ptr<factorama::FactorGraph> graph_;
        GtsamOptimizerSettings settings_;

        gtsam::NonlinearFactorGraph gtsam_graph_;
        gtsam::Values result_;

        double initial_error_ = -1.0;
        double final_error_ = -1.0;
        int iterations_ = 0;
    };
} // namespace factorama_gtsam
