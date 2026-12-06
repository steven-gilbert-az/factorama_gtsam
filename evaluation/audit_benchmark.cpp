#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

#include "benchmark/problem_generator.hpp"
#include "benchmark/slam_factorama_problem.hpp"
#if defined(AUDIT_full) || defined(AUDIT_native)
#include <tbb/global_control.h>
#endif
#if defined(AUDIT_classic)
#include "factorama/sparse_optimizer.hpp"
#elif defined(AUDIT_native)
#include "benchmark/gtsam_native_problem.hpp"
#include "benchmark/gtsam_native_slam_problem.hpp"
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#else
#include "factorama_gtsam/gtsam_optimizer.hpp"
#endif

using namespace factorama_gtsam::bench;
using Clock = std::chrono::steady_clock;

template <typename Function>
double TimeMs(Function function) {
    const auto start = Clock::now();
    function();
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

template <typename Problem>
double FactoramaError(const Problem &problem) {
    double error = 0.0;
    for(const auto &factor : problem.factors) {
        error += 0.5 * factor->compute_residual().squaredNorm();
    }
    return error;
}

template <typename Data, typename Builder>
void Run(const Data &data, Builder builder, const std::string &name, bool linear,
         int max_iterations, bool force_iterations, const std::string &output_directory) {
    const std::string label = name + (force_iterations ? "_fixed" : "_converged");
    for(int repeat = -1; repeat < 7; ++repeat) {
        decltype(builder(data)) problem;
        const double build_ms = TimeMs([&] {
            problem = builder(data);
#if defined(AUDIT_classic)
            problem.graph->finalize_structure();
#endif
        });
        double solve_ms = 0.0;
        double initial_error = 0.0;
        double final_error = 0.0;
        int iterations = 0;
        std::ofstream state;
        if(repeat == 0) {
            state.open(output_directory + "/" + label + "_state.csv");
            state << std::setprecision(17);
        }
#if defined(AUDIT_native)
        initial_error = problem.graph.error(problem.values);
        gtsam::Values result;
        // Include optimizer construction and final result extraction for every backend.
        const auto optimize = [&](auto &optimizer) {
            if(force_iterations) {
                for(int i = 0; i < max_iterations; ++i) {
                    optimizer.iterate();
                }
                result = optimizer.values();
            } else {
                result = optimizer.optimize();
            }
            iterations = optimizer.iterations();
        };
        solve_ms = TimeMs([&] {
            if(linear) {
                gtsam::GaussNewtonParams settings;
                settings.setMaxIterations(max_iterations);
                gtsam::GaussNewtonOptimizer optimizer(problem.graph, problem.values, settings);
                optimize(optimizer);
            } else {
                gtsam::LevenbergMarquardtParams settings;
                settings.setMaxIterations(max_iterations);
                gtsam::LevenbergMarquardtOptimizer optimizer(problem.graph, problem.values, settings);
                optimize(optimizer);
            }
        });
        final_error = problem.graph.error(result);
        if(state.is_open()) {
            for(const auto &entry : result) {
                if(linear) {
                    state << entry.key << ',' << result.at<gtsam::Point3>(entry.key).transpose() << '\n';
                } else {
                    // Native SLAM has a different objective and anchor; keep costs only.
                    break;
                }
            }
        }
#else
        initial_error = FactoramaError(problem);
#if defined(AUDIT_classic)
        factorama::OptimizerSettings settings;
        settings.method = linear ? factorama::OptimizerMethod::GaussNewton : factorama::OptimizerMethod::LevenbergMarquardt;
        settings.max_num_iterations = max_iterations;
        if(force_iterations) {
            settings.step_tolerance = 0.0;
            settings.residual_tolerance = 0.0;
        }
        factorama::SparseOptimizer optimizer;
#else
        factorama_gtsam::GtsamOptimizerSettings settings;
        settings.method = linear ? factorama_gtsam::GtsamMethod::GaussNewton : factorama_gtsam::GtsamMethod::LevenbergMarquardt;
        settings.max_iterations = max_iterations;
        settings.force_iterations = force_iterations;
        factorama_gtsam::GtsamOptimizer optimizer;
#endif
        solve_ms = TimeMs([&] {
            optimizer.setup(problem.graph, settings);
            optimizer.optimize();
        });
#if defined(AUDIT_classic)
        iterations = optimizer.current_stats_.current_iteration;
        if(!optimizer.current_stats_.valid) {
            throw std::runtime_error("classic optimizer failed");
        }
#else
        iterations = optimizer.iterations();
#endif
        final_error = FactoramaError(problem);
        if(state.is_open()) {
            for(const auto &variable : problem.graph->get_all_variables()) {
                if(!variable->is_constant()) {
                    state << variable->id() << ',' << variable->value().transpose() << '\n';
                }
            }
        }
#endif
        if(!std::isfinite(final_error) || final_error > initial_error + 1e-8) {
            throw std::runtime_error("audit solve did not reduce the objective");
        }
        if(repeat >= 0) {
            std::cout << label << ',' << repeat << ',' << build_ms << ',' << solve_ms << ','
                      << iterations << ',' << initial_error << ',' << final_error << '\n';
        }
    }
}

int main(int argc, char **argv) {
    if(argc != 2) {
        throw std::runtime_error("pass an output directory for state snapshots");
    }
#if defined(AUDIT_full) || defined(AUDIT_native)
    std::unique_ptr<tbb::global_control> thread_limit;
    if(const char *threads = std::getenv("AUDIT_TBB_THREADS")) {
        thread_limit = std::make_unique<tbb::global_control>(
            tbb::global_control::max_allowed_parallelism, std::stoi(threads));
    }
#endif
    std::cout << std::setprecision(17);
    std::cout << "scenario,repeat,build_ms,solve_ms,iterations,initial_error,final_error\n";
    for(int size : {10, 100, 1000}) {
        ProblemConfig config;
        config.num_landmarks = size;
        config.num_factors = size * 2;
        config.seed = 42;
        const auto data = generate_problem(config);
#if defined(AUDIT_native)
        Run(data, build_gtsam_native, "linear_" + std::to_string(size), true, 1, true, argv[1]);
#else
        Run(data, build_factorama, "linear_" + std::to_string(size), true, 1, true, argv[1]);
#endif
    }
    for(const auto &config : DefaultSlamProblems()) {
        const auto data = GenerateSlamProblem(config);
#if defined(AUDIT_native)
        const auto builder = BuildGtsamNativeSlam;
#else
        const auto builder = BuildFactoramaSlam;
#endif
        Run(data, builder, "slam_" + config.name, false, 10, true, argv[1]);
        Run(data, builder, "slam_" + config.name, false, 100, false, argv[1]);
    }
}
