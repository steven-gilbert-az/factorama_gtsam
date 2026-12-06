#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#include "benchmark/slam_factorama_problem.hpp"
#include "factorama/sparse_optimizer.hpp"

using namespace factorama_gtsam::bench;

namespace
{
    using Clock = std::chrono::steady_clock;

    struct Timing
    {
        double build_ms = std::numeric_limits<double>::infinity();
        double solve_ms = std::numeric_limits<double>::infinity();
        int iterations = 0;
        double initial_error = 0.0;
        double final_error = 0.0;
    };

    template <typename F>
    double TimeMs(F&& function)
    {
        const auto start = Clock::now();
        function();
        return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    }

    Timing RunVanilla(const SlamProblemData& data, int iterations, int repeats)
    {
        Timing timing;
        for(int repeat = 0; repeat < repeats; ++repeat) {
            SlamFactoramaProblem problem;
            timing.build_ms = std::min(timing.build_ms, TimeMs([&] {
                problem = BuildFactoramaSlam(data);
                problem.graph->finalize_structure();
            }));
            factorama::OptimizerSettings settings;
            settings.method = factorama::OptimizerMethod::LevenbergMarquardt;
            settings.max_num_iterations = iterations;
            settings.step_tolerance = 0.0;
            settings.residual_tolerance = 0.0;
            factorama::SparseOptimizer optimizer;
            optimizer.setup(problem.graph, settings);
            const double solve_ms = TimeMs([&] { optimizer.optimize(); });
            if(!optimizer.current_stats_.valid || !std::isfinite(optimizer.current_stats_.chi2)) {
                throw std::runtime_error("vanilla Factorama benchmark produced a non-finite error");
            }
            if(solve_ms < timing.solve_ms) {
                timing.solve_ms = solve_ms;
                timing.iterations = optimizer.current_stats_.current_iteration;
                timing.initial_error = optimizer.initial_stats_.chi2;
                timing.final_error = optimizer.current_stats_.chi2;
            }
        }
        return timing;
    }
} // namespace

int main(int argc, char *argv[])
{
    const bool csv = argc == 2 && std::string(argv[1]) == "--csv";
    constexpr int iterations = 10;
    constexpr int repeats = 10;

    for(const SlamProblemConfig& config : DefaultSlamProblems()) {
        const Timing timing = RunVanilla(GenerateSlamProblem(config), iterations, repeats);
        if(csv) {
            std::cout << config.name << ',' << std::setprecision(17) << timing.build_ms << ',' << timing.solve_ms
                      << ',' << timing.iterations << ',' << timing.initial_error << ',' << timing.final_error << '\n';
        } else {
            std::cout << config.name << ": build " << std::fixed << std::setprecision(3) << timing.build_ms
                      << "ms, solve " << timing.solve_ms << "ms\n";
        }
    }

    return 0;
}
