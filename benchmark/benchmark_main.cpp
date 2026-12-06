#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>

#include "benchmark/gtsam_native_slam_problem.hpp"
#include "benchmark/slam_factorama_problem.hpp"
#include "factorama_gtsam/gtsam_optimizer.hpp"

using namespace factorama_gtsam;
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

    Timing RunGtsamNative(const SlamProblemData& data, int iterations, int repeats)
    {
        Timing timing;
        for(int repeat = 0; repeat < repeats; ++repeat) {
            GtsamNativeSlamProblem problem;
            timing.build_ms = std::min(timing.build_ms, TimeMs([&] { problem = BuildGtsamNativeSlam(data); }));

            gtsam::LevenbergMarquardtParams params;
            params.setMaxIterations(iterations);
            const double initial_error = problem.graph.error(problem.values);
            gtsam::LevenbergMarquardtOptimizer optimizer(problem.graph, problem.values, params);
            gtsam::Values result;
            double solve_ms;
            try {
                solve_ms = TimeMs([&] {
                    for(int iteration = 0; iteration < iterations; ++iteration) {
                        optimizer.iterate();
                    }
                    result = optimizer.values();
                });
            } catch(const std::exception& error) {
                throw std::runtime_error("native GTSAM benchmark failed: " + std::string(error.what()));
            }
            if(!std::isfinite(problem.graph.error(result))) {
                throw std::runtime_error("native GTSAM benchmark produced a non-finite error");
            }
            if(!GtsamNativeResultHasPositiveDepth(data, result)) {
                throw std::runtime_error("native GTSAM benchmark produced a landmark behind a camera");
            }
            if(solve_ms < timing.solve_ms) {
                timing.solve_ms = solve_ms;
                timing.iterations = static_cast<int>(optimizer.iterations());
                timing.initial_error = initial_error;
                timing.final_error = problem.graph.error(result);
            }
        }
        return timing;
    }

    Timing RunBridge(const SlamProblemData& data, int iterations, int repeats)
    {
        Timing timing;
        for(int repeat = 0; repeat < repeats; ++repeat) {
            SlamFactoramaProblem problem;
            timing.build_ms = std::min(timing.build_ms, TimeMs([&] { problem = BuildFactoramaSlam(data); }));

            GtsamOptimizerSettings settings;
            settings.method = GtsamMethod::LevenbergMarquardt;
            settings.max_iterations = iterations;
            settings.force_iterations = true;
            GtsamOptimizer optimizer;
            optimizer.setup(problem.graph, settings);
            double solve_ms;
            try {
                solve_ms = TimeMs([&] { optimizer.optimize(); });
            } catch(const std::exception& error) {
                throw std::runtime_error("Factorama bridge benchmark failed: " + std::string(error.what()));
            }
            if(!std::isfinite(optimizer.final_error())) {
                throw std::runtime_error("Factorama bridge benchmark produced a non-finite error");
            }
            if(solve_ms < timing.solve_ms) {
                timing.solve_ms = solve_ms;
                timing.iterations = optimizer.iterations();
                timing.initial_error = optimizer.initial_error();
                timing.final_error = optimizer.final_error();
            }
        }
        return timing;
    }

    std::unordered_map<std::string, Timing> RunVanillaBenchmark()
    {
        std::unordered_map<std::string, Timing> timings;
        const std::string command = std::string(VANILLA_BENCHMARK_PATH) + " --csv";
        FILE *pipe = popen(command.c_str(), "r");
        if(pipe == nullptr) {
            throw std::runtime_error("could not run vanilla Factorama benchmark");
        }

        std::array<char, 256> buffer{};
        while(fgets(buffer.data(), static_cast<int>(buffer.size()), pipe) != nullptr) {
            std::istringstream row(buffer.data());
            std::string name;
            std::string build_ms;
            std::string solve_ms;
            std::string iterations;
            std::string initial_error;
            std::string final_error;
            if(!std::getline(row, name, ',') || !std::getline(row, build_ms, ',') || !std::getline(row, solve_ms, ',') ||
               !std::getline(row, iterations, ',') || !std::getline(row, initial_error, ',') ||
               !std::getline(row, final_error)) {
                pclose(pipe);
                throw std::runtime_error("could not parse vanilla Factorama benchmark output");
            }
            timings.emplace(name, Timing{std::stod(build_ms), std::stod(solve_ms), std::stoi(iterations),
                                         std::stod(initial_error), std::stod(final_error)});
        }

        if(pclose(pipe) != 0) {
            throw std::runtime_error("vanilla Factorama benchmark failed");
        }
        return timings;
    }

    void PrintHeader()
    {
        std::cout << std::left << std::setw(10) << "scenario" << std::setw(10) << "poses" << std::setw(12)
                  << "landmarks" << std::setw(14) << "observations" << std::right << std::setw(20)
                  << "vanilla Factorama" << std::setw(22) << "Factorama + GTSAM" << std::setw(16) << "GTSAM" << '\n';
        std::cout << std::string(94, '-') << '\n';
    }

    void PrintProblemDetails(const SlamProblemConfig& config)
    {
        const int observations = config.num_landmarks * config.observations_per_landmark;
        const int active_dof = 6 * (config.num_poses - 1) + 3 * config.num_landmarks;
        const int factorama_factors = 2 * (config.num_poses - 1) + observations;
        const int factorama_residuals = 6 * (config.num_poses - 1) + 3 * observations;
        const int gtsam_factors = 1 + (config.num_poses - 1) + observations;
        const int gtsam_residuals = 6 * config.num_poses + 2 * observations;
        std::cout << std::left << std::setw(10) << config.name << std::right << std::setw(8) << active_dof << std::setw(12)
                  << config.num_poses - 1 << std::setw(13) << factorama_factors << std::setw(15) << factorama_residuals
                  << std::setw(13) << gtsam_factors << std::setw(15) << gtsam_residuals << '\n';
    }

    void PrintRow(const SlamProblemConfig& config, const Timing& vanilla, const Timing& bridge, const Timing& native,
                  bool include_build)
    {
        const double vanilla_ms = include_build ? vanilla.build_ms + vanilla.solve_ms : vanilla.solve_ms;
        const double bridge_ms = include_build ? bridge.build_ms + bridge.solve_ms : bridge.solve_ms;
        const double native_ms = include_build ? native.build_ms + native.solve_ms : native.solve_ms;
        std::cout << std::left << std::setw(10) << config.name << std::setw(10) << config.num_poses << std::setw(12)
                  << config.num_landmarks << std::setw(14) << config.num_landmarks * config.observations_per_landmark
                  << std::right << std::fixed << std::setprecision(3) << std::setw(18) << vanilla_ms << "ms"
                  << std::setw(20) << bridge_ms << "ms" << std::setw(14) << native_ms << "ms\n";
    }

    void PrintWorkRow(const SlamProblemConfig& config, const Timing& vanilla, const Timing& bridge, const Timing& native)
    {
        const auto ratio = [](const Timing& timing) {
            return timing.final_error / timing.initial_error;
        };
        std::cout << std::left << std::setw(10) << config.name << std::right << std::setw(10) << vanilla.iterations
                  << std::setw(14) << std::scientific << std::setprecision(2) << ratio(vanilla) << std::fixed
                  << std::setw(10) << bridge.iterations << std::setw(14) << std::scientific << std::setprecision(2)
                  << ratio(bridge) << std::fixed << std::setw(10) << native.iterations << std::setw(14)
                  << std::scientific << std::setprecision(2) << ratio(native) << std::fixed << '\n';
    }
} // namespace

int main()
{
    constexpr int iterations = 10;
    constexpr int repeats = 10;
    const std::vector<SlamProblemConfig> configs = DefaultSlamProblems();
    const std::unordered_map<std::string, Timing> vanilla = RunVanillaBenchmark();

    std::cout << "SLAM-like Levenberg-Marquardt benchmark: exactly " << iterations << " iterations, min of " << repeats
              << " runs. Pose 0 is fixed; consecutive poses have position and orientation between factors.\n";
    std::cout << "Factorama columns use 3D unit-bearing residuals. Native GTSAM uses 2D calibrated camera-frame "
              << "projection residuals, so its factors have lower residual dimensionality.\n\n";

    std::cout << "Problem sizes (pose 0 fixed; Factorama splits each between constraint into position and orientation factors):\n";
    std::cout << std::left << std::setw(10) << "scenario" << std::right << std::setw(8) << "DoF" << std::setw(12)
              << "between" << std::setw(13) << "Factorama f" << std::setw(15) << "Factorama r" << std::setw(13)
              << "GTSAM f" << std::setw(15) << "GTSAM r" << '\n';
    std::cout << std::string(86, '-') << '\n';
    for(const SlamProblemConfig& config : configs) {
        PrintProblemDetails(config);
    }

    std::cout << "Table 1: SOLVE only (bridge includes Factorama-to-GTSAM translation)\n";
    PrintHeader();
    for(const SlamProblemConfig& config : configs) {
        const auto vanilla_timing = vanilla.find(config.name);
        if(vanilla_timing == vanilla.end()) {
            throw std::runtime_error("vanilla Factorama benchmark omitted a scenario");
        }
        const SlamProblemData data = GenerateSlamProblem(config);
        PrintRow(config, vanilla_timing->second, RunBridge(data, iterations, repeats),
                 RunGtsamNative(data, iterations, repeats), false);
    }

    std::cout << "\nTable 2: BUILD + SOLVE\n";
    PrintHeader();
    for(const SlamProblemConfig& config : configs) {
        const auto vanilla_timing = vanilla.find(config.name);
        const SlamProblemData data = GenerateSlamProblem(config);
        PrintRow(config, vanilla_timing->second, RunBridge(data, iterations, repeats),
                 RunGtsamNative(data, iterations, repeats), true);
    }

    std::cout << "\nTable 3: WORK IN THE FASTEST SOLVE RUN (accepted LM updates and final/initial objective ratio)\n";
    std::cout << std::left << std::setw(10) << "scenario" << std::right << std::setw(10) << "vanilla ok" << std::setw(14)
              << "vanilla ratio" << std::setw(10) << "bridge ok" << std::setw(14) << "bridge ratio" << std::setw(10)
              << "GTSAM ok" << std::setw(14) << "GTSAM ratio" << '\n';
    std::cout << std::string(82, '-') << '\n';
    for(const SlamProblemConfig& config : configs) {
        const auto vanilla_timing = vanilla.find(config.name);
        const SlamProblemData data = GenerateSlamProblem(config);
        PrintWorkRow(config, vanilla_timing->second, RunBridge(data, iterations, repeats),
                     RunGtsamNative(data, iterations, repeats));
    }

    return 0;
}
