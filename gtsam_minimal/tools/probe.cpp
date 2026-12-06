/**
 * @file  probe.cpp
 * @brief Exercises exactly the GTSAM surface the Factorama bridge uses.
 *
 * This drives which files the minimal subset contains, so it must *use* the API,
 * not merely include it. An earlier version only included headers and was
 * syntax-checked; because C++ does not instantiate a template until something
 * uses it, that silently approved deleting the -inl.h / -inst.h files holding
 * the template bodies. Everything here is therefore instantiated and linked.
 *
 * Mirrors factorama_gtsam::GtsamOptimizer: a dynamically-sized custom manifold
 * held in Values, CustomFactor with Unit noise, all three optimizers, and
 * Marginals for covariance.
 */

#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/CustomFactor.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/DoglegOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/linear/NoiseModel.h>

namespace probe
{
    /// Stand-in for factorama_gtsam::FactoramaManifold: a dynamically-sized
    /// vector-space value, which is the shape the bridge stores in Values.
    struct DynamicManifold
    {
        Eigen::VectorXd value;

        enum
        {
            dimension = Eigen::Dynamic
        };

        DynamicManifold() = default;

        explicit DynamicManifold(Eigen::VectorXd v)
            : value(std::move(v))
        {
        }

        size_t dim() const { return static_cast<size_t>(value.size()); }

        DynamicManifold retract(const Eigen::VectorXd& delta) const
        {
            return DynamicManifold(value + delta);
        }

        Eigen::VectorXd localCoordinates(const DynamicManifold& other) const
        {
            return other.value - value;
        }

        void print(const std::string& s = "") const
        {
            std::cout << s << "DynamicManifold[" << value.transpose() << "]\n";
        }

        bool equals(const DynamicManifold& other, double tol = 1e-9) const
        {
            if (value.size() != other.value.size()) {
                return false;
            }
            return (value - other.value).cwiseAbs().maxCoeff() < tol;
        }
    };
} // namespace probe

namespace gtsam
{
    template <>
    struct traits<probe::DynamicManifold>
        : public internal::Manifold<probe::DynamicManifold>
    {
    };

    template <>
    struct traits<const probe::DynamicManifold>
        : public internal::Manifold<probe::DynamicManifold>
    {
    };
} // namespace gtsam

namespace
{
    constexpr int VARIABLE_COUNT = 4;
    constexpr int VARIABLE_SIZE = 3;

    /// Pull a variable out of the linearization point, exactly as the bridge does
    /// via atRef, so Values' template machinery is genuinely instantiated.
    gtsam::Vector residual_for(const gtsam::Values& x, gtsam::Key key,
                               const Eigen::VectorXd& target,
                               gtsam::OptionalJacobianVector H)
    {
        const auto& m = x.atRef<probe::DynamicManifold>(key);
        if (H) {
            H->get()[0] = Eigen::MatrixXd::Identity(VARIABLE_SIZE, VARIABLE_SIZE);
        }
        return m.value - target;
    }

    gtsam::Values build_values()
    {
        gtsam::Values values;
        for (int i = 0; i < VARIABLE_COUNT; ++i) {
            values.insert(gtsam::Key(i),
                          probe::DynamicManifold(Eigen::VectorXd::Zero(VARIABLE_SIZE)));
        }
        return values;
    }

    gtsam::NonlinearFactorGraph build_graph()
    {
        gtsam::NonlinearFactorGraph graph;
        for (int i = 0; i < VARIABLE_COUNT; ++i) {
            const Eigen::VectorXd target = Eigen::VectorXd::Constant(VARIABLE_SIZE, i + 1);
            gtsam::KeyVector keys{gtsam::Key(i)};
            auto noise = gtsam::noiseModel::Unit::Create(VARIABLE_SIZE);
            graph.emplace_shared<gtsam::CustomFactor>(
                noise, keys,
                [target](const gtsam::CustomFactor&, const gtsam::Values& x,
                         gtsam::OptionalJacobianVector H) -> gtsam::Vector {
                    return residual_for(x, gtsam::Key(0), target, H);
                });
        }
        return graph;
    }
} // namespace

int main()
{
    const gtsam::NonlinearFactorGraph graph = build_graph();
    const gtsam::Values initial = build_values();

    double total = graph.error(initial);

    {
        gtsam::GaussNewtonParams params;
        params.setMaxIterations(5);
        gtsam::GaussNewtonOptimizer optimizer(graph, initial, params);
        gtsam::Values result = optimizer.optimize();
        total += graph.error(result) + static_cast<double>(optimizer.iterations());
    }
    {
        gtsam::LevenbergMarquardtParams params;
        params.setMaxIterations(5);
        gtsam::LevenbergMarquardtOptimizer optimizer(graph, initial, params);
        gtsam::Values result = optimizer.optimize();
        total += graph.error(result) + static_cast<double>(optimizer.iterations());

        gtsam::Marginals marginals(graph, result);
        total += marginals.marginalCovariance(gtsam::Key(0)).trace();
    }
    {
        gtsam::DoglegParams params;
        params.setMaxIterations(5);
        gtsam::DoglegOptimizer optimizer(graph, initial, params);
        gtsam::Values result = optimizer.optimize();
        total += graph.error(result) + static_cast<double>(optimizer.iterations());
    }

    std::cout << "probe ok, total=" << total << "\n";
    return 0;
}
