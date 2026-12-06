#pragma once
#include <memory>
#include <string>
#include <iostream>
#include <Eigen/Core>

#include <gtsam/base/Manifold.h>
#include <gtsam/base/Testable.h>

#include "factorama/base_types.hpp"

namespace factorama_gtsam
{
    /**
     * @brief A generic GTSAM manifold value that wraps one Factorama Variable.
     *
     * This is the entire "Option A" bridge on the value side: GTSAM's optimizer only ever
     * touches a value through the manifold concept (dimension / retract / localCoordinates).
     * We satisfy that concept by delegating to the Factorama Variable's own contract:
     *   - dim()             -> Variable::size()
     *   - retract(delta)    -> Variable::clone() + Variable::apply_increment(delta)
     *   - localCoordinates  -> ambient difference (exact for linear variables)
     *
     * Consequences:
     *   - No GTSAM-native geometry types (Pose3, Point3, ...) appear anywhere in Factorama.
     *   - GTSAM sees a single homogeneous value type; the pose-vs-landmark manifold behavior
     *     rides dynamically inside the wrapped Variable pointer.
     *   - Retract must be a pure function (GTSAM relies on immutability for step rejection /
     *     rollback), while Factorama's apply_increment mutates in place -- hence clone-then-increment.
     *
     * @note localCoordinates() is the ambient difference, which is exact for linear variables
     *       (Landmark, Generic). A manifold-correct inverse retract for rotations/poses is
     *       deferred until we bridge PoseVariable; the linear benchmark does not exercise it.
     */
    struct FactoramaManifold
    {
        std::shared_ptr<factorama::Variable> var;

        // GTSAM's manifold machinery requires a dynamically-sized tangent space here.
        enum
        {
            dimension = Eigen::Dynamic
        };

        FactoramaManifold() = default;

        explicit FactoramaManifold(std::shared_ptr<factorama::Variable> v)
            : var(std::move(v))
        {
        }

        /// Tangent-space dimension (used by GTSAM for dynamic manifolds).
        size_t dim() const { return static_cast<size_t>(var->size()); }

        /// Retract: value (+) delta on the manifold. Pure -- clones, then increments the clone.
        FactoramaManifold retract(const Eigen::VectorXd& delta) const
        {
            auto incremented = var->clone();
            incremented->apply_increment(delta);
            return FactoramaManifold(incremented);
        }

        /// Inverse retract. Ambient difference -- exact for linear variables (see class note).
        Eigen::VectorXd localCoordinates(const FactoramaManifold& other) const
        {
            return other.var->value() - var->value();
        }

        void print(const std::string& s = "") const
        {
            std::cout << s << "FactoramaManifold(id=" << var->id() << ") value=[" << var->value().transpose() << "]"
                      << std::endl;
        }

        bool equals(const FactoramaManifold& other, double tol = 1e-9) const
        {
            if (var->size() != other.var->size()) {
                return false;
            }
            return (var->value() - other.var->value()).cwiseAbs().maxCoeff() < tol;
        }
    };
} // namespace factorama_gtsam

namespace gtsam
{
    /// Pull in the standard manifold + Testable trait implementations, which forward to the
    /// FactoramaManifold member methods above (dim / retract / localCoordinates / print / equals).
    template <>
    struct traits<factorama_gtsam::FactoramaManifold>
        : public internal::Manifold<factorama_gtsam::FactoramaManifold>
    {
    };

    template <>
    struct traits<const factorama_gtsam::FactoramaManifold>
        : public internal::Manifold<factorama_gtsam::FactoramaManifold>
    {
    };
} // namespace gtsam
