#pragma once
#include <memory>
#include <vector>
#include "factorama/base_types.hpp"

namespace factorama
{
    /**
     * @brief Container of variables and factors.
     *
     * With the GTSAM backend the graph is just a bag of variables and factors; the optimizer
     * reads them directly. No structure finalization or Jacobian assembly lives here.
     */
    class FactorGraph
    {
    public:
        void add_variable(const std::shared_ptr<Variable>& variable) { variables_.push_back(variable); }
        void add_factor(const std::shared_ptr<Factor>& factor) { factors_.push_back(factor); }

        const std::vector<std::shared_ptr<Variable>>& get_all_variables() const { return variables_; }
        const std::vector<std::shared_ptr<Factor>>& get_all_factors() const { return factors_; }

    private:
        std::vector<std::shared_ptr<Variable>> variables_;
        std::vector<std::shared_ptr<Factor>> factors_;
    };
} // namespace factorama
