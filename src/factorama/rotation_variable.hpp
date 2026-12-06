#pragma once

#include "factorama/base_types.hpp"
#include "factorama/random_utils.hpp"
#include <Eigen/Dense>
#include <iostream>

namespace factorama
{

    /**
     * @brief Rotation-only variable for extrinsic calibration
     */
    class RotationVariable : public Variable
    {
    public:
        RotationVariable(int id, const Eigen::Matrix3d& dcm_AB)
            : dcm_AB_(dcm_AB)
        {
            id_ = id;
            value_ = LogMapSO3(dcm_AB_);
        }

        int size() const override { return 3; }

        VariableType::VariableTypeEnum type() const override { return VariableType::extrinsic_rotation; }

        const Eigen::VectorXd& value() const override { return value_; }

        void set_value_from_vector(const Eigen::VectorXd& x) override
        {
            value_ = x;
            dcm_AB_ = ExpMapSO3(x);
        }

        void apply_increment(const Eigen::VectorXd& dx) override
        {
            dcm_AB_ = ExpMapSO3(dx) * dcm_AB_;
            value_ = LogMapSO3(dcm_AB_);
        }

        Eigen::Matrix3d& dcm_AB() { return dcm_AB_; }

        void print() const override
        {
            std::cout << "RotationVariable ID " << id_ << std::endl;
            std::cout << dcm_AB_ << std::endl;
        }

        const Eigen::Matrix3d& rotation() const { return dcm_AB_; }

        std::shared_ptr<Variable> clone() const override { return std::make_shared<RotationVariable>(*this); }

    private:
        Eigen::VectorXd value_;
        Eigen::Matrix3d dcm_AB_;
    };
} // namespace factorama
