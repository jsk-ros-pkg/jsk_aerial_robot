#pragma once
#include "allocation.h"
#include <aerial_robot_dynamics/inverse_dynamics/gimbal_solver.h>

namespace aerial_robot_dynamics::id
{
Problem linearizeGimbals(Robot&, const Allocation&, const VectorXd& q, const VectorXd& v, const VectorXd& a,
                         const VectorXd& thrust, const std::vector<Joint>& joints, const GimbalOptions&, double radius);
void validateGimbals(const Model&, const VectorXd& q, const std::vector<Joint>&, const std::vector<Contact>&);
}  // namespace aerial_robot_dynamics::id
