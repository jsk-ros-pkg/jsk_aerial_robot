#pragma once
#include <Eigen/Core>
namespace aerial_robot_dynamics::id
{
using Eigen::MatrixXd;
using Eigen::VectorXd;
struct Problem
{
  MatrixXd A, C;
  VectorXd b, weights, lower, upper;
  // Phase I minimizes the balance error for an infeasible gimbal seed.
  bool minimize(VectorXd& x, double tolerance, bool phase_one = false) const;
};
}  // namespace aerial_robot_dynamics::id
