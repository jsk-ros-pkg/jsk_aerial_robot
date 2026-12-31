#pragma once
#include <aerial_robot_dynamics/inverse_dynamics/solver.h>
namespace aerial_robot_dynamics
{
struct GimbalOptions
{
  std::vector<std::string> joints;  // explicit scalar joints, in result order
  int max_iterations = 60;
  double trust_radius = 0.2;  // radians per SQP step
  double step_tolerance = 1.e-6;
  double relative_cost_tolerance = 1.e-6;
  double step_weight = 0.01;
};

class GimbalInverseDynamicsSolver : public InverseDynamicsSolver
{
public:
  GimbalInverseDynamicsSolver(PinocchioRobotModel& robot, GimbalOptions gimbals, InverseDynamicsOptions options = {});
  InverseDynamicsResult solve(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                              const Eigen::VectorXd& a) const override;

private:
  GimbalOptions gimbals_;
};
}  // namespace aerial_robot_dynamics
