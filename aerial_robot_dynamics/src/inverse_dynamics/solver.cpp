#include "allocation.h"
namespace aerial_robot_dynamics
{
using namespace id;
namespace
{
void checkWeights(const VectorXd& weights, int size)
{
  if (weights.size() && (weights.size() != size || !weights.allFinite() || weights.minCoeff() <= 0.))
    throw std::invalid_argument("Expected a positive weight per component, size " + std::to_string(size));
}
}  // namespace
InverseDynamicsSolver::InverseDynamicsSolver(Robot& robot, InverseDynamicsOptions options)
  : robot_(robot), options_(std::move(options))
{
  if (!robot.getData() || !positive(options_.torque_weight) || !positive(options_.thrust_weight) ||
      !positive(options_.contact_weight) || !positive(options_.tolerance))
    throw std::invalid_argument("Invalid model or inverse dynamics settings");
  checkWeights(options_.torque_weights, robot.getModel()->nv - (robot.getIsFloatingBase() ? 6 : 0));
  checkWeights(options_.thrust_weights, robot.getRotorNum());
  if (options_.thrust_share &&
      (!robot.getIsFloatingBase() || !(*options_.thrust_share >= 0. && *options_.thrust_share <= 1.)))
    throw std::invalid_argument("thrust_share requires a floating base and a fraction in [0,1]");
  auto& direction = options_.thrust_share_direction;
  if (!direction.allFinite() || direction.isZero(0.))
    throw std::invalid_argument("thrust_share_direction must be finite and nonzero");
  direction.stableNormalize();
  indices(*robot.getModel(), options_.unlimited_torque_joints);
}
void InverseDynamicsSolver::addContact(const Contact& c)
{
  if (!robot_.getModel()->existFrame(c.frame) || !c.offset.allFinite() || !c.rotation.allFinite() ||
      !(c.rotation.transpose() * c.rotation).isIdentity(1.e-8) || c.rotation.determinant() < 0)
    throw std::invalid_argument("Invalid contact frame or placement: " + c.frame);
  checkWeights(c.wrench_weights, 6);
  if (!(c.min_force.array() <= c.max_force.array()).all() || c.min_force.z() < 0. ||
      (c.min_force.array() == INFINITY).any() || (c.max_force.array() == -INFINITY).any())
    throw std::invalid_argument("Invalid contact force bounds: " + c.frame);
  contactWrenchCone(c);
  contacts_.push_back(c);
}
void InverseDynamicsSolver::addExternalWrench(const ExternalWrench& w)
{
  if (!robot_.getModel()->existFrame(w.frame) || !w.offset.allFinite() || !w.force.allFinite() || !w.moment.allFinite())
    throw std::invalid_argument("Invalid external wrench: " + w.frame);
  external_wrenches_.push_back(w);
}
Result InverseDynamicsSolver::solveStatic(const VectorXd& q) const
{
  const VectorXd zero = VectorXd::Zero(robot_.getModel()->nv);
  return solve(q, zero, zero);
}
Result InverseDynamicsSolver::solve(const VectorXd& q, const VectorXd& v, const VectorXd& a) const
{
  validate(*robot_.getModel(), q, v, a);
  Allocation allocation(robot_, options_, contacts_, external_wrenches_, q, v, a);
  Result result;
  result.q = q;
  result.status = "infeasible_or_qp_failed";
  VectorXd x;
  if (allocation.qp.weights.size() && allocation.qp.minimize(x, options_.tolerance))
  {
    result.status = "solved";
    allocation.unpack(result, x, contacts_);
  }
  return result;
}
}  // namespace aerial_robot_dynamics
