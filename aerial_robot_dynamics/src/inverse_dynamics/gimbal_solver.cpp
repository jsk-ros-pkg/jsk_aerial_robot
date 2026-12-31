#include <aerial_robot_dynamics/inverse_dynamics/gimbal_solver.h>
#include "gimbal_linearization.h"
namespace aerial_robot_dynamics
{
using namespace id;
namespace id
{
// Add angle increments to the same bounded allocation problem. At fixed v,a
// d(RNEA - B f)/dq includes moving rotor axes, lever arms and link inertia.
// Contact frames are required to be independent of the selected joints.
Problem linearizeGimbals(Robot& robot, const Allocation& allocation, const VectorXd& q, const VectorXd& v,
                         const VectorXd& a, const VectorXd& thrust, const std::vector<Joint>& joints,
                         const GimbalOptions& opt, double radius)
{
  const auto& p = allocation.qp;
  const int n = p.A.cols(), k = joints.size(), r = p.C.rows();
  auto& m = *robot.getModel();
  auto& data = *robot.getData();
  auto forces = robot.computeFExtByThrust(thrust);
  MatrixXd correction;
  if (!allocation.loads.empty())
  {
    correction = MatrixXd::Zero(m.nv, m.nv);
    addLoads(m, data, q, allocation.loads, forces, &correction);
  }
  VectorXd projected_thrust_derivative;
  if (allocation.share)
    projected_thrust_derivative =
        robot.computeTauExtByThrustQDerivativeRnea(q, thrust).topRows(3).transpose() * allocation.share_axis;
  pinocchio::computeRNEADerivatives(m, data, q, v, a, forces);
  if (correction.size())
    data.dtau_dq += correction;
  Problem step = p;
  step.A.conservativeResize(p.A.rows(), n + k);
  step.weights.conservativeResize(n + k);
  step.weights.tail(k).setConstant(opt.step_weight);
  step.C = MatrixXd::Zero(r + k, n + k);
  step.C.topLeftCorner(r, n) = p.C;
  step.C.bottomRightCorner(k, k).setIdentity();
  step.lower.conservativeResize(r + k);
  step.upper.conservativeResize(r + k);
  for (int i = 0; i < k; ++i)
  {
    const auto& joint = m.joints[joints[i]];
    const int j = joint.idx_q();
    step.A.col(n + i).head(m.nv) = -data.dtau_dq.col(joint.idx_v());
    if (allocation.share)
    {
      // Project d(B f - beta load) = beta d(B f - load) + (1-beta) d(B f).
      const double beta = *allocation.share;
      step.A(m.nv, n + i) = beta * allocation.share_axis.dot(step.A.col(n + i).head<3>()) +
                            (1. - beta) * projected_thrust_derivative[joint.idx_v()];
    }
    step.lower[r + i] = std::max(-radius, m.lowerPositionLimit[j] - q[j]);
    step.upper[r + i] = std::min(radius, m.upperPositionLimit[j] - q[j]);
  }
  return step;
}
void validateGimbals(const Model& m, const VectorXd& seed, const std::vector<Joint>& joints,
                     const std::vector<Contact>& contacts)
{
  for (auto j : joints)
  {
    const int iq = m.joints[j].idx_q();
    if (seed[iq] < m.lowerPositionLimit[iq] || seed[iq] > m.upperPositionLimit[iq])
      throw std::invalid_argument("Gimbal seed outside limits");
    for (const auto& c : contacts)
      for (auto parent = m.frames[m.getFrameId(c.frame)].parentJoint; parent; parent = m.parents[parent])
        if (parent == j)
          throw std::invalid_argument("Optimized joint moves a contact frame: " + c.frame);
  }
}
}  // namespace id
GimbalInverseDynamicsSolver::GimbalInverseDynamicsSolver(Robot& robot, GimbalOptions gimbals,
                                                         InverseDynamicsOptions options)
  : InverseDynamicsSolver(robot, std::move(options)), gimbals_(std::move(gimbals))
{
  const auto& m = *robot.getModel();
  if (gimbals_.joints.empty() || gimbals_.max_iterations < 1 || !positive(gimbals_.trust_radius) ||
      !positive(gimbals_.relative_cost_tolerance) || !positive(gimbals_.step_weight) ||
      !positive(gimbals_.step_tolerance))
    throw std::invalid_argument("Invalid gimbal settings");
  for (auto j : indices(m, gimbals_.joints))
    if (m.joints[j].nq() != 1)
      throw std::invalid_argument("Expected bounded scalar gimbal");
}
Result GimbalInverseDynamicsSolver::solve(const VectorXd& seed, const VectorXd& v, const VectorXd& a) const
{
  auto& m = *robot_.getModel();
  validate(m, seed, v, a);
  const auto& opt = gimbals_;
  const auto joints = indices(m, opt.joints);
  const int k = joints.size();
  validateGimbals(m, seed, joints, contacts_);
  Result result;
  result.q = seed;
  auto& q = result.q;
  Allocation allocation(robot_, options_, contacts_, external_wrenches_, q, v, a);
  auto& p = allocation.qp;
  const double tol = options_.tolerance;
  VectorXd x;
  result.status = "infeasible_or_qp_failed";
  if (!p.weights.size())
    return result;
  bool exact = p.minimize(x, tol);
  if (!exact && !p.minimize(x, tol, true))
    return result;
  result.status = "iteration_limit";
  double radius = opt.trust_radius;
  for (int iter = 0; iter < opt.max_iterations; ++iter)
  {
    ++result.iterations;
    const Problem step = linearizeGimbals(robot_, allocation, q, v, a,
                                          x.segment(allocation.actuators, allocation.rotors), joints, opt, radius);
    VectorXd y;
    if (!step.minimize(y, tol) && (exact || !step.minimize(y, tol, true)))
    {
      result.status = "step_failed";
      break;
    }
    if (exact && y.tail(k).lpNorm<Eigen::Infinity>() < opt.step_tolerance)
    {
      result.status = "stationary";
      break;
    }
    // Use the predicted reduction in allocation cost (excluding step
    // regularization) to distinguish a poor linearization from a small gain.
    const double predicted = exact ? objective(p, x) - objective(p, y.head(x.size())) : 0.;
    if (exact && predicted >= 0. && predicted <= opt.relative_cost_tolerance * std::max(1., objective(p, x)))
    {
      result.status = "cost_tolerance";
      break;
    }
    VectorXd trial = q;
    for (int i = 0; i < k; ++i)
    {
      const int j = m.joints[joints[i]].idx_q();
      trial[j] = std::clamp(q[j] + y[x.size() + i], m.lowerPositionLimit[j], m.upperPositionLimit[j]);
    }
    Problem next = p;
    allocation.update(next, robot_, trial, v, a);
    VectorXd candidate;
    const bool feasible = next.minimize(candidate, tol);
    const bool improve = feasible ? (!exact || objective(next, candidate) < objective(p, x)) :
                                    (!exact && next.minimize(candidate, tol, true) &&
                                     (next.A * candidate - next.b).squaredNorm() < (p.A * x - p.b).squaredNorm());
    if (improve)
    {
      const double ratio = exact && predicted > 0. ? (objective(p, x) - objective(next, candidate)) / predicted : 1.;
      if (ratio < 0.25)
        radius = std::max(opt.step_tolerance, radius * .5);
      else if (ratio > 0.75)
        radius = std::min(opt.trust_radius, 2. * radius);
      q = trial;
      x = candidate;
      p = std::move(next);
      exact = feasible;
    }
    else if ((radius *= .5) < opt.step_tolerance)
    {
      result.status = "trust_region_limit";
      break;
    }
  }
  if (!exact)
  {
    result.status = "infeasible_or_qp_failed";
    return result;
  }
  allocation.unpack(result, x, contacts_);
  result.gimbal_angles.resize(k);
  for (int i = 0; i < k; ++i)
    result.gimbal_angles[i] = q[m.joints[joints[i]].idx_q()];
  return result;
}
}  // namespace aerial_robot_dynamics
