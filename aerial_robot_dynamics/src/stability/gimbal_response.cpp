#include <aerial_robot_dynamics/stability/wrench_margin.h>
#include "../inverse_dynamics/gimbal_linearization.h"
#include "margin_lp.h"

namespace aerial_robot_dynamics
{
using namespace id;
WrenchMarginResult WrenchMarginEvaluator::evaluateResponse(const VectorXd& q, const MotionCheck& check,
                                                           std::optional<double> threshold) const
{
  const auto& model = *robot_.getModel();
  const auto joints = indices(model, margin_.gimbal_joints);
  validateGimbals(model, q, joints, contacts_);
  const int k = joints.size(), count = margin_.vertices.rows();
  const double tol = options_.tolerance;
  const VectorXd zero = VectorXd::Zero(model.nv);
  VectorXd lo(k), hi(k);
  for (int i = 0; i < k; ++i)
  {
    const auto& joint = model.joints[joints[i]];
    const int j = joint.idx_q();
    const double radius = std::min(margin_.angle_cap, margin_.response_time * model.velocityLimit[joint.idx_v()]);
    lo[i] = std::max(-radius, model.lowerPositionLimit[j] - q[j]);
    hi[i] = std::min(radius, model.upperPositionLimit[j] - q[j]);
  }
  Allocation nominal(robot_, options_, contacts_, external_wrenches_, q, zero, zero);
  const MatrixXd directions = disturbanceMap(q);
  const int actuators = nominal.actuators, rotors = nominal.rotors;
  // Require a real zero-disturbance allocation at the seed. A nonzero
  // angle increment in the LP's nominal block cannot rescue an invalid seed.
  WrenchMarginResult result;
  std::vector<bool> covered;
  if (threshold)
  {
    result.solved = testMargin(nominal.qp, actuators, rotors, directions, *threshold, tol, &covered);
    if (result.solved || covered.empty())
      return result;
  }
  VectorXd x;
  const bool allocated = nominal.qp.weights.size() && nominal.qp.minimize(x, tol);
  if (threshold && !allocated)
    return result;
  if (!threshold && (margin_.verify_gimbal || !allocated))
  {
    // Per-ray fixed limits let us skip every vertex already covered by
    // the original convex set. A failed refinement always retains this set.
    result = solveMargin(nominal.qp, actuators, rotors, directions, MarginMethod::DirectionalLP, tol);
    if (!result.solved)
      return result;
    result.fixed_margin = result.margin;
    result.verified = true;
    result.gimbal_deltas = MatrixXd::Zero(count, k);
    if (!allocated || !std::isfinite(result.margin))
    {
      result.status = allocated ? "unbounded" : "fixed_nominal_qp_failed";
      return result;
    }
  }

  // Reuse the SQP balance derivative, including the changing moment arms,
  // gravity, known loads, joint torques and projected thrust share.
  GimbalOptions settings;
  auto step = linearizeGimbals(robot_, nominal, q, zero, zero, x.segment(actuators, rotors), joints, settings,
                               margin_.angle_cap);
  step.lower.tail(k) = lo;
  step.upper.tail(k) = hi;
  WrenchMarginResult estimate;
  VectorXd fixed;
  if (!threshold)
  {
    estimate = solveMargin(step, actuators, rotors, directions, margin_.method, tol);
    estimate.linearized_margin = estimate.margin;
    if (!margin_.verify_gimbal)
    {
      if (estimate.solved)
        estimate.status = "linearized";
      return estimate;
    }
    result.linearized_margin = estimate.margin;
    fixed = result.directional_margins;
    result.directional_margins.resize(0);
    if (!estimate.solved || !std::isfinite(estimate.margin) || estimate.margin <= result.margin + tol)
    {
      result.status = estimate.solved ? "fixed" : "fixed_linearization_failed";
      return result;
    }
  }

  // At a proposed common scale, solve a bounded allocation for each new
  // vertex. Recenter the derivative but never the original response box.
  // Only a successful full nonlinear re-evaluation can accept a vertex.
  auto verify = [&](int vertex, double rho, VectorXd& delta) {
    delta = VectorXd::Zero(k);
    if (threshold ? covered[vertex] : rho <= fixed[vertex])
      return true;
    Problem correction = step;
    correction.b -= rho * directions.col(vertex);
    VectorXd y, trial = q;
    for (int iter = 0; iter < margin_.refinement_steps; ++iter)
    {
      if (!correction.minimize(y, tol))
        return false;
      for (int i = 0; i < k; ++i)
      {
        int j = model.joints[joints[i]].idx_q();
        delta[i] = std::clamp(delta[i] + y[y.size() - k + i], lo[i], hi[i]);
        trial[j] = std::clamp(q[j] + delta[i], model.lowerPositionLimit[j], model.upperPositionLimit[j]);
        delta[i] = trial[j] - q[j];
      }
      Allocation actual(robot_, options_, contacts_, external_wrenches_, trial, zero, zero);
      actual.qp.b -= rho * disturbanceMap(trial).col(vertex);
      VectorXd witness;
      if (actual.qp.minimize(witness, tol))
        return !check || check(q, trial);
      if (iter + 1 == margin_.refinement_steps)
        break;
      correction = linearizeGimbals(robot_, actual, trial, zero, zero, y.segment(actuators, rotors), joints, settings,
                                    margin_.angle_cap);
      correction.lower.tail(k) = lo - delta;
      correction.upper.tail(k) = hi - delta;
    }
    return false;
  };

  if (threshold)
  {
    // The first correction QP already tests the linearized allocation at
    // the requested scale. No angular LP maximum or backtracking is needed.
    VectorXd delta;
    for (int i = 0; i < count; ++i)
      if (!verify(i, *threshold, delta))
        return result;
    result.solved = true;
    return result;
  }
  auto verifyAll = [&](double rho) {
    MatrixXd deltas(count, k);
    for (int i = 0; i < count; ++i)
    {
      VectorXd delta;
      if (!verify(i, rho, delta))
        return false;
      deltas.row(i) = delta.transpose();
    }
    result.gimbal_deltas = std::move(deltas);
    result.margin = rho;
    result.status = "vertices_verified";
    return true;
  };
  // A larger verified endpoint does not imply feasibility at a smaller
  // required wrench. Check the latter separately and retain its witnesses.
  const double required = margin_.verification_scale;
  if (required > result.fixed_margin && required <= estimate.margin && !verifyAll(required))
  {
    result.status = "fixed_required_scale_failed";
    return result;
  }
  double rho = estimate.margin;
  for (int attempt = 0; attempt <= margin_.backtracking_steps && rho > result.margin; ++attempt)
  {
    if (verifyAll(rho))
      return result;
    rho = result.fixed_margin + .5 * (rho - result.fixed_margin);
    if (rho <= result.fixed_margin + tol)
      break;
  }
  if (result.margin == result.fixed_margin)
    result.status = "fixed_verification_failed";
  return result;
}
}  // namespace aerial_robot_dynamics
