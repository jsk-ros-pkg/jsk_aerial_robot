#include <aerial_robot_dynamics/stability/wrench_margin.h>
#include "../inverse_dynamics/allocation.h"
#include <pinocchio/algorithm/center-of-mass.hpp>
#include "margin_lp.h"
namespace aerial_robot_dynamics
{
using Eigen::MatrixXd;
using Eigen::VectorXd;
WrenchMarginEvaluator::WrenchMarginEvaluator(PinocchioRobotModel& robot, WrenchMarginOptions margin,
                                             InverseDynamicsOptions dynamics)
  : InverseDynamicsSolver(robot, std::move(dynamics)), margin_(std::move(margin))
{
  if (!robot.getIsFloatingBase())
    throw std::invalid_argument("Wrench margin requires a floating base");
  if (!margin_.offset.allFinite() ||
      (margin_.frame.empty() ? !margin_.offset.isZero(0.) : !robot.getModel()->existFrame(margin_.frame)))
    throw std::invalid_argument("Invalid disturbance frame or offset");
  if (!std::isfinite(margin_.response_time) || margin_.response_time < 0 || !id::positive(margin_.angle_cap) ||
      !std::isfinite(margin_.verification_scale) || margin_.verification_scale < 0 ||
      (!margin_.verify_gimbal && margin_.verification_scale > 0) || margin_.refinement_steps < 1 ||
      margin_.backtracking_steps < 0 || (margin_.response_time > 0 && margin_.gimbal_joints.empty()))
    throw std::invalid_argument("Invalid gimbal response settings");
  const auto& model = *robot.getModel();
  for (auto j : id::indices(model, margin_.gimbal_joints))
  {
    const auto& joint = model.joints[j];
    const double speed = model.velocityLimit[joint.idx_v()];
    if (joint.nq() != 1 || joint.shortname().rfind("JointModelR", 0) != 0 || !std::isfinite(speed) || speed < 0)
      throw std::invalid_argument("Expected bounded scalar gimbals with finite speed limits");
  }
  auto& vertices = margin_.vertices;
  if (!vertices.rows())
  {
    vertices.resize(12, 6);
    vertices << MatrixXd::Identity(6, 6), -MatrixXd::Identity(6, 6);
  }
  if (vertices.cols() != 6 || margin_.scales.size() != 6 || !margin_.scales.allFinite() ||
      (margin_.scales.array() <= 0.).any())
    throw std::invalid_argument("Expected Nx6 vertices and six positive wrench scales");
  vertices.array().rowwise() *= margin_.scales.transpose().array();
  if (!vertices.allFinite() || (vertices.cwiseAbs().rowwise().maxCoeff().array() == 0.).any())
    throw std::invalid_argument("Expected finite nonzero wrench vertices");
}

bool WrenchMarginEvaluator::feasibleStatic(const VectorXd& q, double minimum, const MotionCheck& check) const
{
  if (!std::isfinite(minimum) || minimum < 0)
    throw std::invalid_argument("Invalid margin threshold");
  const auto& m = *robot_.getModel();
  const VectorXd zero = VectorXd::Zero(m.nv);
  id::validate(m, q, zero, zero);
  if (margin_.response_time > 0)
  {
    if (!margin_.verify_gimbal)
      throw std::invalid_argument("Feasibility requires gimbal verification");
    return evaluateResponse(q, check, minimum).solved;
  }
  id::Allocation allocation(robot_, options_, contacts_, external_wrenches_, q, zero, zero);
  return id::testMargin(allocation.qp, allocation.actuators, allocation.rotors, disturbanceMap(q), minimum,
                        options_.tolerance);
}

WrenchMarginResult WrenchMarginEvaluator::evaluateStaticChecked(const VectorXd& q, const MotionCheck& check) const
{
  if (!check || margin_.response_time == 0.)
    return evaluateStatic(q);
  if (!margin_.verify_gimbal)
    throw std::invalid_argument("Motion checks require gimbal verification");
  const auto& m = *robot_.getModel();
  const VectorXd zero = VectorXd::Zero(m.nv);
  id::validate(m, q, zero, zero);
  return evaluateResponse(q, check);
}
WrenchMarginResult WrenchMarginEvaluator::evaluateStatic(const VectorXd& q) const
{
  const VectorXd zero = VectorXd::Zero(robot_.getModel()->nv);
  return evaluate(q, zero, zero);
}

WrenchMarginResult WrenchMarginEvaluator::evaluate(const VectorXd& q, const VectorXd& v, const VectorXd& a) const
{
  auto& m = *robot_.getModel();
  id::validate(m, q, v, a);
  if (margin_.response_time > 0)
  {
    if (!v.isZero(0.) || !a.isZero(0.))
      throw std::invalid_argument("Gimbal response requires a static seed");
    return evaluateResponse(q);
  }
  id::Allocation allocation(robot_, options_, contacts_, external_wrenches_, q, v, a);
  auto result = id::solveMargin(allocation.qp, allocation.actuators, allocation.rotors, disturbanceMap(q),
                                margin_.method, options_.tolerance);
  result.verified = result.solved;
  result.fixed_margin = result.margin;
  return result;
}

// The caller has constructed an Allocation at q, updating the frame Jacobians.
MatrixXd WrenchMarginEvaluator::disturbanceMap(const VectorXd& q) const
{
  auto& m = *robot_.getModel();
  auto& data = *robot_.getData();
  MatrixXd J = MatrixXd::Zero(6, m.nv);
  if (margin_.frame.empty())
  {
    const Eigen::Vector3d com = pinocchio::centerOfMass(m, data, q);
    const auto& base = data.oMi[1];
    J.topLeftCorner<3, 3>() = base.rotation();
    J.block<3, 3>(3, 3) = base.rotation();
    J.block<3, 3>(0, 3) = -pinocchio::skew(com - base.translation()) * base.rotation();
  }
  else
  {
    auto frame = m.getFrameId(margin_.frame);
    pinocchio::getFrameJacobian(m, data, frame, pinocchio::LOCAL_WORLD_ALIGNED, J);
    J.topRows(3) -= pinocchio::skew(data.oMf[frame].rotation() * margin_.offset) * J.bottomRows(3);
  }
  MatrixXd map(m.nv + options_.thrust_share.has_value(), 6);
  map.topRows(m.nv) = J.transpose();
  if (options_.thrust_share)
  {
    const Eigen::Vector3d axis = Eigen::Quaterniond(q.segment<4>(3)).conjugate() * options_.thrust_share_direction;
    map.row(m.nv) = *options_.thrust_share * axis.transpose() * map.topRows(3);
  }
  return map * margin_.vertices.transpose();
}
}  // namespace aerial_robot_dynamics
