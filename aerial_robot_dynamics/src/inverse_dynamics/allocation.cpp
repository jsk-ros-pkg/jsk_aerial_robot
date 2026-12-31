#include "allocation.h"
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <set>
namespace aerial_robot_dynamics::id
{
void validate(const Model& m, const VectorXd& seed, const VectorXd& v, const VectorXd& a)
{
  if (seed.size() != m.nq || v.size() != m.nv || a.size() != m.nv || !seed.allFinite() || !v.allFinite() ||
      !a.allFinite() || !pinocchio::isNormalized(m, seed, 1.e-6))
    throw std::invalid_argument("Invalid q, v or a");
}
bool positive(double x)
{
  return x > 0 && std::isfinite(x);
}
int dimension(const Contact& c)
{
  return c.type == Contact::Type::Point ? 3 : c.type == Contact::Type::Rolling ? 5 : 6;
}

std::vector<Joint> indices(const Model& m, const std::vector<std::string>& names)
{
  std::vector<Joint> ids;
  std::set<std::string> unique;
  for (const auto& name : names)
  {
    const auto id = m.getJointId(name);
    if (!id || id >= m.joints.size() || m.joints[id].nv() != 1 || !unique.insert(name).second)
      throw std::invalid_argument("Expected unique scalar joint: " + name);
    ids.push_back(id);
  }
  return ids;
}

// Map reduced contact coordinates to a frame-local wrench. The cylindrical
// contact point lies below the axle, even as the foot rotates about it.
MatrixXd contactMap(const Model& m, pinocchio::Data& data, const Contact& c)
{
  const auto id = m.getFrameId(c.frame);
  Eigen::Vector3d offset = c.offset;
  Eigen::Matrix3d R = c.rotation;
  if (c.type == Contact::Type::Rolling)
  {
    const Eigen::Vector3d normal = data.oMf[id].rotation().row(2).transpose();
    if (std::abs(normal.dot(R.col(0))) > 1.e-6)
      throw std::invalid_argument("Rolling axis must be parallel to the ground");
    R.col(2) = normal;
    R.col(1) = normal.cross(R.col(0));
    offset -= c.radius * normal;
  }
  MatrixXd J = MatrixXd::Zero(6, m.nv);
  pinocchio::getFrameJacobian(m, data, id, pinocchio::LOCAL, J);
  const MatrixXd map = J.transpose() * pinocchio::SE3(R, offset).toDualActionMatrix();
  if (c.type == Contact::Type::Rolling)
  {
    MatrixXd reduced(m.nv, 5);
    reduced << map.leftCols(3), map.rightCols(2);
    return reduced;
  }
  return map.leftCols(dimension(c));
}

void addLoads(const Model& m, pinocchio::Data& data, const VectorXd& q, const std::vector<ExternalWrench>& loads,
              std::vector<pinocchio::Force>& forces, MatrixXd* correction)
{
  pinocchio::computeJointJacobians(m, data, q);
  for (const auto& load : loads)
  {
    const auto id = m.getFrameId(load.frame);
    const auto& frame = m.frames[id];
    const auto& pose = pinocchio::updateFramePlacement(m, data, id);
    const Eigen::Vector3d force = pose.rotation().transpose() * load.force;
    const Eigen::Vector3d moment = pose.rotation().transpose() * load.moment;
    forces[frame.parentJoint] += frame.placement.act(pinocchio::Force(force, moment + load.offset.cross(force)));
    if (correction)
    {
      // Pinocchio differentiates with local forces held fixed. For a world
      // vector w, d(R^T w) = (R^T w) x omega_local. RNEA subtracts J^T w.
      MatrixXd J = MatrixXd::Zero(6, m.nv);
      pinocchio::getFrameJacobian(m, data, id, pinocchio::LOCAL, J);
      MatrixXd dw(6, m.nv);
      dw.topRows(3).noalias() = pinocchio::skew(force) * J.bottomRows(3);
      dw.bottomRows(3).noalias() =
          pinocchio::skew(moment) * J.bottomRows(3) + pinocchio::skew(load.offset) * dw.topRows(3);
      correction->noalias() -= J.transpose() * dw;
    }
  }
}

Allocation::Allocation(Robot& robot, const InverseDynamicsOptions& opt, const std::vector<Contact>& contacts,
                       const std::vector<ExternalWrench>& external, const VectorXd& q, const VectorXd& v,
                       const VectorXd& a)
  : base(robot.getIsFloatingBase() ? 6 : 0)
  , actuators(robot.getModel()->nv - base)
  , rotors(robot.getRotorNum())
  , loads(external)
  , share(opt.thrust_share)
{
  auto& m = *robot.getModel();
  auto& data = *robot.getData();
  // Pinocchio expresses the free-flyer force in local axes. The base
  // orientation is fixed throughout a gimbal solve.
  if (share)
    share_axis = Eigen::Quaterniond(q.segment<4>(3)).conjugate() * opt.thrust_share_direction;
  const int boxes = actuators + rotors;
  int n = boxes, nrows = boxes;
  std::vector<MatrixXd> cones;
  for (const auto& c : contacts)
  {
    cones.push_back(contactWrenchCone(c));
    n += cones.back().cols();
    nrows += cones.back().rows();
    for (int j = 0; j < 2; ++j)
      if (std::isfinite(c.min_force[j]) || std::isfinite(c.max_force[j]))
        ++nrows;
  }
  qp.weights = VectorXd::Constant(n, opt.contact_weight);
  qp.weights.head(actuators).setConstant(opt.torque_weight);
  qp.weights.segment(actuators, rotors).setConstant(opt.thrust_weight);
  if (opt.torque_weights.size())
    qp.weights.head(actuators) = opt.torque_weights;
  if (opt.thrust_weights.size())
    qp.weights.segment(actuators, rotors) = opt.thrust_weights;
  qp.lower = VectorXd::Constant(nrows, -1.e20);
  qp.upper = VectorXd::Zero(nrows);
  qp.C = MatrixXd::Zero(nrows, n);
  qp.C.topLeftCorner(boxes, boxes).setIdentity();
  qp.upper.head(actuators) = robot.getJointTorqueLimits().tail(actuators);
  for (auto j : indices(m, opt.unlimited_torque_joints))
    qp.upper[m.joints[j].idx_v() - base] = 1.e20;
  qp.lower.head(actuators) = -qp.upper.head(actuators);
  if (opt.use_thrust)
  {
    qp.upper.segment(actuators, rotors) = robot.getThrustUpperLimits();
    qp.lower.segment(actuators, rotors) = robot.getThrustLowerLimits();
  }
  else
    qp.lower.segment(actuators, rotors).setZero();
  if (!qp.lower.allFinite() || !qp.upper.allFinite() || (qp.lower.array() > qp.upper.array()).any())
    throw std::invalid_argument("Invalid actuator bounds");
  qp.A = MatrixXd::Zero(m.nv + share.has_value(), n);
  qp.A.block(base, 0, actuators, actuators).setIdentity();
  update(qp, robot, q, v, a);
  pinocchio::computeJointJacobians(m, data, q);
  pinocchio::updateFramePlacements(m, data);
  int row = boxes, col = boxes;
  for (size_t i = 0; i < contacts.size(); ++i)
  {
    const auto& cone = cones[i];
    qp.C.block(row, col, cone.rows(), cone.cols()) = cone;
    const auto& c = contacts[i];
    qp.A.block(0, col, m.nv, cone.cols()) = contactMap(m, data, c);
    if (c.wrench_weights.size())
    {
      qp.weights.segment<3>(col) = c.wrench_weights.head<3>();
      const int moments = cone.cols() - 3;
      qp.weights.segment(col + 3, moments) = c.wrench_weights.tail(moments);
    }
    // Cone row 4 already encodes -Fz <= 0.
    qp.upper[row + 4] = -c.min_force.z();
    if (std::isfinite(c.max_force.z()))
      qp.lower[row + 4] = -c.max_force.z();
    row += cone.rows();
    for (int j = 0; j < 2; ++j)
      if (std::isfinite(c.min_force[j]) || std::isfinite(c.max_force[j]))
      {
        qp.C(row, col + j) = 1.;
        qp.lower[row] = std::max(-1.e20, c.min_force[j]);
        qp.upper[row++] = std::min(1.e20, c.max_force[j]);
      }
    col += cone.cols();
  }
}
void Allocation::update(Problem& qp, Robot& robot, const VectorXd& q, const VectorXd& v, const VectorXd& a) const
{
  auto& m = *robot.getModel();
  auto& data = *robot.getData();
  qp.A.block(0, actuators, m.nv, rotors) = robot.computeTauExtByThrustDerivative(q);
  if (loads.empty())
    qp.b = pinocchio::rnea(m, data, q, v, a);
  else
  {
    std::vector<pinocchio::Force> forces(m.njoints, pinocchio::Force::Zero());
    addLoads(m, data, q, loads, forces);
    qp.b = pinocchio::rnea(m, data, q, v, a, forces);
  }
  if (share)
  {
    qp.A.row(m.nv).segment(actuators, rotors) = share_axis.transpose() * qp.A.block(0, actuators, 3, rotors);
    qp.b.conservativeResize(m.nv + 1);
    qp.b[m.nv] = *share * share_axis.dot(qp.b.head<3>());
  }
}
double objective(const Problem& p, const VectorXd& x)
{
  return .5 * p.weights.dot(x.cwiseAbs2());
}

void Allocation::unpack(Result& result, const VectorXd& x, const std::vector<Contact>& contacts_) const
{
  result.solved = true;
  result.cost = objective(qp, x);
  result.dynamics_residual = qp.A.topRows(base + actuators) * x - qp.b.head(base + actuators);
  result.tau = VectorXd::Zero(base + actuators);
  result.tau.tail(actuators) = x.head(actuators);
  result.thrust = x.segment(actuators, rotors);
  result.contact_wrenches = MatrixXd::Zero(contacts_.size(), 6);
  int col = actuators + rotors;
  for (size_t i = 0; i < contacts_.size(); ++i)
  {
    auto row = result.contact_wrenches.row(i);
    row.head(3) = x.segment<3>(col).transpose();
    const int moments = dimension(contacts_[i]) - 3;
    if (moments)
      row.tail(moments) = x.segment(col + 3, moments).transpose();
    col += 3 + moments;
  }
}
}  // namespace aerial_robot_dynamics::id
