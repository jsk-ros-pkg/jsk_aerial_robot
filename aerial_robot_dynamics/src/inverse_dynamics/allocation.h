#pragma once
#include <aerial_robot_dynamics/robot_model.h>
#include <aerial_robot_dynamics/inverse_dynamics/solver.h>
#include "qp.h"
namespace aerial_robot_dynamics::id
{
using Model = pinocchio::Model;
using Joint = pinocchio::JointIndex;
using Result = InverseDynamicsResult;
using Robot = PinocchioRobotModel;
bool positive(double x);
std::vector<Joint> indices(const Model&, const std::vector<std::string>&);
void validate(const Model&, const VectorXd&, const VectorXd&, const VectorXd&);
double objective(const Problem&, const VectorXd&);
// Convert world wrenches at frame-fixed points to joint-local forces.
// Optionally accumulate the derivative of RNEA due to rotating world axes.
void addLoads(const Model&, pinocchio::Data&, const VectorXd&, const std::vector<ExternalWrench>&,
              std::vector<pinocchio::Force>&, MatrixXd* correction = nullptr);
struct Allocation
{
  Problem qp;
  int base, actuators, rotors;
  const std::vector<ExternalWrench>& loads;
  std::optional<double> share;
  Eigen::Vector3d share_axis = Eigen::Vector3d::Zero();  // free-flyer coordinates
  Allocation(Robot& robot, const InverseDynamicsOptions& opt, const std::vector<Contact>& contacts,
             const std::vector<ExternalWrench>& loads, const VectorXd& q, const VectorXd& v, const VectorXd& a);
  void update(Problem& qp, Robot& robot, const VectorXd& q, const VectorXd& v, const VectorXd& a) const;
  void unpack(Result& result, const VectorXd& x, const std::vector<Contact>& contacts) const;
};
}  // namespace aerial_robot_dynamics::id
