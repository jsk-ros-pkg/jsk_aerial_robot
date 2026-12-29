#pragma once
#include <aerial_robot_dynamics/contact/contact.h>
#include <Eigen/Core>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace aerial_robot_dynamics
{
class PinocchioRobotModel;
struct InverseDynamicsOptions
{
  bool use_thrust = true;
  double torque_weight = 1.;
  double thrust_weight = 1.;
  double contact_weight = 1.e-4;
  // These actuator torques are still computed and penalized.
  std::vector<std::string> unlimited_torque_joints;
  double tolerance = 1.e-6;
  // Nonempty positive diagonals override scalar defaults, in actuated velocity
  // order (excluding the floating base) and model rotor order respectively.
  Eigen::VectorXd torque_weights;
  Eigen::VectorXd thrust_weights;
  // Fraction of net projected load (including inertia and known wrenches)
  // carried by rotors. Full balance is still required, even without contacts.
  std::optional<double> thrust_share;
  // Projection axis in world coordinates, normalized by the solver. Defaults to world +Z.
  Eigen::Vector3d thrust_share_direction = Eigen::Vector3d::UnitZ();
};

struct InverseDynamicsResult
{
  bool solved = false;  // verified force balance and inequalities, not an optimality certificate
  std::string status;
  Eigen::VectorXd q;
  Eigen::VectorXd tau;     // nv, zero free-flyer entries
  Eigen::VectorXd thrust;  // rotor order, including zeros if disabled
  Eigen::VectorXd gimbal_angles;
  // One row per contact: Fx Fy Fz Mx My Mz, about the contact center.
  // Local axes for point/surface, support axes (axis, normal cross axis, normal) for rolling.
  Eigen::MatrixXd contact_wrenches;
  Eigen::VectorXd dynamics_residual;
  double cost = std::numeric_limits<double>::infinity();
  int iterations = 0;
};

// Robot must outlive the solver. q,v,a are prescribed, including contact kinematics.
// No contact detection or acceleration tracking. Use one model per thread.
class InverseDynamicsSolver
{
public:
  explicit InverseDynamicsSolver(PinocchioRobotModel& robot, InverseDynamicsOptions options = {});
  virtual ~InverseDynamicsSolver() = default;
  const PinocchioRobotModel& robot() const
  {
    return robot_;
  }
  void addContact(const Contact& contact);
  void addExternalWrench(const ExternalWrench& wrench);
  void clearExternalWrenches()
  {
    external_wrenches_.clear();
  }
  void clearContacts()
  {
    contacts_.clear();
  }
  virtual InverseDynamicsResult solve(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                      const Eigen::VectorXd& a) const;
  InverseDynamicsResult solveStatic(const Eigen::VectorXd& q) const;

protected:
  PinocchioRobotModel& robot_;
  InverseDynamicsOptions options_;
  std::vector<Contact> contacts_;
  std::vector<ExternalWrench> external_wrenches_;
};

}  // namespace aerial_robot_dynamics
