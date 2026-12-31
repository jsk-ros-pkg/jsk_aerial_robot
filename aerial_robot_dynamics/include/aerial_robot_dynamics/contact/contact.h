#pragma once
#include <Eigen/Core>
#include <string>
#include <limits>
namespace aerial_robot_dynamics
{

// Applied to the robot. Force and moment about the application point are
// expressed in world axes. The point is fixed in the named frame.
struct ExternalWrench
{
  std::string frame;
  Eigen::Vector3d force = Eigen::Vector3d::Zero();
  Eigen::Vector3d moment = Eigen::Vector3d::Zero();
  Eigen::Vector3d offset = Eigen::Vector3d::Zero();
};

struct Contact
{
  enum class Type
  {
    Point,
    Surface,
    Rolling
  };
  std::string frame;
  Type type = Type::Point;
  // Contact center in frame coordinates. For rolling, the center of the cylinder axis.
  Eigen::Vector3d offset = Eigen::Vector3d::Zero();
  double friction = 0.5;
  bool inner_approximation = true;                         // four facets, mu / sqrt(2) when inscribed
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();  // contact axes in frame coordinates
  double half_length = 0.;                                 // along local x (the rolling axis)
  double half_width = 0.;                                  // surface only, along local y
  double radius = 0.;                                      // rolling only, on a horizontal plane
  // Bounds in contact axes (support axes for rolling), in N. Equal bounds fix a component.
  Eigen::Vector3d min_force =
      Eigen::Vector3d(-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(), 0.);
  Eigen::Vector3d max_force = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
  // Optional diagonal in output order [Fx,Fy,Fz,Mx,My,Mz]. Unused moments are ignored.
  Eigen::VectorXd wrench_weights;
};

// Homogeneous cone only, excluding min_force/max_force. A * wrench <= 0. Columns are force, then moments (rolling omits
// Mx).
Eigen::MatrixXd contactWrenchCone(const Contact& contact);
}  // namespace aerial_robot_dynamics
