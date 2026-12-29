#pragma once
#include <functional>
#include <aerial_robot_dynamics/inverse_dynamics/solver.h>

namespace aerial_robot_dynamics
{
enum class MarginMethod
{
  RobustLP,
  DirectionalLP
};

struct WrenchMarginOptions
{
  MarginMethod method = MarginMethod::RobustLP;
  // World axes, [Fx,Fy,Fz,Mx,My,Mz] in N and Nm per unit margin.
  Eigen::VectorXd scales = Eigen::VectorXd::Ones(6);
  // One dimensionless vertex per row. Empty selects +I then -I.
  // The tested set is rho * conv(0, scaled vertices), not a Euclidean ball.
  Eigen::MatrixXd vertices;
  // Empty frame applies a wrench to the floating base about the system CoM.
  // Otherwise apply to this frame at a frame-local offset.
  std::string frame;
  Eigen::Vector3d offset = Eigen::Vector3d::Zero();

  // Zero seconds preserves the fixed-angle LP. Otherwise each tested vertex
  // may use different angular increments, bounded by velocityLimit * time,
  // position limits, and the local linearization cap (rad). Static states only.
  std::vector<std::string> gimbal_joints;
  double response_time = 0.;
  double angle_cap = 0.15;
  // False returns a first-order estimate only. Verification checks individual
  // vertices, not the intervening trajectory or the nonlinear convex hull.
  bool verify_gimbal = true;
  // Also verify the vertices at this required scale when claiming a larger
  // margin. With angle recourse the feasible wrench set need not be convex.
  double verification_scale = 0.;
  int refinement_steps = 4;
  int backtracking_steps = 4;
};

struct WrenchMarginResult
{
  bool solved = false;
  std::string status;
  double margin = std::numeric_limits<double>::quiet_NaN();
  // Fixed/linearized DirectionalLP only. Individual rays may be unbounded (+infinity).
  Eigen::VectorXd directional_margins;
  // Populated for gimbal response. Unavailable diagnostics are NaN.
  double fixed_margin = std::numeric_limits<double>::quiet_NaN();
  double linearized_margin = std::numeric_limits<double>::quiet_NaN();
  bool verified = false;
  // Verified angular offsets from the seed, one row per disturbance vertex.
  Eigen::MatrixXd gimbal_deltas;
};

// Prescribed nominal q, v, a and contact mode. Each disturbance can
// independently redistribute thrust, joint torques and contact forces.
// Uses inverse dynamics constraints, not the quadratic allocation weights.
class WrenchMarginEvaluator : public InverseDynamicsSolver
{
public:
  explicit WrenchMarginEvaluator(PinocchioRobotModel& robot, WrenchMarginOptions margin = {},
                                 InverseDynamicsOptions dynamics = {});
  WrenchMarginResult evaluate(const Eigen::VectorXd& q, const Eigen::VectorXd& v, const Eigen::VectorXd& a) const;
  // Optional motion check for recourse. Called on the seed and trial pair
  // after a successful nonlinear allocation. The seed is validated separately.
  using MotionCheck = std::function<bool(const Eigen::VectorXd&, const Eigen::VectorXd&)>;
  // Threshold query only. Tests the nominal allocation and each scaled
  // vertex without solving for the maximum. Static gimbal recourse retains
  // the same nonlinear refinement and optional motion checks.
  bool feasibleStatic(const Eigen::VectorXd& q, double minimum, const MotionCheck& check = {}) const;
  WrenchMarginResult evaluateStaticChecked(const Eigen::VectorXd& q, const MotionCheck& check) const;
  WrenchMarginResult evaluateStatic(const Eigen::VectorXd& q) const;

private:
  WrenchMarginOptions margin_;
  Eigen::MatrixXd disturbanceMap(const Eigen::VectorXd& q) const;
  WrenchMarginResult evaluateResponse(const Eigen::VectorXd& q, const MotionCheck& check = {},
                                      std::optional<double> threshold = std::nullopt) const;
};
}  // namespace aerial_robot_dynamics
