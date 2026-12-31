#include "qp.h"
#include <Eigen/QR>
#include <proxsuite/proxqp/dense/dense.hpp>
namespace aerial_robot_dynamics::id
{
bool Problem::minimize(VectorXd& x, double tolerance, bool phase_one) const
{
  namespace qp = proxsuite::proxqp;
  MatrixXd H = weights.asDiagonal();
  VectorXd g = VectorXd::Zero(weights.size());
  if (phase_one)
  {
    H *= 1.e-9;
    H.noalias() += A.transpose() * A;
    g.noalias() = -A.transpose() * b;
  }
  // Avoid amplifying nearly zero rows at singular configurations. Solve
  // independent rows, then check the original, unscaled balance in full.
  MatrixXd equality(0, A.cols());
  VectorXd rhs(0);
  if (!phase_one)
  {
    const auto qr = A.transpose().colPivHouseholderQr();
    const auto rank = qr.rank();
    equality = (qr.colsPermutation().transpose() * A).topRows(rank);
    rhs = (qr.colsPermutation().transpose() * b).head(rank);
  }
  qp::dense::QP<double> solver(weights.size(), equality.rows(), C.rows());
  solver.settings.eps_abs = std::min(1.e-8, 0.1 * tolerance);
  solver.settings.eps_rel = 0;
  solver.settings.max_iter = 150;
  solver.init(H, g, equality, rhs, C, lower, upper);
  solver.solve();
  if (solver.results.info.status != qp::QPSolverOutput::PROXQP_SOLVED)
    return false;
  x = solver.results.x;
  if (!x.allFinite())
    return false;
  const VectorXd y = C * x;
  return (y.array() >= lower.array() - tolerance).all() && (y.array() <= upper.array() + tolerance).all() &&
         (phase_one || (A * x - b).lpNorm<Eigen::Infinity>() <= tolerance);
}
}  // namespace aerial_robot_dynamics::id
