#include "margin_lp.h"
#include <coin/ClpSimplex.hpp>
#include <coin/CoinPackedVector.hpp>
namespace aerial_robot_dynamics::id
{
namespace
{
// Eliminate tau using its identity block in the joint equations. This
// leaves only thrusts and contact wrenches per scenario and one shared rho.
struct Constraints
{
  MatrixXd A;
  VectorXd lo, hi;
  int rotors;
  VectorXd min_thrust, max_thrust;
  Constraints(const Problem& p, int joints, int rotor_count) : rotors(rotor_count)
  {
    int contacts = p.C.rows() - joints - rotors;
    int n = p.A.cols() - joints;
    A.resize(p.A.rows() + contacts, n);
    A << p.A.rightCols(n), p.C.bottomRightCorner(contacts, n);
    lo.resize(A.rows());
    hi.resize(A.rows());
    lo << p.b, p.lower.tail(contacts);
    hi << p.b, p.upper.tail(contacts);
    lo.segment(6, joints) -= p.upper.head(joints);
    hi.segment(6, joints) -= p.lower.head(joints);
    min_thrust = p.lower.segment(joints, rotors);
    max_thrust = p.upper.segment(joints, rotors);
  }
};

// CLP uses DBL_MAX for absent bounds. Translate the allocation's sentinels.
double bound(double x)
{
  return std::abs(x) >= 1.e20 ? std::copysign(COIN_DBL_MAX, x) : x;
}

class MarginLP
{
  ClpSimplex model_;
  const Constraints& c_;
  int blocks_;
  double tolerance_;

public:
  // For a joint solve append a nominal block for asymmetric vertex sets.
  // For ray solves check the nominal state once with rho fixed at zero.
  MarginLP(const Constraints& c, const MatrixXd& directions, bool robust, double tolerance)
    : c_(c), blocks_(robust ? directions.cols() + 1 : 1), tolerance_(tolerance)
  {
    if (!directions.allFinite() || !c.A.allFinite() || !c.lo.allFinite() || !c.hi.allFinite())
      throw std::invalid_argument("Non-finite dynamics or disturbance");
    const int n = c.A.cols(), m = c.A.rows(), rho = n * blocks_;
    CoinPackedMatrix matrix(true, 0., 0.);
    matrix.setDimensions(m * blocks_, 0);
    VectorXd lower = VectorXd::Constant(rho + 1, -COIN_DBL_MAX);
    VectorXd upper = VectorXd::Constant(rho + 1, COIN_DBL_MAX);
    CoinPackedVector column;
    for (int s = 0; s < blocks_; ++s)
    {
      lower.segment(s * n, c.rotors) = c.min_thrust;
      upper.segment(s * n, c.rotors) = c.max_thrust;
      for (int j = 0; j < n; j++)
      {
        column.clear();
        for (int i = 0; i < m; i++)
          if (c.A(i, j) != 0.)
            column.insert(s * m + i, c.A(i, j));
        matrix.appendCol(column);
      }
    }
    column.clear();
    if (robust)
      for (int s = 0; s < directions.cols(); ++s)
        for (int i = 0; i < directions.rows(); ++i)
          if (directions(i, s) != 0.)
            column.insert(s * m + i, directions(i, s));
    matrix.appendCol(column);
    lower[rho] = 0.;
    if (!robust)
      upper[rho] = 0.;
    VectorXd l = c.lo.unaryExpr(&bound).replicate(blocks_, 1);
    VectorXd u = c.hi.unaryExpr(&bound).replicate(blocks_, 1);
    model_.setLogLevel(0);
    // Near-zero Jacobian entries can cause extreme automatic row/column scaling.
    model_.scaling(0);
    model_.loadProblem(matrix, lower.data(), upper.data(), nullptr, l.data(), u.data());
    model_.setObjectiveCoefficient(rho, -1.);
    model_.setPrimalTolerance(std::min(1.e-8, tolerance));
    model_.setDualTolerance(1.e-9);
  }

  // Fix rho and absorb its contribution into the row bounds. Only the
  // right-hand sides vary between vertices, so reuse Clp's simplex basis.
  bool test(const MatrixXd& directions, double minimum, std::vector<bool>* coverage)
  {
    if (coverage)
      coverage->clear();
    model_.setObjectiveCoefficient(model_.numberColumns() - 1, 0.);
    bool all = true;
    for (int s = -1; s < directions.cols(); ++s)
    {
      if (s >= 0)
      {
        for (int i = 0; i < directions.rows(); ++i)
        {
          const double offset = minimum * directions(i, s);
          if (!std::isfinite(offset))
            throw std::invalid_argument("Non-finite scaled vertex");
          model_.setRowBounds(i, bound(c_.lo[i]) - offset, bound(c_.hi[i]) - offset);
        }
      }
      // Keep work areas and reuse the previous factorization.
      model_.primal(0, s < 0 ? 1 : 3);
      bool ok = model_.isProvenOptimal();
      if (ok)
      {
        const Eigen::Map<const VectorXd> x(model_.primalColumnSolution(), c_.A.cols());
        VectorXd y = c_.A * x;
        if (s >= 0)
          y.head(directions.rows()) += minimum * directions.col(s);
        ok = valid(x, y);
      }
      if (s < 0)
      {
        if (!ok || minimum == 0.)
          return ok;
      }
      else
      {
        if (!ok && !coverage)
          return false;
        if (coverage)
          coverage->push_back(ok);
        all &= ok;
      }
    }
    return all;
  }

  bool valid(const Eigen::Ref<const VectorXd>& x, const VectorXd& y) const
  {
    return x.allFinite() && y.allFinite() && (y.array() >= c_.lo.array() - tolerance_).all() &&
           (y.array() <= c_.hi.array() + tolerance_).all() &&
           (x.head(c_.rotors).array() >= c_.min_thrust.array() - tolerance_).all() &&
           (x.head(c_.rotors).array() <= c_.max_thrust.array() + tolerance_).all();
  }

  WrenchMarginResult solve(const Eigen::Ref<const MatrixXd>& directions)
  {
    const int rho = model_.numberColumns() - 1;
    if (blocks_ == 1 && directions.cols())
    {
      // Change only the rho column, retaining CLP's basis between rays.
      model_.setColumnUpper(rho, COIN_DBL_MAX);
      for (int i = 0; i < directions.rows(); ++i)
        model_.modifyCoefficient(i, rho, directions(i, 0));
    }
    model_.primal();
    WrenchMarginResult result;
    if (!model_.isProvenOptimal() && !model_.isProvenDualInfeasible())
    {
      result.status = model_.isProvenPrimalInfeasible() ? "nominal_infeasible" : "solver_failure";
      return result;
    }
    const Eigen::Map<const VectorXd> solution(model_.primalColumnSolution(), rho + 1);
    double scale = solution[rho];
    for (int s = 0; s < blocks_; ++s)
    {
      auto x = solution.segment(s * c_.A.cols(), c_.A.cols());
      VectorXd y = c_.A * x;
      if (s < directions.cols())
        y.head(directions.rows()) += scale * directions.col(s);
      if (!std::isfinite(scale) || scale < -tolerance_ || !valid(x, y))
      {
        result.status = "residual_failure";
        return result;
      }
    }
    result.solved = true;
    result.status = model_.isProvenOptimal() ? "optimal" : "unbounded";
    result.margin = model_.isProvenOptimal() ? std::max(0., scale) : std::numeric_limits<double>::infinity();
    return result;
  }
};
}  // namespace

bool testMargin(const Problem& p, int joints, int rotors, const MatrixXd& directions, double minimum, double tolerance,
                std::vector<bool>* coverage)
{
  Constraints constraints(p, joints, rotors);
  MarginLP lp(constraints, directions, false, tolerance);
  return lp.test(directions, minimum, coverage);
}

WrenchMarginResult solveMargin(const Problem& p, int joints, int rotors, const MatrixXd& directions,
                               MarginMethod method, double tolerance)
{
  Constraints constraints(p, joints, rotors);
  const bool robust = method == MarginMethod::RobustLP;
  MarginLP lp(constraints, directions, robust, tolerance);
  if (robust)
    return lp.solve(directions);
  auto result = lp.solve(directions.leftCols(0));
  if (!result.solved)
    return result;
  result.directional_margins.resize(directions.cols());
  for (int i = 0; i < directions.cols(); i++)
  {
    auto ray = lp.solve(directions.middleCols(i, 1));
    if (!ray.solved)
      return ray;
    result.directional_margins[i] = ray.margin;
  }
  result.margin = result.directional_margins.minCoeff();
  result.status = std::isfinite(result.margin) ? "optimal" : "unbounded";
  return result;
}
}  // namespace aerial_robot_dynamics::id
