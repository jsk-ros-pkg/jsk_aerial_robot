#include <aerial_robot_dynamics/contact/contact.h>
#include <cmath>
#include <stdexcept>

namespace aerial_robot_dynamics
{
Eigen::MatrixXd contactWrenchCone(const Contact& c)
{
  using Type = Contact::Type;
  const bool point = c.type == Type::Point;
  const bool line = c.type == Type::Rolling;
  const auto positive = [](double d) { return std::isfinite(d) && d > 0.; };
  if (!(std::isfinite(c.friction) && c.friction >= 0.) || (!point && !positive(c.half_length)) ||
      (line && !positive(c.radius)) || (c.type == Type::Surface && !positive(c.half_width)))
    throw std::invalid_argument("Invalid contact dimensions or friction");
  const double mu = c.inner_approximation ? c.friction / std::sqrt(2.) : c.friction;
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(point ? 5 : line ? 11 : 17, point ? 3 : line ? 5 : 6);
  for (int i = 0; i < 4; ++i)
  {
    A(i, i / 2) = i % 2 ? -1. : 1.;
    A(i, 2) = -mu;
  }
  A(4, 2) = -1.;
  if (point)
    return A;

  // Caron, Pham & Nakamura (ICRA 2015), rectangular wrench cone.
  // For a line along x, W=0 and Mx=0. Drop the duplicate yaw inequalities.
  const double L = c.half_length, W = line ? 0. : c.half_width;
  int r = 5;
  for (int j = 3; j < A.cols() - 1; ++j)
  {
    for (double sign : { 1., -1. })
    {
      A(r, 2) = (!line && j == 3) ? -W : -L;
      A(r++, j) = sign;
    }
  }
  for (double yaw : { -1., 1. })
  {
    for (double sx : { 1., -1. })
    {
      if (line && sx < 0.)
        continue;
      for (double sy : { 1., -1. })
      {
        A(r, 0) = sx * W;
        A(r, 1) = sy * L;
        A(r, 2) = -mu * (L + W);
        if (!line)
          A(r, 3) = yaw * sx * mu;
        A(r, A.cols() - 2) = yaw * sy * mu;
        A(r++, A.cols() - 1) = yaw;
      }
    }
  }
  return A;
}
}  // namespace aerial_robot_dynamics
