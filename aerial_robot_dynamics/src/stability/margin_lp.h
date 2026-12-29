#pragma once
#include <aerial_robot_dynamics/stability/wrench_margin.h>
#include "../inverse_dynamics/qp.h"

namespace aerial_robot_dynamics::id
{
// With coverage requested, visit every vertex. Empty coverage indicates
// nominal infeasibility. Without coverage stop at the first failed test.
bool testMargin(const Problem&, int joints, int rotors, const MatrixXd& directions, double minimum, double tolerance,
                std::vector<bool>* coverage = nullptr);
WrenchMarginResult solveMargin(const Problem& p, int joints, int rotors, const MatrixXd& directions,
                               MarginMethod method, double tolerance);
}  // namespace aerial_robot_dynamics::id
