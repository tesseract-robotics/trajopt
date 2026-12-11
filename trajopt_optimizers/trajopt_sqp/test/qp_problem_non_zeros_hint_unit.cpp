/**
 * @file qp_problem_non_zeros_hint_unit.cpp
 * @brief Pins that a set which never sets its Jacobian non-zero hint reports 0, and that TrajOptQPProblem
 *        convexifies such a set as it does the same set with an exact hint.
 */
#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Core>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>
TRAJOPT_IGNORE_WARNINGS_POP

#include <trajopt_sqp/trajopt_qp_problem.h>
#include <trajopt_sqp/types.h>
#include <trajopt_ifopt/core/bounds.h>
#include <trajopt_ifopt/core/constraint_set.h>
#include <trajopt_ifopt/variable_sets/nodes_variables.h>
#include <trajopt_ifopt/variable_sets/node.h>

namespace
{
/**
 * @brief The residual x_2 - 2, one row whose Jacobian has a single non-zero.
 * @details Given no hint, it leaves non_zeros_ at the Differentiable default, as any set written without the
 * hint in mind does.
 */
class PinCost : public trajopt_ifopt::ConstraintSet
{
public:
  explicit PinCost(std::optional<Eigen::Index> non_zeros) : ConstraintSet("pin", 1)
  {
    if (non_zeros)
      non_zeros_ = *non_zeros;
  }

  Eigen::VectorXd getValues() const override { return Eigen::VectorXd::Constant(1, variables_->getValues()(2) - 2.0); }
  std::vector<trajopt_ifopt::Bounds> getBounds() const override { return { trajopt_ifopt::Bounds(0.0, 0.0) }; }
  int update() override { return rows_; }
  Eigen::VectorXd getCoefficients() const override { return Eigen::VectorXd::Ones(1); }

  trajopt_ifopt::Jacobian getJacobian() const override
  {
    trajopt_ifopt::Jacobian jac(1, variables_->getRows());
    jac.insert(0, 2) = 1.0;
    return jac;
  }
};

std::shared_ptr<trajopt_ifopt::NodesVariables> makeVariables()
{
  std::vector<std::unique_ptr<trajopt_ifopt::Node>> nodes;
  for (int i = 0; i < 4; ++i)
  {
    auto node = std::make_unique<trajopt_ifopt::Node>("node_" + std::to_string(i));
    node->addVar("joints", { "j0" }, Eigen::VectorXd::Constant(1, 1.95), { trajopt_ifopt::Bounds(-10.0, 10.0) });
    nodes.push_back(std::move(node));
  }
  return std::make_shared<trajopt_ifopt::NodesVariables>("trajectory", std::move(nodes));
}
}  // namespace

TEST(QPProblemNonZerosHint, UnsetHintIsZero)  // NOLINT
{
  const PinCost cost(std::nullopt);
  EXPECT_EQ(cost.getNonZeros(), 0);
}

TEST(QPProblemNonZerosHint, SquaredCostWithUnsetHintConvexifies)  // NOLINT
{
  trajopt_sqp::TrajOptQPProblem unset(makeVariables());
  unset.addCostSet(std::make_shared<PinCost>(std::nullopt), trajopt_sqp::CostPenaltyType::kSquared);
  ASSERT_NO_THROW(unset.setup());
  ASSERT_NO_THROW(unset.convexify());

  trajopt_sqp::TrajOptQPProblem exact(makeVariables());
  exact.addCostSet(std::make_shared<PinCost>(Eigen::Index{ 1 }), trajopt_sqp::CostPenaltyType::kSquared);
  ASSERT_NO_THROW(exact.setup());
  ASSERT_NO_THROW(exact.convexify());

  EXPECT_TRUE(unset.getHessian().toDense().isApprox(exact.getHessian().toDense()));
  EXPECT_TRUE(unset.getGradient().isApprox(exact.getGradient()));
  EXPECT_TRUE(unset.getConstraintMatrix().toDense().isApprox(exact.getConstraintMatrix().toDense()));
  EXPECT_TRUE(unset.getBoundsLower().isApprox(exact.getBoundsLower()));
  EXPECT_TRUE(unset.getBoundsUpper().isApprox(exact.getBoundsUpper()));
}
