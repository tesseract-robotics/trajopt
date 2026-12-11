/**
 * @file cost_wrappers_unit.cpp
 * @brief Test the cost wrappers unit
 *
 * @author Levi Armstrong
 * @date May 20, 2021
 *
 * @copyright Copyright (c) 2021, Southwest Research Institute
 *
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 * @par
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <cmath>
#include <limits>
#include <Eigen/Eigen>
#include <gtest/gtest.h>
TRAJOPT_IGNORE_WARNINGS_POP

#include <trajopt_ifopt/core/constraint_set.h>
#include <trajopt_ifopt/core/problem.h>
#include <trajopt_ifopt/variable_sets/nodes_variables.h>
#include <trajopt_ifopt/variable_sets/node.h>
#include <trajopt_ifopt/variable_sets/var.h>
#include <trajopt_ifopt/costs/absolute_cost.h>
#include <trajopt_ifopt/costs/squared_cost.h>
#include <trajopt_ifopt/utils/ifopt_utils.h>

/**
 * @brief The SimpleTestConstraint class
 * @details
 *    y(x) = x^2 + 4x + 3
 *   dy(x) = 2x + 4
 */
class SimpleTestConstraint : public trajopt_ifopt::ConstraintSet
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  SimpleTestConstraint(std::shared_ptr<const trajopt_ifopt::Var> position_var,
                       std::string name = "SimpleTestConstraint",
                       double coeff = 1)
    : ConstraintSet(std::move(name), 1), position_var_(std::move(position_var))
  {
    coeffs_ = Eigen::VectorXd::Constant(1, coeff);
    bounds_ = std::vector<trajopt_ifopt::Bounds>(1, trajopt_ifopt::BoundZero);
  }

  int update() final { return rows_; }

  Eigen::VectorXd getValues() const final
  {
    Eigen::VectorXd output(1);
    double v = position_var_->value()(0);
    output(0) = std::pow(v, 2) + (4 * v) + 3;
    return output;
  }

  Eigen::VectorXd getCoefficients() const final { return coeffs_; }

  std::vector<trajopt_ifopt::Bounds> getBounds() const final { return bounds_; }

  trajopt_ifopt::Jacobian getJacobian() const final
  {
    trajopt_ifopt::Jacobian jac(rows_, variables_->getRows());
    // dy = 2x + 4;
    // Reserve enough room in the sparse matrix
    jac.reserve(1);
    jac.coeffRef(0, position_var_->getIndex()) = (2 * position_var_->value()(0)) + 4;
    return jac;
  }

private:
  /** @brief The constraint coefficients */
  Eigen::VectorXd coeffs_;

  /** @brief Bounds on the positions of each joint */
  std::vector<trajopt_ifopt::Bounds> bounds_;

  /** @brief Pointers to the vars used by this constraint.
   *
   * Do not access them directly. Instead use this->GetVariables()->GetComponent(position_var->getName())->getValues()*/
  std::shared_ptr<const trajopt_ifopt::Var> position_var_;
};

/** @brief A one-row constraint with a fixed value, a zero target and a unit Jacobian */
class FixedValueConstraint : public trajopt_ifopt::ConstraintSet
{
public:
  FixedValueConstraint(std::shared_ptr<const trajopt_ifopt::Var> var, double value)
    : ConstraintSet("FixedValueConstraint", 1), var_(std::move(var)), value_(value)
  {
  }

  int update() final { return rows_; }
  Eigen::VectorXd getValues() const final { return Eigen::VectorXd::Constant(1, value_); }
  Eigen::VectorXd getCoefficients() const final { return Eigen::VectorXd::Ones(1); }
  std::vector<trajopt_ifopt::Bounds> getBounds() const final { return { trajopt_ifopt::BoundZero }; }

  trajopt_ifopt::Jacobian getJacobian() const final
  {
    trajopt_ifopt::Jacobian jac(rows_, variables_->getRows());
    jac.coeffRef(0, var_->getIndex()) = 1.0;
    return jac;
  }

private:
  std::shared_ptr<const trajopt_ifopt::Var> var_;
  double value_;
};

/** @brief The gradient entry of a cost of weight 2 on a FixedValueConstraint with @p value */
template <typename Cost>
double fixedValueGradient(double value)
{
  std::vector<std::unique_ptr<trajopt_ifopt::Node>> nodes;
  auto node = std::make_unique<trajopt_ifopt::Node>("Node");
  std::shared_ptr<const trajopt_ifopt::Var> var =
      node->addVar("position", { "x" }, Eigen::VectorXd::Zero(1), { trajopt_ifopt::NoBound });
  nodes.push_back(std::move(node));
  auto variables = std::make_shared<trajopt_ifopt::NodesVariables>("joint-trajectory", std::move(nodes));

  auto cnt = std::make_shared<FixedValueConstraint>(var, value);
  cnt->linkWithVariables(variables);
  const Cost cost(cnt, Eigen::VectorXd::Constant(1, 2.0));
  return cost.getJacobian().coeff(0, var->getIndex());
}

TEST(CostWrapperUnit, NaNValueGivesANaNGradient)  // NOLINT
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(std::isnan(fixedValueGradient<trajopt_ifopt::AbsoluteCost>(nan)));
  EXPECT_TRUE(std::isnan(fixedValueGradient<trajopt_ifopt::SquaredCost>(nan)));
}

TEST(CostWrapperUnit, InfiniteValueKeepsTheGradientSign)  // NOLINT
{
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_DOUBLE_EQ(fixedValueGradient<trajopt_ifopt::AbsoluteCost>(inf), 2.0);
  EXPECT_DOUBLE_EQ(fixedValueGradient<trajopt_ifopt::AbsoluteCost>(-inf), -2.0);
}

/** @brief Tests that GetValues and FillJacobianBlock return the correct values */
TEST(CostWrapperUnit, SquaredCost)  // NOLINT
{
  // 2) Add Variables
  std::vector<std::unique_ptr<trajopt_ifopt::Node>> nodes;
  std::shared_ptr<const trajopt_ifopt::Var> var;
  {
    auto node = std::make_unique<trajopt_ifopt::Node>("Node");
    Eigen::VectorXd pos(1);
    pos << -4;
    const std::vector<std::string> var_names = { "x" };
    var = node->addVar("position", { "x" }, pos, { trajopt_ifopt::NoBound });
    nodes.push_back(std::move(node));
  }
  auto variables = std::make_shared<trajopt_ifopt::NodesVariables>("joint-trajectory", std::move(nodes));

  // 3) Create the problem
  trajopt_ifopt::Problem nlp(variables);

  // 4) add cost
  auto cnt = std::make_shared<SimpleTestConstraint>(var);
  cnt->linkWithVariables(nlp.getOptVariables());
  auto cost = std::make_shared<trajopt_ifopt::SquaredCost>(cnt);
  nlp.addCostSet(cost);

  nlp.setVariables(var->value().data());
  auto exact_jac = nlp.evaluateCostFunctionGradient();
  auto numerical_jac = trajopt_ifopt::calcNumericalCostGradient(var->value().data(), nlp, 1e-8);

  EXPECT_NEAR(exact_jac(0, 0), numerical_jac(0, 0), 1e-6);

  // Squared cost jacobian = 2 * y(x) * dy(x)
  //   y(x) = x^2 + 4x + 3
  //   dy(x) = 2x + 4
  const double x = var->value()(0);
  const double jac = 2 * (std::pow(x, 2) + 4 * x + 3) * (2 * x + 4);
  EXPECT_NEAR(exact_jac(0, 0), jac, 1e-6);
  EXPECT_NEAR(numerical_jac(0, 0), jac, 1e-6);
}

/** @brief Tests that GetValues and FillJacobianBlock return the correct values */
TEST(CostWrapperUnit, WeightedSquaredCost)  // NOLINT
{
  // 2) Add Variables
  std::vector<std::unique_ptr<trajopt_ifopt::Node>> nodes;
  std::shared_ptr<const trajopt_ifopt::Var> var;
  {
    auto node = std::make_unique<trajopt_ifopt::Node>("Node");
    Eigen::VectorXd pos(1);
    pos << -4;
    const std::vector<std::string> var_names = { "x" };
    var = node->addVar("position", { "x" }, pos, { trajopt_ifopt::NoBound });
    nodes.push_back(std::move(node));
  }

  // 3) Create the problem
  auto variables = std::make_shared<trajopt_ifopt::NodesVariables>("joint-trajectory", std::move(nodes));
  trajopt_ifopt::Problem nlp(variables);

  // 4) add cost
  Eigen::VectorXd weights(1);
  weights(0) = 2;
  auto cnt = std::make_shared<SimpleTestConstraint>(var);
  cnt->linkWithVariables(nlp.getOptVariables());
  auto cost = std::make_shared<trajopt_ifopt::SquaredCost>(cnt, weights);
  nlp.addCostSet(cost);

  nlp.setVariables(var->value().data());
  auto exact_jac = nlp.evaluateCostFunctionGradient();
  auto numerical_jac = trajopt_ifopt::calcNumericalCostGradient(var->value().data(), nlp, 1e-8);

  EXPECT_NEAR(exact_jac(0, 0), numerical_jac(0, 0), 1e-6);

  // Squared cost jacobian = 2 * y(x) * dy(x)
  //   y(x) = x^2 + 4x + 3
  //   dy(x) = 2x + 4
  const double x = var->value()(0);
  const double jac = 2 * weights(0) * (std::pow(x, 2) + 4 * x + 3) * (2 * x + 4);
  EXPECT_NEAR(exact_jac(0, 0), jac, 1e-6);
  EXPECT_NEAR(numerical_jac(0, 0), jac, 1e-6);
}

/** @brief Tests that GetValues and FillJacobianBlock return the correct values */
TEST(CostWrapperUnit, AbsoluteCost)  // NOLINT
{
  // 2) Add Variables
  std::vector<std::unique_ptr<trajopt_ifopt::Node>> nodes;
  std::shared_ptr<const trajopt_ifopt::Var> var;
  {
    auto node = std::make_unique<trajopt_ifopt::Node>("Node");
    Eigen::VectorXd pos(1);
    pos << -4;
    const std::vector<std::string> var_names = { "x" };
    var = node->addVar("position", { "x" }, pos, { trajopt_ifopt::NoBound });
    nodes.push_back(std::move(node));
  }
  auto variables = std::make_shared<trajopt_ifopt::NodesVariables>("joint-trajectory", std::move(nodes));

  // 3) Create the problem
  trajopt_ifopt::Problem nlp(variables);

  // 4) add cost
  auto cnt = std::make_shared<SimpleTestConstraint>(var);
  cnt->linkWithVariables(nlp.getOptVariables());
  auto cost = std::make_shared<trajopt_ifopt::AbsoluteCost>(cnt);
  nlp.addCostSet(cost);

  nlp.setVariables(var->value().data());
  auto exact_jac = nlp.evaluateCostFunctionGradient();
  auto numerical_jac = trajopt_ifopt::calcNumericalCostGradient(var->value().data(), nlp, 1e-8);

  EXPECT_NEAR(exact_jac(0, 0), numerical_jac(0, 0), 1e-6);

  // Absolute cost jacobian = (y(x) / |y(x)|) * dy(x)
  //   y(x) = x^2 + 4x + 3
  //   dy(x) = 2x + 4
  const double x = var->value()(0);
  const double jac = ((std::pow(x, 2) + (4 * x) + 3) / std::abs(std::pow(x, 2) + (4 * x) + 3)) * ((2 * x) + 4);
  EXPECT_NEAR(exact_jac(0, 0), jac, 1e-6);
  EXPECT_NEAR(numerical_jac(0, 0), jac, 1e-6);
}

/** @brief Tests that GetValues and FillJacobianBlock return the correct values */
TEST(CostWrapperUnit, WeightedAbsoluteCost)  // NOLINT
{
  // 2) Add Variables
  std::vector<std::unique_ptr<trajopt_ifopt::Node>> nodes;
  std::shared_ptr<const trajopt_ifopt::Var> var;
  {
    auto node = std::make_unique<trajopt_ifopt::Node>("Node");
    Eigen::VectorXd pos(1);
    pos << -4;
    const std::vector<std::string> var_names = { "x" };
    var = node->addVar("position", { "x" }, pos, { trajopt_ifopt::NoBound });
    nodes.push_back(std::move(node));
  }
  auto variables = std::make_shared<trajopt_ifopt::NodesVariables>("joint-trajectory", std::move(nodes));

  // 3) Create the problem
  trajopt_ifopt::Problem nlp(variables);

  // 4) add cost
  Eigen::VectorXd weights(1);
  weights(0) = 2;
  auto cnt = std::make_shared<SimpleTestConstraint>(var);
  cnt->linkWithVariables(nlp.getOptVariables());
  auto cost = std::make_shared<trajopt_ifopt::AbsoluteCost>(cnt, weights);
  nlp.addCostSet(cost);

  nlp.setVariables(var->value().data());
  auto exact_jac = nlp.evaluateCostFunctionGradient();
  auto numerical_jac = trajopt_ifopt::calcNumericalCostGradient(var->value().data(), nlp, 1e-8);  // NOLINT

  EXPECT_NEAR(exact_jac(0, 0), numerical_jac(0, 0), 1e-6);

  // Absolute cost jacobian = (y(x) / |y(x)|) * dy(x)
  //   y(x) = x^2 + 4x + 3
  //   dy(x) = 2x + 4
  const double x = var->value()(0);
  const double jac =
      (weights(0) * (std::pow(x, 2) + (4 * x) + 3) / std::abs(std::pow(x, 2) + (4 * x) + 3)) * ((2 * x) + 4);
  EXPECT_NEAR(exact_jac(0, 0), jac, 1e-6);
  EXPECT_NEAR(numerical_jac(0, 0), jac, 1e-6);
}

// A cost wrapper is one row, so it reports one unit weight whatever its wrapped constraint's coefficients are;
// the weights given to its constructor are already in getCost().
TEST(CostWrapperUnit, WrapperCoefficientsAreOnePerRow)  // NOLINT
{
  std::vector<std::unique_ptr<trajopt_ifopt::Node>> nodes;
  auto node = std::make_unique<trajopt_ifopt::Node>("Node");
  std::shared_ptr<const trajopt_ifopt::Var> var =
      node->addVar("position", { "x" }, Eigen::VectorXd::Constant(1, -4), { trajopt_ifopt::NoBound });
  nodes.push_back(std::move(node));
  auto variables = std::make_shared<trajopt_ifopt::NodesVariables>("joint-trajectory", std::move(nodes));

  auto cnt = std::make_shared<SimpleTestConstraint>(var, "SimpleTestConstraint", 3.0);
  cnt->linkWithVariables(variables);
  const trajopt_ifopt::SquaredCost squared(cnt, Eigen::VectorXd::Constant(1, 2.0));
  const trajopt_ifopt::AbsoluteCost absolute(cnt, Eigen::VectorXd::Constant(1, 2.0));

  EXPECT_TRUE(squared.getCoefficients().isApprox(Eigen::VectorXd::Ones(1)));
  EXPECT_TRUE(absolute.getCoefficients().isApprox(Eigen::VectorXd::Ones(1)));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
