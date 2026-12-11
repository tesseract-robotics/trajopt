/**
 * @file sqp_iteration_cap_unit.cpp
 * @brief Tests the convexification budget of each SQP penalty iteration
 *
 * @author Roelof Oomen
 * @date October 1, 2026
 *
 * @copyright Copyright (c) 2026, Roelof Oomen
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
#include <gtest/gtest.h>
#include <Eigen/Core>
#include <tesseract/common/logging.h>
TRAJOPT_IGNORE_WARNINGS_POP

#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <trajopt_ifopt/constraints/joint_position_constraint.h>
#include <trajopt_ifopt/variable_sets/node.h>
#include <trajopt_ifopt/variable_sets/nodes_variables.h>
#include <trajopt_ifopt/variable_sets/var.h>
#include <trajopt_sqp/osqp_eigen_solver.h>
#include <trajopt_sqp/sqp_callback.h>
#include <trajopt_sqp/trajopt_qp_problem.h>
#include <trajopt_sqp/trust_region_sqp_solver.h>
#include <trajopt_sqp/types.h>

using trajopt_sqp::SQPStatus;

namespace
{
/**
 * @brief One variable x in [-bound, bound], starting at 0 and pulled toward cost_target by a squared cost
 * @param constraint_target When set, adds the hard constraint x = constraint_target (outside the bounds is infeasible)
 * @param cost_target The target of the squared cost
 * @param bound The variable bound magnitude
 * @param upper_limit When set, adds the constraint x <= upper_limit after the pin
 */
std::shared_ptr<trajopt_sqp::TrajOptQPProblem> makeProblem(std::optional<double> constraint_target = std::nullopt,
                                                           double cost_target = 0.8,
                                                           double bound = 1.0,
                                                           std::optional<double> upper_limit = std::nullopt)
{
  auto node = std::make_unique<trajopt_ifopt::Node>("Joints");
  const std::shared_ptr<const trajopt_ifopt::Var> var =
      node->addVar("position", { "j0" }, Eigen::VectorXd::Zero(1), { trajopt_ifopt::Bounds(-bound, bound) });
  std::vector<std::unique_ptr<trajopt_ifopt::Node>> nodes;
  nodes.push_back(std::move(node));
  auto variables = std::make_shared<trajopt_ifopt::NodesVariables>("trajectory", std::move(nodes));

  auto qp = std::make_shared<trajopt_sqp::TrajOptQPProblem>(variables);
  qp->addCostSet(std::make_shared<trajopt_ifopt::JointPosConstraint>(
                     Eigen::VectorXd::Constant(1, cost_target), var, Eigen::VectorXd::Ones(1), "Target"),
                 trajopt_sqp::CostPenaltyType::kSquared);
  if (constraint_target)
  {
    const std::vector<trajopt_ifopt::Bounds> cnt_bounds{ trajopt_ifopt::Bounds(*constraint_target,
                                                                               *constraint_target) };
    qp->addConstraintSet(
        std::make_shared<trajopt_ifopt::JointPosConstraint>(cnt_bounds, var, Eigen::VectorXd::Ones(1), "Pin"));
  }
  if (upper_limit)
  {
    const std::vector<trajopt_ifopt::Bounds> limit{ trajopt_ifopt::Bounds(-std::numeric_limits<double>::infinity(),
                                                                          *upper_limit) };
    qp->addConstraintSet(
        std::make_shared<trajopt_ifopt::JointPosConstraint>(limit, var, Eigen::VectorXd::Ones(1), "Limit"));
  }
  qp->setup();
  return qp;
}

trajopt_sqp::TrustRegionSQPSolver makeSolver() { return { std::make_shared<trajopt_sqp::OSQPEigenSolver>() }; }

/** @brief Stop the optimization at every call from overall iteration stop_from on */
class StopCallback : public trajopt_sqp::SQPCallback
{
public:
  explicit StopCallback(int stop_from = 0) : stop_from_(stop_from) {}
  bool execute(const trajopt_sqp::QPProblem& /*problem*/, const trajopt_sqp::SQPResults& sqp_results) override
  {
    return sqp_results.overall_iteration < stop_from_;
  }

private:
  int stop_from_;
};
}  // namespace

class SQPIterationCap : public testing::Test
{
protected:
  void SetUp() override
  {
    level_ = tesseract::common::getLogger()->level();
    tesseract::common::getLogger()->set_level(spdlog::level::off);
  }

  void TearDown() override { tesseract::common::getLogger()->set_level(level_); }

private:
  spdlog::level::level_enum level_{ spdlog::level::info };
};

TEST_F(SQPIterationCap, ARoundRunsUpToMaxIterConvexifications)  // NOLINT
{
  // A far target, a small fixed box and no expansion: every convexification accepts one short step
  auto qp = makeProblem(std::nullopt, 100.0, 1000.0);

  auto solver = makeSolver();
  solver.params.initial_trust_box_size = 0.5;
  solver.params.trust_expand_ratio = 1.0;
  solver.params.max_iter = 150;
  solver.solve(qp);
  EXPECT_EQ(solver.getResults().convexify_iteration, 150);
  EXPECT_NEAR(solver.getResults().best_var_vals[0], 75.0, 1e-3);
  // Without constraints the iterate is feasible, which ends the solve
  EXPECT_EQ(solver.getStatus(), SQPStatus::kConverged);
}

TEST_F(SQPIterationCap, IterationLimitAtAnInfeasibleIterateRaisesThePenalty)  // NOLINT
{
  auto solver = makeSolver();
  solver.params.max_iter = 1;
  solver.params.max_merit_coeff_increases = 1;
  solver.solve(makeProblem(5.0));  // the pin lies outside the variable bounds
  EXPECT_EQ(solver.getStatus(), SQPStatus::kPenaltyIterationLimit);
  EXPECT_EQ(solver.getResults().penalty_iteration, 1);
  // Without the limit the growing trust box would take several convexifications to reach the variable bound
  EXPECT_EQ(solver.getResults().convexify_iteration, 1);
}

TEST_F(SQPIterationCap, EachPenaltyIterationGetsItsOwnIterationBudget)  // NOLINT
{
  // A fixed 0.01 box and no expansion: every convexification moves x0 by 0.01 toward a pin it cannot reach in time
  auto solver = makeSolver();
  solver.params.initial_trust_box_size = 0.01;
  solver.params.trust_expand_ratio = 1.0;
  solver.params.max_iter = 3;
  solver.params.max_merit_coeff_increases = 2;
  solver.solve(makeProblem(0.9));
  EXPECT_EQ(solver.getStatus(), SQPStatus::kPenaltyIterationLimit);
  EXPECT_EQ(solver.getResults().overall_iteration, 9);
  EXPECT_EQ(solver.getResults().convexify_iteration, 3);
  EXPECT_NEAR(solver.getResults().best_var_vals[0], 0.09, 1e-3);
}

TEST_F(SQPIterationCap, ALateViolatedConstraintGetsItsFullPenaltyBudget)  // NOLINT
{
  // x is pulled toward 0, the unreachable pin x = 5 and the limit x <= 0.2. The pin's coefficient goes 0.1, 1, 10. At
  // 1 it drags x past the limit, which is raised from then on, and the limit holds again once its coefficient
  // matches the pin's
  auto solver = makeSolver();
  solver.params.initial_merit_error_coeff = 0.1;
  solver.params.merit_coeff_increase_ratio = 10;
  solver.params.max_merit_coeff_increases = 2;
  solver.params.inflate_constraints_individually = true;
  solver.solve(makeProblem(5.0, 0.0, 1.0, 0.2));

  const trajopt_sqp::SQPResults& results = solver.getResults();
  EXPECT_EQ(solver.getStatus(), SQPStatus::kPenaltyIterationLimit);
  // The limit is raised a penalty iteration later than the pin, so the solve runs one past the global count
  EXPECT_EQ(results.penalty_iteration, 3);
  EXPECT_EQ(results.merit_coeff_increases, Eigen::Vector2i(2, 2));
  EXPECT_NEAR(results.merit_error_coeffs[0], 10.0, 1e-12);
  EXPECT_NEAR(results.merit_error_coeffs[1], 10.0, 1e-12);
  EXPECT_GT(results.best_constraint_violations.raw[0], solver.params.cnt_tolerance);
  EXPECT_LE(results.best_constraint_violations.raw[1], solver.params.cnt_tolerance);
}

TEST_F(SQPIterationCap, AFeasibleSolveRaisesNothing)  // NOLINT
{
  auto solver = makeSolver();
  solver.solve(makeProblem(0.5, 0.8, 1.0, 0.9));
  EXPECT_EQ(solver.getStatus(), SQPStatus::kConverged);
  EXPECT_EQ(solver.getResults().penalty_iteration, 0);
  EXPECT_EQ(solver.getResults().merit_error_coeffs, Eigen::Vector2d::Constant(solver.params.initial_merit_error_coeff));
  EXPECT_EQ(solver.getResults().merit_coeff_increases, Eigen::Vector2i::Zero());
}

TEST_F(SQPIterationCap, GlobalInflationRaisesMaxMeritCoeffIncreasesTimes)  // NOLINT
{
  // The pin x = 5 is unreachable, so every penalty iteration ends infeasible
  auto solver = makeSolver();
  solver.params.initial_merit_error_coeff = 0.1;
  solver.params.merit_coeff_increase_ratio = 10;
  solver.params.max_merit_coeff_increases = 2;
  solver.params.inflate_constraints_individually = false;
  solver.solve(makeProblem(5.0, 0.0, 1.0, 0.2));

  EXPECT_EQ(solver.getStatus(), SQPStatus::kPenaltyIterationLimit);
  EXPECT_EQ(solver.getResults().penalty_iteration, 2);
  // Every unit is raised together, and not after the last penalty iteration
  EXPECT_EQ(solver.getResults().merit_coeff_increases, Eigen::Vector2i(2, 2));
  EXPECT_NEAR(solver.getResults().merit_error_coeffs[0], 10.0, 1e-12);
  EXPECT_NEAR(solver.getResults().merit_error_coeffs[1], 10.0, 1e-12);
}

TEST_F(SQPIterationCap, ZeroPenaltyBudgetRunsOnePenaltyIteration)  // NOLINT
{
  {  // A feasible problem converges
    auto solver = makeSolver();
    solver.params.max_merit_coeff_increases = 0;
    solver.solve(makeProblem());
    EXPECT_EQ(solver.getStatus(), SQPStatus::kConverged);
    EXPECT_GT(solver.getResults().overall_iteration, 0);
  }

  {  // An infeasible one ends without a raise
    auto solver = makeSolver();
    solver.params.max_merit_coeff_increases = 0;
    solver.solve(makeProblem(5.0));
    EXPECT_EQ(solver.getStatus(), SQPStatus::kPenaltyIterationLimit);
    EXPECT_GT(solver.getResults().overall_iteration, 0);
    EXPECT_EQ(solver.getResults().penalty_iteration, 0);
    EXPECT_EQ(solver.getResults().merit_error_coeffs[0], solver.params.initial_merit_error_coeff);
    EXPECT_EQ(solver.getResults().merit_coeff_increases[0], 0);
  }
}

TEST_F(SQPIterationCap, ZeroIterationBudgetEndsWithoutAStep)  // NOLINT
{
  {  // A feasible start ends at once
    auto solver = makeSolver();
    solver.params.max_iter = 0;
    solver.solve(makeProblem());
    EXPECT_EQ(solver.getStatus(), SQPStatus::kConverged);
    EXPECT_EQ(solver.getResults().overall_iteration, 0);
  }

  {  // An infeasible start raises the penalty every penalty iteration without a step
    auto solver = makeSolver();
    solver.params.max_iter = 0;
    solver.solve(makeProblem(0.5));
    EXPECT_EQ(solver.getStatus(), SQPStatus::kPenaltyIterationLimit);
    EXPECT_EQ(solver.getResults().overall_iteration, 0);
  }
}

TEST_F(SQPIterationCap, CallbackStopEndsTheSolve)  // NOLINT
{
  // A callback stop at the initial point ends the solve before the first QP
  auto solver = makeSolver();
  solver.registerCallback(std::make_shared<StopCallback>());
  solver.solve(makeProblem(0.5));
  EXPECT_EQ(solver.getStatus(), SQPStatus::kStoppedByCallback);
  EXPECT_EQ(solver.getResults().overall_iteration, 0);
  EXPECT_EQ(solver.getResults().penalty_iteration, 0);

  // A stop after the first evaluated trial ends the solve there
  auto solver1 = makeSolver();
  solver1.registerCallback(std::make_shared<StopCallback>(1));
  solver1.solve(makeProblem(0.5));
  EXPECT_EQ(solver1.getStatus(), SQPStatus::kStoppedByCallback);
  EXPECT_EQ(solver1.getResults().overall_iteration, 1);
  EXPECT_EQ(solver1.getResults().penalty_iteration, 0);
}
