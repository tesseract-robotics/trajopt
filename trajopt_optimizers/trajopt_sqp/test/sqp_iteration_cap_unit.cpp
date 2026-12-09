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

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <trajopt_ifopt/constraints/joint_position_constraint.h>
#include <trajopt_ifopt/variable_sets/node.h>
#include <trajopt_ifopt/variable_sets/nodes_variables.h>
#include <trajopt_ifopt/variable_sets/var.h>
#include <trajopt_sqp/ifopt_qp_problem.h>
#include <trajopt_sqp/osqp_eigen_solver.h>
#include <trajopt_sqp/sqp_callback.h>
#include <trajopt_sqp/trajopt_qp_problem.h>
#include <trajopt_sqp/trust_region_sqp_solver.h>
#include <trajopt_sqp/types.h>
#ifdef TRAJOPT_SQP_HAS_PIQP
#include <trajopt_sqp/piqp_solver.h>
#endif

#include "scripted_qp_solver.h"

using trajopt_sqp::SQPStatus;

namespace
{
/**
 * @brief One variable x in [-bound, bound], starting at 0 and pulled toward cost_target by a squared cost
 * @param constraint_target When set, adds the hard constraint x = constraint_target (outside the bounds is infeasible)
 * @param cost_target The target of the squared cost
 * @param bound The variable bound magnitude
 * @tparam Problem The QP problem type
 */
template <typename Problem = trajopt_sqp::TrajOptQPProblem>
std::shared_ptr<Problem> makeProblem(std::optional<double> constraint_target = std::nullopt,
                                     double cost_target = 0.8,
                                     double bound = 1.0)
{
  auto node = std::make_unique<trajopt_ifopt::Node>("Joints");
  const std::shared_ptr<const trajopt_ifopt::Var> var =
      node->addVar("position", { "j0" }, Eigen::VectorXd::Zero(1), { trajopt_ifopt::Bounds(-bound, bound) });
  std::vector<std::unique_ptr<trajopt_ifopt::Node>> nodes;
  nodes.push_back(std::move(node));
  auto variables = std::make_shared<trajopt_ifopt::NodesVariables>("trajectory", std::move(nodes));

  auto qp = std::make_shared<Problem>(variables);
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
  qp->setup();
  return qp;
}

trajopt_sqp::TrustRegionSQPSolver makeSolver() { return { std::make_shared<trajopt_sqp::OSQPEigenSolver>() }; }

/** @brief Stop the optimization after every QP solve */
class StopCallback : public trajopt_sqp::SQPCallback
{
public:
  bool execute(const trajopt_sqp::QPProblem& /*problem*/, const trajopt_sqp::SQPResults& /*sqp_results*/) override
  {
    return false;
  }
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
  solver.params.max_merit_coeff_increases = 2;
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
  solver.params.max_merit_coeff_increases = 3;
  solver.solve(makeProblem(0.9));
  EXPECT_EQ(solver.getStatus(), SQPStatus::kPenaltyIterationLimit);
  EXPECT_EQ(solver.getResults().overall_iteration, 9);
  EXPECT_EQ(solver.getResults().convexify_iteration, 3);
  EXPECT_NEAR(solver.getResults().best_var_vals[0], 0.09, 1e-3);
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
  // An infeasible problem, so that neither the limit nor a converged iterate can end the solve first
  auto solver = makeSolver();
  solver.registerCallback(std::make_shared<StopCallback>());
  solver.solve(makeProblem(0.5));
  EXPECT_EQ(solver.getStatus(), SQPStatus::kStoppedByCallback);
  EXPECT_EQ(solver.getResults().overall_iteration, 1);
  EXPECT_EQ(solver.getResults().penalty_iteration, 0);
}

namespace
{
/** @brief Solve one problem, then with the same solver a larger one, and check the second solve */
void expectReuseOnAProblemOfAnotherSize(const std::shared_ptr<trajopt_sqp::QPSolver>& qp_solver)
{
  // Within the solvers' eps_abs of 1e-4 of the pin, as the other tests here
  constexpr double kPinTol = 1e-3;

  // The pin adds constraint rows and slack variables, so the second QP is larger than the first. IfoptQPProblem sizes
  // its QP at setup, not at the first convexify, so the QP size does not change during the second solve.
  using trajopt_sqp::IfoptQPProblem;
  auto scripted = std::make_shared<trajopt_sqp::test::ScriptedQPSolver>(qp_solver);
  trajopt_sqp::TrustRegionSQPSolver solver(scripted);
  solver.solve(makeProblem<IfoptQPProblem>());
  EXPECT_EQ(solver.getStatus(), SQPStatus::kConverged);

  auto pinned = makeProblem<IfoptQPProblem>(0.5);
  ASSERT_NE(solver.qp_solver->getSolverStatus(), trajopt_sqp::QPSolverStatus::kUninitialized);
  ASSERT_NE(pinned->getNumQPVars(), solver.qp_solver->getNumVars());
  solver.solve(pinned);
  EXPECT_EQ(solver.getStatus(), SQPStatus::kConverged);
  EXPECT_NEAR(solver.getResults().best_var_vals[0], 0.5, kPinTol);
  EXPECT_EQ(solver.qp_solver->getNumVars(), pinned->getNumQPVars());
  EXPECT_EQ(solver.qp_solver->getNumConstraints(), pinned->getNumQPConstraints());
  // The second problem's data never reaches the QP solver before init() has set it up for that size
  EXPECT_EQ(scripted->mismatched_updates, 0);
}
}  // namespace

TEST_F(SQPIterationCap, ReuseOnAProblemOfAnotherSizeInitsTheQPSolverAgain)  // NOLINT
{
  expectReuseOnAProblemOfAnotherSize(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
}

#ifdef TRAJOPT_SQP_HAS_PIQP
TEST_F(SQPIterationCap, ReuseOnAProblemOfAnotherSizeInitsPIQPAgain)  // NOLINT
{
  expectReuseOnAProblemOfAnotherSize(std::make_shared<trajopt_sqp::PIQPSolver>());
}
#endif

TEST_F(SQPIterationCap, EachSolveInitsTheQPSolver)  // NOLINT
{
  // Within the solvers' eps_abs of 1e-4 of the target, as the other tests here
  constexpr double kTargetTol = 1e-3;

  // Two problems of the same size: the second solve must not update the QP solver in place and warm start it from the
  // first problem's iterate. IfoptQPProblem sizes its QP at setup, so the QP size the second solve sees before its
  // first convexify equals the QP solver's; a TrajOptQPProblem reports size 0 until then, which hides the reuse.
  using trajopt_sqp::IfoptQPProblem;
  auto scripted =
      std::make_shared<trajopt_sqp::test::ScriptedQPSolver>(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  trajopt_sqp::TrustRegionSQPSolver solver(scripted);
  solver.solve(makeProblem<IfoptQPProblem>(std::nullopt, 0.8));
  EXPECT_EQ(solver.getStatus(), SQPStatus::kConverged);
  const int first_inits = scripted->inits;
  EXPECT_GE(first_inits, 1);

  auto second = makeProblem<IfoptQPProblem>(std::nullopt, 0.3);
  ASSERT_EQ(second->getNumQPVars(), solver.qp_solver->getNumVars());
  ASSERT_EQ(second->getNumQPConstraints(), solver.qp_solver->getNumConstraints());
  solver.solve(second);
  EXPECT_EQ(solver.getStatus(), SQPStatus::kConverged);
  EXPECT_NEAR(solver.getResults().best_var_vals[0], 0.3, kTargetTol);
  EXPECT_GT(scripted->inits, first_inits);
}
