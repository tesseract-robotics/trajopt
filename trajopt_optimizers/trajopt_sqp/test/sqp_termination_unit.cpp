/**
 * @file sqp_termination_unit.cpp
 * @brief Tests how TrustRegionSQPSolver ends a solve and reports why
 *
 * @author Roelof Oomen
 * @date October 13, 2026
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

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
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

#include "scripted_qp_solver.h"

using trajopt_sqp::SQPStatus;

namespace
{
/** @brief Two variables in [-1, 1], starting at 0 and pulled toward (0.8, -0.3) by a squared cost */
template <typename Problem = trajopt_sqp::TrajOptQPProblem>
std::shared_ptr<Problem> makeProblem()
{
  auto node = std::make_unique<trajopt_ifopt::Node>("Joints");
  const std::vector<std::string> names{ "j0", "j1" };
  const std::vector<trajopt_ifopt::Bounds> bounds(2, trajopt_ifopt::Bounds(-1.0, 1.0));
  const std::shared_ptr<const trajopt_ifopt::Var> var =
      node->addVar("position", names, Eigen::Vector2d::Zero(), bounds);
  std::vector<std::unique_ptr<trajopt_ifopt::Node>> nodes;
  nodes.push_back(std::move(node));
  auto variables = std::make_shared<trajopt_ifopt::NodesVariables>("trajectory", std::move(nodes));

  auto qp = std::make_shared<Problem>(variables);
  qp->addCostSet(std::make_shared<trajopt_ifopt::JointPosConstraint>(
                     Eigen::Vector2d(0.8, -0.3), var, Eigen::VectorXd::Ones(1), "Target"),
                 trajopt_sqp::CostPenaltyType::kSquared);
  qp->setup();
  return qp;
}

/** @brief A QP solver that solves with OSQP and reports what its script says */
std::shared_ptr<trajopt_sqp::test::ScriptedQPSolver> scriptedOsqp()
{
  return std::make_shared<trajopt_sqp::test::ScriptedQPSolver>(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
}

/** @brief A QP problem that records the first coordinate of every point the solver sets */
class RecordingQPProblem : public trajopt_sqp::TrajOptQPProblem
{
public:
  using trajopt_sqp::TrajOptQPProblem::TrajOptQPProblem;

  void setVariables(const double* x) override
  {
    points.push_back(x[0]);
    trajopt_sqp::TrajOptQPProblem::setVariables(x);
  }

  std::vector<double> points;
};

/** @brief A callback that counts its calls and never stops the solve */
class CountingCallback : public trajopt_sqp::SQPCallback
{
public:
  bool execute(const trajopt_sqp::QPProblem& /*problem*/, const trajopt_sqp::SQPResults& /*sqp_results*/) override
  {
    ++calls;
    return true;
  }

  int calls{ 0 };
};
}  // namespace

class SQPTermination : public testing::Test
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

TEST_F(SQPTermination, SpentFailureBudgetEndsTheSolve)  // NOLINT
{
  auto scripted = scriptedOsqp();
  scripted->every_solve = trajopt_sqp::test::ScriptedSolve{ false };
  trajopt_sqp::TrustRegionSQPSolver solver(scripted);
  solver.solve(makeProblem());
  EXPECT_EQ(solver.getStatus(), SQPStatus::kQPSolveFailed);
  EXPECT_EQ(scripted->solves, solver.params.max_qp_solver_failures + 1);
}

TEST_F(SQPTermination, FailureShrinkingToTinyBoxIsATinyBoxExit)  // NOLINT
{
  auto scripted = scriptedOsqp();
  scripted->script.push_back({ false });
  trajopt_sqp::TrustRegionSQPSolver solver(scripted);
  // One shrink by trust_shrink_ratio lands below min_trust_box_size
  solver.params.initial_trust_box_size = 1.5 * solver.params.min_trust_box_size;
  solver.solve(makeProblem());
  EXPECT_EQ(solver.getStatus(), SQPStatus::kConverged);
  EXPECT_EQ(scripted->solves, 1);
}

TEST_F(SQPTermination, StopTrialIsNotEvaluated)  // NOLINT
{
  // The squared cost is modeled exactly, so every step's ratio is 1 and the box grows 0.1, 0.15, 0.225, 0.3375.
  // x0 steps to 0.1, 0.25 and 0.475 (x1 reaches -0.3 on the third), predicting 0.2, 0.225 and 0.2; the step to
  // the target predicts 0.106 < 0.12 and stops.
  auto qp = makeProblem<RecordingQPProblem>();
  auto counter = std::make_shared<CountingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solver(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solver.params.min_approx_improve = 0.12;
  solver.verbose = true;
  solver.registerCallback(counter);
  testing::internal::CaptureStdout();
  solver.solve(qp);
  const std::string stop_output = testing::internal::GetCapturedStdout();
  const auto& r = solver.getResults();
  EXPECT_EQ(solver.getStatus(), SQPStatus::kConverged);
  EXPECT_NE(stop_output.find("min_approx_improve "), std::string::npos);
  EXPECT_EQ(r.overall_iteration, 4);
  EXPECT_NEAR(r.best_var_vals[0], 0.475, 1e-2);
  EXPECT_NEAR(r.new_var_vals[0], 0.8, 1e-2);
  EXPECT_EQ(counter->calls, r.overall_iteration - 1);
  for (const double p : qp->points)
    EXPECT_GT(std::abs(p - r.new_var_vals[0]), 1e-6);  // the stop trial's point is never set

  // A zero step stops too: the default tolerance converges at the target
  auto qp0 = makeProblem<RecordingQPProblem>();
  auto counter0 = std::make_shared<CountingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solver0(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solver0.registerCallback(counter0);
  solver0.solve(qp0);
  EXPECT_EQ(solver0.getStatus(), SQPStatus::kConverged);
  EXPECT_NEAR(solver0.getResults().best_var_vals[0], 0.8, 1e-3);
  EXPECT_EQ(counter0->calls, solver0.getResults().overall_iteration - 1);

  // The fractional tolerance stops too: the first trial predicts 0.2 / 0.73 = 0.274 < 0.3. No trial is evaluated,
  // so the exact fields keep their initial values and verbose output holds only the stop reason
  auto qpf = makeProblem<RecordingQPProblem>();
  auto counterf = std::make_shared<CountingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solverf(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solverf.params.min_approx_improve_frac = 0.3;
  solverf.verbose = true;
  solverf.registerCallback(counterf);
  testing::internal::CaptureStdout();
  solverf.solve(qpf);
  const std::string output = testing::internal::GetCapturedStdout();
  const auto& rf = solverf.getResults();
  EXPECT_EQ(solverf.getStatus(), SQPStatus::kConverged);
  EXPECT_EQ(rf.overall_iteration, 1);
  EXPECT_EQ(counterf->calls, 0);
  EXPECT_EQ(rf.new_exact_merit, std::numeric_limits<double>::max());
  EXPECT_NE(output.find("min_approx_improve_frac"), std::string::npos);
  EXPECT_EQ(output.find("INDIVIDUAL COSTS"), std::string::npos);
  EXPECT_NEAR(rf.best_var_vals[0], 0.0, 1e-6);
  for (const double p : qpf->points)
    EXPECT_GT(std::abs(p - rf.new_var_vals[0]), 1e-6);
}

TEST_F(SQPTermination, SolveQPProblemStillEvaluatesAndCallsBack)  // NOLINT
{
  // Once the solve stops, the loaded QP still yields the target; a direct call evaluates it and calls back
  auto qp = makeProblem<RecordingQPProblem>();
  auto counter = std::make_shared<CountingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solver(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solver.params.min_approx_improve = 0.12;
  solver.registerCallback(counter);
  solver.solve(qp);
  const int calls = counter->calls;
  EXPECT_EQ(solver.solveQPProblem(), SQPStatus::kRunning);
  EXPECT_EQ(counter->calls, calls + 1);
  EXPECT_NEAR(qp->points.at(qp->points.size() - 2), 0.8, 1e-2);  // set to the trial, then back to the best
  EXPECT_NEAR(qp->points.back(), 0.475, 1e-2);
  EXPECT_NEAR(solver.getResults().new_exact_merit, 0.0, 1e-4);  // the direct call evaluated the trial
}
