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

#include <array>
#include <cmath>
#include <cstddef>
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

/**
 * @brief What a callback saw: the iteration, x0 of the problem, the trial and the best point, the decision and whether
 * the call shows a new iterate
 */
struct CallbackCall
{
  int iteration;
  double problem;
  double trial;
  double best;
  bool accepted;
  bool new_iterate;
};

/** @brief A callback that records every call and stops the solve at overall iteration stop_at */
class RecordingCallback : public trajopt_sqp::SQPCallback
{
public:
  explicit RecordingCallback(int stop_at = -1) : stop_at_(stop_at) {}
  bool execute(const trajopt_sqp::QPProblem& problem, const trajopt_sqp::SQPResults& r) override
  {
    calls.push_back({ r.overall_iteration,
                      problem.getVariableValues()[0],
                      r.new_var_vals[0],
                      r.best_var_vals[0],
                      r.trial_accepted,
                      r.isNewIterate() });
    return r.overall_iteration != stop_at_;
  }
  std::vector<CallbackCall> calls;

private:
  int stop_at_;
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
  auto rec = std::make_shared<RecordingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solver(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solver.params.min_approx_improve = 0.12;
  solver.verbose = true;
  solver.registerCallback(rec);
  testing::internal::CaptureStdout();
  solver.solve(qp);
  const std::string stop_output = testing::internal::GetCapturedStdout();
  const auto& r = solver.getResults();
  EXPECT_EQ(solver.getStatus(), SQPStatus::kConverged);
  EXPECT_NE(stop_output.find("min_approx_improve "), std::string::npos);
  EXPECT_EQ(r.overall_iteration, 4);
  EXPECT_NEAR(r.best_var_vals[0], 0.475, 1e-2);
  EXPECT_NEAR(r.new_var_vals[0], 0.8, 1e-2);
  EXPECT_FALSE(r.trial_accepted);  // the stop trial is discarded, although the last evaluated trial was accepted
  EXPECT_EQ(rec->calls.size(), static_cast<std::size_t>(r.overall_iteration));
  for (const double p : qp->points)
    EXPECT_GT(std::abs(p - r.new_var_vals[0]), 1e-6);  // the stop trial's point is never set

  // A zero step stops too: the default tolerance converges at the target
  auto qp0 = makeProblem<RecordingQPProblem>();
  auto rec0 = std::make_shared<RecordingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solver0(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solver0.registerCallback(rec0);
  solver0.solve(qp0);
  EXPECT_EQ(solver0.getStatus(), SQPStatus::kConverged);
  EXPECT_NEAR(solver0.getResults().best_var_vals[0], 0.8, 1e-3);
  EXPECT_EQ(rec0->calls.size(), static_cast<std::size_t>(solver0.getResults().overall_iteration));

  // The fractional tolerance stops too: the first trial predicts 0.2 / 0.73 = 0.274 < 0.3. No trial is evaluated,
  // so the exact fields keep their initial values and verbose output holds only the stop reason
  auto qpf = makeProblem<RecordingQPProblem>();
  auto recf = std::make_shared<RecordingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solverf(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solverf.params.min_approx_improve_frac = 0.3;
  solverf.verbose = true;
  solverf.registerCallback(recf);
  testing::internal::CaptureStdout();
  solverf.solve(qpf);
  const std::string output = testing::internal::GetCapturedStdout();
  const auto& rf = solverf.getResults();
  EXPECT_EQ(solverf.getStatus(), SQPStatus::kConverged);
  EXPECT_EQ(rf.overall_iteration, 1);
  EXPECT_EQ(recf->calls.size(), 1U);
  EXPECT_EQ(rf.new_exact_merit, std::numeric_limits<double>::max());
  EXPECT_NE(output.find("min_approx_improve_frac"), std::string::npos);
  EXPECT_EQ(output.find("INDIVIDUAL COSTS"), std::string::npos);
  EXPECT_NEAR(rf.best_var_vals[0], 0.0, 1e-6);
  EXPECT_FALSE(rf.trial_accepted);
  EXPECT_TRUE(qpf->points.empty());  // no trial is evaluated, so the variables never move
}

TEST_F(SQPTermination, SolveQPProblemStillEvaluatesAndCallsBack)  // NOLINT
{
  // Once the solve stops, the loaded QP still yields the target; a direct call evaluates it and calls back
  auto qp = makeProblem<RecordingQPProblem>();
  auto rec = std::make_shared<RecordingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solver(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solver.params.min_approx_improve = 0.12;
  solver.registerCallback(rec);
  solver.solve(qp);
  const std::size_t calls = rec->calls.size();
  EXPECT_EQ(solver.solveQPProblem(), SQPStatus::kRunning);
  EXPECT_EQ(rec->calls.size(), calls + 1);
  EXPECT_NEAR(rec->calls.back().problem, 0.8, 1e-2);             // the callback sees the trial
  EXPECT_NEAR(qp->points.at(qp->points.size() - 2), 0.8, 1e-2);  // set to the trial, then back to the best
  EXPECT_NEAR(qp->points.back(), 0.475, 1e-2);
  EXPECT_NEAR(solver.getResults().new_exact_merit, 0.0, 1e-4);  // the direct call evaluated the trial

  // A callback that stops at the direct call's iteration ends it, with the problem back at the best point
  auto qp_stop = makeProblem<RecordingQPProblem>();
  auto rec_stop = std::make_shared<RecordingCallback>(4);
  trajopt_sqp::TrustRegionSQPSolver solver_stop(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solver_stop.params.min_approx_improve = 0.12;
  solver_stop.registerCallback(rec_stop);
  solver_stop.solve(qp_stop);
  // The stop trial is not evaluated, so only the direct call reaches iteration 4
  ASSERT_EQ(rec_stop->calls.size(), 4U);
  EXPECT_EQ(solver_stop.solveQPProblem(), SQPStatus::kStoppedByCallback);
  EXPECT_EQ(rec_stop->calls.size(), 5U);
  EXPECT_DOUBLE_EQ(qp_stop->getVariableValues()[0], solver_stop.getResults().best_var_vals[0]);
}

TEST_F(SQPTermination, CallbacksSeeTheInitialPointThenEachTrial)  // NOLINT
{
  // The initial point gets call 0; each evaluated trial gets a call with the problem at that trial
  auto qp = makeProblem<RecordingQPProblem>();
  auto rec = std::make_shared<RecordingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solver(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solver.params.min_approx_improve = 0.12;
  solver.registerCallback(rec);
  solver.solve(qp);
  ASSERT_EQ(rec->calls.size(), 4U);
  EXPECT_EQ(rec->calls[0].iteration, 0);
  EXPECT_EQ(rec->calls[0].problem, 0.0);
  EXPECT_EQ(rec->calls[0].best, 0.0);
  EXPECT_FALSE(rec->calls[0].accepted);
  EXPECT_TRUE(rec->calls[0].new_iterate);
  const std::array<double, 3> expected{ 0.1, 0.25, 0.475 };
  for (std::size_t i = 1; i <= 3; ++i)
  {
    const CallbackCall& c = rec->calls[i];
    EXPECT_EQ(c.iteration, static_cast<int>(i));
    EXPECT_DOUBLE_EQ(c.problem, c.trial);
    EXPECT_NEAR(c.trial, expected[i - 1], 1e-2);
    if (i == 1)
      EXPECT_EQ(c.best, 0.0);
    else
      EXPECT_NEAR(c.best, rec->calls[i - 1].trial, 1e-2);
    EXPECT_TRUE(c.accepted);
    EXPECT_TRUE(c.new_iterate);
  }
  // One setVariables() per evaluated trial: an accepted trial becomes the best point without a restore
  ASSERT_EQ(qp->points.size(), 3U);
  for (std::size_t i = 0; i < 3; ++i)
    EXPECT_NEAR(qp->points[i], expected[i], 1e-2);
  EXPECT_DOUBLE_EQ(qp->getVariableValues()[0], solver.getResults().best_var_vals[0]);
}

TEST_F(SQPTermination, RejectedTrialIsUndoneBeforeTheBoxShrinks)  // NOLINT
{
  // A rejected trial is undone before the bounds are rebuilt, so the shrunk box is centered on the best point
  auto qp = makeProblem<RecordingQPProblem>();
  auto rec = std::make_shared<RecordingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solver(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solver.params.improve_ratio_threshold = 1.5;
  solver.registerCallback(rec);
  solver.solve(qp);
  ASSERT_EQ(solver.getStatus(), SQPStatus::kConverged);
  ASSERT_EQ(rec->calls.size(), 5U);
  for (std::size_t i = 1; i < rec->calls.size(); ++i)
  {
    const CallbackCall& c = rec->calls[i];
    EXPECT_FALSE(c.accepted);
    EXPECT_FALSE(c.new_iterate);
    EXPECT_DOUBLE_EQ(c.problem, c.trial);
    EXPECT_EQ(c.best, 0.0);
    EXPECT_GT(c.trial, 0.0);
  }
  EXPECT_NEAR(rec->calls[1].trial, 0.1, 1e-2);
  EXPECT_NEAR(rec->calls[2].trial, 0.01, 1e-3);  // bounds built around the rejected trial would give about 0.11
  ASSERT_EQ(qp->points.size(), 8U);
  for (std::size_t k = 0; k < 4; ++k)
  {
    EXPECT_EQ(qp->points[2 * k], rec->calls[k + 1].trial);
    EXPECT_EQ(qp->points[(2 * k) + 1], 0.0);
  }
}

TEST_F(SQPTermination, CallbackStopOnAnAcceptedTrialKeepsTheBest)  // NOLINT
{
  // A callback stop on an accepted trial leaves the problem at the best point, not at the unapplied trial
  auto qp = makeProblem<RecordingQPProblem>();
  // Drive init() and stepSQPSolver() directly, as online planning does
  auto rec = std::make_shared<RecordingCallback>(2);
  trajopt_sqp::TrustRegionSQPSolver solver(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solver.registerCallback(rec);
  solver.init(qp);
  EXPECT_FALSE(solver.stepSQPSolver());
  EXPECT_TRUE(solver.stepSQPSolver());
  EXPECT_EQ(solver.getStatus(), SQPStatus::kStoppedByCallback);
  ASSERT_EQ(rec->calls.size(), 2U);
  EXPECT_EQ(rec->calls[1].iteration, 2);
  EXPECT_TRUE(rec->calls[1].accepted);
  EXPECT_DOUBLE_EQ(rec->calls[1].problem, rec->calls[1].trial);
  EXPECT_NEAR(rec->calls[1].trial, 0.25, 1e-2);
  EXPECT_EQ(qp->getVariableValues()[0], solver.getResults().best_var_vals[0]);
  EXPECT_NEAR(qp->getVariableValues()[0], 0.1, 1e-2);
}
