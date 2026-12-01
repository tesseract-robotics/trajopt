/**
 * @file trust_region_update_unit.cpp
 * @brief Tests how TrustRegionSQPSolver resizes the trust region
 *
 * @author Roelof Oomen
 * @date December 1, 2026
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

#include <algorithm>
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

namespace
{
/** @brief Two variables, in [-1, 1] by default, starting at start and pulled toward (0.8, -0.3) by a squared cost */
std::shared_ptr<trajopt_sqp::TrajOptQPProblem>
makeProblem(const std::vector<trajopt_ifopt::Bounds>& bounds =
                std::vector<trajopt_ifopt::Bounds>(2, trajopt_ifopt::Bounds(-1.0, 1.0)),
            const Eigen::Vector2d& start = Eigen::Vector2d::Zero())
{
  auto node = std::make_unique<trajopt_ifopt::Node>("Joints");
  const std::vector<std::string> names{ "j0", "j1" };
  const std::shared_ptr<const trajopt_ifopt::Var> var = node->addVar("position", names, start, bounds);
  std::vector<std::unique_ptr<trajopt_ifopt::Node>> nodes;
  nodes.push_back(std::move(node));
  auto variables = std::make_shared<trajopt_ifopt::NodesVariables>("trajectory", std::move(nodes));

  auto qp = std::make_shared<trajopt_sqp::TrajOptQPProblem>(variables);
  qp->addCostSet(std::make_shared<trajopt_ifopt::JointPosConstraint>(
                     Eigen::Vector2d(0.8, -0.3), var, Eigen::VectorXd::Ones(1), "Target"),
                 trajopt_sqp::CostPenaltyType::kSquared);
  qp->setup();
  return qp;
}

/** @brief A solver with a box of 10 and a shrink ratio of 0.25 */
trajopt_sqp::TrustRegionSQPSolver makeSolver(std::shared_ptr<trajopt_sqp::QPSolver> qp_solver, bool shrink_to_step)
{
  trajopt_sqp::TrustRegionSQPSolver solver(std::move(qp_solver));
  solver.params.initial_trust_box_size = 10;
  solver.params.trust_shrink_ratio = 0.25;
  solver.params.trust_shrink_to_step = shrink_to_step;
  return solver;
}

/** @brief Records the box, the step and the variable bounds of each successful QP solve, and stops the solve after
 * max_solves of them */
class StepRecorder : public trajopt_sqp::SQPCallback
{
public:
  explicit StepRecorder(std::size_t max_solves) : max_solves_(max_solves) {}

  bool execute(const trajopt_sqp::QPProblem& problem, const trajopt_sqp::SQPResults& sqp_results) override
  {
    // The call at the initial point (overall_iteration 0) follows no QP solve
    if (sqp_results.overall_iteration == 0)
      return true;

    const Eigen::Index n = problem.getNumNLPVars();
    boxes.emplace_back(sqp_results.box_size);
    steps.emplace_back(sqp_results.new_var_vals.head(n) - sqp_results.best_var_vals);
    return boxes.size() < max_solves_;
  }

  std::vector<Eigen::VectorXd> boxes;
  std::vector<Eigen::VectorXd> steps;

private:
  std::size_t max_solves_;
};

/** @brief j0 in [-1, 1], a range of 2, and j1 unbounded */
const std::vector<trajopt_ifopt::Bounds> kCappedBounds{ trajopt_ifopt::Bounds(-1.0, 1.0), trajopt_ifopt::NoBound };

/** @brief Solves with OSQP but returns the start point (0, 0), a zero step */
class ZeroStepSolver : public trajopt_sqp::test::ScriptedQPSolver
{
public:
  ZeroStepSolver() : ScriptedQPSolver(std::make_shared<trajopt_sqp::OSQPEigenSolver>()) {}

  Eigen::VectorXd getSolution() override
  {
    Eigen::VectorXd solution = ScriptedQPSolver::getSolution();
    solution.head(2).setZero();
    return solution;
  }
};
}  // namespace

class TrustRegionUpdate : public testing::Test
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

TEST_F(TrustRegionUpdate, RejectedStepShrinksTheBoxOrTheStep)  // NOLINT
{
  for (const bool to_step : { false, true })
  {
    SCOPED_TRACE(to_step ? "shrink to step" : "shrink the box");
    auto solver = makeSolver(std::make_shared<trajopt_sqp::OSQPEigenSolver>(), to_step);
    // The convexification of this problem is exact, so every step has ratio 1; a threshold above 1 rejects it
    solver.params.improve_ratio_threshold = 2;
    auto recorder = std::make_shared<StepRecorder>(2);
    solver.registerCallback(recorder);
    solver.solve(makeProblem());
    ASSERT_EQ(recorder->boxes.size(), 2);

    const Eigen::VectorXd& box = recorder->boxes[0];
    const Eigen::VectorXd& step = recorder->steps[0];
    EXPECT_TRUE(box.isApproxToConstant(10));
    EXPECT_NEAR(step[0], 0.8, 1e-3);
    EXPECT_NEAR(step[1], -0.3, 1e-3);

    const Eigen::VectorXd& next_box = recorder->boxes[1];
    const Eigen::VectorXd& next_step = recorder->steps[1];
    if (to_step)
    {
      // The box norm of the step is max_i |s_i| / box_i = 0.08 of the box
      const double fraction = step.cwiseAbs().cwiseQuotient(box).maxCoeff();
      EXPECT_TRUE(next_box.isApprox(0.25 * fraction * box, 1e-12));
      // The next step is cut by the box
      EXPECT_NEAR(next_step.cwiseAbs().maxCoeff(), next_box.maxCoeff(), 1e-3);
    }
    else
    {
      // The shrunk box still contains the rejected step, so the QP returns it again
      EXPECT_TRUE(next_box.isApprox(0.25 * box, 1e-12));
      EXPECT_TRUE((step.cwiseAbs().array() < next_box.array()).all());
      EXPECT_TRUE(next_step.isApprox(step, 1e-3));
    }
  }
}

TEST_F(TrustRegionUpdate, FailedSolveShrinksTheOldBox)  // NOLINT
{
  auto scripted =
      std::make_shared<trajopt_sqp::test::ScriptedQPSolver>(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  scripted->script.push_back({ false });
  auto solver = makeSolver(scripted, true);
  auto recorder = std::make_shared<StepRecorder>(1);
  solver.registerCallback(recorder);
  solver.solve(makeProblem());
  ASSERT_EQ(recorder->boxes.size(), 1);
  EXPECT_TRUE(recorder->boxes[0].isApproxToConstant(2.5));
}

TEST_F(TrustRegionUpdate, ZeroStepShrinksTheOldBox)  // NOLINT
{
  auto solver = makeSolver(std::make_shared<ZeroStepSolver>(), true);
  // Keep a zero predicted improvement from ending the solve, so that its ratio of 0 rejects the step
  solver.params.min_approx_improve = -1;
  solver.params.min_approx_improve_frac = std::numeric_limits<double>::lowest();
  auto recorder = std::make_shared<StepRecorder>(2);
  solver.registerCallback(recorder);
  solver.solve(makeProblem());
  ASSERT_EQ(recorder->boxes.size(), 2);
  EXPECT_TRUE(recorder->steps[0].isZero());
  EXPECT_TRUE(recorder->boxes[1].isApproxToConstant(2.5));
}

TEST_F(TrustRegionUpdate, BoxCapStopsExpansionAtTheVariableRange)  // NOLINT
{
  std::vector<Eigen::VectorXd> lower;
  std::vector<Eigen::VectorXd> upper;
  for (const bool cap : { false, true })
  {
    SCOPED_TRACE(cap ? "capped" : "uncapped");
    auto solver = makeSolver(std::make_shared<trajopt_sqp::OSQPEigenSolver>(), false);
    solver.params.initial_trust_box_size = 1;
    solver.params.trust_expand_ratio = 4;
    solver.params.trust_box_cap_at_variable_range = cap;
    auto recorder = std::make_shared<StepRecorder>(2);
    solver.registerCallback(recorder);
    auto qp = makeProblem(kCappedBounds);
    solver.solve(qp);

    // The step to the target is accepted, and the next QP, which predicts no improvement, ends the solve unevaluated
    ASSERT_EQ(recorder->boxes.size(), 1);
    EXPECT_TRUE(recorder->boxes[0].isApproxToConstant(1));

    // The accepted step expands the box from 1 to 4, past j0's range of 2
    const Eigen::VectorXd& box = solver.getResults().box_size;
    EXPECT_NEAR(box[0], cap ? 2.0 : 4.0, 1e-12);
    EXPECT_NEAR(box[1], 4.0, 1e-12);
    lower.push_back(qp->getBoundsLower());
    upper.push_back(qp->getBoundsUpper());
  }

  // The last QP, solved in the expanded box, is the same with and without the cap
  EXPECT_TRUE(lower[0] == lower[1]);
  EXPECT_TRUE(upper[0] == upper[1]);
}

TEST_F(TrustRegionUpdate, BoxCapLeavesTheQPBoundsUnchanged)  // NOLINT
{
  // An iterate at a limit needs the whole range to reach the other limit; one outside its limits is clamped first
  for (const Eigen::Vector2d& start : { Eigen::Vector2d(-1, 0), Eigen::Vector2d(0.5, 0), Eigen::Vector2d(3, 0) })
  {
    SCOPED_TRACE("start " + std::to_string(start[0]));
    auto uncapped = makeProblem(kCappedBounds, start);
    auto capped = makeProblem(kCappedBounds, start);
    capped->setBoxCapAtVariableRange(true);
    for (const double box : { 1.5, 2.0, 10.0 })
    {
      SCOPED_TRACE("box " + std::to_string(box));
      uncapped->setBoxSize(Eigen::Vector2d::Constant(box));
      capped->setBoxSize(Eigen::Vector2d::Constant(box));
      EXPECT_NEAR(capped->getBoxSize()[0], std::min(box, 2.0), 1e-12);
      EXPECT_NEAR(capped->getBoxSize()[1], box, 1e-12);
      EXPECT_TRUE(capped->getBoundsLower() == uncapped->getBoundsLower());
      EXPECT_TRUE(capped->getBoundsUpper() == uncapped->getBoundsUpper());
    }
  }
}

TEST_F(TrustRegionUpdate, PenaltyIncreaseRestartsFromTheLargestBoxEntry)  // NOLINT
{
  auto solver = makeSolver(std::make_shared<trajopt_sqp::OSQPEigenSolver>(), false);
  solver.params.trust_box_cap_at_variable_range = true;
  auto qp = makeProblem(kCappedBounds);
  solver.init(qp);
  // The box of 10 is capped at j0's range of 2
  EXPECT_TRUE(solver.getResults().box_size.isApprox(Eigen::Vector2d(2, 10), 1e-12));

  // The restart sets every entry to the largest one, at least the floor, and caps it again
  solver.adjustPenalty();
  const double floor = solver.params.min_trust_box_size / solver.params.trust_shrink_ratio * 1.5;
  const double restart = std::max(10.0, floor);
  EXPECT_TRUE(solver.getResults().box_size.isApprox(Eigen::Vector2d(2, restart), 1e-12));
}
