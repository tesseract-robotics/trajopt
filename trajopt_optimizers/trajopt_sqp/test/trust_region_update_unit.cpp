/**
 * @file trust_region_update_unit.cpp
 * @brief Tests how TrustRegionSQPSolver resizes the trust region after a rejected step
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
/** @brief Two variables in [-1, 1], starting at 0 and pulled toward (0.8, -0.3) by a squared cost */
std::shared_ptr<trajopt_sqp::TrajOptQPProblem> makeProblem()
{
  auto node = std::make_unique<trajopt_ifopt::Node>("Joints");
  const std::vector<std::string> names{ "j0", "j1" };
  const std::vector<trajopt_ifopt::Bounds> bounds(2, trajopt_ifopt::Bounds(-1.0, 1.0));
  const std::shared_ptr<const trajopt_ifopt::Var> var =
      node->addVar("position", names, Eigen::Vector2d::Zero(), bounds);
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

/** @brief Records the box and the step of each successful QP solve, and stops the solve after max_solves of them */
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
