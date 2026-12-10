/**
 * @file non_finite_unit.cpp
 * @brief Tests that TrustRegionSQPSolver never accepts a non-finite trial
 *
 * @author Roelof Oomen
 * @date December 10, 2026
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
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <trajopt_ifopt/constraints/joint_position_constraint.h>
#include <trajopt_ifopt/core/bounds.h>
#include <trajopt_ifopt/core/constraint_set.h>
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
const double NAN_D = std::numeric_limits<double>::quiet_NaN();

/**
 * @brief One row x0 <= 1 on the first variable of a block, valued at that variable with Jacobian 1, made non-finite by
 * mode. The bound holds wherever the value is finite.
 */
class NonFiniteSet : public trajopt_ifopt::ConstraintSet
{
public:
  enum class Mode
  {
    kValueNaNAbove,  ///< the value is NaN where the variable exceeds 0.4
    kJacobianNaN,    ///< the Jacobian entry is NaN everywhere
    kValueInf,       ///< the value is +inf everywhere
  };

  NonFiniteSet(std::shared_ptr<const trajopt_ifopt::Var> var, Mode mode)
    : ConstraintSet("NonFinite", 1), var_(std::move(var)), mode_(mode)
  {
    non_zeros_ = 1;
  }

  int update() override { return rows_; }

  Eigen::VectorXd getValues() const override
  {
    const double x = var_->value()[0];
    if (mode_ == Mode::kValueInf)
      return Eigen::VectorXd::Constant(1, std::numeric_limits<double>::infinity());
    if (mode_ == Mode::kValueNaNAbove && x > 0.4)
      return Eigen::VectorXd::Constant(1, NAN_D);
    return Eigen::VectorXd::Constant(1, x);
  }

  Eigen::VectorXd getCoefficients() const override { return Eigen::VectorXd::Ones(1); }
  std::vector<trajopt_ifopt::Bounds> getBounds() const override
  {
    return { trajopt_ifopt::Bounds(-std::numeric_limits<double>::infinity(), 1.0) };
  }

  trajopt_ifopt::Jacobian getJacobian() const override
  {
    trajopt_ifopt::Jacobian jac(1, variables_->getRows());
    jac.reserve(1);
    jac.coeffRef(0, var_->getIndex()) = (mode_ == Mode::kJacobianNaN) ? NAN_D : 1.0;
    return jac;
  }

private:
  std::shared_ptr<const trajopt_ifopt::Var> var_;
  Mode mode_;
};

/**
 * @brief Two variables in [-1, 1], starting at 0 and pulled toward (0.8, -0.3) by a squared cost, plus a NonFiniteSet
 * constraint on the first when mode is given
 */
template <typename Problem = trajopt_sqp::TrajOptQPProblem>
std::shared_ptr<Problem> makeProblem(std::optional<NonFiniteSet::Mode> mode = std::nullopt)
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
  if (mode)
    qp->addConstraintSet(std::make_shared<NonFiniteSet>(var, *mode));
  qp->setup();
  return qp;
}

/** @brief A QP problem whose model costs are NaN, so the predicted improvement is NaN while the exact merits are not */
class NaNModelQPProblem : public trajopt_sqp::TrajOptQPProblem
{
public:
  using trajopt_sqp::TrajOptQPProblem::TrajOptQPProblem;

  Eigen::VectorXd evaluateConvexCosts(const Eigen::Ref<const Eigen::VectorXd>& var_vals) const override
  {
    Eigen::VectorXd costs = trajopt_sqp::TrajOptQPProblem::evaluateConvexCosts(var_vals);
    costs.setConstant(NAN_D);
    return costs;
  }
};

/**
 * @brief A QP problem whose model costs are the exact costs at the problem's variables. The solver evaluates the model
 * with the variables at the best point, so without constraint rows the predicted improvement is exactly 0.
 */
class FlatModelQPProblem : public trajopt_sqp::TrajOptQPProblem
{
public:
  using trajopt_sqp::TrajOptQPProblem::TrajOptQPProblem;

  Eigen::VectorXd evaluateConvexCosts(const Eigen::Ref<const Eigen::VectorXd>& /*var_vals*/) const override
  {
    return getExactCosts();
  }
};

/** @brief What a callback saw */
struct CallbackCall
{
  int iteration;
  bool accepted;
  bool new_iterate;
  double approx_merit_improve;
  Eigen::VectorXd trial;
  Eigen::VectorXd best;
};

/** @brief A callback that records every call */
class RecordingCallback : public trajopt_sqp::SQPCallback
{
public:
  bool execute(const trajopt_sqp::QPProblem& /*problem*/, const trajopt_sqp::SQPResults& r) override
  {
    calls.push_back({ r.overall_iteration,
                      r.trial_accepted,
                      r.isNewIterate(),
                      r.approx_merit_improve,
                      r.new_var_vals,
                      r.best_var_vals });
    return true;
  }

  /** @brief The call at overall_iteration, or nullptr if there was none */
  const CallbackCall* at(int iteration) const
  {
    for (const auto& c : calls)
      if (c.iteration == iteration)
        return &c;
    return nullptr;
  }

  std::vector<CallbackCall> calls;
};
}  // namespace

class NonFinite : public testing::Test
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

TEST_F(NonFinite, NaNPredictedImprovementIsRejected)  // NOLINT
{
  auto rec = std::make_shared<RecordingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solver(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solver.registerCallback(rec);
  solver.solve(makeProblem<NaNModelQPProblem>());

  const CallbackCall* first = rec->at(1);
  ASSERT_NE(first, nullptr);
  EXPECT_FALSE(first->accepted);
  EXPECT_TRUE(solver.getResults().best_var_vals.isZero());
}

TEST_F(NonFinite, NaNValueAtTheTrialIsRejected)  // NOLINT
{
  auto rec = std::make_shared<RecordingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solver(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solver.registerCallback(rec);
  solver.solve(makeProblem(NonFiniteSet::Mode::kValueNaNAbove));

  bool rejected_nan_trial = false;
  for (const auto& c : rec->calls)
  {
    rejected_nan_trial = rejected_nan_trial || (c.iteration > 0 && c.trial[0] > 0.4 && !c.accepted);
    if (!c.new_iterate)
      continue;
    const Eigen::VectorXd& point = (c.iteration == 0) ? c.best : c.trial;
    EXPECT_TRUE(point.allFinite()) << "iteration " << c.iteration;
    EXPECT_LE(point[0], 0.4 + 1e-9) << "iteration " << c.iteration;
  }
  EXPECT_TRUE(rejected_nan_trial);  // the solve did meet a NaN value
  EXPECT_TRUE(solver.getResults().best_var_vals.allFinite());
  EXPECT_TRUE(std::isfinite(solver.getResults().best_exact_merit));
}

TEST_F(NonFinite, ZeroPredictedImprovementIsStillRejected)  // NOLINT
{
  auto rec = std::make_shared<RecordingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solver(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
  solver.params.min_approx_improve = -1;
  solver.registerCallback(rec);
  solver.solve(makeProblem<FlatModelQPProblem>());

  const CallbackCall* first = rec->at(1);
  ASSERT_NE(first, nullptr);
  EXPECT_EQ(first->approx_merit_improve, 0.0);
  EXPECT_FALSE(first->accepted);
}
