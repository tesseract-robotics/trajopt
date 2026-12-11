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

#include "scripted_qp_solver.h"

using trajopt_sqp::SQPStatus;

namespace
{
const double NAN_D = std::numeric_limits<double>::quiet_NaN();
const double INF_D = std::numeric_limits<double>::infinity();

/**
 * @brief One one-sided row on the first variable of a block, valued at that variable with Jacobian 1, made non-finite
 * by mode. Its bound holds wherever the value is finite.
 */
class NonFiniteSet : public trajopt_ifopt::ConstraintSet
{
public:
  enum class Mode
  {
    kValueNaNAbove,  ///< the value is NaN where the variable exceeds 0.4
    kJacobianNaN,    ///< the Jacobian entry is NaN everywhere
    kValueInf,       ///< the value is +inf everywhere
    kFinite,         ///< the value and the Jacobian are finite everywhere
  };

  NonFiniteSet(std::shared_ptr<const trajopt_ifopt::Var> var,
               Mode mode,
               trajopt_ifopt::Bounds bounds,
               double weight = 1.0)
    : ConstraintSet("NonFinite", 1), var_(std::move(var)), mode_(mode), bounds_(bounds), weight_(weight)
  {
    non_zeros_ = 1;
  }

  int update() override { return rows_; }

  Eigen::VectorXd getValues() const override
  {
    const double x = var_->value()[0];
    if (mode_ == Mode::kValueInf)
      return Eigen::VectorXd::Constant(1, INF_D);
    if (mode_ == Mode::kValueNaNAbove && x > 0.4)
      return Eigen::VectorXd::Constant(1, NAN_D);
    return Eigen::VectorXd::Constant(1, x);
  }

  Eigen::VectorXd getCoefficients() const override { return Eigen::VectorXd::Constant(1, weight_); }
  std::vector<trajopt_ifopt::Bounds> getBounds() const override { return { bounds_ }; }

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
  trajopt_ifopt::Bounds bounds_;
  double weight_;
};

/** @brief One row per entry of a block, valued at that entry with Jacobian 1, weighted by weights and bounded by bounds
 */
class IdentityRowsSet : public trajopt_ifopt::ConstraintSet
{
public:
  IdentityRowsSet(std::shared_ptr<const trajopt_ifopt::Var> var, Eigen::VectorXd weights, trajopt_ifopt::Bounds bounds)
    : ConstraintSet("IdentityRows", static_cast<int>(weights.size()))
    , weights(std::move(weights))
    , var_(std::move(var))
    , bounds_(static_cast<std::size_t>(rows_), bounds)
  {
    non_zeros_ = rows_;
  }

  int update() override { return rows_; }
  Eigen::VectorXd getValues() const override { return var_->value(); }
  Eigen::VectorXd getCoefficients() const override { return weights; }
  std::vector<trajopt_ifopt::Bounds> getBounds() const override { return bounds_; }

  trajopt_ifopt::Jacobian getJacobian() const override
  {
    trajopt_ifopt::Jacobian jac(rows_, variables_->getRows());
    jac.reserve(rows_);
    for (Eigen::Index r = 0; r < rows_; ++r)
      jac.coeffRef(r, var_->getIndex() + r) = 1.0;
    return jac;
  }

  /** @brief The row weights, read at every linearization */
  Eigen::VectorXd weights;

private:
  std::shared_ptr<const trajopt_ifopt::Var> var_;
  std::vector<trajopt_ifopt::Bounds> bounds_;
};

/** @brief Two joint variables in [-1, 1], starting at 0 */
struct Joints
{
  std::shared_ptr<const trajopt_ifopt::Var> var;
  std::shared_ptr<trajopt_ifopt::NodesVariables> variables;
};

Joints makeJoints()
{
  auto node = std::make_unique<trajopt_ifopt::Node>("Joints");
  const std::vector<std::string> names{ "j0", "j1" };
  const std::vector<trajopt_ifopt::Bounds> bounds(2, trajopt_ifopt::Bounds(-1.0, 1.0));
  Joints joints;
  joints.var = node->addVar("position", names, Eigen::Vector2d::Zero(), bounds);
  std::vector<std::unique_ptr<trajopt_ifopt::Node>> nodes;
  nodes.push_back(std::move(node));
  joints.variables = std::make_shared<trajopt_ifopt::NodesVariables>("trajectory", std::move(nodes));
  return joints;
}

/**
 * @brief Two variables in [-1, 1], starting at 0 and pulled toward (0.8, -0.3) by a squared cost, plus a NonFiniteSet
 * constraint with set_bounds, x0 <= 1 by default, on the first when mode is given. The set reports set_weight and is a
 * cost of set_penalty instead of a constraint when that is given.
 */
template <typename Problem = trajopt_sqp::TrajOptQPProblem>
std::shared_ptr<Problem> makeProblem(std::optional<NonFiniteSet::Mode> mode = std::nullopt,
                                     trajopt_ifopt::Bounds set_bounds = trajopt_ifopt::Bounds(-INF_D, 1.0),
                                     double set_weight = 1.0,
                                     std::optional<trajopt_sqp::CostPenaltyType> set_penalty = std::nullopt)
{
  const Joints joints = makeJoints();
  const std::shared_ptr<const trajopt_ifopt::Var>& var = joints.var;

  auto qp = std::make_shared<Problem>(joints.variables);
  qp->addCostSet(std::make_shared<trajopt_ifopt::JointPosConstraint>(
                     Eigen::Vector2d(0.8, -0.3), var, Eigen::VectorXd::Ones(1), "Target"),
                 trajopt_sqp::CostPenaltyType::kSquared);
  if (mode)
  {
    auto set = std::make_shared<NonFiniteSet>(var, *mode, set_bounds, set_weight);
    if (set_penalty)
      qp->addCostSet(set, *set_penalty);
    else
      qp->addConstraintSet(set);
  }
  qp->setup();
  return qp;
}

/** @brief A QP solver that solves with OSQP and applies its script */
std::shared_ptr<trajopt_sqp::test::ScriptedQPSolver> scriptedOsqp()
{
  return std::make_shared<trajopt_sqp::test::ScriptedQPSolver>(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
}

/** @brief A QP problem whose convexified costs are model_cost at every point, while the exact merits stay finite */
class ConstantModelQPProblem : public trajopt_sqp::TrajOptQPProblem
{
public:
  using trajopt_sqp::TrajOptQPProblem::TrajOptQPProblem;

  Eigen::VectorXd evaluateConvexCosts(const Eigen::Ref<const Eigen::VectorXd>& var_vals) const override
  {
    Eigen::VectorXd costs = trajopt_sqp::TrajOptQPProblem::evaluateConvexCosts(var_vals);
    costs.setConstant(model_cost);
    return costs;
  }

  double model_cost{ NAN_D };
};

/** @brief A QP problem that makes one part of every convexified QP non-finite: one entry NaN */
class PoisonedQPProblem : public trajopt_sqp::TrajOptQPProblem
{
public:
  enum class Part
  {
    kHessian,
    kGradient,
    kBounds,
  };

  using trajopt_sqp::TrajOptQPProblem::TrajOptQPProblem;

  const trajopt_ifopt::Jacobian& getHessian() const override
  {
    if (poison != Part::kHessian)
      return trajopt_sqp::TrajOptQPProblem::getHessian();
    hessian_ = trajopt_sqp::TrajOptQPProblem::getHessian();
    hessian_.coeffRef(0, 0) = NAN_D;
    return hessian_;
  }

  const Eigen::VectorXd& getGradient() const override
  {
    if (poison != Part::kGradient)
      return trajopt_sqp::TrajOptQPProblem::getGradient();
    gradient_ = trajopt_sqp::TrajOptQPProblem::getGradient();
    gradient_[0] = NAN_D;
    return gradient_;
  }

  const Eigen::VectorXd& getBoundsLower() const override
  {
    if (poison != Part::kBounds)
      return trajopt_sqp::TrajOptQPProblem::getBoundsLower();
    bounds_lower_ = trajopt_sqp::TrajOptQPProblem::getBoundsLower();
    bounds_lower_[0] = NAN_D;
    return bounds_lower_;
  }

  Part poison{ Part::kHessian };

private:
  mutable trajopt_ifopt::Jacobian hessian_;
  mutable Eigen::VectorXd gradient_;
  mutable Eigen::VectorXd bounds_lower_;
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

// A +inf model merit gives a -inf predicted improvement, which must not pass the predicted-decrease stop
TEST_F(NonFinite, NonFiniteModelMeritIsAFailedSolve)  // NOLINT
{
  for (const double model_cost : { NAN_D, INF_D })
  {
    auto qp = makeProblem<ConstantModelQPProblem>();
    qp->model_cost = model_cost;
    auto rec = std::make_shared<RecordingCallback>();
    trajopt_sqp::TrustRegionSQPSolver solver(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
    solver.registerCallback(rec);
    solver.solve(qp);

    EXPECT_EQ(solver.getStatus(), SQPStatus::kQPSolveFailed) << "model cost " << model_cost;
    EXPECT_EQ(rec->calls.size(), 1U) << "model cost " << model_cost;  // only the initial point
    EXPECT_TRUE(solver.getResults().best_var_vals.isZero()) << "model cost " << model_cost;
  }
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

  ASSERT_GE(rec->calls.size(), 2U);
  const CallbackCall& first = rec->calls[1];
  EXPECT_EQ(first.iteration, 1);
  EXPECT_EQ(first.approx_merit_improve, 0.0);
  EXPECT_FALSE(first.accepted);
}

TEST_F(NonFinite, NonFiniteSolutionIsAFailedSolve)  // NOLINT
{
  auto scripted = scriptedOsqp();
  scripted->script.push_back({ true, /*non_finite_solution=*/true });
  auto rec = std::make_shared<RecordingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solver(scripted);
  solver.registerCallback(rec);
  solver.solve(makeProblem());

  // The failed solve is never evaluated, so no callback sees its point
  for (const auto& c : rec->calls)
  {
    if (c.iteration > 0)
    {
      EXPECT_TRUE(c.trial.allFinite()) << "iteration " << c.iteration;
    }
  }
  EXPECT_EQ(solver.getStatus(), SQPStatus::kConverged);
  EXPECT_TRUE(solver.getResults().best_var_vals.isApprox(Eigen::Vector2d(0.8, -0.3), 1e-3));
}

TEST_F(NonFinite, NonFiniteSolutionsSpendTheFailureBudget)  // NOLINT
{
  auto scripted = scriptedOsqp();
  scripted->every_solve = { true, /*non_finite_solution=*/true };
  trajopt_sqp::TrustRegionSQPSolver solver(scripted);
  // Each failure shrinks the box; these keep it at or above the minimum until the budget is spent
  solver.params.initial_trust_box_size = 0.1;
  solver.params.trust_shrink_ratio = 0.1;
  solver.params.min_trust_box_size = 1e-4;
  solver.params.max_qp_solver_failures = 3;
  solver.solve(makeProblem());

  EXPECT_EQ(solver.getStatus(), SQPStatus::kQPSolveFailed);
  EXPECT_EQ(scripted->solves, solver.params.max_qp_solver_failures + 1);
  EXPECT_TRUE(solver.getResults().best_var_vals.allFinite());
}

TEST_F(NonFinite, NonFiniteJacobianEndsTheSolve)  // NOLINT
{
  auto scripted = scriptedOsqp();
  trajopt_sqp::TrustRegionSQPSolver solver(scripted);
  solver.solve(makeProblem(NonFiniteSet::Mode::kJacobianNaN));

  EXPECT_EQ(solver.getStatus(), SQPStatus::kQPSolveFailed);
  EXPECT_EQ(scripted->solves, 0);
}

TEST_F(NonFinite, NonFiniteQPDataEndsTheSolve)  // NOLINT
{
  for (const auto part :
       { PoisonedQPProblem::Part::kHessian, PoisonedQPProblem::Part::kGradient, PoisonedQPProblem::Part::kBounds })
  {
    auto qp = makeProblem<PoisonedQPProblem>();
    qp->poison = part;
    auto scripted = scriptedOsqp();
    trajopt_sqp::TrustRegionSQPSolver solver(scripted);
    solver.solve(qp);

    EXPECT_EQ(solver.getStatus(), SQPStatus::kQPSolveFailed) << "part " << static_cast<int>(part);
    EXPECT_EQ(scripted->solves, 0) << "part " << static_cast<int>(part);
  }
}

TEST_F(NonFinite, NonFiniteInitialMeritEndsTheSolve)  // NOLINT
{
  auto scripted = scriptedOsqp();
  auto rec = std::make_shared<RecordingCallback>();
  trajopt_sqp::TrustRegionSQPSolver solver(scripted);
  solver.registerCallback(rec);
  solver.solve(makeProblem(NonFiniteSet::Mode::kValueInf));

  EXPECT_EQ(solver.getStatus(), SQPStatus::kQPSolveFailed);
  EXPECT_EQ(scripted->solves, 0);
  EXPECT_TRUE(rec->calls.empty());

  trajopt_sqp::TrustRegionSQPSolver fresh(scriptedOsqp());
  EXPECT_FALSE(fresh.init(makeProblem(NonFiniteSet::Mode::kValueInf)));
}

TEST_F(NonFinite, OneSidedBoundsAreNotNonFinite)  // NOLINT
{
  for (const auto& bounds : { trajopt_ifopt::Bounds(-INF_D, 1.0), trajopt_ifopt::Bounds(-1.0, INF_D) })
  {
    trajopt_sqp::TrustRegionSQPSolver solver(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
    solver.solve(makeProblem(NonFiniteSet::Mode::kFinite, bounds));

    EXPECT_EQ(solver.getStatus(), SQPStatus::kConverged);
    EXPECT_TRUE(solver.getResults().best_var_vals.isApprox(Eigen::Vector2d(0.8, -0.3), 1e-3));
  }
}

// A row of weight 0 is left out of the merit, so neither its values nor its Jacobian may reach the QP
TEST_F(NonFinite, DisabledNonFiniteRowIsLeftOutOfTheQP)  // NOLINT
{
  using Mode = NonFiniteSet::Mode;
  using trajopt_sqp::CostPenaltyType;
  const std::vector<std::optional<CostPenaltyType>> roles{
    std::nullopt, CostPenaltyType::kSquared, CostPenaltyType::kAbsolute, CostPenaltyType::kHinge
  };
  for (const auto mode : { Mode::kValueInf, Mode::kValueNaNAbove, Mode::kJacobianNaN })
    for (const auto& bounds : { trajopt_ifopt::Bounds(-INF_D, 1.0), trajopt_ifopt::Bounds(0.0, 0.0) })
      for (const auto& role : roles)
      {
        SCOPED_TRACE(testing::Message() << "mode " << static_cast<int>(mode) << ", lower bound " << bounds.getLower()
                                        << ", penalty " << (role ? static_cast<int>(*role) : -1));
        trajopt_sqp::TrustRegionSQPSolver solver(std::make_shared<trajopt_sqp::OSQPEigenSolver>());
        solver.solve(makeProblem(mode, bounds, 0.0, role));
        EXPECT_EQ(solver.getStatus(), SQPStatus::kConverged);
        EXPECT_TRUE(solver.getResults().best_var_vals.isApprox(Eigen::Vector2d(0.8, -0.3), 1e-3));
      }
}

// Disabling one row of a set leaves the linearization of the set's other rows as it is
TEST_F(NonFinite, DisabledRowsLeaveTheOtherRowsUnchanged)  // NOLINT
{
  struct Linearized
  {
    Eigen::MatrixXd nlp_columns;
    Eigen::VectorXd lower;
    Eigen::VectorXd upper;
  };
  const auto linearize = [](const Eigen::Vector2d& weights) {
    const Joints joints = makeJoints();
    trajopt_sqp::TrajOptQPProblem qp(joints.variables);
    qp.addConstraintSet(std::make_shared<IdentityRowsSet>(joints.var, weights, trajopt_ifopt::Bounds(0.5, 0.5)));
    qp.setup();
    qp.convexify();

    const Eigen::Index n = qp.getNumNLPVars();
    const Eigen::MatrixXd dense = Eigen::MatrixXd(qp.getConstraintMatrix());
    return Linearized{ dense.leftCols(n).topRows(2), qp.getBoundsLower().head(2), qp.getBoundsUpper().head(2) };
  };

  const Linearized all = linearize(Eigen::Vector2d(1.0, 1.0));
  const Linearized disabled = linearize(Eigen::Vector2d(0.0, 1.0));

  EXPECT_TRUE(disabled.nlp_columns.row(0).isZero());
  EXPECT_EQ(disabled.lower[0], 0.0);
  EXPECT_EQ(disabled.upper[0], 0.0);
  EXPECT_EQ(disabled.nlp_columns.row(1), all.nlp_columns.row(1));
  EXPECT_EQ(disabled.lower[1], all.lower[1]);
  EXPECT_EQ(disabled.upper[1], all.upper[1]);
}

// Rows are disabled in place, so a weight that changes between linearizations keeps the matrices' sparsity pattern
TEST_F(NonFinite, DisablingARowKeepsTheSparsityPattern)  // NOLINT
{
  const Joints joints = makeJoints();
  auto constraint =
      std::make_shared<IdentityRowsSet>(joints.var, Eigen::Vector2d::Ones(), trajopt_ifopt::Bounds(0.5, 0.5));
  auto cost = std::make_shared<IdentityRowsSet>(joints.var, Eigen::Vector2d::Ones(), trajopt_ifopt::Bounds(0.5, 0.5));
  trajopt_sqp::TrajOptQPProblem qp(joints.variables);
  qp.addConstraintSet(constraint);
  qp.addCostSet(cost, trajopt_sqp::CostPenaltyType::kSquared);
  qp.setup();

  qp.convexify();
  const Eigen::Index constraint_nnz = qp.getConstraintMatrix().nonZeros();
  const Eigen::Index hessian_nnz = qp.getHessian().nonZeros();

  constraint->weights = Eigen::Vector2d(0.0, 1.0);
  cost->weights = Eigen::Vector2d(0.0, 1.0);
  qp.convexify();
  EXPECT_EQ(qp.getConstraintMatrix().nonZeros(), constraint_nnz);
  EXPECT_EQ(qp.getHessian().nonZeros(), hessian_nnz);
}
