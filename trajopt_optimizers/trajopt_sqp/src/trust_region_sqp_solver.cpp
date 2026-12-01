/**
 * @file trust_region_sqp_solver.cpp
 * @brief Contains the main trust region SQP solver. While it is based on the paper below, it has been completely
 * rewritten from trajopt_sco
 *
 * Schulman, J., Ho, J., Lee, A. X., Awwal, I., Bradlow, H., & Abbeel, P. (2013, June). Finding Locally Optimal,
 * Collision-Free Trajectories with Sequential Convex Optimization. In Robotics: science and systems (Vol. 9, No. 1, pp.
 * 1-10).
 *
 * @author Matthew Powelson
 * @date May 18, 2020
 *
 * @copyright Copyright (c) 2020, Southwest Research Institute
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
#include <trajopt_ifopt/core/eigen_types.h>
#include <trajopt_sqp/trust_region_sqp_solver.h>
#include <trajopt_sqp/qp_problem.h>
#include <trajopt_sqp/qp_solver.h>
#include <trajopt_sqp/sqp_callback.h>

#include <tesseract/common/logging.h>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cassert>
#include <cmath>
#include <utility>

namespace trajopt_sqp
{
namespace
{
/** @brief Evaluate the merit: the summed costs plus each merit unit's weighted violation times its coefficient. */
double meritValue(const Eigen::VectorXd& costs,
                  const ConstraintViolations& violations,
                  const Eigen::VectorXd& merit_error_coeffs)
{
  return costs.sum() + violations.weighted.dot(merit_error_coeffs);
}

/** @brief Whether every stored entry of the sparse matrix is finite */
bool allFinite(const trajopt_ifopt::Jacobian& m)
{
  for (Eigen::Index k = 0; k < m.outerSize(); ++k)
  {
    for (trajopt_ifopt::Jacobian::InnerIterator it(m, k); it; ++it)
    {
      if (!std::isfinite(it.value()))
        return false;
    }
  }
  return true;
}

/**
 * @brief Name the first non-finite part of the convexified QP, or return nullptr if it is finite
 * @details A one-sided row has an infinite bound, so the bounds are checked for NaN only
 */
const char* nonFiniteQPPart(const QPProblem& qp)
{
  if (!allFinite(qp.getHessian()))
    return "Hessian";
  if (!qp.getGradient().allFinite())
    return "gradient";
  if (!allFinite(qp.getConstraintMatrix()))
    return "constraint matrix";
  if (qp.getBoundsLower().hasNaN() || qp.getBoundsUpper().hasNaN())
    return "bounds";
  return nullptr;
}

/** @brief The step from @p from to @p to in the box's own norm, max_i |to_i - from_i| / box_i, capped at 1 */
double boxFraction(const Eigen::Ref<const Eigen::VectorXd>& to,
                   const Eigen::Ref<const Eigen::VectorXd>& from,
                   const Eigen::Ref<const Eigen::VectorXd>& box)
{
  double fraction = 0;
  for (Eigen::Index i = 0; i < box.size(); ++i)
  {
    if (box[i] > 0)
      fraction = std::max(fraction, std::abs(to[i] - from[i]) / box[i]);
  }
  return std::min(fraction, 1.0);
}
}  // namespace

const bool SUPER_DEBUG_MODE = false;

TrustRegionSQPSolver::TrustRegionSQPSolver(QPSolver::Ptr qp_solver) : qp_solver(std::move(qp_solver)) {}

bool TrustRegionSQPSolver::init(QPProblem::Ptr qp_prob)
{
  qp_problem = std::move(qp_prob);

  // Initialize optimization parameters
  results_ = SQPResults(qp_problem->getNumNLPVars(), qp_problem->getNumNLPConstraints(), qp_problem->getNumNLPCosts());
  results_.best_var_vals = qp_problem->getVariableValues();
  results_.merit_error_coeffs =
      Eigen::VectorXd::Constant(qp_problem->getNumNLPConstraints(), params.initial_merit_error_coeff);

  results_.best_costs = qp_problem->getExactCosts();

  qp_problem->setSumConstraintSetViolations(params.sum_constraint_set_violations);
  qp_problem->setBoxCapAtVariableRange(params.trust_box_cap_at_variable_range);
  results_.best_constraint_violations = qp_problem->getExactConstraintViolations();

  setBoxSize(params.initial_trust_box_size);
  constraintMeritCoeffChanged();

  // Every accepted trial has a finite merit, so a finite start keeps best_exact_merit finite throughout
  if (!std::isfinite(results_.best_exact_merit))
  {
    TESSERACT_LOG_ERROR("The merit at the initial point is not finite: {}", results_.best_exact_merit);
    return false;
  }
  return true;
}

void TrustRegionSQPSolver::setBoxSize(double box_size)
{
  qp_problem->setBoxSize(Eigen::VectorXd::Constant(qp_problem->getNumNLPVars(), box_size));
  results_.box_size = qp_problem->getBoxSize();
}

void TrustRegionSQPSolver::constraintMeritCoeffChanged()
{
  qp_problem->setConstraintMeritCoeff(results_.merit_error_coeffs);

  // Recalculate the best exact merit because merit coeffs may have changed
  results_.best_exact_merit =
      meritValue(results_.best_costs, results_.best_constraint_violations, results_.merit_error_coeffs);
}

void TrustRegionSQPSolver::registerCallback(const SQPCallback::Ptr& callback) { callbacks_.push_back(callback); }

const SQPStatus& TrustRegionSQPSolver::getStatus() { return status_; }

const SQPResults& TrustRegionSQPSolver::getResults() { return results_; }

void TrustRegionSQPSolver::solve(const QPProblem::Ptr& qp_problem)
{
  status_ = SQPStatus::kRunning;

  // Start time
  using Clock = std::chrono::steady_clock;
  auto start_time = Clock::now();

  // Initialize solver
  if (!init(qp_problem))
  {
    status_ = SQPStatus::kQPSolveFailed;
    return;
  }
  if (!callCallbacks())
  {
    status_ = SQPStatus::kStoppedByCallback;
    return;
  }

  // Penalty Iteration Loop; it ends when adjustPenalty() raises nothing (see SQPParameters::max_merit_coeff_increases)
  for (int penalty_iteration = 0;; penalty_iteration++)
  {
    results_.penalty_iteration = penalty_iteration;
    results_.convexify_iteration = 0;

    // Convexification loop: max_iter bounds each penalty iteration and max_time the whole run
    while (true)
    {
      const double elapsed_time = std::chrono::duration<double, std::milli>(Clock::now() - start_time).count() / 1000.0;
      if (elapsed_time > params.max_time)
      {
        TESSERACT_LOG_DEBUG("Elapsed time {} has exceeded max time {}", elapsed_time, params.max_time);
        status_ = SQPStatus::kTimeLimit;
        break;
      }

      // The limit ends this penalty iteration; a feasible iterate then ends the solve, an infeasible one raises the
      // penalty, and after the last penalty iteration ends the solve with kPenaltyIterationLimit
      if (results_.convexify_iteration >= params.max_iter)
      {
        TESSERACT_LOG_DEBUG("Iteration limit");
        break;
      }

      if (stepSQPSolver())
        break;
    }

    // A spent QP failure budget and a callback stop end the solve with their own status
    if (status_ == SQPStatus::kQPSolveFailed || status_ == SQPStatus::kStoppedByCallback)
      break;

    // Check if constraints are satisfied
    if (verifySQPSolverConvergence())
    {
      status_ = SQPStatus::kConverged;
      break;
    }

    // A time limit ends the penalty iteration loop
    if (status_ == SQPStatus::kTimeLimit)
      break;

    // Set status to running
    status_ = SQPStatus::kRunning;

    // ---------------------------
    // Constraints are not satisfied!
    // Penalty Adjustment
    // ---------------------------
    if (!adjustPenalty())
      break;
  }  // Penalty adjustment loop

  // If status is still set to running the penalty iteration limit was reached
  if (status_ == SQPStatus::kRunning)
  {
    status_ = SQPStatus::kPenaltyIterationLimit;
    TESSERACT_LOG_DEBUG("Penalty iteration limit, optimization couldn't satisfy all constraints");
  }

  // Final Cleanup
  if (SUPER_DEBUG_MODE)
    results_.print();
}

bool TrustRegionSQPSolver::verifySQPSolverConvergence()
{
  // Check if constraints are satisfied
  if (results_.best_constraint_violations.raw.size() == 0)
  {
    TESSERACT_LOG_DEBUG("Optimization has converged and there are no constraints");
    return true;
  }

  if (results_.best_constraint_violations.raw.maxCoeff() <= params.cnt_tolerance)
  {
    TESSERACT_LOG_DEBUG("woo-hoo! constraints are satisfied (to tolerance {:.2e})", params.cnt_tolerance);
    return true;
  }

  return false;
}

bool TrustRegionSQPSolver::adjustPenalty()
{
  assert(results_.best_constraint_violations.raw.size() == results_.merit_error_coeffs.size());
  assert(results_.merit_coeff_increases.size() == results_.merit_error_coeffs.size());
  if (!params.inflate_constraints_individually)
    TESSERACT_LOG_DEBUG("Not all constraints are satisfied. Increasing constraint penalties uniformly");

  bool raised = false;
  for (Eigen::Index idx = 0; idx < results_.merit_error_coeffs.size(); idx++)
  {
    if (results_.merit_coeff_increases[idx] >= params.max_merit_coeff_increases)
      continue;

    if (params.inflate_constraints_individually)
    {
      if (results_.best_constraint_violations.raw[idx] <= params.cnt_tolerance)
        continue;
      TESSERACT_LOG_DEBUG("Not all constraints are satisfied. Increasing constraint penalties for {}", idx);
    }
    results_.merit_error_coeffs[idx] *= params.merit_coeff_increase_ratio;
    ++results_.merit_coeff_increases[idx];
    raised = true;
  }
  if (!raised)
    return false;

  setBoxSize(fmax(results_.box_size.maxCoeff(), params.min_trust_box_size / params.trust_shrink_ratio * 1.5));
  constraintMeritCoeffChanged();
  return true;
}

bool TrustRegionSQPSolver::stepSQPSolver()
{
  results_.convexify_iteration++;

  const auto prev_nv = qp_problem->getNumQPVars();
  const auto prev_nc = qp_problem->getNumQPConstraints();

  qp_problem->convexify();

  if (const char* part = nonFiniteQPPart(*qp_problem))
  {
    TESSERACT_LOG_ERROR("The QP {} is not finite", part);
    status_ = SQPStatus::kQPSolveFailed;
    return true;
  }

  const auto nv = qp_problem->getNumQPVars();
  const auto nc = qp_problem->getNumQPConstraints();

  const bool first_time = qp_solver->getSolverStatus() == QPSolverStatus::kUninitialized;
  const bool dims_changed = (nv != prev_nv || nc != prev_nc);

  if (first_time || dims_changed)
  {
    qp_solver->clear();
    qp_solver->init(nv, nc);
    qp_solver->updateHessianMatrix(qp_problem->getHessian());
    qp_solver->updateGradient(qp_problem->getGradient());
    qp_solver->updateLinearConstraintsMatrix(qp_problem->getConstraintMatrix());
    qp_solver->updateBounds(qp_problem->getBoundsLower(), qp_problem->getBoundsUpper());
    qp_solver->setWarmStart(*qp_problem);
  }
  else
  {
    // try update-in-place
    if (!qp_solver->updateHessianMatrix(qp_problem->getHessian()) ||
        !qp_solver->updateGradient(qp_problem->getGradient()) ||
        !qp_solver->updateLinearConstraintsMatrix(qp_problem->getConstraintMatrix()) ||
        !qp_solver->updateBounds(qp_problem->getBoundsLower(), qp_problem->getBoundsUpper()))
    {
      // pattern likely changed; fall back to full rebuild
      qp_solver->clear();
      qp_solver->init(nv, nc);
      qp_solver->updateHessianMatrix(qp_problem->getHessian());
      qp_solver->updateGradient(qp_problem->getGradient());
      qp_solver->updateLinearConstraintsMatrix(qp_problem->getConstraintMatrix());
      qp_solver->updateBounds(qp_problem->getBoundsLower(), qp_problem->getBoundsUpper());
      qp_solver->setWarmStart(*qp_problem);
    }
  }

  // Trust region loop
  runTrustRegionLoop();

  // A converged inner loop, a spent QP failure budget and a callback stop each end this convexification
  if (status_ == SQPStatus::kConverged || status_ == SQPStatus::kQPSolveFailed ||
      status_ == SQPStatus::kStoppedByCallback)
    return true;

  if (results_.box_size.maxCoeff() < params.min_trust_box_size)
  {
    TESSERACT_LOG_DEBUG("Converged because trust region is tiny");
    status_ = SQPStatus::kConverged;
    return true;
  }
  return false;
}

void TrustRegionSQPSolver::runTrustRegionLoop()
{
  results_.trust_region_iteration = 0;
  int qp_solver_failures = 0;
  while (results_.box_size.maxCoeff() >= params.min_trust_box_size)
  {
    if (SUPER_DEBUG_MODE)
      qp_problem->print();

    results_.overall_iteration++;
    results_.trust_region_iteration++;

    // Solve the current QP problem
    status_ = solveTrialQP();

    if (status_ != SQPStatus::kRunning)
    {
      qp_solver_failures++;
      TESSERACT_LOG_WARN("Convex solver failed ({}/{})!", qp_solver_failures, params.max_qp_solver_failures);

      if (qp_solver_failures < params.max_qp_solver_failures)
      {
        qp_problem->scaleBoxSize(params.trust_shrink_ratio);
        qp_solver->updateBounds(qp_problem->getBoundsLower(), qp_problem->getBoundsUpper());
        results_.box_size = qp_problem->getBoxSize();

        TESSERACT_LOG_DEBUG("Shrunk trust region. New box size: {:.4f}", results_.box_size.maxCoeff());
        continue;
      }

      if (qp_solver_failures == params.max_qp_solver_failures)
      {
        // Convex solver failed and this is the last attempt so setting the trust region to the minimum
        qp_problem->setBoxSize(Eigen::VectorXd::Constant(qp_problem->getNumNLPVars(), params.min_trust_box_size));
        qp_solver->updateBounds(qp_problem->getBoundsLower(), qp_problem->getBoundsUpper());
        results_.box_size = qp_problem->getBoxSize();

        TESSERACT_LOG_DEBUG("Shrunk trust region to minimum. New box size: {:.4f}", results_.box_size.maxCoeff());
        continue;
      }

      TESSERACT_LOG_ERROR("The convex solver failed you one too many times.");
      return;
    }

    // Check if the entire NLP Converged
    if (results_.approx_merit_improve < -1e-5)
    {
      TESSERACT_LOG_WARN("Approximate merit function got worse ({:.3e}). (convexification is probably wrong to "
                         "zeroth order)",
                         results_.approx_merit_improve);
    }

    if (results_.approx_merit_improve < params.min_approx_improve)
    {
      TESSERACT_LOG_DEBUG("Converged because improvement was small ({:.3e} < {:.3e})",
                          results_.approx_merit_improve,
                          params.min_approx_improve);
      if (verbose)
        std::printf("Converged: predicted merit improvement %.3e < min_approx_improve %.3e\n",
                    results_.approx_merit_improve,
                    params.min_approx_improve);
      status_ = SQPStatus::kConverged;
      return;
    }

    const double denom = std::max(std::abs(results_.best_exact_merit), 1e-12);
    const double approx_frac = results_.approx_merit_improve / denom;
    if (approx_frac < params.min_approx_improve_frac)
    {
      TESSERACT_LOG_DEBUG("Converged because improvement ratio was small ({:.3e} < {:.3e})",
                          approx_frac,
                          params.min_approx_improve_frac);
      if (verbose)
        std::printf("Converged: predicted merit improvement ratio %.3e < min_approx_improve_frac %.3e\n",
                    approx_frac,
                    params.min_approx_improve_frac);
      status_ = SQPStatus::kConverged;
      return;
    }

    if (!evaluateTrialPoint())
    {
      qp_problem->setVariables(results_.best_var_vals.data());
      status_ = SQPStatus::kStoppedByCallback;
      return;  // Respect callbacks and exit gracefully
    }

    // Check if the bounding trust region needs to be shrunk
    if (!results_.trial_accepted)
    {
      // The bounds are built around the current variables: undo the trial first
      qp_problem->setVariables(results_.best_var_vals.data());
      // With trust_shrink_to_step, shrink the part of the box the rejected step used; a zero step shrinks the whole box
      double shrink = params.trust_shrink_ratio;
      if (params.trust_shrink_to_step)
      {
        const double fraction = boxFraction(results_.new_var_vals, results_.best_var_vals, qp_problem->getBoxSize());
        if (fraction > 0)
          shrink *= fraction;
      }
      qp_problem->scaleBoxSize(shrink);
      qp_solver->updateBounds(qp_problem->getBoundsLower(), qp_problem->getBoundsUpper());
      results_.box_size = qp_problem->getBoxSize();

      TESSERACT_LOG_DEBUG("Shrunk trust region. new box size: {:.4f}", results_.box_size.maxCoeff());
    }
    else
    {
      results_.best_var_vals = results_.new_var_vals.head(qp_problem->getNumNLPVars());

      results_.best_exact_merit = results_.new_exact_merit;
      results_.best_constraint_violations = results_.new_constraint_violations;
      results_.best_costs = results_.new_costs;

      results_.best_approx_merit = results_.new_approx_merit;
      results_.best_approx_constraint_violations = results_.new_approx_constraint_violations;
      results_.best_approx_costs = results_.new_approx_costs;

      if (SUPER_DEBUG_MODE)
        results_.print();

      qp_problem->scaleBoxSize(params.trust_expand_ratio);
      qp_solver->updateBounds(qp_problem->getBoundsLower(), qp_problem->getBoundsUpper());
      results_.box_size = qp_problem->getBoxSize();
      TESSERACT_LOG_DEBUG("Expanded trust region. new box size: {:.4f}", results_.box_size.maxCoeff());
      return;
    }
  }  // Trust region loop

  // A tiny trust region ends the loop without a terminal status, whatever the last QP solve reported
  status_ = SQPStatus::kRunning;
}

SQPStatus TrustRegionSQPSolver::solveQPProblem()
{
  const SQPStatus status = solveTrialQP();
  if (status != SQPStatus::kRunning)
    return status;

  // A callback returning false stops the solve
  const bool proceed = evaluateTrialPoint();
  qp_problem->setVariables(results_.best_var_vals.data());
  return proceed ? SQPStatus::kRunning : SQPStatus::kStoppedByCallback;
}

SQPStatus TrustRegionSQPSolver::solveTrialQP()
{
  // Solve the QP
  if (!qp_solver->solve())
  {
    TESSERACT_LOG_ERROR("Solver Failure");
    return SQPStatus::kQPSolveFailed;
  }

  // A solver can report success with a non-finite solution; treat it as a failed solve
  Eigen::VectorXd solution = qp_solver->getSolution();
  if (!solution.allFinite())
  {
    TESSERACT_LOG_ERROR("The QP solution is not finite");
    return SQPStatus::kQPSolveFailed;
  }

  results_.new_var_vals = std::move(solution);
  results_.trial_accepted = false;

  // Evaluate convexified constraint violations
  results_.new_approx_constraint_violations = qp_problem->evaluateConvexConstraintViolations(results_.new_var_vals);

  // Evaluate convexified costs
  results_.new_approx_costs = qp_problem->evaluateConvexCosts(results_.new_var_vals);

  // Convexified merit
  results_.new_approx_merit =
      meritValue(results_.new_approx_costs, results_.new_approx_constraint_violations, results_.merit_error_coeffs);

  // A model that is not finite at its own minimizer is unusable; treat it as a failed solve
  if (!std::isfinite(results_.new_approx_merit))
  {
    TESSERACT_LOG_ERROR("The QP model merit is not finite");
    return SQPStatus::kQPSolveFailed;
  }

  results_.approx_merit_improve = results_.best_exact_merit - results_.new_approx_merit;

  return SQPStatus::kRunning;
}

bool TrustRegionSQPSolver::evaluateTrialPoint()
{
  qp_problem->setVariables(results_.new_var_vals.data());

  // Evaluate exact costs (expensive)
  results_.new_costs = qp_problem->getExactCosts();

  // Evaluate exact constraint violations (expensive)
  results_.new_constraint_violations = qp_problem->getExactConstraintViolations();

  // Calculate exact NLP merits (expensive) - TODO: Look into caching for qp_solver->Convexify()
  results_.new_exact_merit =
      meritValue(results_.new_costs, results_.new_constraint_violations, results_.merit_error_coeffs);
  results_.exact_merit_improve = results_.best_exact_merit - results_.new_exact_merit;
  // No predicted decrease gives ratio 0, which a positive improve_ratio_threshold rejects
  if (std::abs(results_.approx_merit_improve) < 1e-12)
    results_.merit_improve_ratio = 0.0;
  else
    results_.merit_improve_ratio = results_.exact_merit_improve / results_.approx_merit_improve;

  // Accept only a finite merit whose decrease passes the ratio test: a non-finite merit and a NaN improvement or ratio
  // reject the trial
  results_.trial_accepted = std::isfinite(results_.new_exact_merit) && results_.exact_merit_improve >= 0 &&
                            results_.merit_improve_ratio >= params.improve_ratio_threshold;

  // Print debugging info
  if (verbose)
    printStepInfo();

  // Call callbacks
  return callCallbacks();
}

bool TrustRegionSQPSolver::callCallbacks()
{
  bool success = true;
  for (const auto& callback : callbacks_)
    success &= callback->execute(*qp_problem, results_);
  return success;
}

void TrustRegionSQPSolver::printStepInfo() const
{
  // Print Header
  std::printf("\n| %s |\n", std::string(88, '=').c_str());
  std::printf("| %s %s %s |\n", std::string(36, ' ').c_str(), "ROS Industrial", std::string(36, ' ').c_str());
  std::printf(
      "| %s %s %s |\n", std::string(28, ' ').c_str(), "TrajOpt Ifopt Motion Planning", std::string(29, ' ').c_str());
  std::printf("| %s |\n", std::string(88, '=').c_str());
  std::printf("| %s %s (Box Size: %-3.9f) %s |\n",
              std::string(26, ' ').c_str(),
              "Iteration",
              results_.box_size.maxCoeff(),
              std::string(27, ' ').c_str());
  std::printf("| %s |\n", std::string(88, '-').c_str());
  std::printf("| %14s: %-4d | %14s: %-4d | %15s: %-3d | %14s: %-3d |\n",
              "Overall",
              results_.overall_iteration,
              "Convexify",
              results_.convexify_iteration,
              "Trust Region",
              results_.trust_region_iteration,
              "Penalty",
              results_.penalty_iteration);
  std::printf("| %s |\n", std::string(88, '=').c_str());

  // Print Cost and Constraint Data
  std::printf("| %10s | %10s | %10s | %10s | %10s | %10s | %10s |\n",
              "merit",
              "oldexact",
              "new_exact",
              "new_approx",
              "dapprox",
              "dexact",
              "ratio");

  // Individual Costs
  std::printf("| %s | INDIVIDUAL COSTS\n", std::string(88, '-').c_str());
  // Loop over costs
  const std::vector<std::string>& cost_names = qp_problem->getNLPCostNames();
  for (Eigen::Index cost_number = 0; cost_number < static_cast<Eigen::Index>(cost_names.size()); ++cost_number)
  {
    const double approx_improve = results_.best_costs[cost_number] - results_.new_approx_costs[cost_number];
    const double exact_improve = results_.best_costs[cost_number] - results_.new_costs[cost_number];
    if (fabs(approx_improve) > 1e-8)
      std::printf("| %10s | %10.3e | %10.3e | %10.3e | %10.3e | %10.3e | %10.3e | %-15s\n",
                  "----------",
                  results_.best_costs[cost_number],
                  results_.new_costs[cost_number],
                  results_.new_approx_costs[cost_number],
                  approx_improve,
                  exact_improve,
                  exact_improve / approx_improve,
                  cost_names[static_cast<std::size_t>(cost_number)].c_str());
    else
      std::printf("| %10s | %10.3e | %10.3e | %10.3e | %10.3e | %10.3e | %10s | %-15s\n",
                  "----------",
                  results_.best_costs[cost_number],
                  results_.new_costs[cost_number],
                  results_.new_approx_costs[cost_number],
                  approx_improve,
                  exact_improve,
                  "  ------  ",
                  cost_names[static_cast<std::size_t>(cost_number)].c_str());
  }

  // Sum Cost
  std::printf("| %s |\n", std::string(88, '=').c_str());
  std::printf("| %10s | %10.3e | %10.3e | %10.3e | %10s | %10s | %10s | SUM COSTS\n",
              "----------",
              results_.best_costs.sum(),
              results_.new_costs.sum(),
              results_.new_approx_costs.sum(),
              "----------",
              "----------",
              "----------");
  std::printf("| %s |\n", std::string(88, '=').c_str());

  // Individual Constraints
  // If we want to print the names we will have to add a getConstraints function to IFOPT
  if (results_.new_constraint_violations.raw.size() != 0)
  {
    std::printf("| %s | CONSTRAINTS\n", std::string(88, '-').c_str());
    const std::vector<std::string>& constraint_names = qp_problem->getNLPConstraintNames();
    // Loop over constraints
    for (Eigen::Index cnt_number = 0; cnt_number < static_cast<Eigen::Index>(constraint_names.size()); ++cnt_number)
    {
      // Each column is a merit contribution: the merit coefficient times a weighted violation.
      const double mu = results_.merit_error_coeffs[cnt_number];
      const double best = results_.best_constraint_violations.weighted[cnt_number];
      const double new_exact = results_.new_constraint_violations.weighted[cnt_number];
      const double new_approx = results_.new_approx_constraint_violations.weighted[cnt_number];
      const double approx_improve = best - new_approx;
      const double exact_improve = best - new_exact;
      if (fabs(approx_improve) > 1e-8)
        std::printf("| %10.3e | %10.3e | %10.3e | %10.3e | %10.3e | %10.3e | %10.3e | %-15s\n",
                    mu,
                    mu * best,
                    mu * new_exact,
                    mu * new_approx,
                    mu * approx_improve,
                    mu * exact_improve,
                    exact_improve / approx_improve,
                    constraint_names[static_cast<std::size_t>(cnt_number)].c_str());
      else
        std::printf("| %10.3e | %10.3e | %10.3e | %10.3e | %10.3e | %10.3e | %10s | %-15s \n",
                    mu,
                    mu * best,
                    mu * new_exact,
                    mu * new_approx,
                    mu * approx_improve,
                    mu * exact_improve,
                    "  ------  ",
                    constraint_names[static_cast<std::size_t>(cnt_number)].c_str());
    }
  }

  // Constraint
  const Eigen::VectorXd& new_violations = results_.new_constraint_violations.raw;
  const std::string constraints_satisfied =
      (new_violations.size() == 0 || new_violations.maxCoeff() <= params.cnt_tolerance) ? "True" : "False";
  std::printf("| %s |\n", std::string(88, '=').c_str());
  std::printf("| %10s | %10.3e | %10.3e | %10.3e | %10s | %10s | %10s | SUM CONSTRAINTS (WITHOUT MERIT), Satisfied "
              "(%s)\n",
              "----------",
              results_.best_constraint_violations.raw.sum(),
              results_.new_constraint_violations.raw.sum(),
              results_.new_approx_constraint_violations.raw.sum(),
              "----------",
              "----------",
              "----------",
              constraints_satisfied.c_str());

  // Total
  std::printf("| %s |\n", std::string(88, '=').c_str());
  std::printf("| %10s | %10.3e | %10.3e | %10s | %10.3e | %10.3e | %10.3e | TOTAL = SUM COSTS + SUM CONSTRAINTS (WITH "
              "MERIT)\n",
              "----------",
              results_.best_exact_merit,
              results_.new_exact_merit,
              "----------",
              results_.approx_merit_improve,
              results_.exact_merit_improve,
              results_.merit_improve_ratio);
  std::printf("| %s |\n", std::string(88, '=').c_str());
}

}  // namespace trajopt_sqp
