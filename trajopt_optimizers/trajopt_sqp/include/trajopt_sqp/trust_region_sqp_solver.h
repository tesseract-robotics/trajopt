/**
 * @file trust_region_sqp_solver.h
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
#ifndef TRAJOPT_SQP_INCLUDE_SIMPLE_SQP_SOLVER_H_
#define TRAJOPT_SQP_INCLUDE_SIMPLE_SQP_SOLVER_H_

#include <memory>
#include <vector>

#include <trajopt_sqp/fwd.h>
#include <trajopt_sqp/types.h>

namespace trajopt_sqp
{
/**
 * @brief A simple SQP Solver that uses the QPSolver passed in
 */
class TrustRegionSQPSolver
{
public:
  using Ptr = std::shared_ptr<TrustRegionSQPSolver>;
  using ConstPtr = std::shared_ptr<const TrustRegionSQPSolver>;

  TrustRegionSQPSolver(std::shared_ptr<QPSolver> qp_solver);

  /**
   * @brief Set up the solve of qp_prob from its current variables
   * @return false if the merit at the initial point is not finite
   */
  bool init(std::shared_ptr<QPProblem> qp_prob);

  void solve(const std::shared_ptr<QPProblem>& qp_prob);

  /**
   * @brief Run a single convexification step which calls runTrustRegionLoop
   * @warning This should not normally be call directly, but exposed for online planning
   * @return True when no further step should follow at the current penalty: the step converged, the QP failure budget
   * was spent, the convexified QP was not finite or a callback stopped the solve; getStatus() tells which. It does not
   * mean the SQP solver has converged. Returns with the variables at the best point.
   */
  bool stepSQPSolver();

  /**
   * @brief Check if the SQPSolver constraints are satisfied
   * @warning This should not normally be call directly, but exposed for online planning
   */
  bool verifySQPSolverConvergence();

  /**
   * @brief The SQPSolver reported convergence but the constraints are not satisfied so this function
   * is used to increases the penalty on the constraints.
   * @details Each merit coefficient is raised within its budget, see SQPParameters::max_merit_coeff_increases; under
   * SQPParameters::inflate_constraints_individually only the violated ones are raised
   * @return True if a coefficient was raised, so another penalty iteration should run
   */
  bool adjustPenalty();

  /**
   * @brief Run trust region loop which calls stepOptimization adjusting box size
   * @details Tests the predicted-decrease stops before evaluating a trial: a trial that ends the penalty iteration is
   * not evaluated, printed or passed to the callbacks. With verbose set, a stop prints its reason instead.
   * Returns with the variables at the best point.
   * @warning This should not normally be call directly, but exposed for online planning
   */
  void runTrustRegionLoop();

  /**
   * @brief Solve the current QP Problem, storing the results and calling callbacks
   * @details Evaluates the trial exactly even when its predicted decrease would end the penalty iteration;
   * runTrustRegionLoop() tests the stops first and skips that evaluation. Leaves the variables at the best point.
   * @warning This should not normally be call directly, but exposed for online planning
   * @return SQP Status
   */
  SQPStatus solveQPProblem();

  /**
   * @brief Set the trust region box size
   * @warning This should not normally be call directly, but exposed for online planning
   * @param box_size The box size
   */
  void setBoxSize(double box_size);

  /**
   * @brief Calls all registered callbacks with the current state of of the problem
   * @return Returns false if any single callback returned false
   */
  bool callCallbacks();

  /** @brief Prints info about the current state of of the optimization */
  void printStepInfo() const;

  /** @brief Registers an optimization callback */
  void registerCallback(const std::shared_ptr<SQPCallback>& callback);

  /** @brief Gets the optimization status (currently unset) */
  const SQPStatus& getStatus();

  /** @brief Gets the SQP optimization results */
  const SQPResults& getResults();

  /** @brief If true then debug information will be printed to the terminal */
  bool verbose{ false };

  /** @brief Contains parameters that control the SQP optimization */
  SQPParameters params;

  /** @brief The QP Solver used to solve a single step of the SQP routine  */
  std::shared_ptr<QPSolver> qp_solver;

  /** @brief The QP problem created from the NLP */
  std::shared_ptr<QPProblem> qp_problem;

protected:
  /**
   * @brief Solve the QP and store the trial point with its predicted merit, without evaluating it exactly
   * @details Does not move the variables or call callbacks
   * @return kRunning on success, kQPSolveFailed otherwise
   */
  SQPStatus solveTrialQP();

  /**
   * @brief Evaluate the trial point from solveTrialQP() exactly, leaving the variables at it, set trial_accepted and
   * call callbacks
   * @return Returns false if any single callback returned false
   */
  bool evaluateTrialPoint();

  SQPStatus status_{ SQPStatus::kQPSolveFailed };
  SQPResults results_;
  std::vector<std::shared_ptr<SQPCallback>> callbacks_;

  void constraintMeritCoeffChanged();
};

}  // namespace trajopt_sqp
#endif
