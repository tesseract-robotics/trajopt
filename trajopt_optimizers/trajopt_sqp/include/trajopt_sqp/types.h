/**
 * @file types.h
 * @brief Contains types for the trust region sqp solver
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
#ifndef TRAJOPT_SQP_TYPES_H_
#define TRAJOPT_SQP_TYPES_H_

#include <Eigen/Core>

namespace trajopt_sqp
{
/**
 * @brief Specifies the penalty a cost set charges for each row's violation of its bounds.
 *
 * A row's violation is its distance outside its bounds, so the bounds decide which directions are charged:
 * both for an equality row (lb == ub), one for a one-sided row. A set may mix the two. A row bounded on both
 * sides with lb < ub, or on neither side, is not supported; express a range as two one-sided rows (see
 * trajopt_ifopt::RangeBoundHandling).
 *
 * @note This is the contract of TrajOptQPProblem. IfoptQPProblem accepts kSquared and kAbsolute only, and its QP
 * models every cost row as an equality row: give it equality rows.
 */
enum class CostPenaltyType : std::uint8_t
{
  /**
   * @brief Squared penalty (least-squares style).
   *
   * Charges, with @c w the per-row coefficients:
   * @code
   *   w ∘ (g(x) - target)^2      // equality row
   *   w ∘ max(0, g(x) - ub)^2    // upper-bound row
   *   w ∘ max(0, lb - g(x))^2    // lower-bound row
   * @endcode
   *
   * An equality row is handled as a pure objective term. A one-sided row adds a QP constraint row and a
   * non-negative slack variable, and is charged through the QP Hessian.
   */
  kSquared,

  /**
   * @brief Linear penalty (L1 style).
   *
   * Charges, with @c w the per-row coefficients:
   * @code
   *   w ∘ |g(x) - target|        // equality row
   *   w ∘ max(0, g(x) - ub)      // upper-bound row
   *   w ∘ max(0, lb - g(x))      // lower-bound row
   * @endcode
   *
   * Every row adds a QP constraint row and non-negative slack variables charged through the QP gradient: two
   * for an equality row, one for a one-sided row.
   */
  kAbsolute,

  /** @brief The same linear penalty as kAbsolute. */
  kHinge
};

/**
 * @brief Constraint violations in the two forms the SQP solver consumes, one entry per merit unit.
 * @details @c raw reduces a merit unit's row violations, each in its row's own units and excluding rows whose weight
 * is exactly 0, to their sum, or to the largest of them as set by QPProblem::setSumConstraintSetViolations; it is the
 * feasibility metric compared against SQPParameters::cnt_tolerance. @c weighted sums each row's violation times its
 * weight; the merit function charges it as @c weighted.dot(merit_error_coeffs). A merit unit is a constraint set for
 * TrajOptQPProblem and a constraint row for IfoptQPProblem, which also applies no per-row weights, so its two forms
 * are equal. Entries are non-negative; 0 means satisfied.
 */
struct ConstraintViolations
{
  Eigen::VectorXd raw;
  Eigen::VectorXd weighted;
};

/**
 * @brief This struct defines parameters for the SQP optimization. The optimization should not change this struct
 */
struct SQPParameters
{
  /** @brief Minimum ratio exact_improve/approx_improve to accept step */
  double improve_ratio_threshold = 0.25;
  /** @brief NLP converges if trust region is smaller than this */
  double min_trust_box_size = 1e-4;
  /** @brief NLP converges if approx_merit_improves is smaller than this */
  double min_approx_improve = 1e-4;
  /** @brief NLP converges if approx_merit_improve / best_exact_merit < min_approx_improve_frac */
  double min_approx_improve_frac = std::numeric_limits<double>::lowest();
  /** @brief Max convexifications per penalty iteration; rejected trust-region steps do not count */
  int max_iter = 50;

  /** @brief Trust region is scaled by this when it is shrunk */
  double trust_shrink_ratio = 0.1;
  /** @brief Trust region is expanded by this when it is expanded */
  double trust_expand_ratio = 1.5;
  /**
   * @brief If true, a rejected step s shrinks the trust region to trust_shrink_ratio * ||s|| instead of
   * trust_shrink_ratio times the old trust region
   * @details ||s|| is the box's own norm, max_i |s_i| / box_i times the box, so the box keeps its shape. A failed QP
   * solve or a zero step scales the old trust region. See Conn, Gould & Toint, Trust-Region Methods (2000), Section
   * 10.5.2.
   */
  bool trust_shrink_to_step = false;
  /**
   * @brief If true, each trust-region entry is capped at its variable's range (upper minus lower bound)
   * @details A larger entry gives the same QP bounds, so the cap leaves each QP unchanged; later trust-region updates
   * start from the capped entry. Only TrajOptQPProblem caps, and never a variable with an infinite bound.
   */
  bool trust_box_cap_at_variable_range = false;

  /** @brief Any constraint at or under this value is not considered a violation */
  double cnt_tolerance = 1e-4;
  /** @brief Max number of times each merit coefficient is raised */
  double max_merit_coeff_increases = 4;
  /** @brief Failed QP solves tolerated in one convexification; one more ends the solve with kQPSolveFailed */
  int max_qp_solver_failures = 3;
  /** @brief Constraints are scaled by this amount when inflated */
  double merit_coeff_increase_ratio = 10;
  /** @brief Max time in seconds that the optimizer will run */
  double max_time = std::numeric_limits<double>::max();
  /** @brief Initial coefficient that is used to scale the constraints. The total constaint cost is constaint_value
   * coeff * merit_coeff */
  double initial_merit_error_coeff = 10;
  /**
   * @brief If true, only the constraints that are violated will be inflated, each within its own budget; see
   * max_merit_coeff_increases
   */
  bool inflate_constraints_individually = true;
  /**
   * @brief If true, cnt_tolerance is tested against a set's summed row violations; if false, against its largest row
   * @details Tested per row, a set of k rows may carry up to k times cnt_tolerance in total (a collision set has one
   * row per contact). The chosen quantity is reported as ConstraintViolations::raw and selects the sets inflated
   * under inflate_constraints_individually. TrustRegionSQPSolver::init() applies it; a later change is ignored until
   * the next init(). It has no effect with IfoptQPProblem, which tests every row.
   */
  bool sum_constraint_set_violations = true;
  /** @brief Initial size of the trust region */
  double initial_trust_box_size = 1e-1;
  /** @brief Unused */
  bool log_results = false;
  /** @brief Unused */
  std::string log_dir = "/tmp";

  bool operator==(const SQPParameters& rhs) const;
  bool operator!=(const SQPParameters& rhs) const;
};

/**
 * @brief This struct contains information and results for the SQP problem
 * @details A trial whose predicted decrease ends the penalty iteration is not evaluated: new_var_vals, the
 * new_approx_* fields and trial_accepted describe it, while the fields documented as of the last evaluated trial keep
 * their values, or their initial values when no trial was evaluated.
 */
struct SQPResults
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  SQPResults() = default;
  SQPResults(Eigen::Index num_vars, Eigen::Index num_cnts, Eigen::Index num_costs);

  /** @brief The lowest cost ever achieved */
  double best_exact_merit{ std::numeric_limits<double>::max() };
  /** @brief Exact merit of the last evaluated trial */
  double new_exact_merit{ std::numeric_limits<double>::max() };
  /** @brief The lowest convexified cost ever achieved */
  double best_approx_merit{ std::numeric_limits<double>::max() };
  /** @brief The convexified cost achieved this iteration */
  double new_approx_merit{ std::numeric_limits<double>::max() };

  /** @brief NLP variable values associated with best_exact_merit */
  Eigen::VectorXd best_var_vals;
  /** @brief QP solution of this iteration: the NLP variables followed by the slack variables */
  Eigen::VectorXd new_var_vals;

  /** @brief Amount the convexified cost improved over the best this iteration */
  double approx_merit_improve{ 0 };
  /** @brief Amount the exact merit of the last evaluated trial improved over the best */
  double exact_merit_improve{ 0 };
  /** @brief Exact merit improvement of the last evaluated trial as a ratio of its predicted improvement */
  double merit_improve_ratio{ 0 };
  /**
   * @brief Whether the trust region step accepts the last trial
   * @details False for a trial a predicted-decrease stop discards, and for a trial whose exact merit is not finite or
   * whose improvement or ratio is NaN. A callback that stops the solve prevents an accepted trial from being applied.
   */
  bool trial_accepted{ false };

  /** @brief Vector defing the box size. The box is var_vals +/- box_size */
  Eigen::VectorXd box_size;
  /** @brief Coefficients used to weight the constraint violations */
  Eigen::VectorXd merit_error_coeffs;
  /** @brief Times each coefficient in merit_error_coeffs was raised; see SQPParameters::max_merit_coeff_increases */
  Eigen::VectorXi merit_coeff_increases;

  /** @brief Exact constraint violations at best_var_vals */
  ConstraintViolations best_constraint_violations;
  /** @brief Exact constraint violations of the last evaluated trial */
  ConstraintViolations new_constraint_violations;

  /** @brief Convexified constraint violations at best_var_vals */
  ConstraintViolations best_approx_constraint_violations;
  /** @brief Convexified constraint violations at new_var_vals */
  ConstraintViolations new_approx_constraint_violations;

  /** @brief Vector of the constraint violations. Positive is a violation */
  Eigen::VectorXd best_costs;
  /** @brief Exact costs of the last evaluated trial */
  Eigen::VectorXd new_costs;

  /** @brief Vector of the convexified costs.*/
  Eigen::VectorXd best_approx_costs;
  /** @brief Vector of the convexified costs.*/
  Eigen::VectorXd new_approx_costs;

  /** @brief The names associated to constraint violations */
  std::vector<std::string> constraint_names;
  /** @brief The names associated to costs */
  std::vector<std::string> cost_names;

  int penalty_iteration{ 0 };
  int convexify_iteration{ 0 };
  int trust_region_iteration{ 0 };
  int overall_iteration{ 0 };

  /**
   * @brief Whether an SQPCallback call shows a new iterate: the initial point or an accepted trial
   * @details The other calls show a rejected trial.
   */
  bool isNewIterate() const { return overall_iteration == 0 || trial_accepted; }

  void print() const;
};

/**
 * @brief Status codes reported by the solver.
 *
 * These values describe why an optimization run is still in progress, terminated
 * successfully, or stopped early due to limits/errors.
 */
enum class SQPStatus : std::uint8_t
{
  kRunning,               /**< Optimization is currently running */
  kConverged,             /**< Optimization converged successfully */
  kIterationLimit,        /**< Reached SQP iteration limit */
  kPenaltyIterationLimit, /**< Reached penalty-outer-loop iteration limit */
  kTimeLimit,             /**< Reached optimization time limit */
  kQPSolveFailed,         /**< QP solve failed, or the merit or the QP data is not finite */
  kStoppedByCallback      /**< Stopped because callback returned false */
};

/**
 * @brief Return a string representation of the SQPStatus.
 */
std::string toString(SQPStatus status);

}  // namespace trajopt_sqp

#endif
