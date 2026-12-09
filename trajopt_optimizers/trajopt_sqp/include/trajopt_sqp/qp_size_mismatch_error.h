/**
 * @file qp_size_mismatch_error.h
 * @brief The error a QPSolver throws when given data of another size than init() set
 *
 * @author Jelle Feringa
 * @date December 9, 2026
 *
 * @copyright Copyright (c) 2026, Jelle Feringa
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
#ifndef TRAJOPT_SQP_INCLUDE_QP_SIZE_MISMATCH_ERROR_H_
#define TRAJOPT_SQP_INCLUDE_QP_SIZE_MISMATCH_ERROR_H_

#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <Eigen/Core>
#include <cstdint>
#include <stdexcept>
TRAJOPT_IGNORE_WARNINGS_POP

namespace trajopt_sqp
{
/** @brief A dimension of the data passed to a QPSolver's update methods */
enum class QPInput : std::uint8_t
{
  /** @brief Rows of the Hessian, which must equal the number of variables */
  kHessianRows,
  /** @brief Columns of the Hessian, which must equal the number of variables */
  kHessianCols,
  /** @brief Size of the gradient, which must equal the number of variables */
  kGradient,
  /** @brief Size of the constraint lower bound, which must equal the number of constraints */
  kLowerBound,
  /** @brief Size of the constraint upper bound, which must equal the number of constraints */
  kUpperBound,
  /** @brief Rows of the linear constraint matrix, which must equal the number of constraints */
  kConstraintMatrixRows,
  /** @brief Columns of the linear constraint matrix, which must equal the number of variables */
  kConstraintMatrixCols
};

/** @brief A readable name for the dimension, such as "gradient size" */
const char* toString(QPInput input);

/**
 * @brief Thrown by a QPSolver's update methods when a dimension of their data differs from the size init() set
 * @details The update is rejected as a whole: the solver keeps the data it had.
 */
class QPSizeMismatchError : public std::invalid_argument
{
public:
  QPSizeMismatchError(QPInput input, Eigen::Index expected, Eigen::Index actual);

  /** @brief Throw a QPSizeMismatchError unless actual equals expected */
  static void check(QPInput input, Eigen::Index expected, Eigen::Index actual);

  /** @brief The dimension that did not match */
  QPInput input() const noexcept { return input_; }

  /** @brief The size init() set for the dimension */
  Eigen::Index expected() const noexcept { return expected_; }

  /** @brief The size of the data passed */
  Eigen::Index actual() const noexcept { return actual_; }

private:
  QPInput input_;
  Eigen::Index expected_;
  Eigen::Index actual_;
};
}  // namespace trajopt_sqp

#endif
