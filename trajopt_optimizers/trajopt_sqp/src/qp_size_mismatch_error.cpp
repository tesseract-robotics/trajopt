/**
 * @file qp_size_mismatch_error.cpp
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
#include <trajopt_sqp/qp_size_mismatch_error.h>

#include <string>

namespace trajopt_sqp
{
const char* toString(QPInput input)
{
  switch (input)
  {
    case QPInput::kHessianRows:
      return "Hessian rows";
    case QPInput::kHessianCols:
      return "Hessian columns";
    case QPInput::kGradient:
      return "gradient size";
    case QPInput::kLowerBound:
      return "lower bound size";
    case QPInput::kUpperBound:
      return "upper bound size";
    case QPInput::kConstraintMatrixRows:
      return "constraint matrix rows";
    case QPInput::kConstraintMatrixCols:
      return "constraint matrix columns";
  }
  throw std::invalid_argument("QPInput value " + std::to_string(static_cast<int>(input)) + " has no name");
}

QPSizeMismatchError::QPSizeMismatchError(QPInput input, Eigen::Index expected, Eigen::Index actual)
  : std::invalid_argument(std::string("QP ") + toString(input) + " is " + std::to_string(actual) + ", init() set " +
                          std::to_string(expected))
  , input_(input)
  , expected_(expected)
  , actual_(actual)
{
}

void QPSizeMismatchError::check(QPInput input, Eigen::Index expected, Eigen::Index actual)
{
  if (actual != expected)
    throw QPSizeMismatchError(input, expected, actual);
}
}  // namespace trajopt_sqp
