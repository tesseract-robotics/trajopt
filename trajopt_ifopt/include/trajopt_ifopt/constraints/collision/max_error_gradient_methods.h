/**
 * @file max_error_gradient_methods.h
 * @brief Gradient of the contact that attains a collision results set's maximum error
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
#ifndef TRAJOPT_IFOPT_COLLISION_MAX_ERROR_GRADIENT_METHODS_H
#define TRAJOPT_IFOPT_COLLISION_MAX_ERROR_GRADIENT_METHODS_H

#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <Eigen/Core>
TRAJOPT_IGNORE_WARNINGS_POP

#include <trajopt_common/fwd.h>

namespace trajopt_ifopt
{
/** @brief Which of a set's maximum errors a constraint row's value is */
enum class MaxErrorType
{
  /** @brief GradientResultsSet::getMaxErrorT0, the maximum over contacts excluding those at T1 */
  T0,
  /** @brief GradientResultsSet::getMaxErrorT1, the maximum over contacts excluding those at T0 */
  T1,
  /** @brief GradientResultsSet::getMaxError, the maximum over all contacts */
  T0_T1
};

/**
 * @brief The contact that attains the set's maximum error of the given type
 * @details The contacts considered, and the error compared, are the ones GradientResultsSet::add uses to build the
 * maximum, so the returned contact's error is the value getMaxError, getMaxErrorT0 or getMaxErrorT1 returns. When
 * several contacts attain the maximum, the first in GradientResultsSet::results is returned.
 * @throws std::runtime_error if no contact contributes to the maximum of that type
 */
const trajopt_common::GradientResults& getMaxErrorResult(const trajopt_common::GradientResultsSet& grad_results_set,
                                                         MaxErrorType type);

/**
 * @brief Gradient, with respect to the state at T0, of the distance of the contact attaining the set's maximum error
 * @details Sums the scaled T0 gradients of both links of that contact, excluding a link whose contact is at T1. This is
 * the derivative of the maximum where the maximum is attained by a single contact; where several contacts attain it,
 * it is the derivative of the first (see getMaxErrorResult), a subgradient of the maximum.
 * @return A zero vector if the set is empty
 */
Eigen::VectorXd getMaxErrorGradientT0(const trajopt_common::GradientResultsSet& grad_results_set,
                                      MaxErrorType type,
                                      Eigen::Index size);

/**
 * @brief Gradient, with respect to the state at T1, of the distance of the contact attaining the set's maximum error
 * @details Sums the scaled T1 gradients of both links of that contact, excluding a link whose contact is at T0. See
 * getMaxErrorGradientT0 for ties.
 * @return A zero vector if the set is empty
 */
Eigen::VectorXd getMaxErrorGradientT1(const trajopt_common::GradientResultsSet& grad_results_set,
                                      MaxErrorType type,
                                      Eigen::Index size);
}  // namespace trajopt_ifopt
#endif  // TRAJOPT_IFOPT_COLLISION_MAX_ERROR_GRADIENT_METHODS_H
