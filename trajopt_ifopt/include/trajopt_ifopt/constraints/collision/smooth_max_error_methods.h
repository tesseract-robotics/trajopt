/**
 * @file smooth_max_error_methods.h
 * @brief Smooth max of a collision results set's contact errors and its gradient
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
#ifndef TRAJOPT_IFOPT_COLLISION_SMOOTH_MAX_ERROR_METHODS_H
#define TRAJOPT_IFOPT_COLLISION_SMOOTH_MAX_ERROR_METHODS_H

#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <Eigen/Core>
TRAJOPT_IGNORE_WARNINGS_POP

#include <trajopt_common/fwd.h>

namespace trajopt_ifopt
{
/** @brief Which of a set's contacts a constraint row aggregates, matching the set's maximum errors */
enum class MaxErrorType
{
  /** @brief The contacts of GradientResultsSet::getMaxErrorT0, excluding those at T1 */
  T0,
  /** @brief The contacts of GradientResultsSet::getMaxErrorT1, excluding those at T0 */
  T1,
  /** @brief The contacts of GradientResultsSet::getMaxError, all contacts */
  T0_T1
};

/**
 * @brief Log-sum-exp smooth max of the errors of the set's contacts of the given type
 * @details With e_k the errors of the n contacts that GradientResultsSet::add counts towards the maximum of that type,
 * and m = max_k e_k, returns s = m + t * log(sum_k exp((e_k - m) / t)). It satisfies m <= s <= m + t * log(n), so a
 * constraint s <= 0 never reports less than the worst contact. Unlike the max, s is smooth where several contacts
 * attain the max.
 * @param temperature The temperature t (m), positive
 * @throws std::runtime_error if the temperature is not positive or no contact contributes to the maximum of that type
 */
double getSmoothMaxError(const trajopt_common::GradientResultsSet& grad_results_set,
                         MaxErrorType type,
                         double temperature);

/**
 * @brief Gradient of getSmoothMaxError with respect to the state at T0
 * @details Sums, over the contacts of that type, the softmax weight exp((e_k - s) / t) times the contact's scaled T0
 * gradient of both links, excluding a link whose contact is at T1.
 * @param temperature The temperature t (m), positive
 * @return A zero vector if the set is empty
 * @throws std::runtime_error as getSmoothMaxError
 */
Eigen::VectorXd getSmoothMaxErrorGradientT0(const trajopt_common::GradientResultsSet& grad_results_set,
                                            MaxErrorType type,
                                            double temperature,
                                            Eigen::Index size);

/**
 * @brief Gradient of getSmoothMaxError with respect to the state at T1
 * @details As getSmoothMaxErrorGradientT0, with the contacts' scaled T1 gradients, excluding a link whose contact is
 * at T0.
 * @param temperature The temperature t (m), positive
 * @return A zero vector if the set is empty
 * @throws std::runtime_error as getSmoothMaxError
 */
Eigen::VectorXd getSmoothMaxErrorGradientT1(const trajopt_common::GradientResultsSet& grad_results_set,
                                            MaxErrorType type,
                                            double temperature,
                                            Eigen::Index size);
}  // namespace trajopt_ifopt
#endif  // TRAJOPT_IFOPT_COLLISION_SMOOTH_MAX_ERROR_METHODS_H
