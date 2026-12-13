/**
 * @file max_error_gradient_methods.cpp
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

#include <trajopt_ifopt/constraints/collision/max_error_gradient_methods.h>
#include <trajopt_common/collision_types.h>

#include <stdexcept>

namespace trajopt_ifopt
{
namespace
{
/** @brief Whether the contact contributes to the set's maximum error of the given type, as in GradientResultsSet::add
 */
bool contributesToMaxError(const trajopt_common::GradientResults& grad, MaxErrorType type)
{
  for (const auto& g : grad.gradients)
  {
    if (!g.has_gradient)
      continue;

    switch (type)
    {
      case MaxErrorType::T0:
        if (g.cc_type != tesseract::collision::ContinuousCollisionType::CCType_Time1)
          return true;
        break;
      case MaxErrorType::T1:
        if (g.cc_type != tesseract::collision::ContinuousCollisionType::CCType_Time0)
          return true;
        break;
      case MaxErrorType::T0_T1:
        return true;
    }
  }
  return false;
}
}  // namespace

const trajopt_common::GradientResults& getMaxErrorResult(const trajopt_common::GradientResultsSet& grad_results_set,
                                                         MaxErrorType type)
{
  const trajopt_common::GradientResults* max_result{ nullptr };
  for (const auto& grad : grad_results_set.results)
  {
    // Strictly greater, so the first contact attaining the maximum is kept
    if (contributesToMaxError(grad, type) && (max_result == nullptr || grad.error > max_result->error))
      max_result = &grad;
  }

  if (max_result == nullptr)
    throw std::runtime_error("getMaxErrorResult: no contact contributes to the max error");

  return *max_result;
}

Eigen::VectorXd getMaxErrorGradientT0(const trajopt_common::GradientResultsSet& grad_results_set,
                                      MaxErrorType type,
                                      Eigen::Index size)
{
  Eigen::VectorXd grad_vec = Eigen::VectorXd::Zero(size);
  if (grad_results_set.results.empty())
    return grad_vec;

  const trajopt_common::GradientResults& grad = getMaxErrorResult(grad_results_set, type);
  for (const auto& g : grad.gradients)
  {
    if (g.has_gradient && (g.cc_type != tesseract::collision::ContinuousCollisionType::CCType_Time1))
      grad_vec.noalias() += g.scale * g.gradient;
  }
  return grad_vec;
}

Eigen::VectorXd getMaxErrorGradientT1(const trajopt_common::GradientResultsSet& grad_results_set,
                                      MaxErrorType type,
                                      Eigen::Index size)
{
  Eigen::VectorXd grad_vec = Eigen::VectorXd::Zero(size);
  if (grad_results_set.results.empty())
    return grad_vec;

  const trajopt_common::GradientResults& grad = getMaxErrorResult(grad_results_set, type);
  for (const auto& g : grad.cc_gradients)
  {
    if (g.has_gradient && (g.cc_type != tesseract::collision::ContinuousCollisionType::CCType_Time0))
      grad_vec.noalias() += g.scale * g.gradient;
  }
  return grad_vec;
}
}  // namespace trajopt_ifopt
