/**
 * @file smooth_max_error_methods.cpp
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

#include <trajopt_ifopt/constraints/collision/smooth_max_error_methods.h>
#include <trajopt_common/collision_types.h>

#include <cmath>
#include <limits>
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

/** @brief The max of the errors of the contacts of the given type */
double maxError(const trajopt_common::GradientResultsSet& grad_results_set, MaxErrorType type)
{
  double max_error{ std::numeric_limits<double>::lowest() };
  bool found{ false };
  for (const auto& grad : grad_results_set.results)
  {
    if (contributesToMaxError(grad, type) && (!found || grad.error > max_error))
    {
      max_error = grad.error;
      found = true;
    }
  }

  if (!found)
    throw std::runtime_error("getSmoothMaxError: no contact contributes to the max error");

  return max_error;
}

void checkTemperature(double temperature)
{
  if (!(temperature > 0))
    throw std::runtime_error("getSmoothMaxError: temperature must be positive");
}

/**
 * @brief Sum over the contacts of the given type of the softmax weight times the contact's gradient
 * @param link_gradients Returns a contact's per-link gradients at the endpoint
 * @param excluded_cc_type A link whose contact is at this cast time does not depend on the endpoint
 */
template <typename LinkGradients>
Eigen::VectorXd smoothMaxErrorGradient(const trajopt_common::GradientResultsSet& grad_results_set,
                                       MaxErrorType type,
                                       double temperature,
                                       Eigen::Index size,
                                       const LinkGradients& link_gradients,
                                       tesseract::collision::ContinuousCollisionType excluded_cc_type)
{
  Eigen::VectorXd grad_vec = Eigen::VectorXd::Zero(size);
  if (grad_results_set.results.empty())
    return grad_vec;

  const double smooth_max = getSmoothMaxError(grad_results_set, type, temperature);
  for (const auto& grad : grad_results_set.results)
  {
    if (!contributesToMaxError(grad, type))
      continue;

    const double weight = std::exp((grad.error - smooth_max) / temperature);
    for (const auto& g : link_gradients(grad))
    {
      if (g.has_gradient && (g.cc_type != excluded_cc_type))
        grad_vec.noalias() += (weight * g.scale) * g.gradient;
    }
  }
  return grad_vec;
}
}  // namespace

double getSmoothMaxError(const trajopt_common::GradientResultsSet& grad_results_set,
                         MaxErrorType type,
                         double temperature)
{
  checkTemperature(temperature);

  // Shift by the max so every exponent is <= 0 and the largest is exactly 0
  const double max_error = maxError(grad_results_set, type);
  double sum{ 0 };
  for (const auto& grad : grad_results_set.results)
  {
    if (contributesToMaxError(grad, type))
      sum += std::exp((grad.error - max_error) / temperature);
  }

  return max_error + (temperature * std::log(sum));
}

Eigen::VectorXd getSmoothMaxErrorGradientT0(const trajopt_common::GradientResultsSet& grad_results_set,
                                            MaxErrorType type,
                                            double temperature,
                                            Eigen::Index size)
{
  return smoothMaxErrorGradient(
      grad_results_set,
      type,
      temperature,
      size,
      [](const trajopt_common::GradientResults& grad) -> const auto& { return grad.gradients; },
      tesseract::collision::ContinuousCollisionType::CCType_Time1);
}

Eigen::VectorXd getSmoothMaxErrorGradientT1(const trajopt_common::GradientResultsSet& grad_results_set,
                                            MaxErrorType type,
                                            double temperature,
                                            Eigen::Index size)
{
  return smoothMaxErrorGradient(
      grad_results_set,
      type,
      temperature,
      size,
      [](const trajopt_common::GradientResults& grad) -> const auto& { return grad.cc_gradients; },
      tesseract::collision::ContinuousCollisionType::CCType_Time0);
}
}  // namespace trajopt_ifopt
