/**
 * @file discrete_collision_evaluators.cpp
 * @brief Contains discrete evaluators for the collision constraint
 *
 * @author Levi Armstrong
 * @author Matthew Powelson
 * @date Nov 24, 2020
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

#include <trajopt_ifopt/constraints/collision/discrete_collision_evaluators.h>
#include <trajopt_common/collision_types.h>
#include <trajopt_common/collision_utils.h>

TRAJOPT_IGNORE_WARNINGS_PUSH
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/environment/environment.h>
TRAJOPT_IGNORE_WARNINGS_POP

namespace trajopt_ifopt
{
SingleTimestepCollisionEvaluator::SingleTimestepCollisionEvaluator(
    std::shared_ptr<const tesseract::kinematics::JointGroup> manip,
    std::shared_ptr<const tesseract::environment::Environment> env,
    const trajopt_common::TrajOptCollisionConfig& collision_config,
    bool dynamic_environment)
  : manip_(std::move(manip))
  , env_(std::move(env))
  , smooth_max_temperature_(collision_config.smooth_max_temperature.value_or(
        collision_config.collision_check_config.longest_valid_segment_length))
  , collision_check_config_(collision_config.collision_check_config)
  , dynamic_environment_(dynamic_environment)
{
  if (!(smooth_max_temperature_ > 0))
    throw std::runtime_error("SingleTimestepCollisionEvaluator, smooth_max_temperature must be positive");

  if (collision_check_config_.type != tesseract::collision::CollisionEvaluatorType::DISCRETE)
    throw std::runtime_error("SingleTimestepCollisionEvaluator, should be configured with DISCRETE");

  for (const auto& id : manip_->getActiveLinkIds())
    manip_active_link_ids_.insert(id);

  // If the environment is not expected to change, then the cloned state solver may be used each time.
  if (dynamic_environment_)
  {
    get_state_fn_ = [&](tesseract::common::LinkIdTransformMap& transforms,
                        const Eigen::Ref<const Eigen::VectorXd>& joint_values) {
      env_->getLinkTransforms(transforms, manip_->getJointIds(), joint_values);
    };
    for (const auto& id : env_->getActiveLinkIds())
      env_active_link_ids_.insert(id);

    for (const auto& id : env_active_link_ids_)
      if (manip_active_link_ids_.find(id) == manip_active_link_ids_.end())
        diff_active_link_ids_.insert(id);
  }
  else
  {
    get_state_fn_ = [&](tesseract::common::LinkIdTransformMap& transforms,
                        const Eigen::Ref<const Eigen::VectorXd>& joint_values) {
      manip_->calcFwdKin(transforms, joint_values);
    };
    env_active_link_ids_ = manip_active_link_ids_;
  }

  all_active_link_ids_ = manip_active_link_ids_;
  all_active_link_ids_.insert(diff_active_link_ids_.begin(), diff_active_link_ids_.end());

  std::unique_ptr<tesseract::collision::DiscreteContactManager> contact_manager = env_->getDiscreteContactManager();
  contact_manager->setActiveCollisionObjects(manip_->getActiveLinkIds());
  contact_manager->applyContactManagerConfig(collision_config.contact_manager_config);
  // Must make a copy after applying the config but before we increment the margin data
  margin_data_ = contact_manager->getCollisionMarginData();
  coeff_data_ = collision_config.collision_coeff_data;
  margin_buffer_ = collision_config.collision_margin_buffer;

  // Increase the default by the buffer
  contact_manager->incrementCollisionMargin(margin_buffer_);

  // Each evaluating thread checks on its own clone of the configured manager
  contact_managers_ =
      std::make_unique<tesseract::collision::PerThreadDiscreteContactManager>(std::move(contact_manager));
}

void SingleTimestepCollisionEvaluator::calcCollisions(trajopt_common::CollisionCacheData& collision_data,
                                                      const Eigen::Ref<const Eigen::VectorXd>& dof_vals,
                                                      std::size_t max_allowed)
{
  collision_data.contact_results_map.clear();
  collision_data.gradient_results_sets.clear();
  calcCollisionsHelper(dof_vals, collision_data.contact_results_map);

  // If max allowed is not set gradient data is computed
  if (max_allowed <= 0)
    return;

  collision_data.gradient_results_sets.reserve(static_cast<std::size_t>(collision_data.contact_results_map.count()));
  for (const auto& pair : collision_data.contact_results_map)
  {
    if (pair.second.empty())
      continue;

    const double coeff = coeff_data_.getCollisionCoeff(pair.first);
    const double margin = margin_data_.getCollisionMargin(pair.first);

    trajopt_common::appendGradientResultsSets(
        collision_data.gradient_results_sets,
        pair.first,
        pair.second,
        coeff,
        /*is_continuous=*/false,
        [&](trajopt_common::GradientResults& grad, const tesseract::collision::ContactResult& dist_result) {
          trajopt_common::getGradient(grad, dof_vals, dist_result, margin, margin_buffer_, *manip_);
        });
  }

  if (collision_data.gradient_results_sets.size() > max_allowed)
  {
    std::sort(collision_data.gradient_results_sets.begin(),
              collision_data.gradient_results_sets.end(),
              [](const trajopt_common::GradientResultsSet& a, const trajopt_common::GradientResultsSet& b) {
                return a.max_error[0].error > b.max_error[0].error;
              });
  }
}

void SingleTimestepCollisionEvaluator::calcCollisionsHelper(const Eigen::Ref<const Eigen::VectorXd>& dof_vals,
                                                            tesseract::collision::ContactResultMap& dist_results)
{
  TRAJOPT_THREAD_LOCAL tesseract::common::LinkIdTransformMap state;
  state.clear();

  get_state_fn_(state, dof_vals);

  tesseract::collision::DiscreteContactManager& contact_manager = contact_managers_->get();

  contact_manager.setCollisionObjectsTransform(all_active_link_ids_, state);

  contact_manager.contactTest(dist_results, collision_check_config_.contact_request);

  // Don't include contacts at the fixed state
  // Don't include contacts with zero coeffs
  auto filter = [this](tesseract::collision::ContactResultMap::PairType& pair) {
    // Remove pairs with zero coeffs
    if (coeff_data_.hasZeroCoeff(pair.first))
    {
      pair.second.clear();
      return;
    }

    // Contains the contact distance threshold and coefficient for the given link pair
    const double margin = margin_data_.getCollisionMargin(pair.first);
    auto end = std::remove_if(
        pair.second.begin(), pair.second.end(), [&margin, this](const tesseract::collision::ContactResult& r) {
          return (r.distance > (margin + margin_buffer_));
        });
    pair.second.erase(end, pair.second.end());
  };

  dist_results.filter(filter);
}

double SingleTimestepCollisionEvaluator::getCollisionMarginBuffer() const { return margin_buffer_; }

double SingleTimestepCollisionEvaluator::getSmoothMaxTemperature() const { return smooth_max_temperature_; }

const tesseract::common::CollisionMarginData& SingleTimestepCollisionEvaluator::getCollisionMarginData() const
{
  return margin_data_;
}

const trajopt_common::CollisionCoeffData& SingleTimestepCollisionEvaluator::getCollisionCoeffData() const
{
  return coeff_data_;
}

const tesseract::kinematics::JointGroup& SingleTimestepCollisionEvaluator::getJointGroup() const { return *manip_; }

}  // namespace trajopt_ifopt
