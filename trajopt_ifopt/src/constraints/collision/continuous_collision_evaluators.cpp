/**
 * @file continuous_collision_evaluators.cpp
 * @brief Contains continuous evaluators for the collision constraint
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

#include <trajopt_ifopt/constraints/collision/continuous_collision_evaluators.h>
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
thread_local tesseract::common::LinkIdTransformMap ContinuousCollisionEvaluator::transforms_cache0;  // NOLINT
thread_local tesseract::common::LinkIdTransformMap ContinuousCollisionEvaluator::transforms_cache1;  // NOLINT

ContinuousCollisionEvaluator::ContinuousCollisionEvaluator(
    std::shared_ptr<const tesseract::kinematics::JointGroup> manip,
    std::shared_ptr<const tesseract::environment::Environment> env,
    const trajopt_common::TrajOptCollisionConfig& collision_config,
    bool dynamic_environment)
  : manip_(std::move(manip))
  , env_(std::move(env))
  , coeff_data_(collision_config.collision_coeff_data)
  , margin_buffer_(collision_config.collision_margin_buffer)
  , collision_check_config_(collision_config.collision_check_config)
{
  for (const auto& id : manip_->getActiveLinkIds())
    manip_active_link_ids_.insert(id);

  // If the environment is not expected to change, then the cloned state solver may be used each time.
  if (dynamic_environment)
  {
    get_state_fn_ = [&](tesseract::common::LinkIdTransformMap& transforms,
                        const Eigen::Ref<const Eigen::VectorXd>& joint_values) {
      env_->getLinkTransforms(transforms, manip_->getJointIds(), joint_values);
    };

    for (const auto& id : env_->getActiveLinkIds())
      if (manip_active_link_ids_.find(id) == manip_active_link_ids_.end())
        diff_active_link_ids_.insert(id);
  }
  else
  {
    get_state_fn_ = [&](tesseract::common::LinkIdTransformMap& transforms,
                        const Eigen::Ref<const Eigen::VectorXd>& joint_values) {
      manip_->calcFwdKin(transforms, joint_values);
    };
  }
}

template <typename ContactManagerT>
void ContinuousCollisionEvaluator::configureContactManager(
    ContactManagerT& contact_manager,
    const trajopt_common::TrajOptCollisionConfig& collision_config)
{
  contact_manager.setActiveCollisionObjects(manip_->getActiveLinkIds());
  contact_manager.applyContactManagerConfig(collision_config.contact_manager_config);
  // Must make a copy after applying the config but before we increment the margin data
  margin_data_ = contact_manager.getCollisionMarginData();

  // Increase the default by the buffer
  contact_manager.incrementCollisionMargin(margin_buffer_);
}

void ContinuousCollisionEvaluator::calcCollisionData(trajopt_common::CollisionCacheData& collision_data,
                                                     const Eigen::Ref<const Eigen::VectorXd>& dof_vals0,
                                                     const Eigen::Ref<const Eigen::VectorXd>& dof_vals1,
                                                     bool vars0_fixed,
                                                     bool vars1_fixed,
                                                     std::size_t max_allowed)
{
  collision_data.contact_results_map.clear();
  collision_data.gradient_results_sets.clear();
  calcCollisionsHelper(collision_data.contact_results_map, dof_vals0, dof_vals1, vars0_fixed, vars1_fixed);

  // If max allowed is not set gradient data is computed
  if (max_allowed <= 0)
    return;

  collision_data.gradient_results_sets.reserve(static_cast<std::size_t>(collision_data.contact_results_map.count()));
  for (const auto& pair : collision_data.contact_results_map)
  {
    const double coeff = coeff_data_.getCollisionCoeff(pair.first);
    const double margin = margin_data_.getCollisionMargin(pair.first);

    trajopt_common::appendGradientResultsSets(
        collision_data.gradient_results_sets,
        pair.first,
        pair.second,
        coeff,
        [&](trajopt_common::GradientResults& grad, const tesseract::collision::ContactResult& dist_result) {
          trajopt_common::getGradient(grad, dof_vals0, dof_vals1, dist_result, margin, margin_buffer_, *manip_);
        });
  }

  if (collision_data.gradient_results_sets.size() > max_allowed)
  {
    auto cmp = [vars0_fixed, vars1_fixed](const trajopt_common::GradientResultsSet& a,
                                          const trajopt_common::GradientResultsSet& b) {
      if (!vars0_fixed && !vars1_fixed)
        return a.getMaxErrorWithBuffer() > b.getMaxErrorWithBuffer();
      if (!vars0_fixed)
        return a.getMaxErrorWithBufferT0() > b.getMaxErrorWithBufferT0();
      return a.getMaxErrorWithBufferT1() > b.getMaxErrorWithBufferT1();
    };

    std::sort(collision_data.gradient_results_sets.begin(), collision_data.gradient_results_sets.end(), cmp);
    // (Optional future tweak: partial_sort + erase to keep only top bounds_size)
  }
}

void ContinuousCollisionEvaluator::filterContacts(tesseract::collision::ContactResultMap::PairType& pair,
                                                  bool vars0_fixed,
                                                  bool vars1_fixed) const
{
  // Remove pairs with zero coeffs
  if (coeff_data_.hasZeroCoeff(pair.first))
  {
    pair.second.clear();
    return;
  }

  // Contains the contact distance threshold and coefficient for the given link pair
  const double margin = margin_data_.getCollisionMargin(pair.first);

  // Don't include contacts at the fixed state
  trajopt_common::removeInvalidContactResults(pair.second, margin, margin_buffer_, vars0_fixed, vars1_fixed);
}

double ContinuousCollisionEvaluator::getCollisionMarginBuffer() const { return margin_buffer_; }

const tesseract::common::CollisionMarginData& ContinuousCollisionEvaluator::getCollisionMarginData() const
{
  return margin_data_;
}

const trajopt_common::CollisionCoeffData& ContinuousCollisionEvaluator::getCollisionCoeffData() const
{
  return coeff_data_;
}

const tesseract::kinematics::JointGroup& ContinuousCollisionEvaluator::getJointGroup() const { return *manip_; }

//////////////////////////////////////////

LVSContinuousCollisionEvaluator::LVSContinuousCollisionEvaluator(
    std::shared_ptr<const tesseract::kinematics::JointGroup> manip,
    std::shared_ptr<const tesseract::environment::Environment> env,
    const trajopt_common::TrajOptCollisionConfig& collision_config,
    bool dynamic_environment)
  : ContinuousCollisionEvaluator(std::move(manip), std::move(env), collision_config, dynamic_environment)
{
  if (collision_check_config_.type != tesseract::collision::CollisionEvaluatorType::CONTINUOUS &&
      collision_check_config_.type != tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS)
  {
    throw std::runtime_error("LVSContinuousCollisionEvaluator, should be configured with CONTINUOUS or LVS_CONTINUOUS");
  }

  single_timestep_ = (collision_check_config_.type == tesseract::collision::CollisionEvaluatorType::CONTINUOUS);

  std::unique_ptr<tesseract::collision::ContinuousContactManager> contact_manager = env_->getContinuousContactManager();
  configureContactManager(*contact_manager, collision_config);

  // Each evaluating thread checks on its own clone of the configured manager
  contact_managers_ =
      std::make_unique<tesseract::collision::PerThreadContinuousContactManager>(std::move(contact_manager));
}

void LVSContinuousCollisionEvaluator::calcCollisionsHelper(tesseract::collision::ContactResultMap& dist_results,
                                                           const Eigen::Ref<const Eigen::VectorXd>& dof_vals0,
                                                           const Eigen::Ref<const Eigen::VectorXd>& dof_vals1,
                                                           bool vars0_fixed,
                                                           bool vars1_fixed)
{
  // Under LVS_CONTINUOUS a segment longer than the longest valid segment length is split into casts of at most that
  // length. CONTINUOUS casts the segment once.
  const double dist = (dof_vals1 - dof_vals0).norm();

  tesseract::collision::ContinuousContactManager& contact_manager = contact_managers_->get();

  transforms_cache0.clear();
  transforms_cache1.clear();

  // If not empty then there are links that are not part of the kinematics object that can move (dynamic environment)
  if (!diff_active_link_ids_.empty())
  {
    get_state_fn_(transforms_cache0, dof_vals0);
    contact_manager.setCollisionObjectsTransform(diff_active_link_ids_, transforms_cache0);
  }

  auto filter = [this, vars0_fixed, vars1_fixed](tesseract::collision::ContactResultMap::PairType& pair) {
    filterContacts(pair, vars0_fixed, vars1_fixed);
  };

  if (!single_timestep_ && dist > collision_check_config_.longest_valid_segment_length)
  {
    // Calculate the number state to interpolate
    const long cnt = static_cast<long>(std::ceil(dist / collision_check_config_.longest_valid_segment_length)) + 1;

    // Create interpolated trajectory between two states that satisfies the longest valid segment length.
    tesseract::common::TrajArray subtraj(cnt, dof_vals0.size());
    for (long i = 0; i < dof_vals0.size(); ++i)
      subtraj.col(i) = Eigen::VectorXd::LinSpaced(cnt, dof_vals0(i), dof_vals1(i));

    /** @note thread_local did not make a difference here */
    tesseract::collision::ContactResultMap contacts;

    // Perform collision checking for sub trajectory and store results in contacts_vector
    // n sub-states give n - 1 casts, so the cast marking the segment end is one below the count.
    // The count keeps the time normalisation: cast i spans [i * dt, (i + 1) * dt].
    const int cast_count{ static_cast<int>(subtraj.rows()) - 1 };
    const int last_cast_idx{ cast_count - 1 };
    const double dt = 1.0 / double(cast_count);
    for (int i = 0; i < subtraj.rows() - 1; ++i)
    {
      get_state_fn_(transforms_cache0, subtraj.row(i));
      get_state_fn_(transforms_cache1, subtraj.row(i + 1));

      contact_manager.setCollisionObjectsTransform(manip_active_link_ids_, transforms_cache0, transforms_cache1);

      contact_manager.contactTest(contacts, collision_check_config_.contact_request);
      if (!contacts.empty())
      {
        dist_results.addInterpolatedCollisionResults(
            contacts, i, last_cast_idx, manip_active_link_ids_, dt, false, filter);
      }
      contacts.clear();
    }
  }
  else
  {
    get_state_fn_(transforms_cache0, dof_vals0);
    get_state_fn_(transforms_cache1, dof_vals1);
    contact_manager.setCollisionObjectsTransform(manip_active_link_ids_, transforms_cache0, transforms_cache1);

    contact_manager.contactTest(dist_results, collision_check_config_.contact_request);

    dist_results.filter(filter);
  }
}

//////////////////////////////////////////

LVSDiscreteCollisionEvaluator::LVSDiscreteCollisionEvaluator(
    std::shared_ptr<const tesseract::kinematics::JointGroup> manip,
    std::shared_ptr<const tesseract::environment::Environment> env,
    const trajopt_common::TrajOptCollisionConfig& collision_config,
    bool dynamic_environment)
  : ContinuousCollisionEvaluator(std::move(manip), std::move(env), collision_config, dynamic_environment)
{
  if (collision_check_config_.type != tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE)
    throw std::runtime_error("LVSDiscreteCollisionEvaluator, should be configured with LVS_DISCRETE");

  std::unique_ptr<tesseract::collision::DiscreteContactManager> contact_manager = env_->getDiscreteContactManager();
  configureContactManager(*contact_manager, collision_config);

  // Each evaluating thread checks on its own clone of the configured manager
  contact_managers_ =
      std::make_unique<tesseract::collision::PerThreadDiscreteContactManager>(std::move(contact_manager));
}

void LVSDiscreteCollisionEvaluator::calcCollisionsHelper(tesseract::collision::ContactResultMap& dist_results,
                                                         const Eigen::Ref<const Eigen::VectorXd>& dof_vals0,
                                                         const Eigen::Ref<const Eigen::VectorXd>& dof_vals1,
                                                         bool vars0_fixed,
                                                         bool vars1_fixed)
{
  tesseract::collision::DiscreteContactManager& contact_manager = contact_managers_->get();

  transforms_cache0.clear();

  // If not empty then there are links that are not part of the kinematics object that can move (dynamic environment)
  if (!diff_active_link_ids_.empty())
  {
    get_state_fn_(transforms_cache0, dof_vals0);
    contact_manager.setCollisionObjectsTransform(diff_active_link_ids_, transforms_cache0);
  }

  auto filter = [this, vars0_fixed, vars1_fixed](tesseract::collision::ContactResultMap::PairType& pair) {
    filterContacts(pair, vars0_fixed, vars1_fixed);
  };

  // The first step is to see if the distance between two states is larger than the longest valid segment. If larger
  // the collision checking is broken up into multiple casted collision checks such that each check is less then
  // the longest valid segment length.
  const double dist = (dof_vals1 - dof_vals0).norm();
  long cnt = 2;
  if (dist > collision_check_config_.longest_valid_segment_length)
  {
    // Calculate the number state to interpolate
    cnt = static_cast<long>(std::ceil(dist / collision_check_config_.longest_valid_segment_length)) + 1;
  }

  // Create interpolated trajectory between two states that satisfies the longest valid segment length.
  tesseract::common::TrajArray subtraj(cnt, dof_vals0.size());
  for (long i = 0; i < dof_vals0.size(); ++i)
    subtraj.col(i) = Eigen::VectorXd::LinSpaced(cnt, dof_vals0(i), dof_vals1(i));

  /** @note thread_local had little impact */
  tesseract::collision::ContactResultMap contacts;

  // Perform casted collision checking for sub trajectory and store results in contacts_vector
  const int last_state_idx{ static_cast<int>(subtraj.rows()) - 1 };
  const double dt = 1.0 / double(last_state_idx);
  for (int i = 0; i < subtraj.rows(); ++i)
  {
    get_state_fn_(transforms_cache0, subtraj.row(i));

    contact_manager.setCollisionObjectsTransform(manip_active_link_ids_, transforms_cache0);

    contact_manager.contactTest(contacts, collision_check_config_.contact_request);

    if (!contacts.empty())
    {
      dist_results.addInterpolatedCollisionResults(
          contacts, i, last_state_idx, manip_active_link_ids_, dt, true, filter);
    }
    contacts.clear();
  }
}

}  // namespace trajopt_ifopt
