/**
 * @file continuous_collision_evaluators.h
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

#ifndef TRAJOPT_IFOPT_CONTINUOUS_COLLISION_EVALUATOR_H
#define TRAJOPT_IFOPT_CONTINUOUS_COLLISION_EVALUATOR_H

#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <Eigen/Core>
#include <memory>
#include <functional>

#include <tesseract/collision/fwd.h>
#include <tesseract/collision/per_thread_contact_manager.h>
#include <tesseract/kinematics/fwd.h>
#include <tesseract/environment/fwd.h>
#include <tesseract/common/eigen_types.h>
#include <tesseract/common/collision_margin_data.h>
TRAJOPT_IGNORE_WARNINGS_POP

#include <trajopt_common/collision_types.h>

namespace trajopt_ifopt
{
using GetStateFn =
    std::function<void(tesseract::common::LinkIdTransformMap&, const Eigen::Ref<const Eigen::VectorXd>& joint_values)>;

/**
 * @brief This collision evaluator operates on two states and checks for collision between the two states using a
 * casted collision objects between to intermediate interpolated states.
 */
class ContinuousCollisionEvaluator
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  using Ptr = std::shared_ptr<ContinuousCollisionEvaluator>;
  using ConstPtr = std::shared_ptr<const ContinuousCollisionEvaluator>;

  virtual ~ContinuousCollisionEvaluator() = default;
  ContinuousCollisionEvaluator(const ContinuousCollisionEvaluator&) = delete;
  ContinuousCollisionEvaluator& operator=(const ContinuousCollisionEvaluator&) = delete;
  ContinuousCollisionEvaluator(ContinuousCollisionEvaluator&&) = delete;
  ContinuousCollisionEvaluator& operator=(ContinuousCollisionEvaluator&&) = delete;

  /**
   * @brief Given joint names and values calculate the collision results for this evaluator
   * @param dof_vals0 Joint values for start state
   * @param dof_vals1 Joint values for end state
   * @param max_allowed Indicate the max number of results allowed
   * @return Collision cache data. If a cache does not exist for the provided joint values it evaluates and stores the
   * data.
   */
  void calcCollisionData(trajopt_common::CollisionCacheData& collision_data,
                         const Eigen::Ref<const Eigen::VectorXd>& dof_vals0,
                         const Eigen::Ref<const Eigen::VectorXd>& dof_vals1,
                         bool vars0_fixed,
                         bool vars1_fixed,
                         std::size_t max_allowed);

  /**
   * @brief Get the collision margin buffer
   * @return The collision margin buffer
   */
  double getCollisionMarginBuffer() const;

  /**
   * @brief Get the collision margin information.
   * @return Collision margin information
   */
  const tesseract::common::CollisionMarginData& getCollisionMarginData() const;

  /**
   * @brief Get the collision coefficient information.
   * @return Collision coefficient information
   */
  const trajopt_common::CollisionCoeffData& getCollisionCoeffData() const;

  /**
   * @brief Get the joint group
   * @return The joint group
   */
  const tesseract::kinematics::JointGroup& getJointGroup() const;

protected:
  ContinuousCollisionEvaluator(std::shared_ptr<const tesseract::kinematics::JointGroup> manip,
                               std::shared_ptr<const tesseract::environment::Environment> env,
                               const trajopt_common::TrajOptCollisionConfig& collision_config,
                               bool dynamic_environment);

  /** @brief Configure the derived class's contact manager and set margin_data_ from it */
  template <typename ContactManagerT>
  void configureContactManager(ContactManagerT& contact_manager,
                               const trajopt_common::TrajOptCollisionConfig& collision_config);

  /** @brief Find the contacts between the two states */
  virtual void calcCollisionsHelper(tesseract::collision::ContactResultMap& dist_results,
                                    const Eigen::Ref<const Eigen::VectorXd>& dof_vals0,
                                    const Eigen::Ref<const Eigen::VectorXd>& dof_vals1,
                                    bool vars0_fixed,
                                    bool vars1_fixed) = 0;

  /** @brief Remove a link pair's contacts that are at a fixed state, out of range or have a zero coeff */
  void filterContacts(tesseract::collision::ContactResultMap::PairType& pair, bool vars0_fixed, bool vars1_fixed) const;

  std::shared_ptr<const tesseract::kinematics::JointGroup> manip_;
  std::shared_ptr<const tesseract::environment::Environment> env_;
  tesseract::common::CollisionMarginData margin_data_;
  trajopt_common::CollisionCoeffData coeff_data_;
  double margin_buffer_{ 0.0 };
  tesseract::collision::CollisionCheckConfig collision_check_config_;
  std::unordered_set<tesseract::common::LinkId> manip_active_link_ids_;
  std::unordered_set<tesseract::common::LinkId> diff_active_link_ids_;
  GetStateFn get_state_fn_;

  static thread_local tesseract::common::LinkIdTransformMap transforms_cache0;  // NOLINT
  static thread_local tesseract::common::LinkIdTransformMap transforms_cache1;  // NOLINT
};

/**
 * @brief This collision evaluator operates on two states and checks for collision between them using casted
 * collision objects. Under LVS_CONTINUOUS the segment is interpolated so that no cast is longer than the longest
 * valid segment length; under CONTINUOUS it is cast once.
 */
class LVSContinuousCollisionEvaluator : public ContinuousCollisionEvaluator
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  using Ptr = std::shared_ptr<LVSContinuousCollisionEvaluator>;
  using ConstPtr = std::shared_ptr<const LVSContinuousCollisionEvaluator>;

  LVSContinuousCollisionEvaluator(std::shared_ptr<const tesseract::kinematics::JointGroup> manip,
                                  std::shared_ptr<const tesseract::environment::Environment> env,
                                  const trajopt_common::TrajOptCollisionConfig& collision_config,
                                  bool dynamic_environment = false);

private:
  bool single_timestep_{ false };
  std::unique_ptr<tesseract::collision::PerThreadContinuousContactManager> contact_managers_;

  void calcCollisionsHelper(tesseract::collision::ContactResultMap& dist_results,
                            const Eigen::Ref<const Eigen::VectorXd>& dof_vals0,
                            const Eigen::Ref<const Eigen::VectorXd>& dof_vals1,
                            bool vars0_fixed,
                            bool vars1_fixed) override final;
};

/**
 * @brief This collision evaluator operates on two states and checks for collision between the two states using a
 * descrete collision objects at each intermediate interpolated states.
 */
class LVSDiscreteCollisionEvaluator : public ContinuousCollisionEvaluator
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  using Ptr = std::shared_ptr<LVSDiscreteCollisionEvaluator>;
  using ConstPtr = std::shared_ptr<const LVSDiscreteCollisionEvaluator>;

  LVSDiscreteCollisionEvaluator(std::shared_ptr<const tesseract::kinematics::JointGroup> manip,
                                std::shared_ptr<const tesseract::environment::Environment> env,
                                const trajopt_common::TrajOptCollisionConfig& collision_config,
                                bool dynamic_environment = false);

private:
  std::unique_ptr<tesseract::collision::PerThreadDiscreteContactManager> contact_managers_;

  void calcCollisionsHelper(tesseract::collision::ContactResultMap& dist_results,
                            const Eigen::Ref<const Eigen::VectorXd>& dof_vals0,
                            const Eigen::Ref<const Eigen::VectorXd>& dof_vals1,
                            bool vars0_fixed,
                            bool vars1_fixed) override final;
};
}  // namespace trajopt_ifopt
#endif  // TRAJOPT_IFOPT_CONTINUOUS_COLLISION_EVALUATOR_H
