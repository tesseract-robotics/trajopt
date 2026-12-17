/**
 * @file discrete_collision_evaluators.h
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
#ifndef TRAJOPT_IFOPT_DISCRETE_COLLISION_EVALUATOR_H
#define TRAJOPT_IFOPT_DISCRETE_COLLISION_EVALUATOR_H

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
 * @brief This collision evaluator only operates on a single state in the trajectory and does not check for collisions
 * between states.
 */
class DiscreteCollisionEvaluator
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  using Ptr = std::shared_ptr<DiscreteCollisionEvaluator>;
  using ConstPtr = std::shared_ptr<const DiscreteCollisionEvaluator>;

  DiscreteCollisionEvaluator() = default;
  virtual ~DiscreteCollisionEvaluator() = default;
  DiscreteCollisionEvaluator(const DiscreteCollisionEvaluator&) = delete;
  DiscreteCollisionEvaluator& operator=(const DiscreteCollisionEvaluator&) = delete;
  DiscreteCollisionEvaluator(DiscreteCollisionEvaluator&&) = delete;
  DiscreteCollisionEvaluator& operator=(DiscreteCollisionEvaluator&&) = delete;

  /**
   * @brief Given joint names and values calculate the collision results for this evaluator
   * @param dof_vals Joint values set prior to collision checking
   * @return Collision cache data. If a cache does not exist for the provided joint values it evaluates and stores the
   * data.
   */
  virtual void calcCollisions(trajopt_common::CollisionCacheData& collision_data,
                              const Eigen::Ref<const Eigen::VectorXd>& dof_vals,
                              std::size_t max_allowed) = 0;

  /**
   * @brief Get the collision margin buffer
   * @return The collision margin buffer
   */
  virtual double getCollisionMarginBuffer() const = 0;

  /**
   * @brief Get the temperature (m) of the smooth max that aggregates a constraint row's contact errors
   * @details The one of the config passed to the constructor, or of a default TrajOptCollisionConfig for an evaluator
   * constructed without one.
   * @see trajopt_common::TrajOptCollisionConfig::getSmoothMaxTemperature
   */
  double getSmoothMaxTemperature() const;

  /**
   * @brief Get the collision margin information.
   * @return Collision margin information
   */
  virtual const tesseract::common::CollisionMarginData& getCollisionMarginData() const = 0;

  /**
   * @brief Get the collision coefficient information.
   * @return Collision coefficient information
   */
  virtual const trajopt_common::CollisionCoeffData& getCollisionCoeffData() const = 0;

  /**
   * @brief Get the joint group
   * @return The joint group
   */
  virtual const tesseract::kinematics::JointGroup& getJointGroup() const = 0;

protected:
  /**
   * @brief Takes the smooth max temperature from the collision config
   * @throws std::runtime_error if it is not positive
   */
  explicit DiscreteCollisionEvaluator(const trajopt_common::TrajOptCollisionConfig& collision_config);

private:
  double smooth_max_temperature_{ trajopt_common::TrajOptCollisionConfig().getSmoothMaxTemperature() };
};

/**
 * @brief This collision evaluator only operates on a single state in the trajectory and does not check for collisions
 * between states.
 */
class SingleTimestepCollisionEvaluator : public DiscreteCollisionEvaluator
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  using Ptr = std::shared_ptr<SingleTimestepCollisionEvaluator>;
  using ConstPtr = std::shared_ptr<const SingleTimestepCollisionEvaluator>;

  SingleTimestepCollisionEvaluator(std::shared_ptr<const tesseract::kinematics::JointGroup> manip,
                                   std::shared_ptr<const tesseract::environment::Environment> env,
                                   const trajopt_common::TrajOptCollisionConfig& collision_config,
                                   bool dynamic_environment = false);

  void calcCollisions(trajopt_common::CollisionCacheData& collision_data,
                      const Eigen::Ref<const Eigen::VectorXd>& dof_vals,
                      std::size_t max_allowed) override final;

  double getCollisionMarginBuffer() const override final;

  const tesseract::common::CollisionMarginData& getCollisionMarginData() const override final;

  const trajopt_common::CollisionCoeffData& getCollisionCoeffData() const override final;

  const tesseract::kinematics::JointGroup& getJointGroup() const override final;

private:
  std::shared_ptr<const tesseract::kinematics::JointGroup> manip_;
  std::shared_ptr<const tesseract::environment::Environment> env_;
  tesseract::common::CollisionMarginData margin_data_;
  trajopt_common::CollisionCoeffData coeff_data_;
  double margin_buffer_{ 0.0 };
  tesseract::collision::CollisionCheckConfig collision_check_config_;
  std::unordered_set<tesseract::common::LinkId> env_active_link_ids_;
  std::unordered_set<tesseract::common::LinkId> manip_active_link_ids_;
  std::unordered_set<tesseract::common::LinkId> diff_active_link_ids_;
  /** @brief The union of manip_active_link_ids_ and diff_active_link_ids_; filled in the constructor, never mutated */
  std::unordered_set<tesseract::common::LinkId> all_active_link_ids_;
  GetStateFn get_state_fn_;
  bool dynamic_environment_;
  std::unique_ptr<tesseract::collision::PerThreadDiscreteContactManager> contact_managers_;

  void calcCollisionsHelper(const Eigen::Ref<const Eigen::VectorXd>& dof_vals,
                            tesseract::collision::ContactResultMap& dist_results);
};

}  // namespace trajopt_ifopt

#endif  // TRAJOPT_IFOPT_DISCRETE_COLLISION_EVALUATOR_H
