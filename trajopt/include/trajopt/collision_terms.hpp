#pragma once
#include <cstdint>
#include <vector>
#include <memory>
#include <Eigen/Core>

#include <tesseract/collision/fwd.h>
#include <tesseract/collision/types.h>
#include <tesseract/kinematics/fwd.h>
#include <tesseract/environment/fwd.h>
#include <tesseract/visualization/fwd.h>

#include <trajopt_common/collision_types.h>
#include <trajopt_sco/sco_common.hpp>

#include <trajopt/cache.hxx>
#include <trajopt/contact_manager_pool.hpp>
#include <trajopt/typedefs.hpp>

namespace trajopt
{
using ContactResultMapConstPtr = std::shared_ptr<const tesseract::collision::ContactResultMap>;
using ContactResultVectorWrapper = std::vector<std::reference_wrapper<const tesseract::collision::ContactResult>>;
using ContactResultVectorConstPtr = std::shared_ptr<const ContactResultVectorWrapper>;

/**
 * @brief This contains the different types of expression evaluators used when performing continuous collision checking.
 */
enum class CollisionExpressionEvaluatorType : std::uint8_t
{
  START_FREE_END_FREE = 0,  /**< @brief Both start and end state variables are free to be adjusted */
  START_FREE_END_FIXED = 1, /**< @brief Only start state variables are free to be adjusted */
  START_FIXED_END_FREE = 2, /**< @brief Only end state variables are free to be adjusted */
  SINGLE_TIME_STEP = 3,     /**< @brief Expressions are only calculated at a single time step */
};

/** @brief A data structure to contain a links gradient results */
struct LinkGradientResults
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  /** @brief Indicates if gradient results are available */
  bool has_gradient{ false };

  /** @brief Gradient Results */
  Eigen::VectorXd gradient;

  /** @brief Gradient Scale */
  double scale{ 1.0 };
};

/** @brief A data structure to contain a link pair gradient results */
struct GradientResults
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  /**
   * @brief Construct the GradientResults
   * @param data The link pair safety margin data
   */
  GradientResults(double margin, double coeff) : margin(margin), coeff(coeff) {}

  /** @brief The gradient results data for LinkA and LinkB */
  std::array<LinkGradientResults, 2> gradients;

  /** @brief The link pair contact margin */
  double margin{ 0 };

  /** @brief The link pair coefficient/weight */
  double coeff{ 0 };
};

/**
 * @brief Base class for collision evaluators containing function that are commonly used between them.
 *
 * This class also facilitates the caching of the contact results to prevent collision checking from being called
 * multiple times throughout the optimization.
 *
 */
struct CollisionEvaluator
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  using Ptr = std::shared_ptr<CollisionEvaluator>;
  using ConstPtr = std::shared_ptr<const CollisionEvaluator>;

  // NOLINTNEXTLINE
  CollisionEvaluator(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                     std::shared_ptr<const tesseract::environment::Environment> env,
                     bool dynamic_environment = false);
  virtual ~CollisionEvaluator() = default;
  CollisionEvaluator(const CollisionEvaluator&) = default;
  CollisionEvaluator& operator=(const CollisionEvaluator&) = default;
  CollisionEvaluator(CollisionEvaluator&&) = default;
  CollisionEvaluator& operator=(CollisionEvaluator&&) = default;

  /**
   * @brief Convert the contact information into an affine expression
   * @param x Optimizer variables
   * @param exprs Returned affine expression representation of the contact information
   * @param exprs_data The safety margin pair associated with the expression
   */
  virtual void CalcDistExpressions(const DblVec& x,
                                   sco::AffExprVector& exprs,
                                   std::vector<double>& exprs_margin,
                                   std::vector<double>& exprs_coeff) = 0;

  /**
   * @brief Given optimizer parameters calculate the collision results for this evaluator
   * @param x Optimizer variables
   * @param dist_results Contact results map
   */
  virtual void CalcCollisions(const DblVec& x, tesseract::collision::ContactResultMap& dist_results) = 0;

  /**
   * @brief Plot the collision evaluator results
   * @param plotter Plotter
   * @param x Optimizer variables
   */
  virtual void Plot(const std::shared_ptr<tesseract::visualization::Visualization>& plotter, const DblVec& x) = 0;

  /**
   * @brief Get the specific optimizer variables associated with this evaluator.
   * @return Evaluators variables
   */
  virtual sco::VarVector GetVars() = 0;

  /**
   * @brief This function checks to see if results are cached for input variable x. If not it calls CalcCollisions and
   * caches the results vector with x as the key.
   * @param x Optimizer variables
   */
  ContactResultVectorConstPtr GetContactResultVectorCached(const DblVec& x);

  /**
   * @brief This function checks to see if results are cached for input variable x. If not it calls CalcCollisions and
   * caches the results with x as the key.
   * @param x Optimizer variables
   */
  ContactResultMapConstPtr GetContactResultMapCached(const DblVec& x);

  /**
   * @brief Extracts the gradient information based on the contact results
   * @param dofvals The joint values
   * @param contact_result The contact results to compute the gradient
   * @param margin The link pair the contact margin.
   * @param coeff The link pair the coefficient/weight.
   * @param isTimestep1 Indicates if this is the second timestep when computing gradient for continuous collision
   * @return The gradient results
   */
  GradientResults GetGradient(const Eigen::VectorXd& dofvals,
                              const tesseract::collision::ContactResult& contact_result,
                              double margin,
                              double coeff,
                              bool isTimestep1);

  /**
   * @brief Extracts the gradient information based on the contact results
   * @param dofvals The joint values
   * @param contact_result The contact results to compute the gradient
   * @param isTimestep1 Indicates if this is the second timestep when computing gradient for continuous collision
   * @return The gradient results
   */
  GradientResults GetGradient(const Eigen::VectorXd& dofvals,
                              const tesseract::collision::ContactResult& contact_result,
                              bool isTimestep1);

  /**
   * @brief Extracts the gradient information based on the contact results
   * @param dofvals0 The joint values at the first timestep
   * @param dofvals1 The joint values at the second timestep
   * @param contact_result The contact results to compute the gradient
   * @param margin The link pair the contact margin.
   * @param coeff The link pair the coefficient/weight.
   * @param isTimestep1 Indicates if this is the second timestep when computing gradient for continuous collision
   * @return The gradient results
   */
  GradientResults GetGradient(const Eigen::VectorXd& dofvals0,
                              const Eigen::VectorXd& dofvals1,
                              const tesseract::collision::ContactResult& contact_result,
                              double margin,
                              double coeff,
                              bool isTimestep1);

  /**
   * @brief Extracts the gradient information based on the contact results
   * @param dofvals0 The joint values at the first timestep
   * @param dofvals1 The joint values at the second timestep
   * @param contact_result The contact results to compute the gradient
   * @param isTimestep1 Indicates if this is the second timestep when computing gradient for continuous collision
   * @return The gradient results
   */
  GradientResults GetGradient(const Eigen::VectorXd& dofvals0,
                              const Eigen::VectorXd& dofvals1,
                              const tesseract::collision::ContactResult& contact_result,
                              bool isTimestep1);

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
   * @brief Get the number of contact managers held by this evaluator's pool
   * @return The pool's prototype plus one manager per thread that has evaluated an evaluator sharing the pool
   */
  virtual std::size_t numContactManagers() const = 0;

  /** @brief The collision results cached results */

  Cache<std::size_t, std::pair<ContactResultMapConstPtr, ContactResultVectorConstPtr>> m_cache{ 2 };

protected:
  std::shared_ptr<const tesseract::kinematics::JointGroup> manip_;
  std::shared_ptr<const tesseract::environment::Environment> env_;
  std::unordered_set<tesseract::common::LinkId> env_active_link_ids_;
  std::unordered_set<tesseract::common::LinkId> manip_active_link_ids_;
  std::unordered_set<tesseract::common::LinkId> diff_active_link_ids_;
  /** @brief The union of manip_active_link_ids_ and diff_active_link_ids_; filled in the constructor, never mutated */
  std::unordered_set<tesseract::common::LinkId> all_active_link_ids_;
  tesseract::common::CollisionMarginData margin_data_;
  trajopt_common::CollisionCoeffData coeff_data_;
  double margin_buffer_{ 0.0 };
  tesseract::collision::CollisionCheckConfig collision_check_config_;

  sco::VarVector vars0_;
  sco::VarVector vars1_;
  bool vars0_fixed_{ false };
  bool vars1_fixed_{ false };
  CollisionExpressionEvaluatorType evaluator_type_{ CollisionExpressionEvaluatorType::START_FREE_END_FREE };
  std::function<void(tesseract::common::LinkIdTransformMap& transforms,
                     const Eigen::Ref<const Eigen::VectorXd>& joint_values)>
      get_state_fn_;
  bool dynamic_environment_{ false };

  std::pair<ContactResultMapConstPtr, ContactResultVectorConstPtr> GetContactResultCached(const DblVec& x);

  tesseract::common::LinkIdTransformMap transforms_cache0_;
  tesseract::common::LinkIdTransformMap transforms_cache1_;

  void CollisionsToDistanceExpressions(sco::AffExprVector& exprs,
                                       std::vector<double>& exprs_margin,
                                       std::vector<double>& exprs_coeff,
                                       const ContactResultVectorWrapper& dist_results,
                                       const sco::VarVector& vars,
                                       const DblVec& x,
                                       bool isTimestep1);

  /**
   * @brief Calculate the distance expressions when the start is free but the end is fixed
   * This creates an expression for every contact results found.
   * @param x The current values
   * @param exprs The returned expression
   * @param exprs_data The safety margin pair associated with the expression
   */
  void CalcDistExpressionsStartFree(const DblVec& x,
                                    sco::AffExprVector& exprs,
                                    std::vector<double>& exprs_margin,
                                    std::vector<double>& exprs_coeff);

  /**
   * @brief Calculate the distance expressions when the end is free but the start is fixed
   * This creates an expression for every contact results found.
   * @param x The current values
   * @param exprs The returned expression
   * @param exprs_data The safety margin pair associated with the expression
   */
  void CalcDistExpressionsEndFree(const DblVec& x,
                                  sco::AffExprVector& exprs,
                                  std::vector<double>& exprs_margin,
                                  std::vector<double>& exprs_coeff);

  /**
   * @brief Calculate the distance expressions when the start and end are free
   * This creates an expression for every contact results found.
   * @param x The current values
   * @param exprs The returned expression
   * @param exprs_data The safety margin pair associated with the expression
   */
  void CalcDistExpressionsBothFree(const DblVec& x,
                                   sco::AffExprVector& exprs,
                                   std::vector<double>& exprs_margin,
                                   std::vector<double>& exprs_coeff);

  /**
   * @brief Calculate the distance expressions for single time step
   * This creates an expression for every contact results found.
   * @param x The current values
   * @param exprs The returned expression
   * @param exprs_data The safety margin pair associated with the expression
   */
  void CalcDistExpressionsSingleTimeStep(const DblVec& x,
                                         sco::AffExprVector& exprs,
                                         std::vector<double>& exprs_margin,
                                         std::vector<double>& exprs_coeff);

private:
  CollisionEvaluator() = default;
};

/**
 * @brief This collision evaluator only operates on a single state in the trajectory and does not check for collisions
 * between states.
 */
struct SingleTimestepCollisionEvaluator : public CollisionEvaluator
{
public:
  using Ptr = std::shared_ptr<SingleTimestepCollisionEvaluator>;
  using ConstPtr = std::shared_ptr<const SingleTimestepCollisionEvaluator>;

  /** @brief Check on the contact managers of a pool shared with the other evaluators of the same term */
  SingleTimestepCollisionEvaluator(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                                   std::shared_ptr<const tesseract::environment::Environment> env,
                                   const trajopt_common::TrajOptCollisionConfig& collision_config,
                                   DiscreteContactManagerPool::ConstPtr contact_managers,
                                   sco::VarVector vars,
                                   CollisionExpressionEvaluatorType type,
                                   bool dynamic_environment = false);
  /** @brief Check on a pool of this evaluator's own, created from env and collision_config */
  SingleTimestepCollisionEvaluator(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                                   const std::shared_ptr<const tesseract::environment::Environment>& env,
                                   const trajopt_common::TrajOptCollisionConfig& collision_config,
                                   sco::VarVector vars,
                                   CollisionExpressionEvaluatorType type,
                                   bool dynamic_environment = false);
  /**
  @brief linearize all contact distances in terms of robot dofs
  ;
  Do a collision check between robot and environment.
  For each contact generated, return a linearization of the signed distance
  function
  */
  void CalcDistExpressions(const DblVec& x,
                           sco::AffExprVector& exprs,
                           std::vector<double>& exprs_margin,
                           std::vector<double>& exprs_coeff) override;
  void CalcCollisions(const DblVec& x, tesseract::collision::ContactResultMap& dist_results) override;
  /**
   * @brief Given joint names and values calculate the collision results for this evaluator
   * @param dof_vals Joint values set prior to collision checking
   * @param dist_results Contact Results Map
   */
  void CalcCollisions(const Eigen::Ref<const Eigen::VectorXd>& dof_vals,
                      tesseract::collision::ContactResultMap& dist_results);
  void Plot(const std::shared_ptr<tesseract::visualization::Visualization>& plotter, const DblVec& x) override;
  sco::VarVector GetVars() override { return vars0_; }
  std::size_t numContactManagers() const override { return contact_managers_->numManagers(); }
  const DiscreteContactManagerPool::ConstPtr& getContactManagerPool() const { return contact_managers_; }

private:
  DiscreteContactManagerPool::ConstPtr contact_managers_;
  std::function<void(const DblVec&, sco::AffExprVector&, std::vector<double>&, std::vector<double>&)> fn_;
};

/**
 * @brief This collision evaluator operates on two states and checks for collision between them using casted
 * collision objects. Under LVS_CONTINUOUS the segment is interpolated so that no cast is longer than the longest
 * valid segment length; under CONTINUOUS it is cast once.
 */
struct CastCollisionEvaluator : public CollisionEvaluator
{
public:
  using Ptr = std::shared_ptr<CastCollisionEvaluator>;
  using ConstPtr = std::shared_ptr<const CastCollisionEvaluator>;

  /** @brief Check on the contact managers of a pool shared with the other evaluators of the same term */
  CastCollisionEvaluator(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                         std::shared_ptr<const tesseract::environment::Environment> env,
                         const trajopt_common::TrajOptCollisionConfig& collision_config,
                         ContinuousContactManagerPool::ConstPtr contact_managers,
                         sco::VarVector vars0,
                         sco::VarVector vars1,
                         CollisionExpressionEvaluatorType type);
  /** @brief Check on a pool of this evaluator's own, created from env and collision_config */
  CastCollisionEvaluator(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                         const std::shared_ptr<const tesseract::environment::Environment>& env,
                         const trajopt_common::TrajOptCollisionConfig& collision_config,
                         sco::VarVector vars0,
                         sco::VarVector vars1,
                         CollisionExpressionEvaluatorType type);
  void CalcDistExpressions(const DblVec& x,
                           sco::AffExprVector& exprs,
                           std::vector<double>& exprs_margin,
                           std::vector<double>& exprs_coeff) override;
  void CalcCollisions(const DblVec& x, tesseract::collision::ContactResultMap& dist_results) override;
  /**
   * @brief Given joint names and values calculate the collision results for this evaluator
   * @param dof_vals0 Joint values for state0
   * @param dof_vals1 Joint values for state1
   * @param dist_results Contact Results Map
   */
  void CalcCollisions(const Eigen::Ref<const Eigen::VectorXd>& dof_vals0,
                      const Eigen::Ref<const Eigen::VectorXd>& dof_vals1,
                      tesseract::collision::ContactResultMap& dist_results);
  void Plot(const std::shared_ptr<tesseract::visualization::Visualization>& plotter, const DblVec& x) override;
  sco::VarVector GetVars() override;
  std::size_t numContactManagers() const override { return contact_managers_->numManagers(); }
  const ContinuousContactManagerPool::ConstPtr& getContactManagerPool() const { return contact_managers_; }

private:
  ContinuousContactManagerPool::ConstPtr contact_managers_;
  std::function<void(const DblVec&, sco::AffExprVector&, std::vector<double>&, std::vector<double>&)> fn_;
};

/**
 * @brief This collision evaluator operates on two states and checks for collision between the two states using a
 * discrete collision objects at each intermediate interpolated states.
 */
struct DiscreteCollisionEvaluator : public CollisionEvaluator
{
public:
  using Ptr = std::shared_ptr<DiscreteCollisionEvaluator>;
  using ConstPtr = std::shared_ptr<const DiscreteCollisionEvaluator>;

  /** @brief Check on the contact managers of a pool shared with the other evaluators of the same term */
  DiscreteCollisionEvaluator(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                             std::shared_ptr<const tesseract::environment::Environment> env,
                             const trajopt_common::TrajOptCollisionConfig& collision_config,
                             DiscreteContactManagerPool::ConstPtr contact_managers,
                             sco::VarVector vars0,
                             sco::VarVector vars1,
                             CollisionExpressionEvaluatorType type);
  /** @brief Check on a pool of this evaluator's own, created from env and collision_config */
  DiscreteCollisionEvaluator(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                             const std::shared_ptr<const tesseract::environment::Environment>& env,
                             const trajopt_common::TrajOptCollisionConfig& collision_config,
                             sco::VarVector vars0,
                             sco::VarVector vars1,
                             CollisionExpressionEvaluatorType type);
  void CalcDistExpressions(const DblVec& x,
                           sco::AffExprVector& exprs,
                           std::vector<double>& exprs_margin,
                           std::vector<double>& exprs_coeff) override;
  void CalcCollisions(const DblVec& x, tesseract::collision::ContactResultMap& dist_results) override;
  /**
   * @brief Given joint names and values calculate the collision results for this evaluator
   * @param dof_vals0 Joint values for state0
   * @param dof_vals1 Joint values for state1
   * @param dist_results Contact Results Map
   */
  void CalcCollisions(const Eigen::Ref<const Eigen::VectorXd>& dof_vals0,
                      const Eigen::Ref<const Eigen::VectorXd>& dof_vals1,
                      tesseract::collision::ContactResultMap& dist_results);
  void Plot(const std::shared_ptr<tesseract::visualization::Visualization>& plotter, const DblVec& x) override;
  sco::VarVector GetVars() override;
  std::size_t numContactManagers() const override { return contact_managers_->numManagers(); }
  const DiscreteContactManagerPool::ConstPtr& getContactManagerPool() const { return contact_managers_; }

private:
  DiscreteContactManagerPool::ConstPtr contact_managers_;
  std::function<void(const DblVec&, sco::AffExprVector&, std::vector<double>&, std::vector<double>&)> fn_;
};

class CollisionCost : public sco::Cost, public Plotter
{
public:
  /* constructor for single timestep */
  CollisionCost(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                std::shared_ptr<const tesseract::environment::Environment> env,
                const trajopt_common::TrajOptCollisionConfig& collision_config,
                DiscreteContactManagerPool::ConstPtr contact_managers,
                sco::VarVector vars,
                CollisionExpressionEvaluatorType type);
  /* constructor for discrete continuous cost */
  CollisionCost(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                std::shared_ptr<const tesseract::environment::Environment> env,
                const trajopt_common::TrajOptCollisionConfig& collision_config,
                DiscreteContactManagerPool::ConstPtr contact_managers,
                sco::VarVector vars0,
                sco::VarVector vars1,
                CollisionExpressionEvaluatorType type);
  /* constructor for cast continuous cost */
  CollisionCost(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                std::shared_ptr<const tesseract::environment::Environment> env,
                const trajopt_common::TrajOptCollisionConfig& collision_config,
                ContinuousContactManagerPool::ConstPtr contact_managers,
                sco::VarVector vars0,
                sco::VarVector vars1,
                CollisionExpressionEvaluatorType type);
  /* constructor for single timestep, on a contact manager pool of its own */
  CollisionCost(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                const std::shared_ptr<const tesseract::environment::Environment>& env,
                const trajopt_common::TrajOptCollisionConfig& collision_config,
                sco::VarVector vars,
                CollisionExpressionEvaluatorType type);
  /* constructor for discrete continuous and cast continuous cost, on a contact manager pool of its own */
  CollisionCost(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                const std::shared_ptr<const tesseract::environment::Environment>& env,
                const trajopt_common::TrajOptCollisionConfig& collision_config,
                sco::VarVector vars0,
                sco::VarVector vars1,
                CollisionExpressionEvaluatorType type,
                bool discrete);
  sco::ConvexObjective::Ptr convex(const DblVec& x, sco::Model* model) override;
  double value(const DblVec&) override;
  void Plot(const std::shared_ptr<tesseract::visualization::Visualization>& plotter, const DblVec& x) override;
  sco::VarVector getVars() override { return m_calc->GetVars(); }
  const CollisionEvaluator::Ptr& getEvaluator() const { return m_calc; }

private:
  CollisionEvaluator::Ptr m_calc;
};

class CollisionConstraint : public sco::IneqConstraint
{
public:
  /* constructor for single timestep */
  CollisionConstraint(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                      std::shared_ptr<const tesseract::environment::Environment> env,
                      const trajopt_common::TrajOptCollisionConfig& collision_config,
                      DiscreteContactManagerPool::ConstPtr contact_managers,
                      sco::VarVector vars,
                      CollisionExpressionEvaluatorType type);
  /* constructor for discrete continuous constraint */
  CollisionConstraint(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                      std::shared_ptr<const tesseract::environment::Environment> env,
                      const trajopt_common::TrajOptCollisionConfig& collision_config,
                      DiscreteContactManagerPool::ConstPtr contact_managers,
                      sco::VarVector vars0,
                      sco::VarVector vars1,
                      CollisionExpressionEvaluatorType type);
  /* constructor for cast continuous constraint */
  CollisionConstraint(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                      std::shared_ptr<const tesseract::environment::Environment> env,
                      const trajopt_common::TrajOptCollisionConfig& collision_config,
                      ContinuousContactManagerPool::ConstPtr contact_managers,
                      sco::VarVector vars0,
                      sco::VarVector vars1,
                      CollisionExpressionEvaluatorType type);
  /* constructor for single timestep, on a contact manager pool of its own */
  CollisionConstraint(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                      const std::shared_ptr<const tesseract::environment::Environment>& env,
                      const trajopt_common::TrajOptCollisionConfig& collision_config,
                      sco::VarVector vars,
                      CollisionExpressionEvaluatorType type);
  /* constructor for discrete continuous and cast continuous constraint, on a contact manager pool of its own */
  CollisionConstraint(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                      const std::shared_ptr<const tesseract::environment::Environment>& env,
                      const trajopt_common::TrajOptCollisionConfig& collision_config,
                      sco::VarVector vars0,
                      sco::VarVector vars1,
                      CollisionExpressionEvaluatorType type,
                      bool discrete);
  sco::ConvexConstraints::Ptr convex(const DblVec& x, sco::Model* model) override;
  DblVec value(const DblVec&) override;
  void Plot(const DblVec& x);
  sco::VarVector getVars() override { return m_calc->GetVars(); }
  const CollisionEvaluator::Ptr& getEvaluator() const { return m_calc; }

private:
  CollisionEvaluator::Ptr m_calc;
};
}  // namespace trajopt
