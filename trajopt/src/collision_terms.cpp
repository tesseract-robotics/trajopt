#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <boost/functional/hash.hpp>
#include <tesseract/environment/environment.h>
#include <tesseract/environment/utils.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/kinematics/utils.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/visualization/visualization.h>
#include <tesseract/visualization/markers/arrow_marker.h>
#include <tesseract/visualization/markers/contact_results_marker.h>
TRAJOPT_IGNORE_WARNINGS_POP

#include <trajopt/collision_terms.hpp>
#include <trajopt/utils.hpp>
#include <trajopt_sco/expr_ops.hpp>
#include <trajopt_sco/expr_vec_ops.hpp>
#include <trajopt_sco/modeling_utils.hpp>
#include <trajopt_sco/sco_common.hpp>
#include <trajopt_common/eigen_conversions.hpp>
#include <tesseract/common/logging.h>
#include <trajopt_common/stl_to_string.hpp>
#include <trajopt_common/collision_types.h>
#include <trajopt_common/collision_utils.h>
#include <trajopt_common/utils.hpp>

namespace trajopt
{
namespace
{
/** @brief A contact manager pool for a single evaluator, configured from the evaluator's own arguments */
template <typename PoolT>
typename PoolT::Ptr createOwnPool(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                                  const std::shared_ptr<const tesseract::environment::Environment>& env,
                                  const trajopt_common::TrajOptCollisionConfig& collision_config)
{
  if (manip == nullptr || env == nullptr)
    throw std::invalid_argument("Collision evaluator, manip and env must not be null");

  return PoolT::create(*env, manip->getActiveLinkIds(), collision_config);
}

void DebugPrintInfoHeader(Eigen::Index dof)
{
  std::printf("\n");
  std::printf("DistanceResult| %30s | %30s | %6s | %6s, %6s, %6s | %6s, %6s, "
              "%6s | %6s, %6s, %6s | %6s, %6s, %6s | %6s, %6s, %6s | %10s %10s |",
              "LINK A",
              "LINK B",
              "DIST",
              "Nx",
              "Ny",
              "Nz",
              "PAx",
              "PAy",
              "PAz",
              "PBx",
              "PBy",
              "PBz",
              "LPAx",
              "LPAy",
              "LPAz",
              "LPBx",
              "LPBy",
              "LPBz",
              "CC TIME A",
              "CC TIME B");

  for (auto i = 0; i < dof; ++i)
  {
    if (i == dof - 1)
    {
      std::printf(" %6s |", ("dA" + std::to_string(i)).c_str());
    }
    else
    {
      std::printf(" %6s,", ("dA" + std::to_string(i)).c_str());
    }
  }

  for (auto i = 0; i < dof; ++i)
  {
    if (i == dof - 1)
    {
      std::printf(" %6s |", ("dB" + std::to_string(i)).c_str());
    }
    else
    {
      std::printf(" %6s,", ("dB" + std::to_string(i)).c_str());
    }
  }

  for (auto i = 0; i < dof; ++i)
  {
    if (i == dof - 1)
    {
      std::printf(" %6s |", ("J" + std::to_string(i)).c_str());
    }
    else
    {
      std::printf(" %6s,", ("J" + std::to_string(i)).c_str());
    }
  }

  std::printf("\n");
}

void DebugPrintInfo(const tesseract::collision::ContactResult& res,
                    const Eigen::VectorXd& dist_grad_A,
                    const Eigen::VectorXd& dist_grad_B,
                    const Eigen::VectorXd& dof_vals)
{
  std::printf("DistanceResult| %30s | %30s | %6.3f | %6.3f, %6.3f, %6.3f | "
              "%6.3f, %6.3f, %6.3f | %6.3f, %6.3f, %6.3f | %6.3f, "
              "%6.3f, %6.3f | %6.3f, %6.3f, %6.3f | %10.3f %10.3f |",
              res.link_ids[0].name().c_str(),
              res.link_ids[1].name().c_str(),
              res.distance,
              res.normal(0),
              res.normal(1),
              res.normal(2),
              res.nearest_points[0](0),
              res.nearest_points[0](1),
              res.nearest_points[0](2),
              res.nearest_points[1](0),
              res.nearest_points[1](1),
              res.nearest_points[1](2),
              res.nearest_points_local[0](0),
              res.nearest_points_local[0](1),
              res.nearest_points_local[0](2),
              res.nearest_points_local[1](0),
              res.nearest_points_local[1](1),
              res.nearest_points_local[1](2),
              res.cc_time[0],
              res.cc_time[1]);

  for (auto i = 0; i < dof_vals.size(); ++i)
  {
    if (dist_grad_A.size() == dof_vals.size())
    {
      if (i == dof_vals.size() - 1)
      {
        std::printf(" %6.3f |", dist_grad_A(i));
      }
      else
      {
        std::printf(" %6.3f,", dist_grad_A(i));
      }
    }
    else
    {
      if (i == dof_vals.size() - 1)
      {
        std::printf(" %6s |", "NA");
      }
      else
      {
        std::printf(" %6s,", "NA");
      }
    }
  }

  for (auto i = 0; i < dist_grad_B.size(); ++i)
  {
    if (dist_grad_B.size() == dof_vals.size())
    {
      if (i == dof_vals.size() - 1)
      {
        std::printf(" %6.3f |", dist_grad_B(i));
      }
      else
      {
        std::printf(" %6.3f,", dist_grad_B(i));
      }
    }
    else
    {
      if (i == dof_vals.size() - 1)
      {
        std::printf(" %6s |", "NA");
      }
      else
      {
        std::printf(" %6s,", "NA");
      }
    }
  }

  for (auto i = 0; i < dof_vals.size(); ++i)
  {
    if (i == dof_vals.size() - 1)
    {
      std::printf(" %6.3f |", dof_vals(i));
    }
    else
    {
      std::printf(" %6.3f,", dof_vals(i));
    }
  }

  std::printf("\n");
}

}  // namespace

GradientResults CollisionEvaluator::GetGradient(const Eigen::VectorXd& dofvals,
                                                const tesseract::collision::ContactResult& contact_result,
                                                double margin,
                                                double coeff,
                                                bool isTimestep1)
{
  GradientResults results(margin, coeff);
  for (std::size_t i = 0; i < 2; ++i)
  {
    if (manip_->isActiveLinkId(contact_result.link_ids[i]))
    {
      results.gradients[i].has_gradient = true;

      // Calculate Jacobian
      Eigen::MatrixXd jac = manip_->calcJacobian(dofvals, contact_result.link_ids[i]);

      // Need to change the base and ref point of the jacobian.
      // When changing ref point you must provide a vector from the current ref
      // point to the new ref point.
      results.gradients[i].scale = 1;
      Eigen::Isometry3d link_transform = contact_result.transform[i];
      if (contact_result.cc_type[i] != tesseract::collision::ContinuousCollisionType::CCType_None)
      {
        assert(contact_result.cc_time[i] >= 0.0 && contact_result.cc_time[i] <= 1.0);
        results.gradients[i].scale = (isTimestep1) ? contact_result.cc_time[i] : (1 - contact_result.cc_time[i]);
        link_transform = (isTimestep1) ? contact_result.cc_transform[i] : contact_result.transform[i];
      }
      // Since the link transform is known do not call calcJacobian with link point
      tesseract::common::jacobianChangeRefPoint(jac, link_transform.linear() * contact_result.nearest_points_local[i]);

#ifndef NDEBUG
//      Eigen::Isometry3d test_link_transform = manip_->calcFwdKin(dofvals).at(contact_result.link_ids[i]);
//      assert(test_link_transform.isApprox(link_transform, 0.0001));

//      Eigen::MatrixXd jac_test;
//      jac_test.resize(6, manip_->numJoints());
//      tesseract::kinematics::numericalJacobian(jac_test, *manip_, dofvals, contact_result.link_ids[i],
//      contact_result.nearest_points_local[i]); bool check = jac.isApprox(jac_test, 1e-3); assert(check == true);
#endif

      results.gradients[i].gradient = ((i == 0) ? -1.0 : 1.0) * contact_result.normal.transpose() * jac.topRows(3);
    }
  }

  // DebugPrintInfo(contact_result, results.gradients[0].gradient, results.gradients[1].gradient, dofvals);

  return results;
}

GradientResults CollisionEvaluator::GetGradient(const Eigen::VectorXd& dofvals,
                                                const tesseract::collision::ContactResult& contact_result,
                                                bool isTimestep1)
{
  // Contains the contact distance threshold and coefficient for the given link pair. Reusing a
  // long-lived pair keeps the per-contact lookup allocation-free.
  TRAJOPT_THREAD_LOCAL tesseract::common::LinkIdPair pair;
  pair.assign(contact_result.link_ids[0], contact_result.link_ids[1]);
  const double margin = margin_data_.getCollisionMargin(pair);
  const double coeff = coeff_data_.getCollisionCoeff(pair);
  return GetGradient(dofvals, contact_result, margin, coeff, isTimestep1);
}

GradientResults CollisionEvaluator::GetGradient(const Eigen::VectorXd& dofvals0,
                                                const Eigen::VectorXd& dofvals1,
                                                const tesseract::collision::ContactResult& contact_result,
                                                double margin,
                                                double coeff,
                                                bool isTimestep1)
{
  GradientResults results(margin, coeff);
  Eigen::VectorXd dofvalst = Eigen::VectorXd::Zero(dofvals0.size());
  for (std::size_t i = 0; i < 2; ++i)
  {
    if (manip_->isActiveLinkId(contact_result.link_ids[i]))
    {
      results.gradients[i].has_gradient = true;

      if (contact_result.cc_type[i] == tesseract::collision::ContinuousCollisionType::CCType_Time0)
        dofvalst = dofvals0;
      else if (contact_result.cc_type[i] == tesseract::collision::ContinuousCollisionType::CCType_Time1)
        dofvalst = dofvals1;
      else
        dofvalst = dofvals0 + (dofvals1 - dofvals0) * contact_result.cc_time[i];

      // Calculate Jacobian
      Eigen::MatrixXd jac = manip_->calcJacobian(dofvalst, contact_result.link_ids[i]);

      // Need to change the base and ref point of the jacobian.
      // When changing ref point you must provide a vector from the current ref
      // point to the new ref point.
      results.gradients[i].scale = 1;
      Eigen::Isometry3d link_transform = contact_result.transform[i];

      assert(contact_result.cc_time[i] >= 0.0 && contact_result.cc_time[i] <= 1.0);
      results.gradients[i].scale = (isTimestep1) ? contact_result.cc_time[i] : (1 - contact_result.cc_time[i]);
      link_transform = (isTimestep1) ? contact_result.cc_transform[i] : contact_result.transform[i];

      // Since the link transform is known do not call calcJacobian with link point
      tesseract::common::jacobianChangeRefPoint(jac, link_transform.linear() * contact_result.nearest_points_local[i]);

#ifndef NDEBUG
      const Eigen::Isometry3d test_link_transform = manip_->calcFwdKin(dofvalst).at(contact_result.link_ids[i]);
      assert(test_link_transform.isApprox(link_transform, 0.0001));

      Eigen::MatrixXd jac_test;
      jac_test.resize(6, manip_->numJoints());
      tesseract::kinematics::numericalJacobian(jac_test,
                                               Eigen::Isometry3d::Identity(),
                                               *manip_,
                                               dofvalst,
                                               contact_result.link_ids[i],
                                               contact_result.nearest_points_local[i]);
      const bool check = jac.isApprox(jac_test, 1e-3);
      assert(check == true);
#endif

      results.gradients[i].gradient = ((i == 0) ? -1.0 : 1.0) * contact_result.normal.transpose() * jac.topRows(3);
    }
  }

  // DebugPrintInfo(contact_result, results.gradients[0].gradient, results.gradients[1].gradient, dofvalst);

  return results;
}

GradientResults CollisionEvaluator::GetGradient(const Eigen::VectorXd& dofvals0,
                                                const Eigen::VectorXd& dofvals1,
                                                const tesseract::collision::ContactResult& contact_result,
                                                bool isTimestep1)
{
  // Contains the contact distance threshold and coefficient for the given link pair. Reusing a
  // long-lived pair keeps the per-contact lookup allocation-free.
  TRAJOPT_THREAD_LOCAL tesseract::common::LinkIdPair pair;
  pair.assign(contact_result.link_ids[0], contact_result.link_ids[1]);
  const double margin = margin_data_.getCollisionMargin(pair);
  const double coeff = coeff_data_.getCollisionCoeff(pair);
  return GetGradient(dofvals0, dofvals1, contact_result, margin, coeff, isTimestep1);
}

const tesseract::common::CollisionMarginData& CollisionEvaluator::getCollisionMarginData() const
{
  return margin_data_;
}

const trajopt_common::CollisionCoeffData& CollisionEvaluator::getCollisionCoeffData() const { return coeff_data_; }

void CollisionEvaluator::CollisionsToDistanceExpressions(sco::AffExprVector& exprs,
                                                         std::vector<double>& exprs_margin,
                                                         std::vector<double>& exprs_coeff,
                                                         const ContactResultVectorWrapper& dist_results,
                                                         const sco::VarVector& vars,
                                                         const DblVec& x,
                                                         bool isTimestep1)
{
  const Eigen::VectorXd dofvals = sco::getVec(x, vars);

  // All collision data is in world coordinate system. This provides the
  // transform for converting data between world frame and manipulator
  // frame.

  exprs.clear();
  exprs_margin.clear();
  exprs_coeff.clear();
  exprs.reserve(dist_results.size());
  exprs_margin.reserve(dist_results.size());
  exprs_coeff.reserve(dist_results.size());
  tesseract::common::LinkIdPair pair;
  for (const auto& res : dist_results)
  {
    sco::AffExpr dist(0);
    const tesseract::collision::ContactResult& contact_result = res.get();
    pair.assign(contact_result.link_ids[0], contact_result.link_ids[1]);
    const double margin = margin_data_.getCollisionMargin(pair);
    const double coeff = coeff_data_.getCollisionCoeff(pair);
    GradientResults grad = GetGradient(dofvals, contact_result, margin, coeff, isTimestep1);
    for (const auto& g : grad.gradients)
    {
      if (g.has_gradient)
      {
        sco::exprInc(dist, sco::varDot(g.scale * g.gradient, vars));
        sco::exprInc(dist, g.scale * -g.gradient.dot(dofvals));
      }
    }

    if (grad.gradients[0].has_gradient || grad.gradients[1].has_gradient)
    {
      exprs.push_back(dist);
      exprs_margin.push_back(grad.margin);
      exprs_coeff.push_back(grad.coeff);
    }
  }
}

CollisionEvaluator::CollisionEvaluator(const tesseract::kinematics::JointGroup::ConstPtr& manip,
                                       tesseract::environment::Environment::ConstPtr env,
                                       bool dynamic_environment)
  : manip_(std::make_shared<tesseract::kinematics::JointGroup>(*manip))
  , env_(std::move(env))
  , dynamic_environment_(dynamic_environment)
{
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
}

inline std::size_t hash(const DblVec& x) { return boost::hash_range(x.begin(), x.end()); }
ContactResultVectorConstPtr CollisionEvaluator::GetContactResultVectorCached(const DblVec& x)
{
  const std::pair<ContactResultMapConstPtr, ContactResultVectorConstPtr> pair = GetContactResultCached(x);
  return pair.second;
}

ContactResultMapConstPtr CollisionEvaluator::GetContactResultMapCached(const DblVec& x)
{
  const std::pair<ContactResultMapConstPtr, ContactResultVectorConstPtr> pair = GetContactResultCached(x);
  return pair.first;
}

std::pair<ContactResultMapConstPtr, ContactResultVectorConstPtr>
CollisionEvaluator::GetContactResultCached(const DblVec& x)
{
  const std::size_t key = hash(sco::getDblVec(x, GetVars()));
  auto* it = m_cache.get(key);
  if (it != nullptr)
  {
    TESSERACT_LOG_DEBUG("using cached collision check\n");
    return *it;
  }

  TESSERACT_LOG_DEBUG("not using cached collision check\n");

  // A per-call local moved into make_shared avoids the deep copy that the
  // previous thread_local approach required on every cache miss.
  tesseract::collision::ContactResultMap dist_map;

  CalcCollisions(x, dist_map);

  auto dist_map_ptr = std::make_shared<tesseract::collision::ContactResultMap>(std::move(dist_map));
  auto dist_vec_ptr = std::make_shared<ContactResultVectorWrapper>();
  dist_map_ptr->flattenWrapperResults(*dist_vec_ptr);

  auto pair = std::make_pair(dist_map_ptr, dist_vec_ptr);
  m_cache.put(key, pair);
  return pair;
}

void CollisionEvaluator::CalcDistExpressionsStartFree(const DblVec& x,
                                                      sco::AffExprVector& exprs,
                                                      std::vector<double>& exprs_margin,
                                                      std::vector<double>& exprs_coeff)
{
  const ContactResultVectorConstPtr dist_vec = GetContactResultVectorCached(x);
  const ContactResultVectorWrapper& dist_results = *dist_vec;

  sco::AffExprVector exprs0;
  CollisionsToDistanceExpressions(exprs0, exprs_margin, exprs_coeff, dist_results, vars0_, x, false);

  exprs.resize(exprs0.size());
  assert(exprs0.size() == dist_results.size());
  for (std::size_t i = 0; i < exprs0.size(); ++i)
  {
    exprs[i] = sco::AffExpr(dist_results[i].get().distance);
    sco::exprInc(exprs[i], std::move(exprs0[i]));
    exprs[i] = sco::cleanupAff(exprs[i]);
  }
}

void CollisionEvaluator::CalcDistExpressionsEndFree(const DblVec& x,
                                                    sco::AffExprVector& exprs,
                                                    std::vector<double>& exprs_margin,
                                                    std::vector<double>& exprs_coeff)
{
  const ContactResultVectorConstPtr dist_vec = GetContactResultVectorCached(x);
  const ContactResultVectorWrapper& dist_results = *dist_vec;

  sco::AffExprVector exprs1;
  CollisionsToDistanceExpressions(exprs1, exprs_margin, exprs_coeff, dist_results, vars1_, x, true);

  exprs.resize(exprs1.size());
  assert(exprs1.size() == dist_results.size());
  for (std::size_t i = 0; i < exprs1.size(); ++i)
  {
    exprs[i] = sco::AffExpr(dist_results[i].get().distance);
    sco::exprInc(exprs[i], std::move(exprs1[i]));
    exprs[i] = sco::cleanupAff(exprs[i]);
  }
}

void CollisionEvaluator::CalcDistExpressionsBothFree(const DblVec& x,
                                                     sco::AffExprVector& exprs,
                                                     std::vector<double>& exprs_margin,
                                                     std::vector<double>& exprs_coeff)
{
  const ContactResultVectorConstPtr dist_vec = GetContactResultVectorCached(x);
  const ContactResultVectorWrapper& dist_results = *dist_vec;

  sco::AffExprVector exprs0;
  sco::AffExprVector exprs1;
  std::vector<double> exprs_margin0;
  std::vector<double> exprs_margin1;
  std::vector<double> exprs_coeff0;
  std::vector<double> exprs_coeff1;
  CollisionsToDistanceExpressions(exprs0, exprs_margin0, exprs_coeff0, dist_results, vars0_, x, false);
  CollisionsToDistanceExpressions(exprs1, exprs_margin1, exprs_coeff1, dist_results, vars1_, x, true);

  exprs_margin = exprs_margin0;
  exprs_coeff = exprs_coeff0;
  exprs.resize(exprs0.size());
  assert(exprs0.size() == dist_results.size());
  assert(exprs0.size() == exprs1.size());
  assert(exprs0.size() == exprs_margin0.size());
  assert(exprs0.size() == exprs_coeff0.size());
  for (std::size_t i = 0; i < exprs0.size(); ++i)
  {
    exprs[i] = sco::AffExpr(dist_results[i].get().distance);
    sco::exprInc(exprs[i], std::move(exprs0[i]));
    sco::exprInc(exprs[i], std::move(exprs1[i]));
    exprs[i] = sco::cleanupAff(exprs[i]);
  }
}

void CollisionEvaluator::CalcDistExpressionsSingleTimeStep(const DblVec& x,
                                                           sco::AffExprVector& exprs,
                                                           std::vector<double>& exprs_margin,
                                                           std::vector<double>& exprs_coeff)
{
  const ContactResultVectorConstPtr dist_vec = GetContactResultVectorCached(x);
  const ContactResultVectorWrapper& dist_results = *dist_vec;

  CollisionsToDistanceExpressions(exprs, exprs_margin, exprs_coeff, dist_results, vars0_, x, false);
  assert(dist_results.size() == exprs.size());

  for (std::size_t i = 0; i < exprs.size(); ++i)
  {
    sco::exprInc(exprs[i], dist_results[i].get().distance);
    exprs[i] = sco::cleanupAff(exprs[i]);
  }
}

SingleTimestepCollisionEvaluator::SingleTimestepCollisionEvaluator(
    const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
    const std::shared_ptr<const tesseract::environment::Environment>& env,
    const trajopt_common::TrajOptCollisionConfig& collision_config,
    sco::VarVector vars,
    CollisionExpressionEvaluatorType type,
    bool dynamic_environment)
  : SingleTimestepCollisionEvaluator(manip,
                                     env,
                                     collision_config,
                                     createOwnPool<DiscreteContactManagerPool>(manip, env, collision_config),
                                     std::move(vars),
                                     type,
                                     dynamic_environment)
{
}

SingleTimestepCollisionEvaluator::SingleTimestepCollisionEvaluator(
    const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
    std::shared_ptr<const tesseract::environment::Environment> env,
    const trajopt_common::TrajOptCollisionConfig& collision_config,
    DiscreteContactManagerPool::ConstPtr contact_managers,
    sco::VarVector vars,
    CollisionExpressionEvaluatorType type,
    bool dynamic_environment)
  : CollisionEvaluator(manip, std::move(env), dynamic_environment), contact_managers_(std::move(contact_managers))
{
  if (contact_managers_ == nullptr)
    throw std::invalid_argument("SingleTimestepCollisionEvaluator, contact manager pool is null");

  collision_check_config_ = collision_config.collision_check_config;
  if (collision_check_config_.type != tesseract::collision::CollisionEvaluatorType::DISCRETE)
    throw std::runtime_error("SingleTimestepCollisionEvaluator, should be configured with DISCRETE");

  vars0_ = std::move(vars);
  evaluator_type_ = type;

  // The pool's managers are configured and have the margin buffer added; this is the margin before the buffer
  margin_data_ = contact_managers_->getCollisionMarginData();
  coeff_data_ = collision_config.collision_coeff_data;
  margin_buffer_ = collision_config.collision_margin_buffer;

  switch (evaluator_type_)
  {
    case CollisionExpressionEvaluatorType::SINGLE_TIME_STEP:
    {
      fn_ = std::bind(&SingleTimestepCollisionEvaluator::CalcDistExpressionsSingleTimeStep,
                      this,
                      std::placeholders::_1,
                      std::placeholders::_2,
                      std::placeholders::_3,
                      std::placeholders::_4);
      break;
    }
    default:
    {
      PRINT_AND_THROW("Invalid CollisionExpressionEvaluatorType for SingleTimestepCollisionEvaluator!");
    }
  }
}

void SingleTimestepCollisionEvaluator::CalcCollisions(const DblVec& x,
                                                      tesseract::collision::ContactResultMap& dist_results)
{
  const Eigen::VectorXd joint_vals = sco::getVec(x, vars0_);
  CalcCollisions(joint_vals, dist_results);
}

void SingleTimestepCollisionEvaluator::CalcCollisions(const Eigen::Ref<const Eigen::VectorXd>& dof_vals,
                                                      tesseract::collision::ContactResultMap& dist_results)
{
  get_state_fn_(transforms_cache0_, dof_vals);

  tesseract::collision::DiscreteContactManager& contact_manager = contact_managers_->get();

  contact_manager.setCollisionObjectsTransform(all_active_link_ids_, transforms_cache0_);

  contact_manager.contactTest(dist_results, collision_check_config_.contact_request);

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
        pair.second.begin(), pair.second.end(), [margin, this](const tesseract::collision::ContactResult& r) {
          return (r.distance > (margin + margin_buffer_));
        });
    pair.second.erase(end, pair.second.end());
  };

  dist_results.filter(filter);
}

void SingleTimestepCollisionEvaluator::CalcDistExpressions(const DblVec& x,
                                                           sco::AffExprVector& exprs,
                                                           std::vector<double>& exprs_margin,
                                                           std::vector<double>& exprs_coeff)
{
  fn_(x, exprs, exprs_margin, exprs_coeff);
}

void SingleTimestepCollisionEvaluator::Plot(const std::shared_ptr<tesseract::visualization::Visualization>& plotter,
                                            const DblVec& x)
{
  const ContactResultVectorConstPtr dist_vec = GetContactResultVectorCached(x);
  const ContactResultVectorWrapper& dist_results = *dist_vec;

  const Eigen::VectorXd dofvals = sco::getVec(x, vars0_);

  tesseract::collision::ContactResultVector dist_results_copy(dist_results.size());
  for (auto i = 0U; i < dist_results.size(); ++i)
  {
    const tesseract::collision::ContactResult& res = dist_results[i].get();
    dist_results_copy[i] = res;

    if (manip_->isActiveLinkId(res.link_ids[0]))
    {
      Eigen::MatrixXd jac = manip_->calcJacobian(dofvals, res.link_ids[0], res.nearest_points[0]);

      const Eigen::VectorXd dist_grad = -res.normal.transpose() * jac.topRows(3);

      const Eigen::Isometry3d pose2 = manip_->calcFwdKin(dofvals + dist_grad).at(res.link_ids[0]);

      tesseract::visualization::ArrowMarker am(res.nearest_points[0], pose2 * res.nearest_points[0]);
      am.material = std::make_shared<tesseract::scene_graph::Material>("collision_error_material");
      am.material->color << 1, 1, 1, 1;
      plotter->plotMarker(am);
    }
  }

  auto margin_fn = [this](const tesseract::common::LinkId& link1, const tesseract::common::LinkId& link2) {
    return margin_data_.getCollisionMargin(link1, link2);
  };

  const tesseract::visualization::ContactResultsMarker cm(manip_->getActiveLinkIds(), dist_results_copy, margin_fn);
  plotter->plotMarker(cm);
}

////////////////////////////////////////

DiscreteCollisionEvaluator::DiscreteCollisionEvaluator(
    const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
    const std::shared_ptr<const tesseract::environment::Environment>& env,
    const trajopt_common::TrajOptCollisionConfig& collision_config,
    sco::VarVector vars0,
    sco::VarVector vars1,
    CollisionExpressionEvaluatorType type)
  : DiscreteCollisionEvaluator(manip,
                               env,
                               collision_config,
                               createOwnPool<DiscreteContactManagerPool>(manip, env, collision_config),
                               std::move(vars0),
                               std::move(vars1),
                               type)
{
}

DiscreteCollisionEvaluator::DiscreteCollisionEvaluator(
    const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
    std::shared_ptr<const tesseract::environment::Environment> env,
    const trajopt_common::TrajOptCollisionConfig& collision_config,
    DiscreteContactManagerPool::ConstPtr contact_managers,
    sco::VarVector vars0,
    sco::VarVector vars1,
    CollisionExpressionEvaluatorType type)
  : CollisionEvaluator(manip, std::move(env)), contact_managers_(std::move(contact_managers))
{
  if (contact_managers_ == nullptr)
    throw std::invalid_argument("DiscreteCollisionEvaluator, contact manager pool is null");

  collision_check_config_ = collision_config.collision_check_config;
  if (collision_check_config_.type != tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE)
    throw std::runtime_error("DiscreteCollisionEvaluator, should be configured with LVS_DISCRETE");

  vars0_ = std::move(vars0);
  vars1_ = std::move(vars1);
  evaluator_type_ = type;

  // The pool's managers are configured and have the margin buffer added; this is the margin before the buffer
  margin_data_ = contact_managers_->getCollisionMarginData();
  coeff_data_ = collision_config.collision_coeff_data;
  margin_buffer_ = collision_config.collision_margin_buffer;

  switch (evaluator_type_)
  {
    case CollisionExpressionEvaluatorType::START_FREE_END_FREE:
    {
      vars0_fixed_ = false;
      vars1_fixed_ = false;
      fn_ = std::bind(&DiscreteCollisionEvaluator::CalcDistExpressionsBothFree,
                      this,
                      std::placeholders::_1,
                      std::placeholders::_2,
                      std::placeholders::_3,
                      std::placeholders::_4);
      break;
    }
    case CollisionExpressionEvaluatorType::START_FIXED_END_FREE:
    {
      vars0_fixed_ = true;
      vars1_fixed_ = false;
      fn_ = std::bind(&DiscreteCollisionEvaluator::CalcDistExpressionsEndFree,
                      this,
                      std::placeholders::_1,
                      std::placeholders::_2,
                      std::placeholders::_3,
                      std::placeholders::_4);
      break;
    }
    case CollisionExpressionEvaluatorType::START_FREE_END_FIXED:
    {
      vars0_fixed_ = false;
      vars1_fixed_ = true;
      fn_ = std::bind(&DiscreteCollisionEvaluator::CalcDistExpressionsStartFree,
                      this,
                      std::placeholders::_1,
                      std::placeholders::_2,
                      std::placeholders::_3,
                      std::placeholders::_4);
      break;
    }
    default:
    {
      PRINT_AND_THROW("Invalid CollisionExpressionEvaluatorType for DiscreteCollisionEvaluator!");
    }
  }
}

void DiscreteCollisionEvaluator::CalcCollisions(const DblVec& x, tesseract::collision::ContactResultMap& dist_results)
{
  const Eigen::VectorXd s0 = sco::getVec(x, vars0_);
  const Eigen::VectorXd s1 = sco::getVec(x, vars1_);
  CalcCollisions(s0, s1, dist_results);
}

void DiscreteCollisionEvaluator::CalcCollisions(const Eigen::Ref<const Eigen::VectorXd>& dof_vals0,
                                                const Eigen::Ref<const Eigen::VectorXd>& dof_vals1,
                                                tesseract::collision::ContactResultMap& dist_results)
{
  tesseract::collision::DiscreteContactManager& contact_manager = contact_managers_->get();
  assert(dist_results.empty());
  // The first step is to see if the distance between two states is larger than the longest valid segment. If larger
  // the collision checking is broken up into multiple casted collision checks such that each check is less then
  // the longest valid segment length.
  const double dist = (dof_vals1 - dof_vals0).norm();

  // If not empty then there are links that are not part of the kinematics object that can move (dynamic environment)
  if (!diff_active_link_ids_.empty())
  {
    get_state_fn_(transforms_cache0_, dof_vals0);

    contact_manager.setCollisionObjectsTransform(diff_active_link_ids_, transforms_cache0_);
  }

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

  // Define Filter
  auto filter = [this](tesseract::collision::ContactResultMap::PairType& pair) {
    // Remove pairs with zero coeffs
    if (coeff_data_.hasZeroCoeff(pair.first))
    {
      pair.second.clear();
      return;
    }

    // Contains the contact distance threshold and coefficient for the given link pair
    const double margin = margin_data_.getCollisionMargin(pair.first);

    // Don't include contacts at the fixed state
    trajopt_common::removeInvalidContactResults(pair.second, margin, margin_buffer_, vars0_fixed_, vars1_fixed_);
  };

  // Perform casted collision checking for sub trajectory and store results in contacts_vector
  const tesseract::common::TrajArray::Index last_state_idx{ subtraj.rows() - 1 };
  const double dt = 1.0 / double(last_state_idx);
  /** @todo require this to be passed in to reduce memory allocations */
  tesseract::collision::ContactResultMap contacts{ dist_results };
  for (int i = 0; i < subtraj.rows(); ++i)
  {
    get_state_fn_(transforms_cache0_, subtraj.row(i));

    contact_manager.setCollisionObjectsTransform(manip_active_link_ids_, transforms_cache0_);

    contact_manager.contactTest(contacts, collision_check_config_.contact_request);

    if (!contacts.empty())
    {
      dist_results.addInterpolatedCollisionResults(
          contacts, i, last_state_idx, manip_active_link_ids_, dt, true, filter);
    }
    contacts.clear();
  }
}

void DiscreteCollisionEvaluator::CalcDistExpressions(const DblVec& x,
                                                     sco::AffExprVector& exprs,
                                                     std::vector<double>& exprs_margin,
                                                     std::vector<double>& exprs_coeff)
{
  fn_(x, exprs, exprs_margin, exprs_coeff);
}

void DiscreteCollisionEvaluator::Plot(const std::shared_ptr<tesseract::visualization::Visualization>& plotter,
                                      const DblVec& x)
{
  const ContactResultVectorConstPtr dist_vec = GetContactResultVectorCached(x);
  const ContactResultVectorWrapper& dist_results = *dist_vec;

  const Eigen::VectorXd dofvals0 = sco::getVec(x, vars0_);
  const Eigen::VectorXd dofvals1 = sco::getVec(x, vars1_);

  manip_->calcFwdKin(transforms_cache0_, dofvals0);
  manip_->calcFwdKin(transforms_cache1_, dofvals1);

  tesseract::collision::ContactResultVector dist_results_copy(dist_results.size());
  for (auto i = 0U; i < dist_results.size(); ++i)
  {
    const tesseract::collision::ContactResult& res = dist_results[i].get();
    dist_results_copy[i] = res;

    if (manip_->isActiveLinkId(res.link_ids[0]))
    {
      Eigen::MatrixXd jac = manip_->calcJacobian(dofvals0, res.link_ids[0], res.nearest_points_local[0]);

      // Eigen::MatrixXd jac_test;
      // jac_test.resize(6, manip_->numJoints());
      // tesseract::kinematics::numericalJacobian(jac_test, *manip_, dofvals0, res.link_ids[0],
      // res.nearest_points_local[0]); bool check = jac.isApprox(jac_test, 1e-3); assert(check == true);

      const Eigen::VectorXd dist_grad = -res.normal.transpose() * jac.topRows(3);

      const Eigen::Isometry3d pose2 = manip_->calcFwdKin(dofvals0 + dist_grad).at(res.link_ids[0]);

      tesseract::visualization::ArrowMarker am(res.nearest_points[0], pose2 * res.nearest_points_local[0]);
      am.material = std::make_shared<tesseract::scene_graph::Material>("collision_error_material");
      am.material->color << 1, 1, 1, 1;
      plotter->plotMarker(am);
    }

    if (manip_->isActiveLinkId(res.link_ids[1]))
    {
      // Calculate Jacobian
      Eigen::MatrixXd jac = manip_->calcJacobian(dofvals0, res.link_ids[1], res.nearest_points_local[1]);

      // Eigen::MatrixXd jac_test;
      // jac_test.resize(6, manip_->numJoints());
      // tesseract::kinematics::numericalJacobian(jac_test, *manip_, dofvals0, res.link_ids[1],
      // res.nearest_points_local[1]); bool check = jac.isApprox(jac_test, 1e-3); assert(check == true);

      const Eigen::VectorXd dist_grad = res.normal.transpose() * jac.topRows(3);

      const Eigen::Isometry3d pose2 = manip_->calcFwdKin(dofvals0 + dist_grad).at(res.link_ids[1]);

      tesseract::visualization::ArrowMarker am(res.nearest_points[1], pose2 * res.nearest_points_local[1]);
      am.material = std::make_shared<tesseract::scene_graph::Material>("collision_error_material");
      am.material->color << 1, 1, 1, 1;
      plotter->plotMarker(am);
    }
  }

  auto margin_fn = [this](const tesseract::common::LinkId& link1, const tesseract::common::LinkId& link2) {
    return margin_data_.getCollisionMargin(link1, link2);
  };

  const tesseract::visualization::ContactResultsMarker cm(manip_->getActiveLinkIds(), dist_results_copy, margin_fn);
  plotter->plotMarker(cm);
}

sco::VarVector DiscreteCollisionEvaluator::GetVars() { return trajopt_common::concat(vars0_, vars1_); }

////////////////////////////////////////

CastCollisionEvaluator::CastCollisionEvaluator(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                                               const std::shared_ptr<const tesseract::environment::Environment>& env,
                                               const trajopt_common::TrajOptCollisionConfig& collision_config,
                                               sco::VarVector vars0,
                                               sco::VarVector vars1,
                                               CollisionExpressionEvaluatorType type)
  : CastCollisionEvaluator(manip,
                           env,
                           collision_config,
                           createOwnPool<ContinuousContactManagerPool>(manip, env, collision_config),
                           std::move(vars0),
                           std::move(vars1),
                           type)
{
}

CastCollisionEvaluator::CastCollisionEvaluator(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                                               std::shared_ptr<const tesseract::environment::Environment> env,
                                               const trajopt_common::TrajOptCollisionConfig& collision_config,
                                               ContinuousContactManagerPool::ConstPtr contact_managers,
                                               sco::VarVector vars0,
                                               sco::VarVector vars1,
                                               CollisionExpressionEvaluatorType type)
  : CollisionEvaluator(manip, std::move(env)), contact_managers_(std::move(contact_managers))
{
  if (contact_managers_ == nullptr)
    throw std::invalid_argument("CastCollisionEvaluator, contact manager pool is null");

  collision_check_config_ = collision_config.collision_check_config;
  if (collision_check_config_.type != tesseract::collision::CollisionEvaluatorType::CONTINUOUS &&
      collision_check_config_.type != tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS)
  {
    throw std::runtime_error("CastCollisionEvaluator, should be configured with CONTINUOUS or LVS_CONTINUOUS");
  }

  vars0_ = std::move(vars0);
  vars1_ = std::move(vars1);
  evaluator_type_ = type;

  // The pool's managers are configured and have the margin buffer added; this is the margin before the buffer
  margin_data_ = contact_managers_->getCollisionMarginData();
  coeff_data_ = collision_config.collision_coeff_data;
  margin_buffer_ = collision_config.collision_margin_buffer;

  switch (evaluator_type_)
  {
    case CollisionExpressionEvaluatorType::START_FREE_END_FREE:
    {
      vars0_fixed_ = false;
      vars1_fixed_ = false;
      fn_ = std::bind(&CastCollisionEvaluator::CalcDistExpressionsBothFree,
                      this,
                      std::placeholders::_1,
                      std::placeholders::_2,
                      std::placeholders::_3,
                      std::placeholders::_4);
      break;
    }
    case CollisionExpressionEvaluatorType::START_FIXED_END_FREE:
    {
      vars0_fixed_ = true;
      vars1_fixed_ = false;
      fn_ = std::bind(&CastCollisionEvaluator::CalcDistExpressionsEndFree,
                      this,
                      std::placeholders::_1,
                      std::placeholders::_2,
                      std::placeholders::_3,
                      std::placeholders::_4);
      break;
    }
    case CollisionExpressionEvaluatorType::START_FREE_END_FIXED:
    {
      vars0_fixed_ = false;
      vars1_fixed_ = true;
      fn_ = std::bind(&CastCollisionEvaluator::CalcDistExpressionsStartFree,
                      this,
                      std::placeholders::_1,
                      std::placeholders::_2,
                      std::placeholders::_3,
                      std::placeholders::_4);
      break;
    }
    default:
    {
      PRINT_AND_THROW("Invalid CollisionExpressionEvaluatorType for CastCollisionEvaluator!");
    }
  }
}

void CastCollisionEvaluator::CalcCollisions(const DblVec& x, tesseract::collision::ContactResultMap& dist_results)
{
  const Eigen::VectorXd s0 = sco::getVec(x, vars0_);
  const Eigen::VectorXd s1 = sco::getVec(x, vars1_);
  CalcCollisions(s0, s1, dist_results);
}

void CastCollisionEvaluator::CalcCollisions(const Eigen::Ref<const Eigen::VectorXd>& dof_vals0,
                                            const Eigen::Ref<const Eigen::VectorXd>& dof_vals1,
                                            tesseract::collision::ContactResultMap& dist_results)
{
  tesseract::collision::ContinuousContactManager& contact_manager = contact_managers_->get();
  assert(dist_results.empty());
  // Under LVS_CONTINUOUS a segment longer than the longest valid segment length is split into casts of at most that
  // length. CONTINUOUS casts the segment once.
  const double dist = (dof_vals1 - dof_vals0).norm();

  // If not empty then there are links that are not part of the kinematics object that can move (dynamic environment)
  if (!diff_active_link_ids_.empty())
  {
    get_state_fn_(transforms_cache0_, dof_vals0);

    contact_manager.setCollisionObjectsTransform(diff_active_link_ids_, transforms_cache0_);
  }

  // Define Filter
  auto filter = [this](tesseract::collision::ContactResultMap::PairType& pair) {
    // Remove pairs with zero coeffs
    if (coeff_data_.hasZeroCoeff(pair.first))
    {
      pair.second.clear();
      return;
    }

    // Contains the contact distance threshold and coefficient for the given link pair
    const double margin = margin_data_.getCollisionMargin(pair.first);

    // Don't include contacts at the fixed state
    trajopt_common::removeInvalidContactResults(pair.second, margin, margin_buffer_, vars0_fixed_, vars1_fixed_);
  };

  if (collision_check_config_.type == tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS &&
      dist > collision_check_config_.longest_valid_segment_length)
  {
    // Calculate the number state to interpolate
    auto cnt = static_cast<long>(std::ceil(dist / collision_check_config_.longest_valid_segment_length)) + 1;

    // Create interpolated trajectory between two states that satisfies the longest valid segment length.
    tesseract::common::TrajArray subtraj(cnt, dof_vals0.size());
    for (long i = 0; i < dof_vals0.size(); ++i)
      subtraj.col(i) = Eigen::VectorXd::LinSpaced(cnt, dof_vals0(i), dof_vals1(i));

    // Perform casted collision checking for sub trajectory and store results in contacts_vector
    /** @todo require this to be passed in to reduce memory allocations */
    tesseract::collision::ContactResultMap contacts{ dist_results };
    // n sub-states give n - 1 casts, so the cast marking the segment end is one below the count.
    // The count keeps the time normalisation: cast i spans [i * dt, (i + 1) * dt].
    const tesseract::common::TrajArray::Index cast_count{ subtraj.rows() - 1 };
    const tesseract::common::TrajArray::Index last_cast_idx{ cast_count - 1 };
    const double dt = 1.0 / double(cast_count);
    for (int i = 0; i < subtraj.rows() - 1; ++i)
    {
      manip_->calcFwdKin(transforms_cache0_, subtraj.row(i));
      manip_->calcFwdKin(transforms_cache1_, subtraj.row(i + 1));

      contact_manager.setCollisionObjectsTransform(manip_active_link_ids_, transforms_cache0_, transforms_cache1_);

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
    manip_->calcFwdKin(transforms_cache0_, dof_vals0);
    manip_->calcFwdKin(transforms_cache1_, dof_vals1);

    contact_manager.setCollisionObjectsTransform(manip_active_link_ids_, transforms_cache0_, transforms_cache1_);

    contact_manager.contactTest(dist_results, collision_check_config_.contact_request);

    dist_results.filter(filter);
  }
}

void CastCollisionEvaluator::CalcDistExpressions(const DblVec& x,
                                                 sco::AffExprVector& exprs,
                                                 std::vector<double>& exprs_margin,
                                                 std::vector<double>& exprs_coeff)
{
  fn_(x, exprs, exprs_margin, exprs_coeff);
}

void CastCollisionEvaluator::Plot(const std::shared_ptr<tesseract::visualization::Visualization>& plotter,
                                  const DblVec& x)
{
  const ContactResultVectorConstPtr dist_vec = GetContactResultVectorCached(x);
  const ContactResultVectorWrapper& dist_results = *dist_vec;

  const Eigen::VectorXd dofvals = sco::getVec(x, vars0_);

  tesseract::collision::ContactResultVector dist_results_copy(dist_results.size());
  for (auto i = 0U; i < dist_results.size(); ++i)
  {
    const tesseract::collision::ContactResult& res = dist_results[i].get();
    dist_results_copy[i] = res;

    if (manip_->isActiveLinkId(res.link_ids[0]))
    {
      Eigen::MatrixXd jac = manip_->calcJacobian(dofvals, res.link_ids[0], res.nearest_points_local[0]);

      // Eigen::MatrixXd jac_test;
      // jac_test.resize(6, manip_->numJoints());
      // tesseract::kinematics::numericalJacobian(jac_test, world_to_base_, *manip_, dofvals, itA->link_name,
      // res.nearest_points_local[0]); bool check = jac.isApprox(jac_test, 1e-3); assert(check == true);

      const Eigen::VectorXd dist_grad = -res.normal.transpose() * jac.topRows(3);

      const Eigen::Isometry3d pose2 = manip_->calcFwdKin(dofvals + dist_grad).at(res.link_ids[0]);
      tesseract::visualization::ArrowMarker am(res.nearest_points[0], pose2 * res.nearest_points_local[0]);
      am.material = std::make_shared<tesseract::scene_graph::Material>("collision_error_material");
      am.material->color << 1, 1, 1, 1;
      plotter->plotMarker(am);
    }

    if (manip_->isActiveLinkId(res.link_ids[1]))
    {
      // Calculate Jacobian
      Eigen::MatrixXd jac = manip_->calcJacobian(dofvals, res.link_ids[1], res.nearest_points_local[1]);

      // Eigen::MatrixXd jac_test;
      // jac_test.resize(6, manip_->numJoints());
      // tesseract::kinematics::numericalJacobian(jac_test, world_to_base_, *manip_, dofvals, itB->link_name,
      // res.nearest_points_local[1]); bool check = jac.isApprox(jac_test, 1e-3); assert(check == true)

      const Eigen::VectorXd dist_grad = res.normal.transpose() * jac.topRows(3);
      const Eigen::Isometry3d pose2 = manip_->calcFwdKin(dofvals + dist_grad).at(res.link_ids[1]);
      tesseract::visualization::ArrowMarker am(res.nearest_points[1], pose2 * res.nearest_points_local[1]);
      am.material = std::make_shared<tesseract::scene_graph::Material>("collision_error_material");
      am.material->color << 1, 1, 1, 1;
      plotter->plotMarker(am);
    }
  }

  auto margin_fn = [this](const tesseract::common::LinkId& link1, const tesseract::common::LinkId& link2) {
    return margin_data_.getCollisionMargin(link1, link2);
  };

  const tesseract::visualization::ContactResultsMarker cm(manip_->getActiveLinkIds(), dist_results_copy, margin_fn);
  plotter->plotMarker(cm);
}

sco::VarVector CastCollisionEvaluator::GetVars() { return trajopt_common::concat(vars0_, vars1_); }

//////////////////////////////////////////

CollisionCost::CollisionCost(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                             std::shared_ptr<const tesseract::environment::Environment> env,
                             const trajopt_common::TrajOptCollisionConfig& collision_config,
                             DiscreteContactManagerPool::ConstPtr contact_managers,
                             sco::VarVector vars,
                             CollisionExpressionEvaluatorType type)
  : Cost("collision")
{
  m_calc = std::make_shared<SingleTimestepCollisionEvaluator>(
      manip, std::move(env), collision_config, std::move(contact_managers), std::move(vars), type);
}

CollisionCost::CollisionCost(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                             std::shared_ptr<const tesseract::environment::Environment> env,
                             const trajopt_common::TrajOptCollisionConfig& collision_config,
                             DiscreteContactManagerPool::ConstPtr contact_managers,
                             sco::VarVector vars0,
                             sco::VarVector vars1,
                             CollisionExpressionEvaluatorType type)
{
  name_ = "discrete_continuous_collision";
  m_calc = std::make_shared<DiscreteCollisionEvaluator>(
      manip, std::move(env), collision_config, std::move(contact_managers), std::move(vars0), std::move(vars1), type);
}

CollisionCost::CollisionCost(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                             std::shared_ptr<const tesseract::environment::Environment> env,
                             const trajopt_common::TrajOptCollisionConfig& collision_config,
                             ContinuousContactManagerPool::ConstPtr contact_managers,
                             sco::VarVector vars0,
                             sco::VarVector vars1,
                             CollisionExpressionEvaluatorType type)
{
  name_ = "cast_continuous_collision";
  m_calc = std::make_shared<CastCollisionEvaluator>(
      manip, std::move(env), collision_config, std::move(contact_managers), std::move(vars0), std::move(vars1), type);
}

CollisionCost::CollisionCost(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                             const std::shared_ptr<const tesseract::environment::Environment>& env,
                             const trajopt_common::TrajOptCollisionConfig& collision_config,
                             sco::VarVector vars,
                             CollisionExpressionEvaluatorType type)
  : Cost("collision")
{
  m_calc = std::make_shared<SingleTimestepCollisionEvaluator>(manip, env, collision_config, std::move(vars), type);
}

CollisionCost::CollisionCost(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                             const std::shared_ptr<const tesseract::environment::Environment>& env,
                             const trajopt_common::TrajOptCollisionConfig& collision_config,
                             sco::VarVector vars0,
                             sco::VarVector vars1,
                             CollisionExpressionEvaluatorType type,
                             bool discrete)
{
  if (discrete)
  {
    name_ = "discrete_continuous_collision";
    m_calc = std::make_shared<DiscreteCollisionEvaluator>(
        manip, env, collision_config, std::move(vars0), std::move(vars1), type);
  }
  else
  {
    name_ = "cast_continuous_collision";
    m_calc = std::make_shared<CastCollisionEvaluator>(
        manip, env, collision_config, std::move(vars0), std::move(vars1), type);
  }
}

sco::ConvexObjective::Ptr CollisionCost::convex(const sco::DblVec& x, sco::Model* model)
{
  auto out = std::make_shared<sco::ConvexObjective>(model);
  /** @todo might make exprs and exprs_data thread local */
  sco::AffExprVector exprs;
  std::vector<double> exprs_margin;
  std::vector<double> exprs_coeff;

  m_calc->CalcDistExpressions(x, exprs, exprs_margin, exprs_coeff);
  assert(exprs.size() == exprs_margin.size());
  assert(exprs.size() == exprs_coeff.size());

  for (std::size_t i = 0; i < exprs.size(); ++i)
  {
    const sco::AffExpr viol = sco::exprSub(sco::AffExpr(exprs_margin[i]), exprs[i]);
    out->addHinge(viol, exprs_coeff[i]);
  }
  return out;
}

double CollisionCost::value(const sco::DblVec& x)
{
  auto dist_vec = m_calc->GetContactResultVectorCached(x);
  const ContactResultVectorWrapper& dist_results = *dist_vec;

  const auto& margin_data = m_calc->getCollisionMarginData();
  const auto& coeff_data = m_calc->getCollisionCoeffData();
  tesseract::common::LinkIdPair pair;
  double out = 0;
  for (const auto& dist_result : dist_results)
  {
    const tesseract::collision::ContactResult& res = dist_result.get();
    pair.assign(res.link_ids[0], res.link_ids[1]);
    const double margin = margin_data.getCollisionMargin(pair);
    const double coeff = coeff_data.getCollisionCoeff(pair);
    // The margin_buffer is not leverage here because we want the actual error
    out += sco::pospart(margin - res.distance) * coeff;
  }
  return out;
}

void CollisionCost::Plot(const std::shared_ptr<tesseract::visualization::Visualization>& plotter, const DblVec& x)
{
  m_calc->Plot(plotter, x);
}
// ALMOST EXACTLY COPIED FROM CollisionCost

CollisionConstraint::CollisionConstraint(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                                         std::shared_ptr<const tesseract::environment::Environment> env,
                                         const trajopt_common::TrajOptCollisionConfig& collision_config,
                                         DiscreteContactManagerPool::ConstPtr contact_managers,
                                         sco::VarVector vars,
                                         CollisionExpressionEvaluatorType type)
{
  name_ = "collision";
  m_calc = std::make_shared<SingleTimestepCollisionEvaluator>(
      manip, std::move(env), collision_config, std::move(contact_managers), std::move(vars), type);
}

CollisionConstraint::CollisionConstraint(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                                         std::shared_ptr<const tesseract::environment::Environment> env,
                                         const trajopt_common::TrajOptCollisionConfig& collision_config,
                                         DiscreteContactManagerPool::ConstPtr contact_managers,
                                         sco::VarVector vars0,
                                         sco::VarVector vars1,
                                         CollisionExpressionEvaluatorType type)
{
  name_ = "discrete_continuous_collision";
  m_calc = std::make_shared<DiscreteCollisionEvaluator>(
      manip, std::move(env), collision_config, std::move(contact_managers), std::move(vars0), std::move(vars1), type);
}

CollisionConstraint::CollisionConstraint(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                                         std::shared_ptr<const tesseract::environment::Environment> env,
                                         const trajopt_common::TrajOptCollisionConfig& collision_config,
                                         ContinuousContactManagerPool::ConstPtr contact_managers,
                                         sco::VarVector vars0,
                                         sco::VarVector vars1,
                                         CollisionExpressionEvaluatorType type)
{
  name_ = "cast_continuous_collision";
  m_calc = std::make_shared<CastCollisionEvaluator>(
      manip, std::move(env), collision_config, std::move(contact_managers), std::move(vars0), std::move(vars1), type);
}

CollisionConstraint::CollisionConstraint(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                                         const std::shared_ptr<const tesseract::environment::Environment>& env,
                                         const trajopt_common::TrajOptCollisionConfig& collision_config,
                                         sco::VarVector vars,
                                         CollisionExpressionEvaluatorType type)
{
  name_ = "collision";
  m_calc = std::make_shared<SingleTimestepCollisionEvaluator>(manip, env, collision_config, std::move(vars), type);
}

CollisionConstraint::CollisionConstraint(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                                         const std::shared_ptr<const tesseract::environment::Environment>& env,
                                         const trajopt_common::TrajOptCollisionConfig& collision_config,
                                         sco::VarVector vars0,
                                         sco::VarVector vars1,
                                         CollisionExpressionEvaluatorType type,
                                         bool discrete)
{
  if (discrete)
  {
    name_ = "discrete_continuous_collision";
    m_calc = std::make_shared<DiscreteCollisionEvaluator>(
        manip, env, collision_config, std::move(vars0), std::move(vars1), type);
  }
  else
  {
    name_ = "cast_continuous_collision";
    m_calc = std::make_shared<CastCollisionEvaluator>(
        manip, env, collision_config, std::move(vars0), std::move(vars1), type);
  }
}

sco::ConvexConstraints::Ptr CollisionConstraint::convex(const sco::DblVec& x, sco::Model* model)
{
  auto out = std::make_shared<sco::ConvexConstraints>(model);
  /** @todo Try using thread_local */
  sco::AffExprVector exprs;
  std::vector<double> exprs_margin;
  std::vector<double> exprs_coeff;

  m_calc->CalcDistExpressions(x, exprs, exprs_margin, exprs_coeff);
  assert(exprs.size() == exprs_margin.size());
  assert(exprs.size() == exprs_coeff.size());

  for (std::size_t i = 0; i < exprs.size(); ++i)
  {
    const sco::AffExpr viol = sco::exprSub(sco::AffExpr(exprs_margin[i]), exprs[i]);
    out->addIneqCnt(sco::exprMult(viol, exprs_coeff[i]));
  }
  return out;
}

DblVec CollisionConstraint::value(const sco::DblVec& x)
{
  auto dist_vec = m_calc->GetContactResultVectorCached(x);
  const ContactResultVectorWrapper& dist_results = *dist_vec;

  const auto& margin_data = m_calc->getCollisionMarginData();
  const auto& coeff_data = m_calc->getCollisionCoeffData();
  tesseract::common::LinkIdPair pair;
  DblVec out(dist_results.size());
  for (std::size_t i = 0; i < dist_results.size(); ++i)
  {
    const tesseract::collision::ContactResult& res = dist_results[i].get();
    pair.assign(res.link_ids[0], res.link_ids[1]);
    const double margin = margin_data.getCollisionMargin(pair);
    const double coeff = coeff_data.getCollisionCoeff(pair);
    // The margin_buffer is not leverage here because we want the actual error
    out[i] = sco::pospart(margin - res.distance) * coeff;
  }
  return out;
}
}  // namespace trajopt
