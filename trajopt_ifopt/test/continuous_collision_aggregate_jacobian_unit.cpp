#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>
TRAJOPT_IGNORE_WARNINGS_POP

#include <tesseract/common/logging.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/common/types.h>
#include <tesseract/collision/types.h>
#include <tesseract/environment/environment.h>
#include <tesseract/kinematics/joint_group.h>

#include <trajopt_common/collision_types.h>
#include <trajopt_ifopt/constraints/collision/continuous_collision_constraint.h>
#include <trajopt_ifopt/constraints/collision/continuous_collision_evaluators.h>
#include <trajopt_ifopt/utils/ifopt_utils.h>
#include <trajopt_ifopt/variable_sets/node.h>
#include <trajopt_ifopt/variable_sets/nodes_variables.h>
#include <trajopt_ifopt/variable_sets/var.h>

using namespace trajopt_ifopt;
using namespace tesseract::collision;
using namespace tesseract::environment;

namespace
{
/** @brief Central-difference step (m) of the reference Jacobian */
constexpr double CENTRAL_DIFF_STEP{ 1e-5 };

/**
 * @brief Tolerance between the constraint's Jacobian and the reference.
 *
 * The row value is a smooth function of the joint values at both setups (a log-sum-exp of distances that Bullet's
 * casts compute exactly for spheres and boxes), so the central differences carry an O(step^2) truncation error.
 * The value's second derivative is of order 1 / t, with the temperature t at least 0.05 m here, giving a truncation
 * error of order 1e-9. 1e-4 leaves room for round-off and is three orders below the Jacobian's entries (about 0.1 to
 * 0.5).
 */
constexpr double JACOBIAN_TOL{ 1e-4 };

/** @brief Tolerance (m) on the bound max <= value <= max + t log(n); the value is computed in double precision */
constexpr double BOUND_TOL{ 1e-12 };

/**
 * @brief The row values' Jacobian by central differences of getValues() over all variables
 */
Eigen::MatrixXd centralDifferences(const std::shared_ptr<NodesVariables>& variables,
                                   const std::shared_ptr<ContinuousCollisionConstraint>& constraint)
{
  const Eigen::VectorXd x = variables->getValues();
  Eigen::MatrixXd reference(constraint->getRows(), variables->getRows());
  for (Eigen::Index i = 0; i < x.size(); ++i)
  {
    Eigen::VectorXd x_plus = x;
    x_plus(i) += CENTRAL_DIFF_STEP;
    variables->setVariables(x_plus);
    constraint->update();
    const Eigen::VectorXd g_plus = constraint->getValues();

    Eigen::VectorXd x_minus = x;
    x_minus(i) -= CENTRAL_DIFF_STEP;
    variables->setVariables(x_minus);
    constraint->update();
    const Eigen::VectorXd g_minus = constraint->getValues();

    reference.col(i) = (g_plus - g_minus) / (2.0 * CENTRAL_DIFF_STEP);
  }
  variables->setVariables(x);
  constraint->update();
  return reference;
}

/**
 * @brief Checks max <= value <= max + t log(n) for the row of a single results set
 */
void expectConservativeBound(double value, double max_error, std::size_t num_contacts, double temperature)
{
  EXPECT_GE(value, max_error - BOUND_TOL);
  EXPECT_LE(value, max_error + (temperature * std::log(static_cast<double>(num_contacts))) + BOUND_TOL);
}

/**
 * @brief Checks the Jacobian's columns of the free variables against the reference
 */
void expectJacobianMatches(const Eigen::MatrixXd& jac,
                           const Eigen::MatrixXd& reference,
                           const std::vector<std::shared_ptr<const Var>>& free_vars)
{
  for (const auto& var : free_vars)
  {
    SCOPED_TRACE("variable at index " + std::to_string(var->getIndex()));
    const Eigen::Index col = var->getIndex();
    const Eigen::Index n_dof = var->size();
    EXPECT_LT((jac.middleCols(col, n_dof) - reference.middleCols(col, n_dof)).cwiseAbs().maxCoeff(), JACOBIAN_TOL)
        << "jacobian:\n"
        << jac.middleCols(col, n_dof) << "\nreference:\n"
        << reference.middleCols(col, n_dof);
  }
}

std::shared_ptr<Environment> makeEnvironment(const std::string& robot)
{
  auto env = std::make_shared<Environment>();
  const std::filesystem::path urdf_file(std::string(TRAJOPT_DATA_DIR) + "/" + robot + ".urdf");
  const std::filesystem::path srdf_file(std::string(TRAJOPT_DATA_DIR) + "/" + robot + ".srdf");
  const tesseract::common::ResourceLocator::Ptr locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
  if (!env->init(urdf_file, srdf_file, locator))
    return nullptr;
  return env;
}
}  // namespace

class ContinuousCollisionAggregateJacobianUnit : public testing::Test
{
public:
  void SetUp() override { tesseract::common::getLogger()->set_level(spdlog::level::err); }
};

/**
 * @brief A row's Jacobian is the derivative of its value, the smooth max of its set's contact errors.
 *
 * The row's set holds several contacts with distinct positive errors and distinct gradients.
 */
TEST_F(ContinuousCollisionAggregateJacobianUnit, MultiContactJacobianMatchesCentralDifferences)  // NOLINT
{
  /** @brief Collision margin (m) */
  constexpr double margin{ 0.2 };

  /** @brief Collision margin buffer (m) */
  constexpr double margin_buffer{ 0.05 };

  /**
   * @brief The spherebot's y position (m) along the cast.
   *
   * The robot and test_sphere_link3 (at y = 0.75 m) are spheres of radius 0.5 m, so the cast along x passes 0.1 m
   * from test_sphere_link3 at x = 0 and stays more than margin + margin_buffer from the other two test spheres.
   */
  constexpr double cast_y{ 1.85 };

  /** @brief The cast's x start and end (m); asymmetric about x = 0 so no two sub-casts end equally close to it */
  constexpr double cast_x0{ -1.0 };
  constexpr double cast_x1{ 1.3 };

  /**
   * @brief Longest valid segment length (m) of the LVS cast.
   *
   * The 2.3 m cast is split into 4 sub-casts of 0.575 m, with boundaries at x = -0.425, 0.15 and 0.725 m. Three of
   * them come within the margin of test_sphere_link3, each giving one contact of the same shape pair: errors 0.1 m
   * (at x = 0), 0.090 m (at x = 0.15) and 0.021 m (at x = -0.425), with normals that differ in their x component.
   * 2.3 / 0.6 is far from an integer, so the central-difference steps keep the same split.
   */
  constexpr double longest_valid_segment_length{ 0.6 };

  /** @brief Number of contacts of the shape pair with a positive error the setup above produces */
  constexpr std::size_t expected_positive_contacts{ 3 };

  auto env = makeEnvironment("spherebot");
  ASSERT_NE(env, nullptr);
  const auto manip = env->getJointGroup("manipulator");
  const std::vector<std::string> joint_names = tesseract::common::toNames(manip->getJointIds());
  const std::vector<Bounds> bounds = toBounds(manip->getLimits().joint_limits);

  std::vector<std::unique_ptr<Node>> nodes;
  nodes.push_back(std::make_unique<Node>("Joint_Position_0"));
  auto var0 = nodes.back()->addVar("position", joint_names, Eigen::Vector2d(cast_x0, cast_y), bounds);
  nodes.push_back(std::make_unique<Node>("Joint_Position_1"));
  auto var1 = nodes.back()->addVar("position", joint_names, Eigen::Vector2d(cast_x1, cast_y), bounds);
  auto variables = std::make_shared<NodesVariables>("joint_trajectory", std::move(nodes));

  trajopt_common::TrajOptCollisionConfig config(margin, 1);
  config.collision_check_config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
  config.collision_check_config.longest_valid_segment_length = longest_valid_segment_length;
  config.collision_margin_buffer = margin_buffer;
  auto evaluator = std::make_shared<LVSContinuousCollisionEvaluator>(manip, env, config);

  const std::array<std::shared_ptr<const Var>, 2> position_vars{ var0, var1 };
  auto constraint = std::make_shared<ContinuousCollisionConstraint>(evaluator, position_vars, false, false, 1);
  constraint->linkWithVariables(variables);
  constraint->update();

  // The setup puts several contacts with distinct positive errors into the row's set
  trajopt_common::CollisionCacheData data;
  evaluator->calcCollisionData(data, var0->value(), var1->value(), false, false, 1);
  ASSERT_EQ(data.gradient_results_sets.size(), 1);
  const trajopt_common::GradientResultsSet& set = data.gradient_results_sets.front();
  std::set<double> positive_errors;
  for (const auto& r : set.results)
  {
    if (r.error > 0)
      positive_errors.insert(r.error);
  }
  ASSERT_EQ(positive_errors.size(), expected_positive_contacts);

  const double value = constraint->getValues()(0);
  expectConservativeBound(value, set.getMaxError(), set.results.size(), evaluator->getSmoothMaxTemperature());

  const Eigen::MatrixXd jac = constraint->getJacobian().toDense();
  const Eigen::MatrixXd reference = centralDifferences(variables, constraint);
  expectJacobianMatches(jac, reference, { var0, var1 });
}

/**
 * @brief At a tie between two contacts with different gradients the row's value is still differentiable, and its
 * Jacobian is the derivative.
 *
 * A box moving diagonally past the corner of a static box: at the sub-cast where the corners pass, the contact on
 * the static box's -x face and the one on its +y face have the same error. The max of the two has a kink there, and
 * the gradient of either contact alone is not a derivative; the smooth max blends both.
 */
TEST_F(ContinuousCollisionAggregateJacobianUnit, TieJacobianMatchesCentralDifferences)  // NOLINT
{
  /** @brief Collision margin (m) */
  constexpr double margin{ 0.02 };

  /** @brief Collision margin buffer (m) */
  constexpr double margin_buffer{ 0.5 };

  /** @brief Longest valid segment length (m) of the LVS cast */
  constexpr double longest_valid_segment_length{ 0.05 };

  /**
   * @brief The fixed start and free end (m) of the cast.
   *
   * The boxbot (a 1 m cube) moves along the diagonal y = x + 1.9 m past the static 1 m cube at the origin. By
   * symmetry about the line y = -x, the contacts on the static cube's -x and +y faces at the middle sub-cast have the
   * same error, 0.07 m.
   */
  const Eigen::Vector2d start(-1.9, 0.0);
  const Eigen::Vector2d end(0.0, 1.9);

  /** @brief Tolerance (m) for two contact errors to count as tied; the setup's symmetry makes them equal */
  constexpr double tie_tol{ 1e-9 };

  auto env = makeEnvironment("boxbot");
  ASSERT_NE(env, nullptr);
  const auto manip = env->getJointGroup("manipulator");
  const std::vector<std::string> joint_names = tesseract::common::toNames(manip->getJointIds());
  const std::vector<Bounds> bounds = toBounds(manip->getLimits().joint_limits);

  std::vector<std::unique_ptr<Node>> nodes;
  nodes.push_back(std::make_unique<Node>("Joint_Position_0"));
  auto var0 = nodes.back()->addVar("position", joint_names, start, bounds);
  nodes.push_back(std::make_unique<Node>("Joint_Position_1"));
  auto var1 = nodes.back()->addVar("position", joint_names, end, bounds);
  auto variables = std::make_shared<NodesVariables>("joint_trajectory", std::move(nodes));

  trajopt_common::TrajOptCollisionConfig config(margin, 1);
  config.collision_check_config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
  config.collision_check_config.longest_valid_segment_length = longest_valid_segment_length;
  config.collision_margin_buffer = margin_buffer;
  auto evaluator = std::make_shared<LVSContinuousCollisionEvaluator>(manip, env, config);

  const std::array<std::shared_ptr<const Var>, 2> position_vars{ var0, var1 };
  auto constraint = std::make_shared<ContinuousCollisionConstraint>(evaluator, position_vars, true, false, 1);
  constraint->linkWithVariables(variables);
  constraint->update();

  // The setup's two largest errors are tied and their gradients with respect to the free end differ
  trajopt_common::CollisionCacheData data;
  evaluator->calcCollisionData(data, var0->value(), var1->value(), true, false, 1);
  ASSERT_EQ(data.gradient_results_sets.size(), 1);
  const trajopt_common::GradientResultsSet& set = data.gradient_results_sets.front();
  ASSERT_GE(set.results.size(), 2);
  std::vector<const trajopt_common::GradientResults*> sorted;
  sorted.reserve(set.results.size());
  for (const auto& r : set.results)
    sorted.push_back(&r);
  std::sort(sorted.begin(), sorted.end(), [](const auto* a, const auto* b) { return a->error > b->error; });
  ASSERT_NEAR(sorted[0]->error, sorted[1]->error, tie_tol);
  ASSERT_EQ(sorted[0]->error, set.getMaxErrorT1());
  auto free_end_gradient = [n_dof = var1->size()](const trajopt_common::GradientResults& r) {
    Eigen::VectorXd g = Eigen::VectorXd::Zero(n_dof);
    for (const auto& lg : r.cc_gradients)
    {
      if (lg.has_gradient)
        g += lg.scale * lg.gradient;
    }
    return g;
  };
  ASSERT_GT((free_end_gradient(*sorted[0]) - free_end_gradient(*sorted[1])).norm(), JACOBIAN_TOL);

  const double value = constraint->getValues()(0);
  expectConservativeBound(value, set.getMaxErrorT1(), set.results.size(), evaluator->getSmoothMaxTemperature());

  const Eigen::MatrixXd jac = constraint->getJacobian().toDense();
  const Eigen::MatrixXd reference = centralDifferences(variables, constraint);
  expectJacobianMatches(jac, reference, { var1 });
}

/**
 * @brief The smooth max temperature defaults to the longest valid segment length, can be set, and must be positive
 */
TEST_F(ContinuousCollisionAggregateJacobianUnit, SmoothMaxTemperature)  // NOLINT
{
  /** @brief Longest valid segment length (m) */
  constexpr double longest_valid_segment_length{ 0.04 };

  /** @brief An explicit temperature (m), different from the longest valid segment length */
  constexpr double temperature{ 0.003 };

  auto env = makeEnvironment("spherebot");
  ASSERT_NE(env, nullptr);
  const auto manip = env->getJointGroup("manipulator");

  trajopt_common::TrajOptCollisionConfig config(0.1, 1);
  config.collision_check_config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
  config.collision_check_config.longest_valid_segment_length = longest_valid_segment_length;
  EXPECT_EQ(LVSContinuousCollisionEvaluator(manip, env, config).getSmoothMaxTemperature(),
            longest_valid_segment_length);

  config.smooth_max_temperature = temperature;
  EXPECT_EQ(LVSContinuousCollisionEvaluator(manip, env, config).getSmoothMaxTemperature(), temperature);

  config.smooth_max_temperature = 0.0;
  EXPECT_ANY_THROW(LVSContinuousCollisionEvaluator(manip, env, config));  // NOLINT

  config.collision_check_config.type = CollisionEvaluatorType::LVS_DISCRETE;
  config.smooth_max_temperature.reset();
  EXPECT_EQ(LVSDiscreteCollisionEvaluator(manip, env, config).getSmoothMaxTemperature(), longest_valid_segment_length);

  config.smooth_max_temperature = -temperature;
  EXPECT_ANY_THROW(LVSDiscreteCollisionEvaluator(manip, env, config));  // NOLINT
}

namespace
{
/** @brief An evaluator written without the smooth max temperature, as a subclass outside this package may be */
class EvaluatorWithoutConfig : public ContinuousCollisionEvaluator
{
public:
  void calcCollisionData(trajopt_common::CollisionCacheData& /*collision_data*/,
                         const Eigen::Ref<const Eigen::VectorXd>& /*dof_vals0*/,
                         const Eigen::Ref<const Eigen::VectorXd>& /*dof_vals1*/,
                         bool /*vars0_fixed*/,
                         bool /*vars1_fixed*/,
                         std::size_t /*max_allowed*/) override
  {
  }
  double getCollisionMarginBuffer() const override { return 0; }
  const tesseract::common::CollisionMarginData& getCollisionMarginData() const override { return margin_data_; }
  const trajopt_common::CollisionCoeffData& getCollisionCoeffData() const override { return coeff_data_; }
  const tesseract::kinematics::JointGroup& getJointGroup() const override
  {
    throw std::runtime_error("EvaluatorWithoutConfig has no joint group");
  }

private:
  tesseract::common::CollisionMarginData margin_data_;
  trajopt_common::CollisionCoeffData coeff_data_;
};
}  // namespace

/**
 * @brief An evaluator constructed without a config has the temperature of a default config
 */
TEST_F(ContinuousCollisionAggregateJacobianUnit, SmoothMaxTemperatureWithoutConfig)  // NOLINT
{
  const EvaluatorWithoutConfig evaluator;
  EXPECT_EQ(evaluator.getSmoothMaxTemperature(), trajopt_common::TrajOptCollisionConfig().getSmoothMaxTemperature());
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
