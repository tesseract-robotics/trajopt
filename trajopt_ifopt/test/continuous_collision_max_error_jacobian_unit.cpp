#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Core>
#include <array>
#include <filesystem>
#include <memory>
#include <set>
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
/** @brief Collision margin (m) */
constexpr double MARGIN{ 0.2 };

/** @brief Collision margin buffer (m) */
constexpr double MARGIN_BUFFER{ 0.05 };

/**
 * @brief The spherebot's y position (m) along the cast.
 *
 * The robot and test_sphere_link3 (at y = 0.75 m) are spheres of radius 0.5 m, so the cast along x passes 0.1 m
 * from test_sphere_link3 at x = 0 and stays more than MARGIN + MARGIN_BUFFER from the other two test spheres.
 */
constexpr double CAST_Y{ 1.85 };

/** @brief The cast's x start and end (m); asymmetric about x = 0 so no two sub-casts end equally close to it */
constexpr double CAST_X0{ -1.0 };
constexpr double CAST_X1{ 1.3 };

/**
 * @brief Longest valid segment length (m) of the LVS cast.
 *
 * The 2.3 m cast is split into 4 sub-casts of 0.575 m, with boundaries at x = -0.425, 0.15 and 0.725 m. Three of
 * them come within the margin of test_sphere_link3, each giving one contact of the same shape pair: errors 0.1 m
 * (at x = 0), 0.090 m (at x = 0.15) and 0.021 m (at x = -0.425), with normals that differ in their x component.
 * 2.3 / 0.6 is far from an integer, so the central-difference steps keep the same split.
 */
constexpr double LONGEST_VALID_SEGMENT_LENGTH{ 0.6 };

/** @brief Number of contacts of the shape pair with a positive error the setup above produces */
constexpr std::size_t EXPECTED_POSITIVE_CONTACTS{ 3 };

/** @brief Central-difference step (m) of the reference Jacobian */
constexpr double CENTRAL_DIFF_STEP{ 1e-5 };

/**
 * @brief Tolerance between the constraint's Jacobian and the reference.
 *
 * Bullet's sphere-sphere cast distance is exact to round-off and the value is smooth at the setup (the maximum is
 * unique), so the central differences carry an O(step^2) truncation error, well below 1e-6. 1e-4 leaves room for
 * the cast's round-off and is three orders below the y entries (about 0.5).
 */
constexpr double JACOBIAN_TOL{ 1e-4 };
}  // namespace

class ContinuousCollisionMaxErrorJacobianUnit : public testing::Test
{
public:
  Environment::Ptr env = std::make_shared<Environment>();

  void SetUp() override
  {
    const std::filesystem::path urdf_file(std::string(TRAJOPT_DATA_DIR) + "/spherebot.urdf");
    const std::filesystem::path srdf_file(std::string(TRAJOPT_DATA_DIR) + "/spherebot.srdf");

    const tesseract::common::ResourceLocator::Ptr locator =
        std::make_shared<tesseract::common::GeneralResourceLocator>();
    ASSERT_TRUE(env->init(urdf_file, srdf_file, locator));

    tesseract::common::getLogger()->set_level(spdlog::level::err);
  }
};

/**
 * @brief A row's Jacobian is the derivative of its value, the largest error among its set's contacts.
 *
 * The row's set holds several contacts with distinct positive errors and distinct gradients, so an average of their
 * gradients is not the derivative of the maximum.
 */
TEST_F(ContinuousCollisionMaxErrorJacobianUnit, JacobianMatchesCentralDifferences)  // NOLINT
{
  const auto manip = env->getJointGroup("manipulator");
  const std::vector<std::string> joint_names = tesseract::common::toNames(manip->getJointIds());
  const std::vector<Bounds> bounds = toBounds(manip->getLimits().joint_limits);

  std::vector<std::unique_ptr<Node>> nodes;
  nodes.push_back(std::make_unique<Node>("Joint_Position_0"));
  auto var0 = nodes.back()->addVar("position", joint_names, Eigen::Vector2d(CAST_X0, CAST_Y), bounds);
  nodes.push_back(std::make_unique<Node>("Joint_Position_1"));
  auto var1 = nodes.back()->addVar("position", joint_names, Eigen::Vector2d(CAST_X1, CAST_Y), bounds);
  auto variables = std::make_shared<NodesVariables>("joint_trajectory", std::move(nodes));

  trajopt_common::TrajOptCollisionConfig config(MARGIN, 1);
  config.collision_check_config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
  config.collision_check_config.longest_valid_segment_length = LONGEST_VALID_SEGMENT_LENGTH;
  config.collision_margin_buffer = MARGIN_BUFFER;
  auto evaluator = std::make_shared<LVSContinuousCollisionEvaluator>(manip, env, config);

  const std::array<std::shared_ptr<const Var>, 2> position_vars{ var0, var1 };
  auto constraint = std::make_shared<ContinuousCollisionConstraint>(evaluator, position_vars, false, false, 1);
  constraint->linkWithVariables(variables);
  constraint->update();

  // The setup puts several contacts with distinct positive errors into the row's set
  {
    trajopt_common::CollisionCacheData data;
    evaluator->calcCollisionData(data, var0->value(), var1->value(), false, false, 1);
    ASSERT_EQ(data.gradient_results_sets.size(), 1);
    std::set<double> positive_errors;
    for (const auto& r : data.gradient_results_sets.front().results)
    {
      if (r.error > 0)
        positive_errors.insert(r.error);
    }
    ASSERT_EQ(positive_errors.size(), EXPECTED_POSITIVE_CONTACTS);
  }

  ASSERT_GT(constraint->getValues()(0), 0.0);

  const Eigen::MatrixXd jac = constraint->getJacobian().toDense();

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

  for (Eigen::Index p = 0; p < 2; ++p)
  {
    SCOPED_TRACE("endpoint " + std::to_string(p));
    const Eigen::Index col = position_vars[static_cast<std::size_t>(p)]->getIndex();
    const Eigen::Index n_dof = position_vars[static_cast<std::size_t>(p)]->size();
    EXPECT_LT((jac.middleCols(col, n_dof) - reference.middleCols(col, n_dof)).cwiseAbs().maxCoeff(), JACOBIAN_TOL)
        << "jacobian:\n"
        << jac.middleCols(col, n_dof) << "\nreference:\n"
        << reference.middleCols(col, n_dof);
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
