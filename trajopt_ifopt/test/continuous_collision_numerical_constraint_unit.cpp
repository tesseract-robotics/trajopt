#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Core>
#include <array>
#include <filesystem>
#include <memory>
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
#include <trajopt_ifopt/constraints/collision/continuous_collision_evaluators.h>
#include <trajopt_ifopt/constraints/collision/continuous_collision_numerical_constraint.h>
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
 * from test_sphere_link3 at x = 0, the middle of the segment, and stays more than MARGIN + MARGIN_BUFFER from the
 * other two test spheres.
 */
constexpr double CAST_Y{ 1.85 };

/** @brief The cast's x start and end (m); its contact lies at the middle, x = 0 */
constexpr double CAST_X0{ -1.0 };
constexpr double CAST_X1{ 1.0 };

/** @brief Central-difference step (m) of the reference Jacobian */
constexpr double CENTRAL_DIFF_STEP{ 1e-5 };

/**
 * @brief Tolerance between the constraint's Jacobian and the reference.
 *
 * The constraint takes forward differences with a 1e-8 step of Bullet's cast distance, so it carries more noise
 * than the central differences; 1e-3 is still three orders below the magnitude of the y entries (0.5).
 */
constexpr double JACOBIAN_TOL{ 1e-3 };
}  // namespace

class ContinuousCollisionNumericalConstraintUnit : public testing::Test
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
 * @brief Each block of the Jacobian is the derivative of the row's value with respect to its own endpoint.
 *
 * The cast's only contact lies strictly inside the segment, so the value depends on both endpoints, and a block
 * evaluated at a wrong pair of states does not find the contact.
 */
TEST_F(ContinuousCollisionNumericalConstraintUnit, JacobianMatchesCentralDifferences)  // NOLINT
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
  config.collision_check_config.type = CollisionEvaluatorType::CONTINUOUS;
  config.collision_margin_buffer = MARGIN_BUFFER;
  auto evaluator = std::make_shared<LVSContinuousCollisionEvaluator>(manip, env, config);

  const std::array<std::shared_ptr<const Var>, 2> position_vars{ var0, var1 };
  auto constraint = std::make_shared<ContinuousCollisionNumericalConstraint>(evaluator, position_vars, false, false, 1);
  constraint->linkWithVariables(variables);
  constraint->update();

  // The contact is inside the margin, so the row holds its error, not the no-contact value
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
