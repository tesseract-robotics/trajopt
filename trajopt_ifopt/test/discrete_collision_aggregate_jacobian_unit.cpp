#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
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
#include <tesseract/environment/commands/add_link_command.h>
#include <tesseract/geometry/impl/box.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/scene_graph/joint.h>
#include <tesseract/scene_graph/link.h>

#include <trajopt_common/collision_types.h>
#include <trajopt_ifopt/constraints/collision/discrete_collision_constraint.h>
#include <trajopt_ifopt/constraints/collision/discrete_collision_evaluators.h>
#include <trajopt_ifopt/utils/ifopt_utils.h>
#include <trajopt_ifopt/variable_sets/node.h>
#include <trajopt_ifopt/variable_sets/nodes_variables.h>
#include <trajopt_ifopt/variable_sets/var.h>

using namespace trajopt_ifopt;
using namespace tesseract::collision;
using namespace tesseract::environment;
using namespace tesseract::scene_graph;

namespace
{
/**
 * @brief Collision margin (m).
 *
 * FCL's discrete manager runs its single-contact distance test whenever the margin plus buffer is positive, and its
 * collision test, which reports several contacts per shape pair, only when both are zero.
 */
constexpr double MARGIN{ 0.0 };

/** @brief Collision margin buffer (m); zero for the reason given at MARGIN */
constexpr double MARGIN_BUFFER{ 0.0 };

/** @brief Height (m) of the tilt joint, which hangs from the spherebot, far below the spherebot's spheres */
constexpr double TILT_JOINT_Z{ -1.5 };

/** @brief Side length (m) of the cube centred on the tilt joint */
constexpr double TILT_BOX_SIDE{ 0.2 };

/** @brief Ratio of the tilt axis' y to x component; skews the axis so the cube's bottom corners sit at distinct heights
 */
constexpr double TILT_AXIS_SKEW{ 0.4 };

/**
 * @brief Tilt joint angle (rad) of the setup.
 *
 * Tilts the cube's bottom face so its corners sit at z = -1.6238, -1.6091, -1.5869 and -1.5722 m.
 */
constexpr double TILT_ANGLE{ 0.2 };

/** @brief Horizontal side length (m) of the slab under the cube; wide enough to hold the cube's whole bottom face */
constexpr double SLAB_SIDE{ 2.0 };

/** @brief Thickness (m) of the slab */
constexpr double SLAB_THICKNESS{ 0.2 };

/**
 * @brief Height (m) of the slab's top face.
 *
 * Three of the cube's bottom corners are below it, at penetration depths 0.044, 0.029 and 0.007 m. FCL's box-box
 * test reports each penetrating corner as a contact of the same shape pair, so the row's set holds three contacts
 * with distinct errors. All share the slab's normal, but the corners lie at different distances from the tilt axis,
 * so their gradients with respect to the tilt angle differ.
 */
constexpr double SLAB_TOP_Z{ -1.58 };

/** @brief Number of contacts of the shape pair with a positive error the setup above produces */
constexpr std::size_t EXPECTED_POSITIVE_CONTACTS{ 3 };

/** @brief Central-difference step (rad) of the reference Jacobian */
constexpr double CENTRAL_DIFF_STEP{ 1e-5 };

/**
 * @brief Tolerance between the constraint's Jacobian and the reference.
 *
 * The corners' depths are smooth functions of the tilt angle, and so is their smooth max, whose second derivative is
 * of order 1 / t with the default temperature t of 0.005 m. The central differences carry an O(step^2) truncation
 * error of order 1e-8. 1e-4 leaves room for round-off and is three orders below the derivative (about 0.1).
 */
constexpr double JACOBIAN_TOL{ 1e-4 };

/** @brief Tolerance (m) on the bound max <= value <= max + t log(n); the value is computed in double precision */
constexpr double BOUND_TOL{ 1e-12 };
}  // namespace

class DiscreteCollisionAggregateJacobianUnit : public testing::Test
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

    auto tilt_box = std::make_shared<tesseract::geometry::Box>(TILT_BOX_SIDE, TILT_BOX_SIDE, TILT_BOX_SIDE);
    auto tilt_collision = std::make_shared<Collision>();
    tilt_collision->geometry = tilt_box;
    Link tilt_link("tilt_box_link");
    tilt_link.collision.push_back(tilt_collision);

    Joint tilt_joint("tilt_joint");
    tilt_joint.type = JointType::REVOLUTE;
    tilt_joint.parent_link_id = "spherebot_link";
    tilt_joint.child_link_id = "tilt_box_link";
    tilt_joint.parent_to_joint_origin_transform.translation() = Eigen::Vector3d(0, 0, TILT_JOINT_Z);
    tilt_joint.axis = Eigen::Vector3d(1, TILT_AXIS_SKEW, 0).normalized();
    tilt_joint.limits = std::make_shared<JointLimits>(-1.0, 1.0, 0, 2.0, 0, 0);
    ASSERT_TRUE(env->applyCommand(std::make_shared<AddLinkCommand>(tilt_link, tilt_joint)));

    auto slab = std::make_shared<tesseract::geometry::Box>(SLAB_SIDE, SLAB_SIDE, SLAB_THICKNESS);
    auto slab_collision = std::make_shared<Collision>();
    slab_collision->geometry = slab;
    Link slab_link("slab_link");
    slab_link.collision.push_back(slab_collision);

    Joint slab_joint("slab_joint");
    slab_joint.type = JointType::FIXED;
    slab_joint.parent_link_id = "base_link";
    slab_joint.child_link_id = "slab_link";
    slab_joint.parent_to_joint_origin_transform.translation() =
        Eigen::Vector3d(0, 0, SLAB_TOP_Z - (SLAB_THICKNESS / 2.0));
    ASSERT_TRUE(env->applyCommand(std::make_shared<AddLinkCommand>(slab_link, slab_joint)));

    // FCL's box-box collision test reports up to four contacts per shape pair; Bullet reports one
    ASSERT_TRUE(env->setActiveDiscreteContactManager("FCLDiscreteBVHManager"));
  }
};

/**
 * @brief A row's Jacobian is the derivative of its value, the smooth max of its set's contact errors.
 *
 * The row's set holds several contacts with distinct positive errors and distinct gradients.
 */
TEST_F(DiscreteCollisionAggregateJacobianUnit, JacobianMatchesCentralDifferences)  // NOLINT
{
  const auto manip = env->getJointGroup("tilt", { tesseract::common::JointId("tilt_joint") });
  const std::vector<std::string> joint_names = tesseract::common::toNames(manip->getJointIds());
  const std::vector<Bounds> bounds = toBounds(manip->getLimits().joint_limits);

  std::vector<std::unique_ptr<Node>> nodes;
  nodes.push_back(std::make_unique<Node>("Joint_Position_0"));
  auto var = nodes.back()->addVar("position", joint_names, Eigen::VectorXd::Constant(1, TILT_ANGLE), bounds);
  auto variables = std::make_shared<NodesVariables>("joint_trajectory", std::move(nodes));

  trajopt_common::TrajOptCollisionConfig config(MARGIN, 1);
  config.collision_margin_buffer = MARGIN_BUFFER;
  auto evaluator = std::make_shared<SingleTimestepCollisionEvaluator>(manip, env, config);

  auto constraint = std::make_shared<DiscreteCollisionConstraint>(evaluator, var, 1);
  constraint->linkWithVariables(variables);
  constraint->update();

  // The setup puts several contacts with distinct positive errors into the row's set
  trajopt_common::CollisionCacheData data;
  evaluator->calcCollisions(data, var->value(), 1);
  ASSERT_EQ(data.gradient_results_sets.size(), 1);
  const trajopt_common::GradientResultsSet& set = data.gradient_results_sets.front();
  std::set<double> positive_errors;
  for (const auto& r : set.results)
  {
    if (r.error > 0)
      positive_errors.insert(r.error);
  }
  ASSERT_EQ(positive_errors.size(), EXPECTED_POSITIVE_CONTACTS);

  // The value is conservative: max <= value <= max + t log(n)
  const double value = constraint->getValues()(0);
  const double max_error = set.getMaxErrorT0();
  const double temperature = evaluator->getSmoothMaxTemperature();
  ASSERT_GT(max_error, 0.0);
  EXPECT_GE(value, max_error - BOUND_TOL);
  EXPECT_LE(value, max_error + (temperature * std::log(static_cast<double>(set.results.size()))) + BOUND_TOL);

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

  EXPECT_LT((jac - reference).cwiseAbs().maxCoeff(), JACOBIAN_TOL) << "jacobian:\n"
                                                                   << jac << "\nreference:\n"
                                                                   << reference;
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
