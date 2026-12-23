#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
TRAJOPT_IGNORE_WARNINGS_POP

#include <tesseract/common/logging.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/common/types.h>
#include <tesseract/environment/environment.h>
#include <tesseract/kinematics/joint_group.h>

#include <trajopt_common/collision_types.h>
#include <trajopt_ifopt/constraints/collision/discrete_collision_constraint.h>
#include <trajopt_ifopt/constraints/collision/discrete_collision_evaluators.h>
#include <trajopt_ifopt/utils/ifopt_utils.h>
#include <trajopt_ifopt/variable_sets/node.h>
#include <trajopt_ifopt/variable_sets/nodes_variables.h>
#include <trajopt_ifopt/variable_sets/var.h>

using namespace trajopt_ifopt;
using namespace tesseract::environment;

namespace
{
/** @brief Number of fixed pegs, one contact pair each */
constexpr std::size_t NUM_PEGS{ 4 };

/** @brief How far each peg reaches into the plate (m), ascending so std::next_permutation visits every order */
constexpr std::array<double, NUM_PEGS> PEG_DEPTHS{ 0.001, 0.002, 0.004, 0.030 };

/** @brief Collision margin (m); a row's value is margin - distance, so peg i contributes MARGIN + depth */
constexpr double MARGIN{ 0.005 };

/** @brief Tolerance (m) on a row's value: half the smallest gap between two pegs' depths tells them apart */
constexpr double VALUE_TOL{ 0.0005 };

/** @brief Length of a peg along x (m) */
constexpr double PEG_LENGTH{ 0.2 };

/** @brief Thickness of the plate along x (m) */
constexpr double PLATE_THICKNESS{ 0.02 };

/** @brief Distance between two pegs along y (m) */
constexpr double PEG_PITCH{ 0.2 };

/**
 * @brief Names of the moving link.
 *
 * Whether the moving link is LinkA or LinkB of a contact follows from the link ids, which hash the names, and from
 * the contact manager. With these names both cases occur.
 */
const std::array<std::string, 4> PLATE_NAMES{ "a", "b", "c", "plate" };

const std::string SRDF = R"(<robot name="plate_and_pegs">
  <contact_managers_plugin_config filename="package://trajopt_common/data/contact_manager_plugins.yaml"/>
</robot>)";

/** @brief A plate on a prismatic x joint; at x = 0 each fixed peg reaches its depth into it */
std::string createURDF(const std::string& plate, const std::array<double, NUM_PEGS>& depths)
{
  std::string urdf = R"(<robot name="plate_and_pegs" xmlns:tesseract="http://ros.org/wiki/tesseract")"
                     R"( tesseract:make_convex="false"><link name="world"/>)";
  for (std::size_t i = 0; i < NUM_PEGS; ++i)
  {
    const std::string id = std::to_string(i);
    const double x = ((PLATE_THICKNESS + PEG_LENGTH) / 2.0) - depths.at(i);
    const double y = PEG_PITCH * (static_cast<double>(i) - (static_cast<double>(NUM_PEGS - 1) / 2.0));
    urdf += R"(<link name="peg_)" + id + R"("><collision><geometry><box size=")" + std::to_string(PEG_LENGTH) +
            R"( 0.05 0.05"/></geometry></collision></link>)" + R"(<joint name="fix_)" + id +
            R"(" type="fixed"><parent link="world"/><child link="peg_)" + id + R"("/><origin xyz=")" +
            std::to_string(x) + " " + std::to_string(y) + R"( 0"/></joint>)";
  }
  urdf += R"(<link name=")" + plate + R"("><collision><geometry><box size=")" + std::to_string(PLATE_THICKNESS) +
          R"( 1.0 0.3"/></geometry></collision></link>)" +
          R"(<joint name="x" type="prismatic"><parent link="world"/><child link=")" + plate +
          R"("/><axis xyz="1 0 0"/><limit effort="1" lower="-1" upper="1" velocity="1"/></joint></robot>)";
  return urdf;
}

/** @brief The values of a DiscreteCollisionConstraint with max_num_cnt rows, with the plate at x = 0 */
Eigen::VectorXd evaluate(const std::string& urdf, const std::string& contact_manager, int max_num_cnt)
{
  auto env = std::make_shared<Environment>();
  if (!env->init(urdf, SRDF, std::make_shared<tesseract::common::GeneralResourceLocator>()))
    throw std::runtime_error("Failed to initialize the environment");
  if (!env->setActiveDiscreteContactManager(contact_manager))
    throw std::runtime_error("Failed to activate " + contact_manager);

  const auto manip = env->getJointGroup("manipulator", { "x" });
  std::vector<std::unique_ptr<Node>> nodes;
  nodes.push_back(std::make_unique<Node>("Joint_Position_0"));
  auto var =
      nodes.back()->addVar("position", { "x" }, Eigen::VectorXd::Zero(1), toBounds(manip->getLimits().joint_limits));
  auto variables = std::make_shared<NodesVariables>("joint_trajectory", std::move(nodes));

  const trajopt_common::TrajOptCollisionConfig config(MARGIN, 1);
  auto evaluator = std::make_shared<SingleTimestepCollisionEvaluator>(manip, env, config);
  DiscreteCollisionConstraint constraint(evaluator, var, max_num_cnt);
  constraint.linkWithVariables(variables);
  constraint.update();
  return constraint.getValues();
}
}  // namespace

/** @brief Runs on every discrete manager in contact_manager_plugins.yaml */
class DiscreteCollisionMaxNumCntUnit : public testing::TestWithParam<std::string>
{
public:
  void SetUp() override { tesseract::common::getLogger()->set_level(spdlog::level::err); }
};

/**
 * @brief With more pairs in contact than rows, the rows hold the worst pairs, worst first.
 *
 * This must not depend on the order of the pairs, nor on which side of a pair moves.
 */
TEST_P(DiscreteCollisionMaxNumCntUnit, RowsHoldTheWorstPairs)  // NOLINT
{
  std::array<double, NUM_PEGS> worst_first = PEG_DEPTHS;
  std::sort(worst_first.begin(), worst_first.end(), std::greater<>());

  for (const auto& plate : PLATE_NAMES)
  {
    std::array<double, NUM_PEGS> depths = PEG_DEPTHS;
    do
    {
      const std::string urdf = createURDF(plate, depths);
      for (int max_num_cnt = 1; max_num_cnt < static_cast<int>(NUM_PEGS); ++max_num_cnt)
      {
        const Eigen::VectorXd values = evaluate(urdf, GetParam(), max_num_cnt);
        ASSERT_EQ(values.size(), max_num_cnt);
        for (Eigen::Index row = 0; row < values.size(); ++row)
        {
          EXPECT_NEAR(values(row), MARGIN + worst_first.at(static_cast<std::size_t>(row)), VALUE_TOL)
              << "moving link '" << plate << "', peg depths " << depths[0] << " " << depths[1] << " " << depths[2]
              << " " << depths[3] << ", max_num_cnt " << max_num_cnt << ", row " << row;
        }
      }
    } while (std::next_permutation(depths.begin(), depths.end()));
  }
}

INSTANTIATE_TEST_SUITE_P(ContactManagers,  // NOLINT
                         DiscreteCollisionMaxNumCntUnit,
                         testing::Values("BulletDiscreteBVHManager",
                                         "BulletDiscreteSimpleManager",
                                         "FCLDiscreteBVHManager"),
                         [](const testing::TestParamInfo<std::string>& info) { return info.param; });

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
