/**
 * @file diff_drive_constraints_unit.cpp
 * @brief Tests the differential-drive constraints
 *
 * Each constraint's Jacobian is checked against a central difference over the whole problem, with the base joints
 * among an arm's, so the column placement is checked too. The values are checked on motions with a known answer: an
 * arc, a sideways step, a spin on the spot, a start from rest.
 *
 * @copyright Copyright (c) 2026, Southwest Research Institute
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
#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <cmath>
#include <functional>
#include <random>
#include <set>
#include <gtest/gtest.h>
TRAJOPT_IGNORE_WARNINGS_POP

#include <trajopt_ifopt/constraints/base/diff_drive_constraints.h>
#include <trajopt_ifopt/variable_sets/nodes_variables.h>
#include <trajopt_ifopt/variable_sets/node.h>
#include <trajopt_ifopt/variable_sets/var.h>
#include <trajopt_ifopt/utils/ifopt_utils.h>

using namespace trajopt_ifopt;

namespace
{
/** @brief The base joints between two arm joints, to check the constraints find their columns by name */
const std::vector<std::string> JOINTS{ "joint_1", "base_x", "joint_2", "base_y", "base_theta" };
const std::array<Eigen::Index, 3> BASE{ 1, 3, 4 };
const std::array<Eigen::Index, 2> ARM{ 0, 2 };
/** @brief Time step [s], track width [m], wheel speed [m/s], accelerations [m/s^2, rad/s^2] */
constexpr double DT = 0.2;
constexpr double TRACK = 0.5;
constexpr double WHEEL_SPEED = 1.0;
constexpr double ACCEL = 0.8;
constexpr double YAW_ACCEL = 2.0;
/** @brief Step of the central difference the Jacobians are checked against */
constexpr double NUM_JAC_STEP = 1e-6;
/** @brief Central differences agree to ~1e-9 here; the acceleration rows divide by DT^2 = 0.04 */
constexpr double JAC_TOL = 1e-6;

/** @brief A trajectory over JOINTS: its variables, and each waypoint's variable */
struct Trajectory
{
  std::shared_ptr<NodesVariables> variables;
  std::vector<std::shared_ptr<const Var>> vars;
};

/** @brief Waypoints over `joints`, one per row of `states` */
Trajectory makeTrajectory(const Eigen::MatrixXd& states, const std::vector<std::string>& joints = JOINTS)
{
  Trajectory trajectory;
  std::vector<std::unique_ptr<Node>> nodes;
  for (Eigen::Index i = 0; i < states.rows(); ++i)
  {
    auto node = std::make_unique<Node>();
    const std::vector<Bounds> bounds(joints.size(), NoBound);
    trajectory.vars.push_back(node->addVar("joints", joints, states.row(i).transpose(), bounds));
    nodes.push_back(std::move(node));
  }
  trajectory.variables = std::make_shared<NodesVariables>("trajectory", std::move(nodes));
  return trajectory;
}

/** @brief Waypoints over JOINTS with the base at `base` (x, y, yaw per row) and the arm at `arm` */
Trajectory makeBaseTrajectory(const Eigen::MatrixX3d& base, const Eigen::MatrixX2d& arm = Eigen::MatrixX2d())
{
  Eigen::MatrixXd states = Eigen::MatrixXd::Zero(base.rows(), static_cast<Eigen::Index>(JOINTS.size()));
  for (std::size_t k = 0; k < BASE.size(); ++k)
    states.col(BASE[k]) = base.col(static_cast<Eigen::Index>(k));
  if (arm.rows() > 0)
  {
    for (std::size_t k = 0; k < ARM.size(); ++k)
      states.col(ARM[k]) = arm.col(static_cast<Eigen::Index>(k));
  }
  return makeTrajectory(states);
}

/** @brief `n` base poses on a left arc of `radius` through `angle` from the origin, heading +x */
Eigen::MatrixX3d arc(double radius, double angle, Eigen::Index n)
{
  Eigen::MatrixX3d poses(n, 3);
  const Eigen::VectorXd phi = Eigen::VectorXd::LinSpaced(n, 0.0, angle);
  poses.col(0) = radius * phi.array().sin();
  poses.col(1) = radius * (1.0 - phi.array().cos());
  poses.col(2) = phi;
  return poses;
}

/** @brief The base poses along +x with the given positions, heading +x */
Eigen::MatrixX3d alongX(const std::vector<double>& x)
{
  Eigen::MatrixX3d poses = Eigen::MatrixX3d::Zero(static_cast<Eigen::Index>(x.size()), 3);
  for (std::size_t i = 0; i < x.size(); ++i)
    poses(static_cast<Eigen::Index>(i), 0) = x[i];
  return poses;
}

using Factory = std::function<std::shared_ptr<DiffDriveConstraint>(const std::vector<std::shared_ptr<const Var>>&)>;

/** @brief Every constraint, in each of its forms */
const std::vector<std::pair<std::string, Factory>>& factories()
{
  static const std::vector<std::pair<std::string, Factory>> all{
    { "no_slip", [](const auto& v) { return std::make_shared<DiffDriveNoSlipConstraint>(v); } },
    { "no_slip_tol", [](const auto& v) { return std::make_shared<DiffDriveNoSlipConstraint>(v, 0.01); } },
    { "wheel_speed",
      [](const auto& v) { return std::make_shared<DiffDriveWheelSpeedConstraint>(v, TRACK, WHEEL_SPEED, DT); } },
    { "acceleration",
      [](const auto& v) { return std::make_shared<DiffDriveAccelerationConstraint>(v, ACCEL, YAW_ACCEL, DT); } },
    { "acceleration_moving",
      [](const auto& v) {
        return std::make_shared<DiffDriveAccelerationConstraint>(v, ACCEL, YAW_ACCEL, DT, false, false);
      } },
  };
  return all;
}

/** @brief The constraint's Jacobian by central difference over the whole problem */
Eigen::MatrixXd centralJacobian(Trajectory& trajectory, ConstraintSet& constraint)
{
  return 0.5 * (Eigen::MatrixXd(calcNumericalConstraintGradient(*trajectory.variables, constraint, NUM_JAC_STEP)) +
                Eigen::MatrixXd(calcNumericalConstraintGradient(*trajectory.variables, constraint, -NUM_JAC_STEP)));
}

/** @brief The (row, column) of every stored entry of a Jacobian */
std::set<std::pair<Eigen::Index, Eigen::Index>> pattern(const Jacobian& jac)
{
  std::set<std::pair<Eigen::Index, Eigen::Index>> entries;
  for (Eigen::Index row = 0; row < jac.outerSize(); ++row)
  {
    for (Jacobian::InnerIterator it(jac, row); it; ++it)
      entries.emplace(it.row(), it.col());
  }
  return entries;
}

/** @brief Expect each value, in order, within `tol` */
void expectValues(const Eigen::VectorXd& actual, const std::vector<double>& expected, double tol = 1e-12)
{
  ASSERT_EQ(actual.size(), static_cast<Eigen::Index>(expected.size()));
  for (std::size_t i = 0; i < expected.size(); ++i)
    EXPECT_NEAR(actual(static_cast<Eigen::Index>(i)), expected[i], tol) << "row " << i;
}
}  // namespace

TEST(DiffDriveConstraintsUnit, JacobianMatchesNumericalGradient)  // NOLINT
{
  std::mt19937 gen(7);
  std::normal_distribution<double> base_step(0.0, 0.5);
  std::normal_distribution<double> arm_value(0.0, 1.0);
  Eigen::MatrixX3d base(6, 3);
  Eigen::MatrixX2d arm(6, 2);
  for (Eigen::Index i = 0; i < 6; ++i)
  {
    for (Eigen::Index k = 0; k < 3; ++k)
      base(i, k) = ((i > 0) ? base(i - 1, k) : 0.0) + base_step(gen);
    for (Eigen::Index k = 0; k < 2; ++k)
      arm(i, k) = arm_value(gen);
  }

  for (const auto& [name, make] : factories())
  {
    SCOPED_TRACE(name);
    Trajectory trajectory = makeBaseTrajectory(base, arm);
    auto constraint = make(trajectory.vars);
    constraint->linkWithVariables(trajectory.variables);

    const Jacobian jac = constraint->getJacobian();
    ASSERT_EQ(jac.rows(), constraint->getRows());
    ASSERT_EQ(jac.cols(), 6 * static_cast<Eigen::Index>(JOINTS.size()));
    EXPECT_EQ(jac.nonZeros(), constraint->getNonZeros());

    const Eigen::MatrixXd numerical = centralJacobian(trajectory, *constraint);
    EXPECT_LT((Eigen::MatrixXd(jac) - numerical).cwiseAbs().maxCoeff(), JAC_TOL);

    // Nothing in the arm's columns
    for (const auto& [row, col] : pattern(jac))
    {
      const Eigen::Index joint = col % static_cast<Eigen::Index>(JOINTS.size());
      EXPECT_TRUE(joint != ARM[0] && joint != ARM[1]) << "row " << row << " col " << col;
    }
  }
}

TEST(DiffDriveConstraintsUnit, SparsityPatternDoesNotDependOnTheValues)  // NOLINT
{
  // A base standing still zeroes many entries; the pattern holds them as explicit zeros
  for (const auto& [name, make] : factories())
  {
    SCOPED_TRACE(name);
    Trajectory still = makeBaseTrajectory(Eigen::MatrixX3d::Zero(5, 3));
    Trajectory moving = makeBaseTrajectory(arc(1.0, M_PI / 2, 5));
    auto still_constraint = make(still.vars);
    auto moving_constraint = make(moving.vars);
    still_constraint->linkWithVariables(still.variables);
    moving_constraint->linkWithVariables(moving.variables);
    EXPECT_EQ(pattern(still_constraint->getJacobian()), pattern(moving_constraint->getJacobian()));
  }
}

TEST(DiffDriveConstraintsUnit, AnArcDoesNotSlip)  // NOLINT
{
  Trajectory trajectory = makeBaseTrajectory(arc(1.5, 2.0, 9));
  DiffDriveNoSlipConstraint constraint(trajectory.vars);
  constraint.linkWithVariables(trajectory.variables);
  EXPECT_LT(constraint.getValues().cwiseAbs().maxCoeff(), 1e-12);
}

TEST(DiffDriveConstraintsUnit, ASidewaysStepSlipsByItsLength)  // NOLINT
{
  // Heading +x, one step of 0.3 m along +y: slip = dx sin(0) - dy cos(0) = -0.3
  Eigen::MatrixX3d base(2, 3);
  base << 0.0, 0.0, 0.0, 0.0, 0.3, 0.0;
  Trajectory trajectory = makeBaseTrajectory(base);
  DiffDriveNoSlipConstraint constraint(trajectory.vars);
  constraint.linkWithVariables(trajectory.variables);
  expectValues(constraint.getValues(), { -0.3 });
}

TEST(DiffDriveConstraintsUnit, NoSlipRowsAreEqualitiesUnlessToleranced)  // NOLINT
{
  Trajectory trajectory = makeBaseTrajectory(arc(1.0, 1.0, 4));
  DiffDriveNoSlipConstraint exact(trajectory.vars);
  EXPECT_EQ(exact.getRows(), 3);
  for (const Bounds& bounds : exact.getBounds())
  {
    EXPECT_EQ(bounds.getLower(), 0.0);
    EXPECT_EQ(bounds.getUpper(), 0.0);
  }

  // Each range becomes a lower-bound row followed by an upper-bound row
  DiffDriveNoSlipConstraint loose(trajectory.vars, 0.01);
  ASSERT_EQ(loose.getRows(), 6);
  EXPECT_EQ(loose.getBounds()[0].getLower(), -0.01);
  EXPECT_TRUE(std::isinf(loose.getBounds()[0].getUpper()));
  EXPECT_TRUE(std::isinf(loose.getBounds()[1].getLower()));
  EXPECT_EQ(loose.getBounds()[1].getUpper(), 0.01);
}

TEST(DiffDriveConstraintsUnit, SpinningOnTheSpotTurnsTheWheelsOppositeWays)  // NOLINT
{
  // One step turning 0.2 rad in DT: each rim moves 0.2 * TRACK / 2 in DT, opposite ways
  Eigen::MatrixX3d base(2, 3);
  base << 1.0, 2.0, 0.5, 1.0, 2.0, 0.7;
  Trajectory trajectory = makeBaseTrajectory(base);
  DiffDriveWheelSpeedConstraint constraint(trajectory.vars, TRACK, WHEEL_SPEED, DT);
  constraint.linkWithVariables(trajectory.variables);
  const double rim = 0.2 * TRACK / 2 / DT;
  // Each value's two one-sided rows: right wheel, then left wheel
  expectValues(constraint.getValues(), { rim, rim, -rim, -rim }, 1e-9);
  EXPECT_EQ(constraint.getBounds()[0].getLower(), -WHEEL_SPEED);
  EXPECT_EQ(constraint.getBounds()[1].getUpper(), WHEEL_SPEED);
}

TEST(DiffDriveConstraintsUnit, DrivingStraightTurnsBothWheelsAtTheBaseSpeed)  // NOLINT
{
  // Heading pi/4, 0.1 m per step along it: 0.5 m/s at each rim
  const double step = 0.1 / std::sqrt(2.0);
  Eigen::MatrixX3d base(2, 3);
  base << 0.0, 0.0, M_PI / 4, step, step, M_PI / 4;
  Trajectory trajectory = makeBaseTrajectory(base);
  DiffDriveWheelSpeedConstraint constraint(trajectory.vars, TRACK, WHEEL_SPEED, DT);
  constraint.linkWithVariables(trajectory.variables);
  expectValues(constraint.getValues(), { 0.5, 0.5, 0.5, 0.5 });
}

TEST(DiffDriveConstraintsUnit, ATightTurnMeasuresTheWheelsAlongTheirArcs)  // NOLINT
{
  // One 1 rad step on a left arc of radius 0.4: the right (outer) rim travels (0.4 + TRACK / 2) * 1 rad, the left
  // (0.4 - TRACK / 2) * 1 rad; the chord is 4% shorter
  const double radius = 0.4;
  const double turn = 1.0;
  Trajectory trajectory = makeBaseTrajectory(arc(radius, turn, 2));
  DiffDriveWheelSpeedConstraint constraint(trajectory.vars, TRACK, WHEEL_SPEED, DT);
  constraint.linkWithVariables(trajectory.variables);
  const double right = (radius + (TRACK / 2)) * turn / DT;
  const double left = (radius - (TRACK / 2)) * turn / DT;
  expectValues(constraint.getValues(), { right, right, left, left }, 1e-12);
}

TEST(DiffDriveConstraintsUnit, WheelSpeedJacobianHoldsThroughSmallTurns)  // NOLINT
{
  // The arc length switches to its series below a half-turn of 1e-3 rad per step; the Jacobian has to match on
  // either side of the switch and at no turn at all
  for (const double turn : { 0.0, 1e-6, -1e-4, 1.999e-3, 2.001e-3, 0.3 })
  {
    SCOPED_TRACE(turn);
    Eigen::MatrixX3d base(3, 3);
    base << 0.0, 0.0, 0.2, 0.10, 0.03, 0.2 + turn, 0.18, 0.09, 0.2 + (2 * turn);
    Trajectory trajectory = makeBaseTrajectory(base);
    DiffDriveWheelSpeedConstraint constraint(trajectory.vars, TRACK, WHEEL_SPEED, DT);
    constraint.linkWithVariables(trajectory.variables);
    const Eigen::MatrixXd numerical = centralJacobian(trajectory, constraint);
    EXPECT_LT((Eigen::MatrixXd(constraint.getJacobian()) - numerical).cwiseAbs().maxCoeff(), JAC_TOL);
  }
}

TEST(DiffDriveConstraintsUnit, AccelerationFromRestCountsTheFirstStep)  // NOLINT
{
  // Three steps of 0.02, 0.06, 0.06 m along +x: from rest 0.02 / DT^2, then 0.04 / DT^2, then 0, then the stop
  // -0.06 / DT^2; the yaw rows are all zero
  Trajectory trajectory = makeBaseTrajectory(alongX({ 0.0, 0.02, 0.08, 0.14 }));
  DiffDriveAccelerationConstraint constraint(trajectory.vars, ACCEL, YAW_ACCEL, DT);
  constraint.linkWithVariables(trajectory.variables);
  ASSERT_EQ(constraint.getRows(), 16);

  // Each value is a range: a lower-bound row, then an upper-bound row
  std::vector<double> expected;
  for (const double change : { 0.02, 0.04, 0.0, -0.06, 0.0, 0.0, 0.0, 0.0 })
    expected.insert(expected.end(), 2, change / (DT * DT));
  expectValues(constraint.getValues(), expected, 1e-9);
  EXPECT_EQ(constraint.getBounds()[0].getLower(), -ACCEL);
  EXPECT_EQ(constraint.getBounds()[15].getUpper(), YAW_ACCEL);
}

TEST(DiffDriveConstraintsUnit, AccelerationWithoutRestComparesNeighbouringStepsOnly)  // NOLINT
{
  Trajectory trajectory = makeBaseTrajectory(alongX({ 0.0, 0.02, 0.08, 0.14 }));
  DiffDriveAccelerationConstraint constraint(trajectory.vars, ACCEL, YAW_ACCEL, DT, false, false);
  constraint.linkWithVariables(trajectory.variables);
  ASSERT_EQ(constraint.getRows(), 2 * 2 * 2);
  expectValues(constraint.getValues(), { 0.04 / (DT * DT), 0.04 / (DT * DT), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }, 1e-9);
}

TEST(DiffDriveConstraintsUnit, CustomBaseJointNames)  // NOLINT
{
  // Yaw first, then y, then x: the constraints find each by name, not by position
  Eigen::MatrixXd states(2, 3);
  states << 0.0, 0.0, 0.0, 0.0, 0.3, 0.0;
  Trajectory trajectory = makeTrajectory(states, { "yaw", "y", "x" });
  DiffDriveNoSlipConstraint constraint(trajectory.vars, 0.0, { "x", "y", "yaw" });
  constraint.linkWithVariables(trajectory.variables);
  EXPECT_EQ(constraint.getBaseColumns(), (std::array<Eigen::Index, 3>{ 2, 1, 0 }));
  expectValues(constraint.getValues(), { -0.3 });

  const Eigen::MatrixXd numerical = centralJacobian(trajectory, constraint);
  EXPECT_LT((Eigen::MatrixXd(constraint.getJacobian()) - numerical).cwiseAbs().maxCoeff(), JAC_TOL);
}

TEST(DiffDriveConstraintsUnit, MissingBaseJointsThrow)  // NOLINT
{
  Trajectory trajectory = makeTrajectory(Eigen::MatrixXd::Zero(2, 2), { "joint_1", "joint_2" });
  try
  {
    DiffDriveNoSlipConstraint constraint(trajectory.vars);
    FAIL() << "expected std::runtime_error";
  }
  catch (const std::runtime_error& e)
  {
    EXPECT_NE(std::string(e.what()).find("base_x, base_y, base_theta"), std::string::npos) << e.what();
  }
}

TEST(DiffDriveConstraintsUnit, TooFewWaypointsThrow)  // NOLINT
{
  using Make = std::function<void(const std::vector<std::shared_ptr<const Var>>&)>;
  const std::vector<std::pair<Make, Eigen::Index>> cases{
    { [](const auto& v) { DiffDriveNoSlipConstraint c(v); }, 2 },
    { [](const auto& v) { DiffDriveWheelSpeedConstraint c(v, TRACK, WHEEL_SPEED, DT); }, 2 },
    { [](const auto& v) { DiffDriveAccelerationConstraint c(v, ACCEL, YAW_ACCEL, DT); }, 2 },
    { [](const auto& v) { DiffDriveAccelerationConstraint c(v, ACCEL, YAW_ACCEL, DT, true, false); }, 2 },
    { [](const auto& v) { DiffDriveAccelerationConstraint c(v, ACCEL, YAW_ACCEL, DT, false, false); }, 3 },
  };
  for (const auto& [make, needed] : cases)
  {
    SCOPED_TRACE(needed);
    EXPECT_THROW(make(makeBaseTrajectory(Eigen::MatrixX3d::Zero(needed - 1, 3)).vars), std::runtime_error);
    EXPECT_NO_THROW(make(makeBaseTrajectory(Eigen::MatrixX3d::Zero(needed, 3)).vars));
  }
}

TEST(DiffDriveConstraintsUnit, WaypointsOfDifferentSizesThrow)  // NOLINT
{
  Trajectory full = makeTrajectory(Eigen::MatrixXd::Zero(1, 5));
  Trajectory base = makeTrajectory(Eigen::MatrixXd::Zero(1, 3), { "base_x", "base_y", "base_theta" });
  EXPECT_THROW(DiffDriveNoSlipConstraint({ full.vars[0], base.vars[0] }), std::runtime_error);
}

TEST(DiffDriveConstraintsUnit, CoefficientsArePerValueRow)  // NOLINT
{
  Trajectory trajectory = makeBaseTrajectory(arc(1.0, 1.0, 4));

  // Empty: every row weighted 1; one value: every row
  EXPECT_EQ(DiffDriveNoSlipConstraint(trajectory.vars).getCoefficients(), Eigen::VectorXd::Ones(3));
  EXPECT_EQ(DiffDriveNoSlipConstraint(
                trajectory.vars, 0.0, DEFAULT_DIFF_DRIVE_BASE_JOINTS, Eigen::VectorXd::Constant(1, 10.0))
                .getCoefficients(),
            Eigen::VectorXd::Constant(3, 10.0));

  // One per value row; a split range row repeats its value row's
  const Eigen::VectorXd per_row = Eigen::VectorXd::LinSpaced(3, 1.0, 3.0);
  const DiffDriveNoSlipConstraint loose(trajectory.vars, 0.01, DEFAULT_DIFF_DRIVE_BASE_JOINTS, per_row);
  Eigen::VectorXd expected(6);
  expected << 1.0, 1.0, 2.0, 2.0, 3.0, 3.0;
  EXPECT_EQ(loose.getCoefficients(), expected);

  EXPECT_THROW(
      DiffDriveNoSlipConstraint(trajectory.vars, 0.0, DEFAULT_DIFF_DRIVE_BASE_JOINTS, Eigen::VectorXd::Ones(2)),
      std::runtime_error);
  EXPECT_THROW(
      DiffDriveNoSlipConstraint(trajectory.vars, 0.0, DEFAULT_DIFF_DRIVE_BASE_JOINTS, -Eigen::VectorXd::Ones(1)),
      std::runtime_error);
}

TEST(DiffDriveConstraintsUnit, InvalidParametersThrow)  // NOLINT
{
  Trajectory trajectory = makeBaseTrajectory(arc(1.0, 1.0, 4));
  EXPECT_THROW(DiffDriveNoSlipConstraint(trajectory.vars, -0.01), std::runtime_error);
  EXPECT_THROW(DiffDriveWheelSpeedConstraint(trajectory.vars, 0.0, WHEEL_SPEED, DT), std::runtime_error);
  EXPECT_THROW(DiffDriveWheelSpeedConstraint(trajectory.vars, TRACK, -1.0, DT), std::runtime_error);
  EXPECT_THROW(DiffDriveWheelSpeedConstraint(trajectory.vars, TRACK, WHEEL_SPEED, 0.0), std::runtime_error);
  EXPECT_THROW(DiffDriveAccelerationConstraint(trajectory.vars, -1.0, YAW_ACCEL, DT), std::runtime_error);
  EXPECT_THROW(DiffDriveAccelerationConstraint(trajectory.vars, ACCEL, YAW_ACCEL, -DT), std::runtime_error);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
