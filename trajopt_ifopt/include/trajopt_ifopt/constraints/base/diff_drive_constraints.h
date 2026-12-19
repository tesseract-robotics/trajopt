/**
 * @file diff_drive_constraints.h
 * @brief Constraints that make a planar base drive like a differential drive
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
#ifndef TRAJOPT_IFOPT_DIFF_DRIVE_CONSTRAINTS_H
#define TRAJOPT_IFOPT_DIFF_DRIVE_CONSTRAINTS_H

#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include <Eigen/Core>
TRAJOPT_IGNORE_WARNINGS_POP

#include <trajopt_ifopt/core/constraint_set.h>

namespace trajopt_ifopt
{
class Var;

/** @brief Names of a planar base's x, y (prismatic) and yaw (revolute) joints, in that order */
using BaseJointNames = std::array<std::string, 3>;

/** @brief The base joint names the differential-drive constraints look for unless told otherwise */
inline const BaseJointNames DEFAULT_DIFF_DRIVE_BASE_JOINTS{ "base_x", "base_y", "base_theta" };

/**
 * @brief Common machinery of the differential-drive constraints.
 *
 * A planar base is planned as three joints: x and y (prismatic) and yaw (revolute). On their own they let the base
 * slide sideways, which wheels cannot do. The constraints derived from this class couple neighbouring waypoints so
 * that the base drives like a differential drive, with the waypoints a fixed time step apart.
 *
 * Step i runs from waypoint i to waypoint i + 1, and is measured along the mean heading
 * th_m = (th_i + th_{i+1}) / 2, the direction of a constant-curvature arc's chord:
 *   - forward = dx cos(th_m) + dy sin(th_m), the chord
 *   - slip = dx sin(th_m) - dy cos(th_m), sideways travel
 *   - turn = dth
 *   - arc = forward * (dth / 2) / sin(dth / 2), the length of the arc through the chord (for |dth| < 2 pi)
 *
 * Every value row is a fixed weighted sum of these step quantities, divided by a fixed divisor, so each row's
 * Jacobian has a fixed sparsity pattern: the x, y and yaw columns of the waypoints its steps span. Entries that
 * happen to be zero are kept, so the QP keeps one pattern from iteration to iteration.
 *
 * Range bounds are split into a lower-bound row followed by an upper-bound row, as TrajOptQPProblem requires.
 *
 * Differential drive only: the step model assumes the base's x and y joints sit on the axle's midpoint and that
 * the base moves along its heading. A car-like, omnidirectional or legged base needs a step model derived from its
 * own kinematics.
 */
class DiffDriveConstraint : public ConstraintSet
{
public:
  using Ptr = std::shared_ptr<DiffDriveConstraint>;
  using ConstPtr = std::shared_ptr<const DiffDriveConstraint>;

  /** @brief A quantity measured over one step */
  enum class StepQuantity : std::uint8_t
  {
    kForward,
    kSlip,
    kTurn,
    kArc,
  };

  /** @brief One term of a value row: weight * quantity(step) */
  struct Term
  {
    Eigen::Index step{ 0 };
    StepQuantity quantity{ StepQuantity::kForward };
    double weight{ 1.0 };
  };

  /** @brief A value row: (sum of its terms, in order) / divisor */
  struct Row
  {
    std::vector<Term> terms;
    double divisor{ 1.0 };
  };

  int update() override { return rows_; }

  /** @brief The constraint values, one per row (range rows appear twice) */
  Eigen::VectorXd getValues() const override;

  /** @copydoc Differentiable::getCoefficients */
  Eigen::VectorXd getCoefficients() const override;

  /** @brief The bounds of each row */
  std::vector<Bounds> getBounds() const override;

  /** @brief The Jacobian of each row, over the x, y and yaw columns of the waypoints its steps span */
  Jacobian getJacobian() const override;

  /** @brief The positions of the base's x, y and yaw joints within each waypoint's variables */
  const std::array<Eigen::Index, 3>& getBaseColumns() const { return base_cols_; }

  /** @brief The value rows, before range bounds are split */
  const std::vector<Row>& getValueRows() const { return value_rows_; }

protected:
  /**
   * @brief Find the base joints and check the waypoints
   * @param name Name of the constraint
   * @param type_name Class name, for error messages
   * @param position_vars The waypoints' variables, in trajectory order
   * @param base_joints Names of the base's x, y and yaw joints
   * @param min_waypoints The fewest waypoints the constraint can be built on
   * @throws std::runtime_error A waypoint is null, too few are given, they hold different numbers of joints, or a base
   * joint is not among them
   */
  DiffDriveConstraint(std::string name,
                      const std::string& type_name,
                      std::vector<std::shared_ptr<const Var>> position_vars,
                      const BaseJointNames& base_joints,
                      std::size_t min_waypoints);

  /**
   * @brief Set the value rows, their bounds and coefficients, and split range bounds
   * @param type_name Class name, for error messages
   * @param rows The value rows
   * @param bounds One per value row
   * @param coeffs Empty (every row weighted 1), one value for every row, or one per value row
   * @throws std::runtime_error The coefficients are not finite and positive, or their count matches neither
   */
  void setRows(const std::string& type_name,
               std::vector<Row> rows,
               std::vector<Bounds> bounds,
               const Eigen::VectorXd& coeffs);

  /** @brief The number of steps, one less than the number of waypoints */
  Eigen::Index stepCount() const { return static_cast<Eigen::Index>(position_vars_.size()) - 1; }

private:
  /** @brief The waypoints' variables, in trajectory order */
  std::vector<std::shared_ptr<const Var>> position_vars_;

  /** @brief The positions of the base's x, y and yaw joints within each waypoint's variables */
  std::array<Eigen::Index, 3> base_cols_{};

  /** @brief The value rows, before range bounds are split */
  std::vector<Row> value_rows_;

  /** @brief The bounds of each row, after range bounds are split */
  std::vector<Bounds> bounds_;

  /** @brief The coefficient of each row, after range bounds are split */
  Eigen::VectorXd coeffs_;

  /** @brief For each row, the value row it evaluates. Split range rows repeat it. */
  std::vector<Eigen::Index> row_map_;
};

/**
 * @brief A differential-drive base does not slide sideways between waypoints.
 *
 * Value per step: the sideways slip dx sin(th_m) - dy cos(th_m) [m], held at zero (or within the tolerance). The
 * chord of a constant-curvature arc points along the mean heading th_m, so every motion a differential drive can make
 * at constant wheel speeds between two waypoints satisfies it exactly, and a sideways shuffle does not.
 */
class DiffDriveNoSlipConstraint : public DiffDriveConstraint
{
public:
  using Ptr = std::shared_ptr<DiffDriveNoSlipConstraint>;
  using ConstPtr = std::shared_ptr<const DiffDriveNoSlipConstraint>;

  /**
   * @param position_vars The waypoints' variables, in trajectory order (at least two)
   * @param tolerance Allowed slip per step [m]; 0 makes each row an equality
   * @param base_joints Names of the base's x, y and yaw joints
   * @param coeffs Empty (every row weighted 1), one value for every row, or one per step
   * @param name Name of the constraint
   */
  DiffDriveNoSlipConstraint(const std::vector<std::shared_ptr<const Var>>& position_vars,
                            double tolerance = 0.0,
                            const BaseJointNames& base_joints = DEFAULT_DIFF_DRIVE_BASE_JOINTS,
                            const Eigen::VectorXd& coeffs = Eigen::VectorXd(),
                            std::string name = "DiffDriveNoSlip");
};

/**
 * @brief Each drive wheel's rim speed stays within a limit, at a fixed time step.
 *
 * Values: the right wheel's speed (arc + turn * track_width / 2) / dt for every step, then the left wheel's
 * (arc - turn * track_width / 2) / dt [m/s], each in [-max_wheel_speed, max_wheel_speed]. arc is the length of the
 * constant-curvature arc through the step, so each value is that wheel's exact travel at constant wheel speeds; the
 * chord would read a turning step short, by 4% at 1 rad per step. Bounding the wheels rather than x, y and yaw
 * separately is what a differential drive's motors impose: turning on the spot costs as much wheel speed as driving
 * straight.
 */
class DiffDriveWheelSpeedConstraint : public DiffDriveConstraint
{
public:
  using Ptr = std::shared_ptr<DiffDriveWheelSpeedConstraint>;
  using ConstPtr = std::shared_ptr<const DiffDriveWheelSpeedConstraint>;

  /**
   * @param position_vars The waypoints' variables, in trajectory order (at least two)
   * @param track_width Distance between the drive wheels [m]
   * @param max_wheel_speed Highest rim speed of either wheel [m/s]
   * @param dt Time between waypoints [s]
   * @param base_joints Names of the base's x, y and yaw joints
   * @param coeffs Empty (every row weighted 1), one value for every row, or one per value row (2 per step)
   * @param name Name of the constraint
   */
  DiffDriveWheelSpeedConstraint(const std::vector<std::shared_ptr<const Var>>& position_vars,
                                double track_width,
                                double max_wheel_speed,
                                double dt,
                                const BaseJointNames& base_joints = DEFAULT_DIFF_DRIVE_BASE_JOINTS,
                                const Eigen::VectorXd& coeffs = Eigen::VectorXd(),
                                std::string name = "DiffDriveWheelSpeed");
};

/**
 * @brief The base's forward and yaw accelerations stay within bounds, at a fixed time step.
 *
 * Values: the change in forward speed between neighbouring steps, (forward_{i+1} - forward_i) / dt^2 [m/s^2], for
 * every pair of steps, then the change in yaw rate, (turn_{i+1} - turn_i) / dt^2 [rad/s^2]. With from_rest a standing
 * step comes before the first one, so the base must speed up from zero within the bound; to_rest puts one after the
 * last, so it must stop.
 */
class DiffDriveAccelerationConstraint : public DiffDriveConstraint
{
public:
  using Ptr = std::shared_ptr<DiffDriveAccelerationConstraint>;
  using ConstPtr = std::shared_ptr<const DiffDriveAccelerationConstraint>;

  /**
   * @param position_vars The waypoints' variables, in trajectory order (at least two; three without from_rest and
   * to_rest)
   * @param max_accel Highest forward acceleration and deceleration [m/s^2]
   * @param max_yaw_accel Highest yaw acceleration [rad/s^2]
   * @param dt Time between waypoints [s]
   * @param from_rest The base starts at rest
   * @param to_rest The base ends at rest
   * @param base_joints Names of the base's x, y and yaw joints
   * @param coeffs Empty (every row weighted 1), one value for every row, or one per value row
   * @param name Name of the constraint
   */
  DiffDriveAccelerationConstraint(const std::vector<std::shared_ptr<const Var>>& position_vars,
                                  double max_accel,
                                  double max_yaw_accel,
                                  double dt,
                                  bool from_rest = true,
                                  bool to_rest = true,
                                  const BaseJointNames& base_joints = DEFAULT_DIFF_DRIVE_BASE_JOINTS,
                                  const Eigen::VectorXd& coeffs = Eigen::VectorXd(),
                                  std::string name = "DiffDriveAcceleration");
};
}  // namespace trajopt_ifopt
#endif
