/**
 * @file diff_drive_constraints.cpp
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
#include <trajopt_ifopt/constraints/base/diff_drive_constraints.h>
#include <trajopt_ifopt/utils/ifopt_utils.h>
#include <trajopt_ifopt/variable_sets/var.h>

TRAJOPT_IGNORE_WARNINGS_PUSH
#include <algorithm>
#include <cassert>
#include <cmath>
#include <stdexcept>
#include <utility>
TRAJOPT_IGNORE_WARNINGS_POP

namespace trajopt_ifopt
{
namespace
{
/**
 * @brief Below this half-turn [rad], d/dh (h / sin h) is taken from its series: the closed form cancels to 0 / 0.
 * Both agree to 1e-9 here.
 */
constexpr double SMALL_HALF_TURN = 1e-3;

/** @brief The number of variables a step's partials cover: x, y and yaw of its two waypoints */
constexpr std::size_t STEP_PARTIALS = 6;

/** @brief Partials of a step quantity: (x, y, yaw) of the step's first waypoint, then of its second */
using StepPartials = std::array<double, STEP_PARTIALS>;

/** @brief Every step's forward travel, slip, turn and arc length, with their partials */
struct Steps
{
  std::vector<double> forward, slip, turn, arc;
  std::vector<StepPartials> d_forward, d_slip, d_turn, d_arc;
};

/**
 * @brief Partials of a step quantity from its partials in the next waypoint's x and y and in either yaw.
 * @param on_x d/d(next waypoint's x); the current waypoint's is its negative
 * @param on_y d/d(next waypoint's y); the current waypoint's is its negative
 * @param on_th d/d(either yaw) through the mean heading
 * @param d_th The factor of d(dth)/d(yaw): -1 for the current waypoint's yaw, +1 for the next one's
 */
StepPartials makeStepPartials(double on_x, double on_y, double on_th, double d_th = 0.0)
{
  return { -on_x, -on_y, on_th - d_th, on_x, on_y, on_th + d_th };
}

/**
 * @brief h / sin h, the arc length over the chord of an arc turning 2h, and its derivative in h.
 * Useful in converting chord lengths to arc lengths.
 */
std::pair<double, double> arcScale(double half_turn)
{
  // arc length = R * 2h
  // chord length = 2R * sin(h)
  // arc / chord = h/sin(h)
  if (std::abs(half_turn) < SMALL_HALF_TURN)
  {
    const double scale = (half_turn == 0.0) ? 1.0 : half_turn / std::sin(half_turn);
    // Derivative comes from the Taylor approximation, sin(h)/h = 1 - h²/6 + h⁴/120 − …
    return { scale, (half_turn / 3.0) + ((7.0 * half_turn * half_turn * half_turn) / 90.0) };
  }

  const double sin = std::sin(half_turn);
  return { half_turn / sin, (sin - (half_turn * std::cos(half_turn))) / (sin * sin) };
}

Steps computeSteps(const std::vector<std::shared_ptr<const Var>>& vars, const std::array<Eigen::Index, 3>& cols)
{
  const auto [ix, iy, ith] = cols;
  const std::size_t n_steps = vars.size() - 1;

  Steps steps;
  for (auto* v : { &steps.forward, &steps.slip, &steps.turn, &steps.arc })
    v->resize(n_steps);
  for (auto* v : { &steps.d_forward, &steps.d_slip, &steps.d_turn, &steps.d_arc })
    v->resize(n_steps);

  for (std::size_t i = 0; i < n_steps; ++i)
  {
    const Eigen::VectorXd& q0 = vars[i]->value();
    const Eigen::VectorXd& q1 = vars[i + 1]->value();
    const double dx = q1(ix) - q0(ix);
    const double dy = q1(iy) - q0(iy);
    const double dth = q1(ith) - q0(ith);
    const double mid = 0.5 * (q0(ith) + q1(ith));
    const double s = std::sin(mid);
    const double c = std::cos(mid);

    const double forward = (dx * c) + (dy * s);
    const double slip = (dx * s) - (dy * c);
    steps.forward[i] = forward;
    steps.slip[i] = slip;
    steps.turn[i] = dth;

    steps.d_forward[i] = makeStepPartials(c, s, -0.5 * slip);
    steps.d_slip[i] = makeStepPartials(s, -c, 0.5 * forward);
    steps.d_turn[i] = makeStepPartials(0.0, 0.0, 0.0, 1.0);

    // arc = forward * scale(dth / 2); product rule, with d(dth / 2) = d_turn / 2
    const auto [scale, d_scale] = arcScale(0.5 * dth);
    steps.arc[i] = forward * scale;
    const double on_turn = 0.5 * forward * d_scale;
    for (std::size_t k = 0; k < STEP_PARTIALS; ++k)
      steps.d_arc[i][k] = (scale * steps.d_forward[i][k]) + (on_turn * steps.d_turn[i][k]);
  }

  return steps;
}

using StepQuantity = DiffDriveConstraint::StepQuantity;
using Term = DiffDriveConstraint::Term;

double stepValue(const Steps& steps, const Term& term)
{
  const auto step = static_cast<std::size_t>(term.step);
  switch (term.quantity)
  {
    case StepQuantity::kForward:
      return steps.forward[step];
    case StepQuantity::kSlip:
      return steps.slip[step];
    case StepQuantity::kTurn:
      return steps.turn[step];
    case StepQuantity::kArc:
      return steps.arc[step];
  }
  throw std::logic_error("DiffDriveConstraint: unknown step quantity");
}

const StepPartials& stepPartials(const Steps& steps, const Term& term)
{
  const auto step = static_cast<std::size_t>(term.step);
  switch (term.quantity)
  {
    case StepQuantity::kForward:
      return steps.d_forward[step];
    case StepQuantity::kSlip:
      return steps.d_slip[step];
    case StepQuantity::kTurn:
      return steps.d_turn[step];
    case StepQuantity::kArc:
      return steps.d_arc[step];
  }
  throw std::logic_error("DiffDriveConstraint: unknown step quantity");
}

/** @brief The first and last waypoints a row's terms span: the first step's first waypoint, the last step's second */
std::pair<Eigen::Index, Eigen::Index> waypointSpan(const DiffDriveConstraint::Row& row)
{
  const auto [lo, hi] = std::minmax_element(
      row.terms.begin(), row.terms.end(), [](const Term& a, const Term& b) { return a.step < b.step; });
  return { lo->step, hi->step + 1 };
}
}  // namespace

DiffDriveConstraint::DiffDriveConstraint(std::string name,
                                         const std::string& type_name,
                                         std::vector<std::shared_ptr<const Var>> position_vars,
                                         const BaseJointNames& base_joints,
                                         std::size_t min_waypoints)
  : ConstraintSet(std::move(name), 0), position_vars_(std::move(position_vars))
{
  if (position_vars_.size() < min_waypoints)
    throw std::runtime_error(type_name + " needs at least " + std::to_string(min_waypoints) + " waypoints, got " +
                             std::to_string(position_vars_.size()));

  if (std::any_of(position_vars_.begin(), position_vars_.end(), [](const auto& var) { return var == nullptr; }))
    throw std::runtime_error(type_name + ": a waypoint's variables are null");

  const Eigen::Index n_dof = position_vars_.front()->size();
  if (std::any_of(
          position_vars_.begin(), position_vars_.end(), [n_dof](const auto& var) { return var->size() != n_dof; }))
    throw std::runtime_error(type_name + ": the waypoints must all hold the same number of joints");

  const std::vector<std::string>& names = position_vars_.front()->name();
  std::string missing;
  for (std::size_t k = 0; k < base_joints.size(); ++k)
  {
    const auto it = std::find(names.begin(), names.end(), base_joints[k]);
    if (it == names.end())
    {
      missing += (missing.empty() ? "" : ", ") + base_joints[k];
      continue;
    }
    base_cols_[k] = static_cast<Eigen::Index>(std::distance(names.begin(), it));
  }

  if (!missing.empty())
  {
    std::string joints;
    for (const auto& joint : names)
      joints += (joints.empty() ? "" : ", ") + joint;
    throw std::runtime_error(type_name + ": base joints " + missing + " are not among the waypoints' joints (" +
                             joints + ")");
  }
}

void DiffDriveConstraint::setRows(const std::string& type_name,
                                  std::vector<Row> rows,
                                  std::vector<Bounds> bounds,
                                  const Eigen::VectorXd& coeffs)
{
  assert(rows.size() == bounds.size());  // NOLINT
  const auto n_values = static_cast<Eigen::Index>(rows.size());

  if (!coeffs.allFinite() || !(coeffs.array() > 0).all())
    throw std::runtime_error(type_name + ": coeffs must be finite and greater than zero");

  if (coeffs.rows() == 0)
    coeffs_ = Eigen::VectorXd::Ones(n_values);
  else if (coeffs.rows() == 1)
    coeffs_ = Eigen::VectorXd::Constant(n_values, coeffs(0));
  else if (coeffs.rows() == n_values)
    coeffs_ = coeffs;
  else
    throw std::runtime_error(type_name + ": coeffs must have size 0, 1 or " + std::to_string(n_values) + ", got " +
                             std::to_string(coeffs.rows()));

  value_rows_ = std::move(rows);
  bounds_ = std::move(bounds);
  row_map_ = splitRangeBounds(bounds_, coeffs_);
  rows_ = static_cast<int>(row_map_.size());

  // Each row spans the x, y and yaw columns of the waypoints its steps touch
  non_zeros_ = 0;
  for (const Eigen::Index value_row : row_map_)
  {
    const auto [first, last] = waypointSpan(value_rows_[static_cast<std::size_t>(value_row)]);
    non_zeros_ += 3 * (last - first + 1);
  }
}

Eigen::VectorXd DiffDriveConstraint::getValues() const
{
  const Steps steps = computeSteps(position_vars_, base_cols_);

  Eigen::VectorXd values(static_cast<Eigen::Index>(value_rows_.size()));
  for (std::size_t r = 0; r < value_rows_.size(); ++r)
  {
    double sum = 0.0;
    for (const Term& term : value_rows_[r].terms)
      sum += term.weight * stepValue(steps, term);
    values(static_cast<Eigen::Index>(r)) = sum / value_rows_[r].divisor;
  }

  return values(row_map_);
}

Eigen::VectorXd DiffDriveConstraint::getCoefficients() const { return coeffs_; }

std::vector<Bounds> DiffDriveConstraint::getBounds() const { return bounds_; }

Jacobian DiffDriveConstraint::getJacobian() const
{
  const Steps steps = computeSteps(position_vars_, base_cols_);

  Jacobian jac(static_cast<Eigen::Index>(value_rows_.size()), variables_->getRows());
  jac.reserve(non_zeros_);

  // (column, value) of one row's entries, before sorting by column
  std::vector<std::pair<Eigen::Index, double>> entries;
  for (std::size_t r = 0; r < value_rows_.size(); ++r)
  {
    const Row& row = value_rows_[r];
    const auto [first, last] = waypointSpan(row);

    // Accumulate each term's partials into the row's waypoints, slot (waypoint - first) * 3 + base joint
    std::vector<double> sums(static_cast<std::size_t>(3 * (last - first + 1)), 0.0);
    for (const Term& term : row.terms)
    {
      const StepPartials& partials = stepPartials(steps, term);
      const auto offset = static_cast<std::size_t>(3 * (term.step - first));
      for (std::size_t k = 0; k < STEP_PARTIALS; ++k)
        sums[offset + k] += term.weight * partials[k];
    }

    entries.clear();
    for (Eigen::Index waypoint = first; waypoint <= last; ++waypoint)
    {
      const Eigen::Index var_index = position_vars_[static_cast<std::size_t>(waypoint)]->getIndex();
      for (std::size_t k = 0; k < 3; ++k)
      {
        const double sum = sums[static_cast<std::size_t>(3 * (waypoint - first)) + k];
        entries.emplace_back(var_index + base_cols_[k], sum / row.divisor);
      }
    }
    std::sort(entries.begin(), entries.end(), [](const auto& a, const auto& b) { return a.first < b.first; });

    jac.startVec(static_cast<Eigen::Index>(r));
    for (const auto& [col, value] : entries)
      jac.insertBack(static_cast<Eigen::Index>(r), col) = value;
  }

  jac.finalize();  // NOLINT
  return selectRows(jac, row_map_);
}

DiffDriveNoSlipConstraint::DiffDriveNoSlipConstraint(const std::vector<std::shared_ptr<const Var>>& position_vars,
                                                     double tolerance,
                                                     const BaseJointNames& base_joints,
                                                     const Eigen::VectorXd& coeffs,
                                                     std::string name)
  : DiffDriveConstraint(std::move(name), "DiffDriveNoSlipConstraint", position_vars, base_joints, 2)
{
  if (!(tolerance >= 0.0))
    throw std::runtime_error("DiffDriveNoSlipConstraint: tolerance must be zero or positive");

  std::vector<Row> rows;
  std::vector<Bounds> bounds;
  for (Eigen::Index step = 0; step < stepCount(); ++step)
  {
    rows.push_back({ { { step, StepQuantity::kSlip, 1.0 } }, 1.0 });
    bounds.emplace_back(-tolerance, tolerance);
  }
  setRows("DiffDriveNoSlipConstraint", std::move(rows), std::move(bounds), coeffs);
}

DiffDriveWheelSpeedConstraint::DiffDriveWheelSpeedConstraint(
    const std::vector<std::shared_ptr<const Var>>& position_vars,
    double track_width,
    double max_wheel_speed,
    double dt,
    const BaseJointNames& base_joints,
    const Eigen::VectorXd& coeffs,
    std::string name)
  : DiffDriveConstraint(std::move(name), "DiffDriveWheelSpeedConstraint", position_vars, base_joints, 2)
{
  if (!(track_width > 0.0) || !std::isfinite(track_width))
    throw std::runtime_error("DiffDriveWheelSpeedConstraint: track_width must be finite and greater than zero");
  if (!(dt > 0.0) || !std::isfinite(dt))
    throw std::runtime_error("DiffDriveWheelSpeedConstraint: dt must be finite and greater than zero");
  if (!(max_wheel_speed >= 0.0))
    throw std::runtime_error("DiffDriveWheelSpeedConstraint: max_wheel_speed must be zero or positive");

  const double half_track = 0.5 * track_width;
  std::vector<Row> rows;
  std::vector<Bounds> bounds;
  // The right wheel for every step, then the left wheel
  for (const double side : { half_track, -half_track })
  {
    for (Eigen::Index step = 0; step < stepCount(); ++step)
    {
      rows.push_back({ { { step, StepQuantity::kArc, 1.0 }, { step, StepQuantity::kTurn, side } }, dt });
      bounds.emplace_back(-max_wheel_speed, max_wheel_speed);
    }
  }
  setRows("DiffDriveWheelSpeedConstraint", std::move(rows), std::move(bounds), coeffs);
}

DiffDriveAccelerationConstraint::DiffDriveAccelerationConstraint(
    const std::vector<std::shared_ptr<const Var>>& position_vars,
    double max_accel,
    double max_yaw_accel,
    double dt,
    bool from_rest,
    bool to_rest,
    const BaseJointNames& base_joints,
    const Eigen::VectorXd& coeffs,
    std::string name)
  // One step at least; without a standing step at either end, two to compare
  : DiffDriveConstraint(
        std::move(name),
        "DiffDriveAccelerationConstraint",
        position_vars,
        base_joints,
        std::max<std::size_t>(2, 3 - static_cast<std::size_t>(from_rest) - static_cast<std::size_t>(to_rest)))
{
  if (!(dt > 0.0) || !std::isfinite(dt))
    throw std::runtime_error("DiffDriveAccelerationConstraint: dt must be finite and greater than zero");
  if (!(max_accel >= 0.0) || !(max_yaw_accel >= 0.0))
    throw std::runtime_error("DiffDriveAccelerationConstraint: max_accel and max_yaw_accel must be zero or positive");

  // The steps with a standing step (-1) before and after them, as from_rest and to_rest ask
  std::vector<Eigen::Index> padded;
  if (from_rest)
    padded.push_back(-1);
  for (Eigen::Index step = 0; step < stepCount(); ++step)
    padded.push_back(step);
  if (to_rest)
    padded.push_back(-1);

  std::vector<Row> rows;
  std::vector<Bounds> bounds;
  // The change in forward speed between neighbouring steps, then the change in yaw rate
  for (const auto& [quantity, limit] :
       { std::pair{ StepQuantity::kForward, max_accel }, std::pair{ StepQuantity::kTurn, max_yaw_accel } })
  {
    for (std::size_t k = 0; k + 1 < padded.size(); ++k)
    {
      Row row{ {}, dt * dt };
      if (padded[k + 1] >= 0)
        row.terms.push_back({ padded[k + 1], quantity, 1.0 });
      if (padded[k] >= 0)
        row.terms.push_back({ padded[k], quantity, -1.0 });
      rows.push_back(std::move(row));
      bounds.emplace_back(-limit, limit);
    }
  }
  setRows("DiffDriveAccelerationConstraint", std::move(rows), std::move(bounds), coeffs);
}
}  // namespace trajopt_ifopt
