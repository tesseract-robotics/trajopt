/**
 * @file cartesian_error_plotter.cpp
 * @brief A callback to plot cartesian constraints
 *
 * @author Matthew Powelson
 * @date May 18, 2020
 *
 * @copyright Copyright (c) 2020, Southwest Research Institute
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
#include <trajopt_sqp/callbacks/cartesian_error_plotter.h>
#include <trajopt_sqp/types.h>

#include <trajopt_ifopt/constraints/cartesian_position_constraint.h>

#include <tesseract/scene_graph/link.h>

#include <tesseract/visualization/visualization.h>
#include <tesseract/visualization/markers/arrow_marker.h>
#include <tesseract/visualization/markers/axis_marker.h>

using namespace trajopt_sqp;

CartesianErrorPlottingCallback::CartesianErrorPlottingCallback(
    std::shared_ptr<tesseract::visualization::Visualization> plotter)
  : plotter_(std::move(plotter))
{
}

void CartesianErrorPlottingCallback::plot(const QPProblem& /*problem*/)
{
  for (const auto& cnt : cart_position_cnts_)
  {
    Eigen::Isometry3d current_pose = cnt->getCurrentPose();
    Eigen::Isometry3d target_pose = cnt->getTargetPose();

    if (plotter_)
    {
      tesseract::visualization::AxisMarker m1(current_pose);
      m1.setScale(Eigen::Vector3d::Constant(0.05));
      plotter_->plotMarker(m1);

      tesseract::visualization::AxisMarker m2(target_pose);
      m2.setScale(Eigen::Vector3d::Constant(0.05));
      plotter_->plotMarker(m2);

      tesseract::visualization::ArrowMarker m3(current_pose.translation(), target_pose.translation());
      m3.material = std::make_shared<tesseract::scene_graph::Material>("cart_pose_error_material");
      m3.material->color << 1, 0, 1, 1;
      plotter_->plotMarker(m3);
    }
  }
}

void CartesianErrorPlottingCallback::addConstraintSet(
    const std::shared_ptr<const trajopt_ifopt::CartPosConstraint>& cart_position_cnt)
{
  cart_position_cnts_.push_back(cart_position_cnt);
}

void CartesianErrorPlottingCallback::addConstraintSet(
    const std::vector<std::shared_ptr<const trajopt_ifopt::CartPosConstraint>>& cart_position_cnts)
{
  for (const auto& cnt : cart_position_cnts)
    cart_position_cnts_.push_back(cnt);
}

bool CartesianErrorPlottingCallback::execute(const QPProblem& problem, const trajopt_sqp::SQPResults& sqp_results)
{
  if (sqp_results.isNewIterate())
    plot(problem);
  return true;
}
