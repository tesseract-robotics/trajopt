/**
 * @file utils_unit.cpp
 * @brief TrajOpt IFOPT utils unit tests
 *
 * @author Levi Armstrong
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
#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <cmath>
#include <ctime>
#include <limits>
#include <gtest/gtest.h>
TRAJOPT_IGNORE_WARNINGS_POP
#include <trajopt_ifopt/core/bounds.h>
#include <trajopt_ifopt/utils/ifopt_utils.h>
#include <trajopt_common/utils.hpp>
#include <tesseract/common/logging.h>

using namespace trajopt_ifopt;
using namespace std;

TEST(UtilsUnit, toBoundsMatrixX2d)  // NOLINT
{
  TESSERACT_LOG_DEBUG("UtilsUnit, toBoundsMatrixX2d");

  Eigen::MatrixX2d input_bounds(5, 2);
  input_bounds << -1, 1, -2, 2, -3, 3, -4, 4, -5, 5;
  std::vector<Bounds> results = toBounds(input_bounds);

  // Check that the results are the correct size
  EXPECT_EQ(results.size(), input_bounds.rows());

  // Check that all bounds were set correctly
  for (Eigen::Index i = 0; i < input_bounds.rows(); i++)
  {
    EXPECT_EQ(input_bounds(i, 0), results[static_cast<std::size_t>(i)].getLower());
    EXPECT_EQ(input_bounds(i, 1), results[static_cast<std::size_t>(i)].getUpper());
  }
}

TEST(UtilsUnit, toBoundsVectorXd)  // NOLINT
{
  TESSERACT_LOG_DEBUG("UtilsUnit, toBoundsVectorXd");

  Eigen::VectorXd lower_bounds(5);
  Eigen::VectorXd upper_bounds(5);
  lower_bounds << -1, -2, -3, -4, -5;
  upper_bounds << 1, 2, 3, 4, 5;
  std::vector<Bounds> results = toBounds(lower_bounds, upper_bounds);

  // Check that the results are the correct size
  EXPECT_EQ(results.size(), lower_bounds.rows());

  // Check that all bounds were set correctly
  for (Eigen::Index i = 0; i < lower_bounds.rows(); i++)
  {
    EXPECT_EQ(lower_bounds(i), results[static_cast<std::size_t>(i)].getLower());
    EXPECT_EQ(upper_bounds(i), results[static_cast<std::size_t>(i)].getUpper());
  }
}

TEST(UtilsUnit, interpolate)  // NOLINT
{
  TESSERACT_LOG_DEBUG("UtilsUnit, interpolate");

  const Eigen::VectorXd start = Eigen::VectorXd::Zero(10);
  const Eigen::VectorXd end = Eigen::VectorXd::Ones(10);
  std::vector<Eigen::VectorXd> results = interpolate(start, end, 11);

  // Check size
  EXPECT_EQ(results.size(), 11);

  // Check that the start and end are correct
  EXPECT_TRUE(start.isApprox(results.front()));
  EXPECT_TRUE(end.isApprox(results.back()));

  // Check that intermediate results are correct
  EXPECT_TRUE(results[2].isApprox(Eigen::VectorXd::Ones(10) * 0.2));
  EXPECT_TRUE(results[5].isApprox(Eigen::VectorXd::Ones(10) * 0.5));
  EXPECT_TRUE(results[7].isApprox(Eigen::VectorXd::Ones(10) * 0.7));
}

/** @brief Tests getClosestValidPoint: Input within Finite bounds*/
TEST(UtilsUnit, getClosestValidPoint1)  // NOLINT
{
  const Bounds bound(-2.0, 2.0);
  const std::vector<Bounds> bounds(3, bound);
  const Eigen::VectorXd input = Eigen::VectorXd::Ones(3) * 1.0;
  const Eigen::VectorXd output = getClosestValidPoint(input, bounds);
  EXPECT_TRUE(output.isApprox(input));
}

/** @brief Tests getClosestValidPoint: Input greater than Finite bounds*/
TEST(UtilsUnit, getClosestValidPoint2)  // NOLINT
{
  const Bounds bound(-2.0, 2.0);
  const std::vector<Bounds> bounds(3, bound);
  const Eigen::VectorXd input = Eigen::VectorXd::Ones(3) * 3.0;
  const Eigen::VectorXd output = getClosestValidPoint(input, bounds);
  const Eigen::VectorXd desired_results = Eigen::VectorXd::Ones(3) * 2.0;
  EXPECT_TRUE(output.isApprox(desired_results));
}

/** @brief Tests getClosestValidPoint: Input less than Finite bounds*/
TEST(UtilsUnit, getClosestValidPoint3)  // NOLINT
{
  const Bounds bound(-2.0, 2.0);
  const std::vector<Bounds> bounds(3, bound);
  const Eigen::VectorXd input = Eigen::VectorXd::Ones(3) * -3.0;
  const Eigen::VectorXd output = getClosestValidPoint(input, bounds);
  const Eigen::VectorXd desired_results = Eigen::VectorXd::Ones(3) * -2.0;
  EXPECT_TRUE(output.isApprox(desired_results));
}

/** @brief Tests getClosestValidPoint: Input within BoundGreaterZero*/
TEST(UtilsUnit, getClosestValidPoint4)  // NOLINT
{
  const Bounds bound(BoundGreaterZero);
  const std::vector<Bounds> bounds(3, bound);
  const Eigen::VectorXd input = Eigen::VectorXd::Ones(3) * 3.0e6;
  const Eigen::VectorXd output = getClosestValidPoint(input, bounds);
  EXPECT_TRUE(output.isApprox(input));
}

/** @brief Tests getClosestValidPoint: Input within BoundSmallerZero*/
TEST(UtilsUnit, getClosestValidPoint5)  // NOLINT
{
  const Bounds bound(BoundSmallerZero);
  const std::vector<Bounds> bounds(3, bound);
  const Eigen::VectorXd input = Eigen::VectorXd::Ones(3) * -3.0e6;
  const Eigen::VectorXd output = getClosestValidPoint(input, bounds);
  EXPECT_TRUE(output.isApprox(input));
}

/** @brief Tests calcBoundsViolations*/
TEST(UtilsUnit, calcBoundsErrorsAndViolations)  // NOLINT
{
  {  // BoundSmallerZero Outside bounds
    const Bounds bound(BoundSmallerZero);
    const std::vector<Bounds> bounds(3, bound);
    const Eigen::VectorXd input = Eigen::VectorXd::Constant(3, 3.5);
    Eigen::VectorXd output(3);
    calcBoundsErrors(output, input, bounds);
    EXPECT_TRUE(output.isApprox(input));
    Eigen::VectorXd output2(3);
    calcBoundsViolations(output2, input, bounds);
    EXPECT_TRUE(output2.isApprox(output.cwiseAbs()));
  }

  {  // BoundSmallerZero Inside bounds
    const Bounds bound(BoundSmallerZero);
    const std::vector<Bounds> bounds(3, bound);
    const Eigen::VectorXd input = Eigen::VectorXd::Constant(3, -3.5);
    Eigen::VectorXd output(3);
    calcBoundsErrors(output, input, bounds);
    EXPECT_TRUE(output.isApprox(Eigen::VectorXd::Zero(3)));
    Eigen::VectorXd output2(3);
    calcBoundsViolations(output2, input, bounds);
    EXPECT_TRUE(output2.isApprox(output.cwiseAbs()));
  }

  {  // BoundGreaterZero Outside Bounds
    const Bounds bound(BoundGreaterZero);
    const std::vector<Bounds> bounds(3, bound);
    const Eigen::VectorXd input = Eigen::VectorXd::Constant(3, -3.5);
    Eigen::VectorXd output(3);
    calcBoundsErrors(output, input, bounds);
    EXPECT_TRUE(output.isApprox(input));
    Eigen::VectorXd output2(3);
    calcBoundsViolations(output2, input, bounds);
    EXPECT_TRUE(output2.isApprox(output.cwiseAbs()));
  }

  {  // BoundGreaterZero Inside Bounds
    const Bounds bound(BoundGreaterZero);
    const std::vector<Bounds> bounds(3, bound);
    const Eigen::VectorXd input = Eigen::VectorXd::Constant(3, 3.5);
    Eigen::VectorXd output(3);
    calcBoundsErrors(output, input, bounds);
    EXPECT_TRUE(output.isApprox(Eigen::VectorXd::Zero(3)));
    Eigen::VectorXd output2(3);
    calcBoundsViolations(output2, input, bounds);
    EXPECT_TRUE(output2.isApprox(output.cwiseAbs()));
  }

  {  // BoundZero Outside Bounds Positive
    const Bounds bound(BoundZero);
    const std::vector<Bounds> bounds(3, bound);
    const Eigen::VectorXd input = Eigen::VectorXd::Constant(3, 3.5);
    Eigen::VectorXd output(3);
    calcBoundsErrors(output, input, bounds);
    EXPECT_TRUE(output.isApprox(input));
    Eigen::VectorXd output2(3);
    calcBoundsViolations(output2, input, bounds);
    EXPECT_TRUE(output2.isApprox(output.cwiseAbs()));
  }

  {  // BoundZero Outside Bounds Negative
    const Bounds bound(BoundZero);
    const std::vector<Bounds> bounds(3, bound);
    const Eigen::VectorXd input = Eigen::VectorXd::Constant(3, -3.5);
    Eigen::VectorXd output(3);
    calcBoundsErrors(output, input, bounds);
    EXPECT_TRUE(output.isApprox(input));
    Eigen::VectorXd output2(3);
    calcBoundsViolations(output2, input, bounds);
    EXPECT_TRUE(output2.isApprox(output.cwiseAbs()));
  }

  {  // BoundZero Inside Bounds
    const Bounds bound(BoundZero);
    const std::vector<Bounds> bounds(3, bound);
    const Eigen::VectorXd input = Eigen::VectorXd::Zero(3);
    Eigen::VectorXd output(3);
    calcBoundsErrors(output, input, bounds);
    EXPECT_TRUE(output.isApprox(input));
    Eigen::VectorXd output2(3);
    calcBoundsViolations(output2, input, bounds);
    EXPECT_TRUE(output2.isApprox(output.cwiseAbs()));
  }

  {  // Custom Outside Bounds Positive
    const Bounds bound(-3, 6);
    const std::vector<Bounds> bounds(3, bound);
    const Eigen::VectorXd input = Eigen::VectorXd::Constant(3, -3.5);
    Eigen::VectorXd output(3);
    calcBoundsErrors(output, input, bounds);
    const Eigen::VectorXd viol = Eigen::VectorXd::Constant(3, -0.5);
    EXPECT_TRUE(output.isApprox(viol));
    Eigen::VectorXd output2(3);
    calcBoundsViolations(output2, input, bounds);
    EXPECT_TRUE(output2.isApprox(output.cwiseAbs()));
  }

  {  // Custom Outside Bounds Negative
    const Bounds bound(-3, 6);
    const std::vector<Bounds> bounds(3, bound);
    const Eigen::VectorXd input = Eigen::VectorXd::Constant(3, 6.5);
    Eigen::VectorXd output(3);
    calcBoundsErrors(output, input, bounds);
    const Eigen::VectorXd viol = Eigen::VectorXd::Constant(3, 0.5);
    EXPECT_TRUE(output.isApprox(viol));
    Eigen::VectorXd output2(3);
    calcBoundsViolations(output2, input, bounds);
    EXPECT_TRUE(output2.isApprox(output.cwiseAbs()));
  }

  {  // Custom Inside Bounds
    const Bounds bound(-3, 6);
    const std::vector<Bounds> bounds(3, bound);
    const Eigen::VectorXd input = Eigen::VectorXd::Constant(3, 1);
    Eigen::VectorXd output(3);
    calcBoundsErrors(output, input, bounds);
    EXPECT_TRUE(output.isApprox(Eigen::VectorXd::Zero(3)));
    Eigen::VectorXd output2(3);
    calcBoundsViolations(output2, input, bounds);
    EXPECT_TRUE(output2.isApprox(output.cwiseAbs()));
  }
}

TEST(UtilsUnit, NaNValueIsAnInfiniteViolation)  // NOLINT
{
  const std::vector<Bounds> bounds(3, Bounds(-1, 1));
  Eigen::VectorXd input(3);
  input << std::numeric_limits<double>::quiet_NaN(), 0.5, 2.0;

  Eigen::VectorXd violations(3);
  calcBoundsViolations(violations, input, bounds);
  EXPECT_TRUE(std::isinf(violations[0]) && violations[0] > 0);
  EXPECT_EQ(violations[1], 0.0);
  EXPECT_EQ(violations[2], 1.0);

  Eigen::VectorXd errors(3);
  calcBoundsErrors(errors, input, bounds);
  EXPECT_TRUE(std::isnan(errors[0]));
  EXPECT_EQ(errors[1], 0.0);
  EXPECT_EQ(errors[2], 1.0);
}

////////////////////////////////////////////////////////////////////

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
