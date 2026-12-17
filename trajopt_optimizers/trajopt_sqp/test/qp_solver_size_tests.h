/**
 * @file qp_solver_size_tests.h
 * @brief Tests of the sizes a QPSolver is initialized with, typed on the solver and instantiated per solver
 *
 * @author Jelle Feringa
 * @date December 9, 2026
 *
 * @copyright Copyright (c) 2026, Jelle Feringa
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
#ifndef TRAJOPT_SQP_TEST_QP_SOLVER_SIZE_TESTS_H
#define TRAJOPT_SQP_TEST_QP_SOLVER_SIZE_TESTS_H

#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <algorithm>
#include <memory>
#include <vector>
TRAJOPT_IGNORE_WARNINGS_POP

#include <trajopt_ifopt/core/eigen_types.h>
#include <trajopt_sqp/qp_size_mismatch_error.h>
#include <trajopt_sqp/qp_solver.h>

namespace trajopt_sqp::test
{
/** @brief The size init() is called with in these tests */
constexpr Eigen::Index kSizeTestVars = 3;
constexpr Eigen::Index kSizeTestCnts = 2;

/**
 * @brief Separates x = 1, the solution of the one-variable test QP, from x = 5, its solution had a rejected lower
 * bound of 5 been applied. Both solvers converge to well within it: their eps_abs is 1e-4.
 */
constexpr double kSizeTestSolutionTol = 1e-2;

/** @brief Expect update() to throw a QPSizeMismatchError carrying the given input and sizes */
template <typename Update>
void expectSizeMismatch(Update update, QPInput input, Eigen::Index expected, Eigen::Index actual)
{
  try
  {
    update();
    ADD_FAILURE() << "no QPSizeMismatchError thrown";
  }
  catch (const QPSizeMismatchError& e)
  {
    EXPECT_EQ(e.input(), input);
    EXPECT_EQ(e.expected(), expected);
    EXPECT_EQ(e.actual(), actual);
  }
}

/**
 * @brief A row-major matrix of the given size with ones on its diagonal
 * @details Built from triplets: SparseMatrix::setIdentity() asserts a square matrix.
 */
inline trajopt_ifopt::Jacobian makeIdentityLike(Eigen::Index rows, Eigen::Index cols)
{
  std::vector<Eigen::Triplet<double>> diagonal;
  for (Eigen::Index i = 0; i < std::min(rows, cols); ++i)
    diagonal.emplace_back(i, i, 1.0);
  trajopt_ifopt::Jacobian matrix(rows, cols);
  matrix.setFromTriplets(diagonal.begin(), diagonal.end());
  return matrix;
}

template <typename Solver>
class QPSolverSizeTest : public ::testing::Test
{
protected:
  /** @brief Held through the base class: the sizes are part of the QPSolver interface */
  std::shared_ptr<QPSolver> solver_{ std::make_shared<Solver>() };
};

TYPED_TEST_SUITE_P(QPSolverSizeTest);

TYPED_TEST_P(QPSolverSizeTest, SizesAreThoseOfInit)  // NOLINT
{
  QPSolver& solver = *this->solver_;
  EXPECT_EQ(solver.getNumVars(), 0);
  EXPECT_EQ(solver.getNumConstraints(), 0);

  ASSERT_TRUE(solver.init(kSizeTestVars, kSizeTestCnts));
  EXPECT_EQ(solver.getNumVars(), kSizeTestVars);
  EXPECT_EQ(solver.getNumConstraints(), kSizeTestCnts);

  ASSERT_TRUE(solver.clear());
  EXPECT_EQ(solver.getNumVars(), 0);
  EXPECT_EQ(solver.getNumConstraints(), 0);

  ASSERT_TRUE(solver.init(kSizeTestCnts, kSizeTestVars));
  EXPECT_EQ(solver.getNumVars(), kSizeTestCnts);
  EXPECT_EQ(solver.getNumConstraints(), kSizeTestVars);
}

TYPED_TEST_P(QPSolverSizeTest, RightSizesAreAccepted)  // NOLINT
{
  QPSolver& solver = *this->solver_;
  ASSERT_TRUE(solver.init(kSizeTestVars, kSizeTestCnts));
  EXPECT_NO_THROW(solver.updateHessianMatrix(makeIdentityLike(kSizeTestVars, kSizeTestVars)));
  EXPECT_NO_THROW(solver.updateGradient(Eigen::VectorXd::Zero(kSizeTestVars)));
  EXPECT_NO_THROW(solver.updateLinearConstraintsMatrix(makeIdentityLike(kSizeTestCnts, kSizeTestVars)));
  EXPECT_NO_THROW(solver.updateLowerBound(Eigen::VectorXd::Zero(kSizeTestCnts)));
  EXPECT_NO_THROW(solver.updateUpperBound(Eigen::VectorXd::Ones(kSizeTestCnts)));
  EXPECT_NO_THROW(solver.updateBounds(Eigen::VectorXd::Zero(kSizeTestCnts), Eigen::VectorXd::Ones(kSizeTestCnts)));
}

TYPED_TEST_P(QPSolverSizeTest, HessianOfWrongSizeThrows)  // NOLINT
{
  QPSolver& solver = *this->solver_;
  ASSERT_TRUE(solver.init(kSizeTestVars, kSizeTestVars));
  expectSizeMismatch([&] { solver.updateHessianMatrix(makeIdentityLike(kSizeTestVars + 1, kSizeTestVars)); },
                     QPInput::kHessianRows,
                     kSizeTestVars,
                     kSizeTestVars + 1);
  expectSizeMismatch([&] { solver.updateHessianMatrix(makeIdentityLike(kSizeTestVars, kSizeTestVars + 1)); },
                     QPInput::kHessianCols,
                     kSizeTestVars,
                     kSizeTestVars + 1);
}

TYPED_TEST_P(QPSolverSizeTest, GradientOfWrongSizeThrows)  // NOLINT
{
  QPSolver& solver = *this->solver_;
  ASSERT_TRUE(solver.init(kSizeTestVars, kSizeTestCnts));
  expectSizeMismatch([&] { solver.updateGradient(Eigen::VectorXd::Zero(kSizeTestCnts)); },
                     QPInput::kGradient,
                     kSizeTestVars,
                     kSizeTestCnts);
}

TYPED_TEST_P(QPSolverSizeTest, BoundOfWrongSizeThrows)  // NOLINT
{
  QPSolver& solver = *this->solver_;
  ASSERT_TRUE(solver.init(kSizeTestVars, kSizeTestCnts));
  const Eigen::VectorXd right = Eigen::VectorXd::Zero(kSizeTestCnts);
  const Eigen::VectorXd wrong = Eigen::VectorXd::Zero(kSizeTestVars);
  expectSizeMismatch([&] { solver.updateLowerBound(wrong); }, QPInput::kLowerBound, kSizeTestCnts, kSizeTestVars);
  expectSizeMismatch([&] { solver.updateUpperBound(wrong); }, QPInput::kUpperBound, kSizeTestCnts, kSizeTestVars);
  expectSizeMismatch([&] { solver.updateBounds(wrong, right); }, QPInput::kLowerBound, kSizeTestCnts, kSizeTestVars);
  expectSizeMismatch([&] { solver.updateBounds(right, wrong); }, QPInput::kUpperBound, kSizeTestCnts, kSizeTestVars);
}

TYPED_TEST_P(QPSolverSizeTest, ConstraintMatrixOfWrongSizeThrows)  // NOLINT
{
  QPSolver& solver = *this->solver_;
  ASSERT_TRUE(solver.init(kSizeTestVars, kSizeTestCnts));
  expectSizeMismatch([&] { solver.updateLinearConstraintsMatrix(makeIdentityLike(kSizeTestVars, kSizeTestVars)); },
                     QPInput::kConstraintMatrixRows,
                     kSizeTestCnts,
                     kSizeTestVars);
  expectSizeMismatch([&] { solver.updateLinearConstraintsMatrix(makeIdentityLike(kSizeTestCnts, kSizeTestCnts)); },
                     QPInput::kConstraintMatrixCols,
                     kSizeTestVars,
                     kSizeTestCnts);
}

TYPED_TEST_P(QPSolverSizeTest, RejectedBoundsLeaveTheProblemAsItWas)  // NOLINT
{
  // Minimize x^2 - 2x subject to -10 <= x <= 10, which is solved by x = 1
  QPSolver& solver = *this->solver_;
  ASSERT_TRUE(solver.init(1, 1));
  solver.updateHessianMatrix(makeIdentityLike(1, 1));
  solver.updateGradient(Eigen::VectorXd::Constant(1, -2.0));
  solver.updateLinearConstraintsMatrix(makeIdentityLike(1, 1));
  solver.updateBounds(Eigen::VectorXd::Constant(1, -10.0), Eigen::VectorXd::Constant(1, 10.0));
  ASSERT_TRUE(solver.solve());
  EXPECT_NEAR(solver.getSolution()[0], 1.0, kSizeTestSolutionTol);

  // The lower bound alone is of the right size; applied, it would move the solution to x = 5
  EXPECT_THROW(solver.updateBounds(Eigen::VectorXd::Constant(1, 5.0), Eigen::VectorXd::Constant(2, 10.0)),
               QPSizeMismatchError);
  ASSERT_TRUE(solver.solve());
  EXPECT_NEAR(solver.getSolution()[0], 1.0, kSizeTestSolutionTol);
}

REGISTER_TYPED_TEST_SUITE_P(QPSolverSizeTest,
                            SizesAreThoseOfInit,
                            RightSizesAreAccepted,
                            HessianOfWrongSizeThrows,
                            GradientOfWrongSizeThrows,
                            BoundOfWrongSizeThrows,
                            ConstraintMatrixOfWrongSizeThrows,
                            RejectedBoundsLeaveTheProblemAsItWas);
}  // namespace trajopt_sqp::test

#endif
