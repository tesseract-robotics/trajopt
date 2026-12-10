/**
 * @file sqp_callback.h
 * @brief Contains the base class for SQP callbacks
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
#ifndef TRAJOPT_SQP_INCLUDE_SQP_CALLBACK_H_
#define TRAJOPT_SQP_INCLUDE_SQP_CALLBACK_H_

#include <memory>

namespace trajopt_sqp
{
class QPProblem;
struct SQPResults;
/**
 * @brief Base class for callbacks called during the SQP routine
 */
class SQPCallback
{
public:
  using Ptr = std::shared_ptr<SQPCallback>;
  using ConstPtr = std::shared_ptr<const SQPCallback>;

  virtual ~SQPCallback() = default;

  /**
   * @brief This is the function called during the SQP
   * @details It is called once before the first trial, with overall_iteration 0. The problem and best_* describe the
   * initial point, new_* and trial_accepted describe no trial, and the convexified QP is not yet built for this
   * solve: do not read it.
   * It is then called after every evaluated trial. The problem's variables and component state are at the trial,
   * new_* describe the trial, best_* the last accepted iterate, and trial_accepted the trust region decision. The
   * problem's convexified QP is still the one built at the last accepted iterate. SQPResults::isNewIterate() tells the
   * initial point and accepted trials from rejected trials.
   * A trial whose predicted decrease ends the penalty iteration is not evaluated and gets no call.
   * Online planning that drives stepSQPSolver() gets the initial call by calling callCallbacks() after init() returns
   * true.
   * @param problem The QP problem being optimized
   * @param sqp_results The latest SQPResults
   * @return Returning false stops the optimization; an accepted trial is then not applied
   */
  virtual bool execute(const QPProblem& problem, const SQPResults& sqp_results) = 0;
};
}  // namespace trajopt_sqp

#endif
