/**
 * @author Levi Armstrong
 * @date Jan 7, 2025
 *
 * @copyright Copyright (c) 2025, Southwest Research Institute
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
#include <trajopt_ifopt/variable_sets/nodes_variables.h>
#include <trajopt_ifopt/variable_sets/node.h>
#include <trajopt_ifopt/variable_sets/var.h>
#include <memory>

namespace trajopt_ifopt
{
namespace
{
/** @brief Throw if the node belongs to a NodesVariables, which caches its layout and bounds on assembly */
void throwIfAssembled(const NodesVariables* parent, const std::string& node_name, const std::string& action)
{
  if (parent != nullptr)
    throw std::runtime_error("Node: '" + node_name + "' cannot " + action + " after it is added to a NodesVariables");
}
}  // namespace

Node::Node(std::string node_name) : name_(std::move(node_name)) {}
Node::~Node() = default;

Node::Node(Node&& other) noexcept
  : name_(std::move(other.name_))
  , vars_(std::move(other.vars_))
  , vars_by_name_(std::move(other.vars_by_name_))
  , length_(other.length_)
  , parent_(other.parent_)
{
  for (auto& var : vars_)
    var->parent_ = this;
}

Node& Node::operator=(Node&& other) noexcept
{
  if (this == &other)
    return *this;

  name_ = std::move(other.name_);
  vars_ = std::move(other.vars_);
  vars_by_name_ = std::move(other.vars_by_name_);
  length_ = other.length_;
  parent_ = other.parent_;
  for (auto& var : vars_)
    var->parent_ = this;
  return *this;
}

const std::string& Node::getName() const { return name_; }
const NodesVariables* Node::getParent() const { return parent_; }

bool Node::hasVar(const std::string& name) const { return (vars_by_name_.find(name) != vars_by_name_.end()); }

std::shared_ptr<const Var> Node::addVar(const std::string& name, double value, Bounds bounds)
{
  throwIfAssembled(parent_, name_, "add variables");
  vars_.emplace_back(std::make_shared<Var>(length_, name, value, bounds, this));
  vars_by_name_[name] = vars_.back();
  length_ += 1;
  return vars_.back();
}

std::shared_ptr<const Var> Node::addVar(const std::string& name,
                                        const std::vector<std::string>& child_names,
                                        const Eigen::VectorXd& values,
                                        const std::vector<Bounds>& bounds)
{
  throwIfAssembled(parent_, name_, "add variables");
  vars_.emplace_back(std::make_shared<Var>(length_, name, child_names, values, bounds, this));
  vars_by_name_[name] = vars_.back();
  length_ += static_cast<Eigen::Index>(child_names.size());
  return vars_.back();
}

std::shared_ptr<const Var> Node::getVar(const std::string& name) const { return vars_by_name_.at(name); }

void Node::setVarBounds(const std::string& name, const std::vector<Bounds>& bounds)
{
  throwIfAssembled(parent_, name_, "change bounds");
  vars_by_name_.at(name)->setBounds(bounds);
}

Eigen::VectorXd Node::getValues() const
{
  std::vector<double> values;
  values.reserve(static_cast<std::size_t>(length_));
  for (const auto& var : vars_)
  {
    const Eigen::VectorXd& value = var->value();
    values.insert(values.end(), value.data(), value.data() + value.size());
  }
  return Eigen::Map<Eigen::VectorXd>(values.data(), static_cast<Eigen::Index>(values.size()));
}

std::vector<Bounds> Node::getBounds() const
{
  std::vector<Bounds> bounds;
  for (const auto& var : vars_)
  {
    const std::vector<Bounds>& var_bounds = var->bounds();
    bounds.insert(bounds.end(), var_bounds.begin(), var_bounds.end());
  }
  return bounds;
}

Eigen::Index Node::size() const { return length_; }

void Node::setVariables(const Eigen::Ref<const Eigen::VectorXd>& x)
{
  for (auto& var : vars_)
    var->setVariables(x);
}

void Node::incrementIndex(Eigen::Index value)
{
  for (auto& var : vars_)
    var->incrementIndex(value);
}
}  // namespace trajopt_ifopt
