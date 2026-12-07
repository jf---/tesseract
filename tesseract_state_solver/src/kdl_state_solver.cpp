/**
 * @file kdl_state_solver.cpp
 * @brief Tesseract scene graph kdl solver implementation.
 *
 * @author Levi Armstrong
 * @date Dec 18, 2017
 * @version TODO
 * @bug No known bugs
 *
 * @copyright Copyright (c) 2017, Southwest Research Institute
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
#include <tesseract_common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <console_bridge/console.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract_common/utils.h>
#include <tesseract_scene_graph/graph.h>
#include <tesseract_scene_graph/link.h>
#include <tesseract_scene_graph/joint.h>
#include <tesseract_scene_graph/kdl_parser.h>
#include <tesseract_state_solver/kdl/kdl_state_solver.h>

namespace tesseract_scene_graph
{
using Eigen::MatrixXd;
using Eigen::VectorXd;

// This is compared directory to the OFKT state solver results so disable code coverage

// LCOV_EXCL_START

thread_local KDL::JntArray KDLStateSolver::kdl_joints_cache;  // NOLINT
/// DONE ///
StateSolver::UPtr KDLStateSolver::clone() const { return std::make_unique<KDLStateSolver>(*this); }
/// DONE ///
KDLStateSolver::KDLStateSolver(const tesseract_scene_graph::SceneGraph& scene_graph)
{
  if (scene_graph.isEmpty())
    throw std::runtime_error("Cannot create a state solver form empty scene!");

  data_ = tesseract_scene_graph::parseSceneGraph(scene_graph);
  processKDLData(scene_graph);
}
/// DONE ///
KDLStateSolver::KDLStateSolver(const tesseract_scene_graph::SceneGraph& scene_graph, KDLTreeData data)
  : data_(std::move(data))
{
  processKDLData(scene_graph);
}
/// DONE ///
KDLStateSolver::KDLStateSolver(const KDLStateSolver& other) { *this = other; }
/// DONE ///
KDLStateSolver& KDLStateSolver::operator=(const KDLStateSolver& other)
{
  current_state_ = other.current_state_;
  data_ = other.data_;
  joint_to_qnr_ = other.joint_to_qnr_;
  joint_qnr_ = other.joint_qnr_;
  kdl_jnt_array_ = other.kdl_jnt_array_;
  limits_ = other.limits_;
  mimic_joint_to_qnr_ = other.mimic_joint_to_qnr_;
  mimic_joint_qnr_ = other.mimic_joint_qnr_;
  jac_solver_ = std::make_unique<KDL::TreeJntToJacSolver>(data_.tree);
  return *this;
}
/// DONE ///
void KDLStateSolver::setState(const Eigen::Ref<const Eigen::VectorXd>& joint_values,
                              const tesseract_common::TransformMap& /*floating_joint_values*/)
{
  assert(static_cast<Eigen::Index>(data_.active_joint_names.size()) == joint_values.size());
  for (auto i = 0U; i < data_.active_joint_names.size(); ++i)
  {
    if (setJointValuesHelper(kdl_jnt_array_, data_.active_joint_names[i], joint_values[i]))
      current_state_.joints[data_.active_joint_names[i]] = joint_values[i];
  }

  // Update any mimic joints in the SceneState, setJointValuesHelper updated them in kdl_jnt_array_
  calculateMimicJointsHelper(current_state_);

  static const Eigen::Isometry3d parent_frame{ Eigen::Isometry3d::Identity() };

  // NOLINTNEXTLINE(clang-analyzer-core.UndefinedBinaryOperatorResult)
  calculateTransforms(current_state_.link_transforms,
                      current_state_.joint_transforms,
                      kdl_jnt_array_,
                      data_.tree.getRootSegment(),
                      parent_frame);
}
/// DONE ///
void KDLStateSolver::setState(const std::unordered_map<std::string, double>& joint_values,
                              const tesseract_common::TransformMap& /*floating_joint_values*/)
{
  for (const auto& joint : joint_values)
  {
    if (setJointValuesHelper(kdl_jnt_array_, joint.first, joint.second))
      current_state_.joints[joint.first] = joint.second;
  }

  // Update any mimic joints in the SceneState, setJointValuesHelper updated them in kdl_jnt_array_
  calculateMimicJointsHelper(current_state_);

  static const Eigen::Isometry3d parent_frame{ Eigen::Isometry3d::Identity() };

  // NOLINTNEXTLINE(clang-analyzer-core.UndefinedBinaryOperatorResult)
  calculateTransforms(current_state_.link_transforms,
                      current_state_.joint_transforms,
                      kdl_jnt_array_,
                      data_.tree.getRootSegment(),
                      parent_frame);
}
/// DONE ///
void KDLStateSolver::setState(const std::vector<std::string>& joint_names,
                              const Eigen::Ref<const Eigen::VectorXd>& joint_values,
                              const tesseract_common::TransformMap& /*floating_joint_values*/)
{
  assert(static_cast<Eigen::Index>(joint_names.size()) == joint_values.size());
  for (auto i = 0U; i < joint_names.size(); ++i)
  {
    if (setJointValuesHelper(kdl_jnt_array_, joint_names[i], joint_values[i]))
      current_state_.joints[joint_names[i]] = joint_values[i];
  }

  calculateMimicJointsHelper(current_state_);

  static const Eigen::Isometry3d parent_frame{ Eigen::Isometry3d::Identity() };

  // NOLINTNEXTLINE(clang-analyzer-core.UndefinedBinaryOperatorResult)
  calculateTransforms(current_state_.link_transforms,
                      current_state_.joint_transforms,
                      kdl_jnt_array_,
                      data_.tree.getRootSegment(),
                      parent_frame);
}
/// DONE ///
void KDLStateSolver::setState(const tesseract_common::TransformMap& /*floating_joint_values*/)
{
  throw std::runtime_error("KDLStateSolver, not supported!");
}
/// DONE ///
SceneState KDLStateSolver::getState(const Eigen::Ref<const Eigen::VectorXd>& joint_values,
                                    const tesseract_common::TransformMap& /*floating_joint_values*/) const
{
  SceneState state{ current_state_ };

  if (kdl_joints_cache.rows() != kdl_jnt_array_.rows())
    kdl_joints_cache = kdl_jnt_array_;
  else
    kdl_joints_cache.data.noalias() = kdl_jnt_array_.data;

  for (auto i = 0U; i < data_.active_joint_names.size(); ++i)
  {
    // Mimic Joints will automatically be updated in the kdl_joints_cache by setJointValuesHelper
    if (setJointValuesHelper(kdl_joints_cache, data_.active_joint_names[i], joint_values[i]))
      state.joints[data_.active_joint_names[i]] = joint_values[i];
  }

  // calculateTransforms uses only the kdl data to calculate frames,
  // But since the state is returned, we need to calculate mimic positions again
  calculateMimicJointsHelper(state);

  static const Eigen::Isometry3d parent_frame{ Eigen::Isometry3d::Identity() };

  // NOLINTNEXTLINE(clang-analyzer-core.UndefinedBinaryOperatorResult)
  calculateTransforms(
      state.link_transforms, state.joint_transforms, kdl_joints_cache, data_.tree.getRootSegment(), parent_frame);
  return state;
}
/// DONE ///
SceneState KDLStateSolver::getState(const std::unordered_map<std::string, double>& joint_values,
                                    const tesseract_common::TransformMap& /*floating_joint_values*/) const
{
  SceneState state{ current_state_ };

  if (kdl_joints_cache.rows() != kdl_jnt_array_.rows())
    kdl_joints_cache = kdl_jnt_array_;
  else
    kdl_joints_cache.data.noalias() = kdl_jnt_array_.data;

  for (const auto& joint : joint_values)
  {
    // Mimic Joints will automatically be updated in the kdl_joints_cache by setJointValuesHelper
    if (setJointValuesHelper(kdl_joints_cache, joint.first, joint.second))
      state.joints[joint.first] = joint.second;
  }

  // calculateTransforms uses only the kdl data to calculate frames,
  // But since the state is returned, we need to calculate mimic positions again
  calculateMimicJointsHelper(state);

  static const Eigen::Isometry3d parent_frame{ Eigen::Isometry3d::Identity() };

  // NOLINTNEXTLINE(clang-analyzer-core.UndefinedBinaryOperatorResult)
  calculateTransforms(
      state.link_transforms, state.joint_transforms, kdl_joints_cache, data_.tree.getRootSegment(), parent_frame);

  return state;
}
/// DONE ///
void KDLStateSolver::getLinkTransforms(tesseract_common::TransformMap& link_transforms,
                                       const std::vector<std::string>& joint_names,
                                       const Eigen::Ref<const Eigen::VectorXd>& joint_values,
                                       const tesseract_common::TransformMap& /*floating_joint_values*/) const
{
  getLinkTransforms(link_transforms, joint_names, joint_values);
}
/// DONE ///
void KDLStateSolver::getLinkTransforms(tesseract_common::TransformMap& link_transforms,
                                       const std::vector<std::string>& joint_names,
                                       const Eigen::Ref<const Eigen::VectorXd>& joint_values) const
{
  static const Eigen::Isometry3d parent_frame{ Eigen::Isometry3d::Identity() };

  if (kdl_joints_cache.rows() != kdl_jnt_array_.rows())
    kdl_joints_cache = kdl_jnt_array_;
  else
    kdl_joints_cache.data.noalias() = kdl_jnt_array_.data;

  for (auto i = 0U; i < joint_names.size(); ++i)
    setJointValuesHelper(kdl_joints_cache, joint_names[i], joint_values[i]);
    // No need to update mimic joints here, setJointValuesHelper will do that

  // NOLINTNEXTLINE(clang-analyzer-core.UndefinedBinaryOperatorResult)
  calculateTransforms(link_transforms, kdl_joints_cache, data_.tree.getRootSegment(), parent_frame);
}
/// DONE ///
SceneState KDLStateSolver::getState(const std::vector<std::string>& joint_names,
                                    const Eigen::Ref<const Eigen::VectorXd>& joint_values,
                                    const tesseract_common::TransformMap& /*floating_joint_values*/) const
{
  SceneState state{ current_state_ };

  if (kdl_joints_cache.rows() != kdl_jnt_array_.rows())
    kdl_joints_cache = kdl_jnt_array_;
  else
    kdl_joints_cache.data.noalias() = kdl_jnt_array_.data;

  for (auto i = 0U; i < joint_names.size(); ++i)
  {
    if (setJointValuesHelper(kdl_joints_cache, joint_names[i], joint_values[i]))
      state.joints[joint_names[i]] = joint_values[i];
  }

  // setJointValuesHelper calculated the mimic joint values into the kdl_joints_cache for
  // calculating transforms, but we still need to fill them in the state.
  calculateMimicJointsHelper(state);

  static const Eigen::Isometry3d parent_frame{ Eigen::Isometry3d::Identity() };

  // NOLINTNEXTLINE(clang-analyzer-core.UndefinedBinaryOperatorResult)
  calculateTransforms(
      state.link_transforms, state.joint_transforms, kdl_joints_cache, data_.tree.getRootSegment(), parent_frame);

  return state;
}
/// DONE ///
SceneState KDLStateSolver::getState(const tesseract_common::TransformMap& /*floating_joint_values*/) const
{
  throw std::runtime_error("KDLStateSolver, not supported!");
}
/// DONE ///
SceneState KDLStateSolver::getState() const { return current_state_; }
/// DONE ///
SceneState KDLStateSolver::getRandomState() const
{
  Eigen::VectorXd rs = tesseract_common::generateRandomNumber(limits_.joint_limits);
  return getState(data_.active_joint_names, rs);  // NOLINT
}
/// DONE ///
Eigen::MatrixXd KDLStateSolver::getJacobian(const Eigen::Ref<const Eigen::VectorXd>& joint_values,
                                            const std::string& link_name,
                                            const tesseract_common::TransformMap& /*floating_joint_values*/) const
{
  assert(joint_values.size() == data_.tree.getNrOfJoints());
  KDL::JntArray kdl_joint_vals = getKDLJntArray(data_.active_joint_names, joint_values);
  KDL::Jacobian kdl_jacobian;
  return calcJacobianHelper(kdl_joint_vals, link_name);
}
/// DONE ///
Eigen::MatrixXd KDLStateSolver::getJacobian(const std::unordered_map<std::string, double>& joint_values,
                                            const std::string& link_name,
                                            const tesseract_common::TransformMap& /*floating_joint_values*/) const
{
  KDL::JntArray kdl_joint_vals = getKDLJntArray(joint_values);
  return calcJacobianHelper(kdl_joint_vals, link_name);
}
/// DONE ///
Eigen::MatrixXd KDLStateSolver::getJacobian(const std::vector<std::string>& joint_names,
                                            const Eigen::Ref<const Eigen::VectorXd>& joint_values,
                                            const std::string& link_name,
                                            const tesseract_common::TransformMap& /*floating_joint_values*/) const
{
  KDL::JntArray kdl_joint_vals = getKDLJntArray(joint_names, joint_values);
  KDL::Jacobian kdl_jacobian;
  return calcJacobianHelper(kdl_joint_vals, link_name);
}
/// DONE ///
std::vector<std::string> KDLStateSolver::getJointNames() const { return data_.joint_names; }
/// DONE ///
std::vector<std::string> KDLStateSolver::getFloatingJointNames() const { return data_.floating_joint_names; }
/// DONE ///
std::vector<std::string> KDLStateSolver::getActiveJointNames() const { return data_.active_joint_names; }
/// DONE ///
std::vector<std::string> KDLStateSolver::getMimicJointNames() const { return data_.mimic_joint_names; };
/// DONE ///
std::string KDLStateSolver::getBaseLinkName() const { return data_.base_link_name; }
/// DONE ///
std::vector<std::string> KDLStateSolver::getLinkNames() const { return data_.link_names; }
/// DONE ///
std::vector<std::string> KDLStateSolver::getActiveLinkNames() const { return data_.active_link_names; }
/// DONE ///
std::vector<std::string> KDLStateSolver::getStaticLinkNames() const { return data_.static_link_names; }
/// DONE ///
bool KDLStateSolver::isActiveLinkName(const std::string& link_name) const
{
  return (std::find(data_.active_link_names.begin(), data_.active_link_names.end(), link_name) !=
          data_.active_link_names.end());
}
/// DONE ///
bool KDLStateSolver::hasLinkName(const std::string& link_name) const
{
  return (std::find(data_.link_names.begin(), data_.link_names.end(), link_name) != data_.link_names.end());
}
/// DONE ///
tesseract_common::VectorIsometry3d KDLStateSolver::getLinkTransforms() const
{
  tesseract_common::VectorIsometry3d link_tfs;
  link_tfs.reserve(current_state_.link_transforms.size());
  for (const auto& link_name : data_.link_names)
    link_tfs.push_back(current_state_.link_transforms.at(link_name));

  return link_tfs;
}
/// DONE ///
Eigen::Isometry3d KDLStateSolver::getLinkTransform(const std::string& link_name) const
{
  return current_state_.link_transforms.at(link_name);
}
/// DONE ///
Eigen::Isometry3d KDLStateSolver::getRelativeLinkTransform(const std::string& from_link_name,
                                                           const std::string& to_link_name) const
{
  return current_state_.link_transforms.at(from_link_name).inverse() * current_state_.link_transforms.at(to_link_name);
}
/// DONE ///
tesseract_common::KinematicLimits KDLStateSolver::getLimits() const { return limits_; }
/// DONE ///
bool KDLStateSolver::processKDLData(const tesseract_scene_graph::SceneGraph& scene_graph)
{
  current_state_ = SceneState();
  current_state_.floating_joints = data_.floating_joint_values;
  kdl_jnt_array_.resize(data_.tree.getNrOfJoints());
  limits_.joint_limits.resize(static_cast<long int>(data_.tree.getNrOfJoints()), 2);
  limits_.velocity_limits.resize(static_cast<long int>(data_.tree.getNrOfJoints()), 2);
  limits_.acceleration_limits.resize(static_cast<long int>(data_.tree.getNrOfJoints()), 2);
  limits_.jerk_limits.resize(static_cast<long int>(data_.tree.getNrOfJoints()), 2);
  joint_qnr_.clear();
  joint_qnr_.reserve(data_.tree.getNrOfJoints());
  joint_to_qnr_.clear();

  data_.mimic_joint_names.clear();
  mimic_joint_qnr_.clear();
  mimic_joint_qnr_.reserve(data_.tree.getNrOfJoints());
  mimic_joint_to_qnr_.clear();

  size_t j = 0;
  for (const auto& seg : data_.tree.getSegments())
  {
    const KDL::Joint& jnt = seg.second.segment.getJoint();

    if (jnt.getType() == KDL::Joint::None)
      continue;

    if (std::find(data_.mimic_joint_names.begin(), data_.mimic_joint_names.end(), jnt.getName()) != data_.mimic_joint_names.end())
    {
      mimic_joint_to_qnr_.insert(std::make_pair(jnt.getName(), seg.second.q_nr));
      current_state_.mimic_joints.insert(std::make_pair(jnt.getName(), 0.0));
      mimic_joint_qnr_.push_back(static_cast<int>(seg.second.q_nr));
      data_.mimic_joint_names.push_back(jnt.getName());
    }
    else
    {
      joint_to_qnr_.insert(std::make_pair(jnt.getName(), seg.second.q_nr));
      current_state_.joints.insert(std::make_pair(jnt.getName(), 0.0));
      joint_qnr_.push_back(static_cast<int>(seg.second.q_nr));
      data_.active_joint_names[j] = jnt.getName();

      // Store joint limits.
      const auto& sj = scene_graph.getJoint(jnt.getName());
      limits_.joint_limits(static_cast<long>(j), 0) = sj->limits->lower;
      limits_.joint_limits(static_cast<long>(j), 1) = sj->limits->upper;
      limits_.velocity_limits(static_cast<long>(j), 0) = -sj->limits->velocity;
      limits_.velocity_limits(static_cast<long>(j), 1) = sj->limits->velocity;
      limits_.acceleration_limits(static_cast<long>(j), 0) = -sj->limits->acceleration;
      limits_.acceleration_limits(static_cast<long>(j), 1) = sj->limits->acceleration;
      limits_.jerk_limits(static_cast<long>(j), 0) = -sj->limits->jerk;
      limits_.jerk_limits(static_cast<long>(j), 1) = sj->limits->jerk;

      j++;
    }

    kdl_jnt_array_(seg.second.q_nr) = 0.0;
  }

  jac_solver_ = std::make_unique<KDL::TreeJntToJacSolver>(data_.tree);

  calculateMimicJointsHelper(current_state_);

  calculateTransforms(current_state_.link_transforms,
                      current_state_.joint_transforms,
                      kdl_jnt_array_,
                      data_.tree.getRootSegment(),
                      Eigen::Isometry3d::Identity());
  return true;
}
/// DONE ///
bool KDLStateSolver::setJointValuesHelper(KDL::JntArray& q,
                                          const std::string& joint_name,
                                          const double& joint_value) const
{
  if (data_.mimic_infos.count(joint_name))
  {
    CONSOLE_BRIDGE_logError("Tried to set joint name %s which is a mimic joint, set its reference joint `%s` instead.", joint_name.c_str(), data_.mimic_infos.at(joint_name)->joint_name.c_str());
    return false;
  }

  // Update the provided joint, if it is a joint kdl is tracking
  auto qnr = joint_to_qnr_.find(joint_name);
  if (qnr != joint_to_qnr_.end())
  {
    q(qnr->second) = joint_value;

    // If this joint is the reference joint for a mimic joint, update that mimic joint
    for (auto mimic_info : data_.mimic_infos)
    {
      if (mimic_info.second->joint_name == joint_name)
      {
        auto mqnr = mimic_joint_to_qnr_.find(mimic_info.first);

        if (mqnr != mimic_joint_to_qnr_.end())
        q(mqnr->second) = mimic_info.second->multiplier * joint_value + mimic_info.second->offset;
      }
    }

    return true;
  }

  CONSOLE_BRIDGE_logError("Tried to set joint name %s which does not exist!", joint_name.c_str());
  return false;
}
/// DONE ///
bool KDLStateSolver::calculateMimicJointsHelper(SceneState& state) const
{
  // Update any mimic joints in the SceneState, setJointValuesHelper updated them in kdl_jnt_array_
  for (const auto& mimic_info : data_.mimic_infos)
  {
    if (state.mimic_joints.count(mimic_info.first) && state.joints.count(mimic_info.second->joint_name))
    {
      double base_joint_value = state.joints.at(mimic_info.second->joint_name);
      double mimic_joint_value = base_joint_value * mimic_info.second->multiplier + mimic_info.second->offset;
      state.mimic_joints[mimic_info.first] = mimic_joint_value;
    }
    else
    {
      std::string message = "Failed to calculate mimic joints, state does ";
      message = message + (state.mimic_joints.count(mimic_info.first) ? "" : "not ") + "contain " + mimic_info.first + ", and does ";
      message = message + std::string(state.joints.count(mimic_info.second->joint_name) ? "" : "not ") + "contain " + mimic_info.second->joint_name;

      CONSOLE_BRIDGE_logError(message.c_str());
    }
  }
  return true;
}
/// DONE ///
void KDLStateSolver::calculateTransformsHelper(tesseract_common::TransformMap& link_transforms,
                                               tesseract_common::TransformMap& joint_transforms,
                                               const KDL::JntArray& q_in,
                                               const KDL::SegmentMap::const_iterator& it,
                                               const Eigen::Isometry3d& parent_frame) const
{
  if (it != data_.tree.getSegments().end())
  {
    const KDL::TreeElementType& current_element = it->second;
    KDL::Frame current_frame;
    if (q_in.data.size() > 0)
      current_frame = GetTreeElementSegment(current_element).pose(q_in(GetTreeElementQNr(current_element)));
    else
      current_frame = GetTreeElementSegment(current_element).pose(0);

    Eigen::Isometry3d local_frame = convert(current_frame);
    Eigen::Isometry3d global_frame{ parent_frame * local_frame };
    link_transforms[current_element.segment.getName()] = global_frame;
    if (current_element.segment.getName() != data_.tree.getRootSegment()->first)
      joint_transforms[current_element.segment.getJoint().getName()] = global_frame;

    for (const auto& child : current_element.children)
    {
      calculateTransformsHelper(link_transforms, joint_transforms, q_in, child, global_frame);  // NOLINT
    }
  }
}
/// DONE ///
void KDLStateSolver::calculateTransformsHelper(tesseract_common::TransformMap& link_transforms,
                                               const KDL::JntArray& q_in,
                                               const KDL::SegmentMap::const_iterator& it,
                                               const Eigen::Isometry3d& parent_frame) const
{
  if (it != data_.tree.getSegments().end())
  {
    const KDL::TreeElementType& current_element = it->second;
    KDL::Frame current_frame;
    if (q_in.data.size() > 0)
      current_frame = GetTreeElementSegment(current_element).pose(q_in(GetTreeElementQNr(current_element)));
    else
      current_frame = GetTreeElementSegment(current_element).pose(0);

    Eigen::Isometry3d local_frame = convert(current_frame);
    Eigen::Isometry3d global_frame{ parent_frame * local_frame };
    link_transforms[current_element.segment.getName()] = global_frame;
    for (const auto& child : current_element.children)
    {
      calculateTransformsHelper(link_transforms, q_in, child, global_frame);  // NOLINT
    }
  }
}
/// DONE ///
void KDLStateSolver::calculateTransforms(tesseract_common::TransformMap& link_transforms,
                                         tesseract_common::TransformMap& joint_transforms,
                                         const KDL::JntArray& q_in,
                                         const KDL::SegmentMap::const_iterator& it,
                                         const Eigen::Isometry3d& parent_frame) const
{
  std::lock_guard<std::mutex> guard(mutex_);
  calculateTransformsHelper(link_transforms, joint_transforms, q_in, it, parent_frame);  // NOLINT
}
/// DONE ///
void KDLStateSolver::calculateTransforms(tesseract_common::TransformMap& link_transforms,
                                         const KDL::JntArray& q_in,
                                         const KDL::SegmentMap::const_iterator& it,
                                         const Eigen::Isometry3d& parent_frame) const
{
  std::lock_guard<std::mutex> guard(mutex_);
  calculateTransformsHelper(link_transforms, q_in, it, parent_frame);  // NOLINT
}
/// DONE ///
Eigen::MatrixXd KDLStateSolver::calcJacobianHelper(const KDL::JntArray& kdl_joints,
                                                   const std::string& link_name) const
{
  // Calculate the initial jacobian
  KDL::Jacobian kdl_jacobian;
  kdl_jacobian.resize(static_cast<unsigned>(kdl_joints.data.size()));
  if (jac_solver_->JntToJac(kdl_joints, kdl_jacobian, link_name) < 0)
  {
    CONSOLE_BRIDGE_logError("Failed to calculate jacobian");
    throw std::runtime_error("KDLStateSolver: Failed to calculate jacobian.");
  }

  // Convert to an Eigen::MatrixXd
  Eigen::MatrixXd matrix(kdl_jacobian.rows(), joint_qnr_.size());

  // Populate the columns for the primary joints
  for (int j = 0; j < static_cast<int>(joint_qnr_.size()); ++j)
  {
    auto c = static_cast<unsigned>(joint_qnr_[static_cast<size_t>(j)]);
    matrix.col(j) = kdl_jacobian.data.col(c);
  }

  // The columns in the jacobian representing the mimic joints need to be added to the columns
  // representing the base joint for that mimic joint, scaled by the appropriate multiplier.
  for (const std::pair<std::string, unsigned int>& m : mimic_joint_to_qnr_)
  {
    auto c = static_cast<unsigned>(m.second);
    int base_jt_index = joint_to_qnr_.at(data_.mimic_infos.at(m.first)->joint_name);
    double base_jt_multiplier = data_.mimic_infos.at(m.first)->multiplier;
    matrix.col(base_jt_index) += kdl_jacobian.data.col(c) * base_jt_multiplier;
  }

  return matrix;
}
/// DONE ///
KDL::JntArray KDLStateSolver::getKDLJntArray(const std::vector<std::string>& joint_names,
                                             const Eigen::Ref<const Eigen::VectorXd>& joint_values) const
{
  assert(data_.active_joint_names.size() == static_cast<unsigned>(joint_values.size()));

  KDL::JntArray kdl_joints(kdl_jnt_array_);
  for (unsigned i = 0; i < joint_names.size(); ++i)
  {
    kdl_joints.data(joint_to_qnr_.at(joint_names[i])) = joint_values[i];

    // If this joint is the reference joint for a mimic joint, update that mimic joint
    for (const auto& mimic_info : data_.mimic_infos)
    {
      if (mimic_info.second->joint_name == joint_names[i])
      {
        kdl_joints.data(mimic_joint_to_qnr_.at(mimic_info.first)) = mimic_info.second->multiplier * joint_values[i] + mimic_info.second->offset;
      }
    }
  }

  return kdl_joints;
}

/// DONE ///
KDL::JntArray KDLStateSolver::getKDLJntArray(const std::unordered_map<std::string, double>& joint_values) const
{
  assert(data_.active_joint_names.size() == static_cast<unsigned>(joint_values.size()));

  KDL::JntArray kdl_joints(kdl_jnt_array_);
  for (const auto& joint : joint_values)
  {
    kdl_joints.data(joint_to_qnr_.at(joint.first)) = joint.second;

    // If this joint is the reference joint for a mimic joint, update that mimic joint
    for (const auto& mimic_info : data_.mimic_infos)
    {
      if (mimic_info.second->joint_name == joint.first)
      {
        kdl_joints.data(mimic_joint_to_qnr_.at(mimic_info.first)) = mimic_info.second->multiplier * joint.second + mimic_info.second->offset;
      }
    }
  }

  return kdl_joints;
}
// LCOV_EXCL_STOP
}  // namespace tesseract_scene_graph
