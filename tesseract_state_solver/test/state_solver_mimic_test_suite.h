#ifndef TESSERACT_STATE_SOLVER_STATE_SOLVER_MIMIC_TEST_SUITE_H
#define TESSERACT_STATE_SOLVER_STATE_SOLVER_MIMIC_TEST_SUITE_H

#include <tesseract_common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <string>
#include <unordered_map>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract_scene_graph/graph.h>
#include <tesseract_scene_graph/link.h>
#include <tesseract_scene_graph/joint.h>
#include <tesseract_scene_graph/scene_state.h>
#include <tesseract_state_solver/state_solver.h>
#include "state_solver_test_suite.h"

/**
 * Mimic joint contract for state solvers.
 *
 * A mimic joint is a dependent coordinate: q_mimic = multiplier * q_driver + offset.
 * - It is listed in getJointNames() and getMimicJointNames(), but not in getActiveJointNames().
 * - Its value is reported in SceneState::mimic_joints, never in SceneState::joints.
 * - Setting the driver updates the mimic value and every link pose below the mimic joint.
 * - Setting the mimic joint directly has no effect: the driver is the only input.
 * - Limits and Jacobian columns are indexed by active joints only; the mimic joint's
 *   motion is folded into its driver's Jacobian column, scaled by the multiplier.
 */
namespace tesseract_scene_graph::test_suite
{
/** @brief Mimic multiplier [-]; not +-1, so a dropped or sign-flipped multiplier is visible */
constexpr double MIMIC_MULTIPLIER = -0.5;
/** @brief Mimic offset [rad]; nonzero, so a dropped offset is visible */
constexpr double MIMIC_OFFSET = 0.1;
/** @brief Gripper finger mimic multiplier [-]; symmetric fingers, as in a parallel gripper URDF */
constexpr double FINGER_MULTIPLIER = -1.0;
/** @brief Gripper finger mimic offset [m] */
constexpr double FINGER_OFFSET = 0.0;
/** @brief Tolerance for values that are a single multiply-add from the inputs [rad or m] */
constexpr double MIMIC_VALUE_TOL = 1e-12;
/** @brief Tolerance for poses composed through a few transforms [rad or m] */
constexpr double MIMIC_POSE_TOL = 1e-9;
/** @brief Joint position limit magnitude of the test chain [rad or m] */
constexpr double MIMIC_LIMIT = 3.0;
/** @brief Joint velocity, acceleration and jerk limits of the test chain [rad/s^n] */
constexpr double MIMIC_DYN_LIMIT = 1.0;

constexpr const char* MIMIC_DRIVER = "joint_2";
constexpr const char* MIMIC_JOINT = "joint_3";

/** @brief Expected mimic value for a given driver value */
inline double expectedMimic(double driver) { return (MIMIC_MULTIPLIER * driver) + MIMIC_OFFSET; }

/**
 * @brief Planar 3-joint chain about Y; joint_3 mimics joint_2.
 * @details base_link -joint_1-> link_1 -joint_2-> link_2 -joint_3(mimic)-> link_3 -tool_joint(fixed)-> tool0.
 * All revolute axes are Y, so the pitch of link_3 is joint_1 + joint_2 + joint_3.
 */
inline SceneGraph::UPtr getMimicChainSceneGraph()
{
  auto g = std::make_unique<SceneGraph>("mimic_chain");
  for (const char* name : { "base_link", "link_1", "link_2", "link_3", "tool0" })
    EXPECT_TRUE(g->addLink(Link(name)));

  auto revolute = [](const std::string& name, const std::string& parent, const std::string& child, double z) {
    Joint j(name);
    j.type = JointType::REVOLUTE;
    j.parent_link_name = parent;
    j.child_link_name = child;
    j.parent_to_joint_origin_transform.translation() = Eigen::Vector3d(0, 0, z);
    j.axis = Eigen::Vector3d::UnitY();
    j.limits =
        std::make_shared<JointLimits>(-MIMIC_LIMIT, MIMIC_LIMIT, 0, MIMIC_DYN_LIMIT, MIMIC_DYN_LIMIT, MIMIC_DYN_LIMIT);
    return j;
  };
  EXPECT_TRUE(g->addJoint(revolute("joint_1", "base_link", "link_1", 0.5)));
  EXPECT_TRUE(g->addJoint(revolute(MIMIC_DRIVER, "link_1", "link_2", 0.5)));
  Joint j3 = revolute(MIMIC_JOINT, "link_2", "link_3", 0.4);
  j3.mimic = std::make_shared<JointMimic>(MIMIC_OFFSET, MIMIC_MULTIPLIER, MIMIC_DRIVER);
  EXPECT_TRUE(g->addJoint(j3));

  Joint tool("tool_joint");
  tool.type = JointType::FIXED;
  tool.parent_link_name = "link_3";
  tool.child_link_name = "tool0";
  tool.parent_to_joint_origin_transform.translation() = Eigen::Vector3d(0.3, 0, 0);
  EXPECT_TRUE(g->addJoint(tool));
  return g;
}

/**
 * @brief Parallel gripper: two prismatic fingers on one palm, right_finger_joint mimics left_finger_joint.
 * @details The mimic joint is added to the graph before its driver, so a solver that assumes the
 * driver is visited first fails here.
 */
inline SceneGraph::UPtr getMimicGripperSceneGraph()
{
  auto g = std::make_unique<SceneGraph>("mimic_gripper");
  for (const char* name : { "palm", "left_finger", "right_finger" })
    EXPECT_TRUE(g->addLink(Link(name)));

  auto prismatic = [](const std::string& name, const std::string& child, double y) {
    Joint j(name);
    j.type = JointType::PRISMATIC;
    j.parent_link_name = "palm";
    j.child_link_name = child;
    j.parent_to_joint_origin_transform.translation() = Eigen::Vector3d(0, y, 0);
    j.axis = Eigen::Vector3d::UnitY();
    j.limits =
        std::make_shared<JointLimits>(-MIMIC_LIMIT, MIMIC_LIMIT, 0, MIMIC_DYN_LIMIT, MIMIC_DYN_LIMIT, MIMIC_DYN_LIMIT);
    return j;
  };
  Joint right = prismatic("right_finger_joint", "right_finger", -0.05);
  right.mimic = std::make_shared<JointMimic>(FINGER_OFFSET, FINGER_MULTIPLIER, "left_finger_joint");
  EXPECT_TRUE(g->addJoint(right));
  EXPECT_TRUE(g->addJoint(prismatic("left_finger_joint", "left_finger", 0.05)));
  return g;
}

/** @brief Rotation of a link about the world Y axis [rad] */
inline double pitchOf(const Eigen::Isometry3d& tf) { return std::atan2(tf.linear()(0, 2), tf.linear()(0, 0)); }

/** @brief Signed angle difference a - b wrapped to [-pi, pi] [rad] */
inline double angleDiff(double a, double b) { return std::remainder(a - b, 2.0 * M_PI); }

/** @brief Check a state of the mimic chain against driver values j1, j2 */
inline void checkMimicChainState(const SceneState& state, double j1, double j2)
{
  ASSERT_EQ(state.mimic_joints.count(MIMIC_JOINT), 1U);
  EXPECT_NEAR(state.mimic_joints.at(MIMIC_JOINT), expectedMimic(j2), MIMIC_VALUE_TOL);
  EXPECT_EQ(state.joints.count(MIMIC_JOINT), 0U) << "a mimic value belongs in SceneState::mimic_joints only";
  EXPECT_NEAR(state.joints.at("joint_1"), j1, MIMIC_VALUE_TOL);
  EXPECT_NEAR(state.joints.at(MIMIC_DRIVER), j2, MIMIC_VALUE_TOL);

  ASSERT_EQ(state.link_transforms.count("link_3"), 1U);
  const double link_3_pitch = j1 + j2 + expectedMimic(j2);
  EXPECT_NEAR(angleDiff(pitchOf(state.link_transforms.at("link_2")), j1 + j2), 0.0, MIMIC_POSE_TOL);
  EXPECT_NEAR(angleDiff(pitchOf(state.link_transforms.at("link_3")), link_3_pitch), 0.0, MIMIC_POSE_TOL);
  EXPECT_NEAR(angleDiff(pitchOf(state.link_transforms.at("tool0")), link_3_pitch), 0.0, MIMIC_POSE_TOL);
}

/** @brief Name lists and limits: the mimic joint is a joint, but not an active one */
template <typename S>
void runMimicJointNamesTest()
{
  auto scene_graph = getMimicChainSceneGraph();
  S state_solver(*scene_graph);

  const std::vector<std::string> joints = state_solver.getJointNames();
  const std::vector<std::string> active = state_solver.getActiveJointNames();
  const std::vector<std::string> mimic = state_solver.getMimicJointNames();

  EXPECT_NE(std::find(joints.begin(), joints.end(), MIMIC_JOINT), joints.end());
  EXPECT_EQ(std::find(active.begin(), active.end(), MIMIC_JOINT), active.end());
  EXPECT_TRUE(tesseract_common::isIdentical(active, std::vector<std::string>{ "joint_1", MIMIC_DRIVER }, false));
  EXPECT_TRUE(tesseract_common::isIdentical(mimic, std::vector<std::string>{ MIMIC_JOINT }, false));

  const tesseract_common::KinematicLimits limits = state_solver.getLimits();
  const auto n_active = static_cast<Eigen::Index>(active.size());
  EXPECT_EQ(limits.joint_limits.rows(), n_active);
  EXPECT_EQ(limits.velocity_limits.rows(), n_active);
  EXPECT_EQ(limits.acceleration_limits.rows(), n_active);
  EXPECT_EQ(limits.jerk_limits.rows(), n_active);
}

/** @brief The state right after construction already satisfies the mimic relation (driver at zero) */
template <typename S>
void runMimicInitialStateTest()
{
  auto scene_graph = getMimicChainSceneGraph();
  S state_solver(*scene_graph);
  checkMimicChainState(state_solver.getState(), 0.0, 0.0);
}

/** @brief Every setState overload propagates the driver to the mimic joint and to the link poses */
template <typename S>
void runMimicSetStateTest()
{
  auto scene_graph = getMimicChainSceneGraph();
  S state_solver(*scene_graph);

  const double j1{ 0.2 };
  const double j2{ 0.4 };
  state_solver.setState(std::unordered_map<std::string, double>{ { "joint_1", j1 }, { MIMIC_DRIVER, j2 } });
  checkMimicChainState(state_solver.getState(), j1, j2);

  const double k1{ -0.3 };
  const double k2{ 0.7 };
  state_solver.setState(std::vector<std::string>{ MIMIC_DRIVER, "joint_1" }, Eigen::Vector2d(k2, k1));
  checkMimicChainState(state_solver.getState(), k1, k2);

  // Eigen-only overload: values in getActiveJointNames() order
  const std::vector<std::string> active = state_solver.getActiveJointNames();
  ASSERT_EQ(active.size(), 2U);
  const double m1{ 0.15 };
  const double m2{ -0.6 };
  Eigen::VectorXd values(2);
  for (std::size_t i = 0; i < active.size(); ++i)
    values(static_cast<Eigen::Index>(i)) = (active[i] == "joint_1") ? m1 : m2;
  state_solver.setState(values);
  checkMimicChainState(state_solver.getState(), m1, m2);

  // Changing only the driver must still move the mimic
  state_solver.setState(std::unordered_map<std::string, double>{ { MIMIC_DRIVER, j2 } });
  checkMimicChainState(state_solver.getState(), m1, j2);
}

/** @brief The const getState and getLinkTransforms overloads agree with setState and leave the current state alone */
template <typename S>
void runMimicGetStateTest()
{
  auto scene_graph = getMimicChainSceneGraph();
  S state_solver(*scene_graph);
  const SceneState initial = state_solver.getState();

  const double j1{ -0.25 };
  const double j2{ 0.55 };
  const std::unordered_map<std::string, double> map_values{ { "joint_1", j1 }, { MIMIC_DRIVER, j2 } };
  const std::vector<std::string> names{ "joint_1", MIMIC_DRIVER };
  const Eigen::Vector2d values(j1, j2);

  checkMimicChainState(state_solver.getState(map_values), j1, j2);
  checkMimicChainState(state_solver.getState(names, values), j1, j2);

  const std::vector<std::string> active = state_solver.getActiveJointNames();
  ASSERT_EQ(active.size(), 2U);
  Eigen::VectorXd ordered(2);
  for (std::size_t i = 0; i < active.size(); ++i)
    ordered(static_cast<Eigen::Index>(i)) = map_values.at(active[i]);
  checkMimicChainState(state_solver.getState(ordered), j1, j2);

  tesseract_common::TransformMap link_transforms;
  state_solver.getLinkTransforms(link_transforms, names, values);
  EXPECT_NEAR(angleDiff(pitchOf(link_transforms.at("link_3")), j1 + j2 + expectedMimic(j2)), 0.0, MIMIC_POSE_TOL);

  // None of the const queries may change the current state
  checkMimicChainState(state_solver.getState(), 0.0, 0.0);
  runCompareSceneStates(initial, state_solver.getState());
}

/** @brief Setting the mimic joint directly is ignored: the driver is the only input */
template <typename S>
void runMimicNotSettableTest()
{
  auto scene_graph = getMimicChainSceneGraph();
  S state_solver(*scene_graph);

  const double j1{ 0.2 };
  const double j2{ 0.4 };
  const double bogus{ 1.234 };
  state_solver.setState(std::unordered_map<std::string, double>{ { "joint_1", j1 }, { MIMIC_DRIVER, j2 } });
  state_solver.setState(std::unordered_map<std::string, double>{ { MIMIC_JOINT, bogus } });
  checkMimicChainState(state_solver.getState(), j1, j2);

  checkMimicChainState(state_solver.getState(std::unordered_map<std::string, double>{
                           { "joint_1", j1 }, { MIMIC_DRIVER, j2 }, { MIMIC_JOINT, bogus } }),
                       j1,
                       j2);
}

/** @brief Random states and clones keep the mimic relation */
template <typename S>
void runMimicRandomStateAndCloneTest()
{
  auto scene_graph = getMimicChainSceneGraph();
  S state_solver(*scene_graph);

  for (int i = 0; i < 5; ++i)
  {
    const SceneState random_state = state_solver.getRandomState();
    checkMimicChainState(random_state, random_state.joints.at("joint_1"), random_state.joints.at(MIMIC_DRIVER));
  }

  StateSolver::UPtr cloned = state_solver.clone();
  const double j1{ 0.3 };
  const double j2{ -0.8 };
  cloned->setState(std::unordered_map<std::string, double>{ { "joint_1", j1 }, { MIMIC_DRIVER, j2 } });
  checkMimicChainState(cloned->getState(), j1, j2);
  EXPECT_TRUE(
      tesseract_common::isIdentical(cloned->getMimicJointNames(), std::vector<std::string>{ MIMIC_JOINT }, false));
}

/** @brief The Jacobian has one column per active joint and matches the numerical Jacobian of the coupled chain */
template <typename S>
void runMimicJacobianTest()
{
  auto scene_graph = getMimicChainSceneGraph();
  S state_solver(*scene_graph);

  const std::vector<std::string> names{ "joint_1", MIMIC_DRIVER };
  const Eigen::Vector2d values(0.2, 0.4);
  const Eigen::Vector3d link_point(0, 0, 0);
  const Eigen::Isometry3d change_base = Eigen::Isometry3d::Identity();

  const Eigen::MatrixXd jacobian = state_solver.getJacobian(names, values, "tool0");
  EXPECT_EQ(jacobian.rows(), 6);
  EXPECT_EQ(jacobian.cols(), 2);

  runCompareJacobian(state_solver, names, values, "tool0", link_point, change_base);
  runCompareJacobian(state_solver,
                     std::unordered_map<std::string, double>{ { "joint_1", values(0) }, { MIMIC_DRIVER, values(1) } },
                     "tool0",
                     link_point,
                     change_base);
}

/** @brief A mimic joint added to the graph before its driver, on a sibling branch */
template <typename S>
void runMimicGripperTest()
{
  auto scene_graph = getMimicGripperSceneGraph();
  S state_solver(*scene_graph);

  const std::vector<std::string> active = state_solver.getActiveJointNames();
  EXPECT_TRUE(tesseract_common::isIdentical(active, std::vector<std::string>{ "left_finger_joint" }, false));

  const double opening{ 0.02 };
  state_solver.setState(std::unordered_map<std::string, double>{ { "left_finger_joint", opening } });
  const SceneState state = state_solver.getState();
  ASSERT_EQ(state.mimic_joints.count("right_finger_joint"), 1U);
  const double right = (FINGER_MULTIPLIER * opening) + FINGER_OFFSET;
  EXPECT_NEAR(state.mimic_joints.at("right_finger_joint"), right, MIMIC_VALUE_TOL);
  EXPECT_NEAR(state.link_transforms.at("left_finger").translation().y(), 0.05 + opening, MIMIC_POSE_TOL);
  EXPECT_NEAR(state.link_transforms.at("right_finger").translation().y(), -0.05 + right, MIMIC_POSE_TOL);
}

/** @brief Two solver implementations report the same mimic-coupled states */
template <typename S1, typename S2>
void runMimicCompareSolversTest()
{
  auto scene_graph = getMimicChainSceneGraph();
  S1 solver_1(*scene_graph);
  S2 solver_2(*scene_graph);

  EXPECT_TRUE(tesseract_common::isIdentical(solver_1.getMimicJointNames(), solver_2.getMimicJointNames(), false));
  EXPECT_TRUE(tesseract_common::isIdentical(solver_1.getActiveJointNames(), solver_2.getActiveJointNames(), false));

  const std::vector<std::pair<double, double>> samples{ { 0.0, 0.0 }, { 0.2, 0.4 }, { -1.1, 2.3 }, { 0.7, -0.9 } };
  for (const auto& [j1, j2] : samples)
  {
    const std::unordered_map<std::string, double> values{ { "joint_1", j1 }, { MIMIC_DRIVER, j2 } };
    const SceneState s1 = solver_1.getState(values);
    const SceneState s2 = solver_2.getState(values);
    runCompareSceneStates(s1, s2);
    ASSERT_EQ(s1.mimic_joints.size(), s2.mimic_joints.size());
    for (const auto& [name, value] : s1.mimic_joints)
    {
      ASSERT_EQ(s2.mimic_joints.count(name), 1U);
      EXPECT_NEAR(value, s2.mimic_joints.at(name), MIMIC_VALUE_TOL);
    }

    const Eigen::MatrixXd jac_1 = solver_1.getJacobian(values, "tool0");
    const Eigen::MatrixXd jac_2 = solver_2.getJacobian(values, "tool0");
    ASSERT_EQ(jac_1.cols(), jac_2.cols());
    EXPECT_TRUE(jac_1.isApprox(jac_2, MIMIC_POSE_TOL)) << "KDL:\n" << jac_1 << "\nOFKT:\n" << jac_2;
  }
}
}  // namespace tesseract_scene_graph::test_suite

#endif  // TESSERACT_STATE_SOLVER_STATE_SOLVER_MIMIC_TEST_SUITE_H
