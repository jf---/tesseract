#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <vector>
#include <tesseract/urdf/urdf_parser.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/common/utils.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/environment/environment.h>
#include <tesseract/environment/utils.h>

#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/continuous_contact_manager.h>

#include <tesseract/scene_graph/graph.h>

#include <tesseract/srdf/srdf_model.h>

using namespace tesseract::scene_graph;
using namespace tesseract::srdf;
using namespace tesseract::collision;
using namespace tesseract::environment;

SceneGraph::Ptr getSceneGraph(const tesseract::common::ResourceLocator& locator)
{
  std::string path = "package://tesseract/support/urdf/boxbot.urdf";
  return tesseract::urdf::parseURDFFile(locator.locateResource(path)->getFilePath(), locator);
}

SRDFModel::Ptr getSRDFModel(const SceneGraph& scene_graph, const tesseract::common::ResourceLocator& locator)
{
  std::string path = "package://tesseract/support/urdf/boxbot.srdf";

  auto srdf = std::make_shared<SRDFModel>();
  srdf->initFile(scene_graph, locator.locateResource(path)->getFilePath(), locator);

  return srdf;
}

template <typename ManagerType>
void checkIsAllowedFnOverride(std::unique_ptr<ManagerType> manager)
{
  ContactManagerConfig config;

  // ASSIGN
  {
    config.acm.addAllowedCollision("allowed_link_1a", "allowed_link_2a", "Unit test");
    config.acm_override_type = ACMOverrideType::ASSIGN;
    manager->applyContactManagerConfig(config);
    auto fn = manager->getContactAllowedValidator();
    EXPECT_TRUE((*fn)({ "allowed_link_1a", "allowed_link_2a" }));
  }

  // NONE
  {
    // Manager currently allows: a
    config.acm.addAllowedCollision("allowed_link_1b", "allowed_link_2b", "Unit test");
    config.acm_override_type = ACMOverrideType::NONE;
    EXPECT_ANY_THROW(manager->applyContactManagerConfig(config));  // NOLINT
  }

  // OR
  {
    // Manager currently allows: a
    config.acm.addAllowedCollision("allowed_link_1c", "allowed_link_2c", "Unit test");
    config.acm_override_type = ACMOverrideType::OR;
    manager->applyContactManagerConfig(config);
    auto fn = manager->getContactAllowedValidator();
    EXPECT_TRUE((*fn)({ "allowed_link_1a", "allowed_link_2a" }));
    EXPECT_TRUE((*fn)({ "allowed_link_1c", "allowed_link_2c" }));
  }

  // AND
  {
    // Manager currently allows: a, c
    config.acm.removeAllowedCollision("allowed_link_1a", "allowed_link_2a");
    config.acm_override_type = ACMOverrideType::AND;
    manager->applyContactManagerConfig(config);
    auto fn = manager->getContactAllowedValidator();
    EXPECT_FALSE((*fn)({ "allowed_link_1a", "allowed_link_2a" }));
    EXPECT_TRUE((*fn)({ "allowed_link_1c", "allowed_link_2c" }));
  }
}

TEST(TesseractEnvironmentUtils, applyContactManagerConfigIsAllowed)  // NOLINT
{
  tesseract::common::GeneralResourceLocator locator;
  auto scene_graph = getSceneGraph(locator);
  EXPECT_TRUE(scene_graph != nullptr);

  auto srdf = getSRDFModel(*scene_graph, locator);
  EXPECT_TRUE(srdf != nullptr);

  auto env = std::make_shared<Environment>();
  bool success = env->init(*scene_graph, srdf);
  EXPECT_TRUE(success);

  checkIsAllowedFnOverride<DiscreteContactManager>(env->getDiscreteContactManager());
  checkIsAllowedFnOverride<ContinuousContactManager>(env->getContinuousContactManager());
}

TEST(TesseractEnvironmentUtils, applyContactManagerConfigObjectEnable)  // NOLINT
{
  tesseract::common::GeneralResourceLocator locator;

  auto scene_graph = getSceneGraph(locator);
  EXPECT_TRUE(scene_graph != nullptr);

  auto srdf = getSRDFModel(*scene_graph, locator);
  EXPECT_TRUE(srdf != nullptr);

  auto env = std::make_shared<Environment>();
  bool success = env->init(*scene_graph, srdf);
  EXPECT_TRUE(success);

  // Setup CollisionCheckConfig
  CollisionCheckConfig default_collision_check_config;
  default_collision_check_config.longest_valid_segment_length = 0.1;
  default_collision_check_config.contact_request.type = tesseract::collision::ContactTestType::FIRST;
  default_collision_check_config.type = tesseract::collision::CollisionEvaluatorType::DISCRETE;

  ContactManagerConfig default_contact_manager_config;
  default_contact_manager_config.default_margin = 0.0;

  tesseract::collision::ContactResultMap contacts;
  // Check Discrete
  {
    auto contact_manager_config = default_contact_manager_config;
    DiscreteContactManager::Ptr manager = env->getDiscreteContactManager();
    std::vector<tesseract::common::LinkId> active_links = { "boxbot_link", "test_box_link" };
    manager->setActiveCollisionObjects(active_links);

    // Put the boxes 0.1m in collision
    tesseract::common::LinkIdTransformMap tmap;
    tmap["boxbot_link"] = Eigen::Isometry3d::Identity();
    tmap["test_box_link"] = Eigen::Isometry3d::Identity();
    tmap["test_box_link"].translate(Eigen::Vector3d(0.9, 0, 0));

    // In collision by default
    {
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectoryState(contacts, *manager, tmap, default_collision_check_config.contact_request);
      EXPECT_FALSE(contacts.empty());
    }

    // Not in collision if link disabled
    {
      contact_manager_config.modify_object_enabled["boxbot_link"] = false;
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectoryState(contacts, *manager, tmap, default_collision_check_config.contact_request);
      EXPECT_TRUE(contacts.empty());
    }

    // Re-enable it. Now in collision again
    {
      contact_manager_config.modify_object_enabled["boxbot_link"] = true;
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectoryState(contacts, *manager, tmap, default_collision_check_config.contact_request);
      EXPECT_FALSE(contacts.empty());
    }

    // Disable a link that doesn't exist. Still in collision
    {
      contact_manager_config.modify_object_enabled["nonexistant_link"] = false;
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectoryState(contacts, *manager, tmap, default_collision_check_config.contact_request);
      EXPECT_FALSE(contacts.empty());
    }
  }

  // Check Continuous
  {
    auto contact_manager_config = default_contact_manager_config;
    ContinuousContactManager::Ptr manager = env->getContinuousContactManager();
    std::vector<tesseract::common::LinkId> active_links = { "boxbot_link", "test_box_link" };
    manager->setActiveCollisionObjects(active_links);

    // Put the swept volume of the boxes 0.1m in collision
    tesseract::common::LinkIdTransformMap tmap1;
    tmap1["boxbot_link"] = Eigen::Isometry3d::Identity();
    tmap1["test_box_link"] = Eigen::Isometry3d::Identity();
    tmap1["test_box_link"].translate(Eigen::Vector3d(0.9, 2, 0));

    tesseract::common::LinkIdTransformMap tmap2;
    tmap2["boxbot_link"] = Eigen::Isometry3d::Identity();
    tmap2["test_box_link"] = Eigen::Isometry3d::Identity();
    tmap2["test_box_link"].translate(Eigen::Vector3d(0.9, -2, 0));

    {
      contacts.clear();
      checkTrajectorySegment(contacts, *manager, tmap1, tmap2, default_collision_check_config.contact_request);
      // In collision by default
      EXPECT_FALSE(contacts.empty());
    }

    // Not in collision if link disabled
    {
      contact_manager_config.modify_object_enabled["boxbot_link"] = false;
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectorySegment(contacts, *manager, tmap1, tmap2, default_collision_check_config.contact_request);
      EXPECT_TRUE(contacts.empty());
    }

    // Re-enable it. Now in collision again
    {
      contact_manager_config.modify_object_enabled["boxbot_link"] = true;
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectorySegment(contacts, *manager, tmap1, tmap2, default_collision_check_config.contact_request);
      EXPECT_FALSE(contacts.empty());
    }

    // Disable a link that doesn't exist. Still in collision
    {
      contact_manager_config.modify_object_enabled["nonexistant_link"] = false;
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectorySegment(contacts, *manager, tmap1, tmap2, default_collision_check_config.contact_request);
      EXPECT_FALSE(contacts.empty());
    }
  }
}

TEST(TesseractEnvironmentUtils, checkTrajectoryState)  // NOLINT
{
  tesseract::common::GeneralResourceLocator locator;

  auto scene_graph = getSceneGraph(locator);
  EXPECT_TRUE(scene_graph != nullptr);

  auto srdf = getSRDFModel(*scene_graph, locator);
  EXPECT_TRUE(srdf != nullptr);

  auto env = std::make_shared<Environment>();
  bool success = env->init(*scene_graph, srdf);
  EXPECT_TRUE(success);

  // Setup CollisionCheckConfig
  CollisionCheckConfig default_collision_check_config;
  default_collision_check_config.longest_valid_segment_length = 0.1;
  default_collision_check_config.contact_request.type = tesseract::collision::ContactTestType::FIRST;
  default_collision_check_config.type = tesseract::collision::CollisionEvaluatorType::DISCRETE;

  ContactManagerConfig default_contact_manager_config;
  default_contact_manager_config.default_margin = 0.0;

  tesseract::collision::ContactResultMap contacts;
  // Check Discrete
  {
    auto contact_manager_config = default_contact_manager_config;
    DiscreteContactManager::Ptr manager = env->getDiscreteContactManager();
    std::vector<tesseract::common::LinkId> active_links = { "boxbot_link", "test_box_link" };
    manager->setActiveCollisionObjects(active_links);

    // Put the boxes 0.05m away from each other
    tesseract::common::LinkIdTransformMap tmap;
    tmap["boxbot_link"] = Eigen::Isometry3d::Identity();
    tmap["test_box_link"] = Eigen::Isometry3d::Identity();
    tmap["test_box_link"].translate(Eigen::Vector3d(1.05, 0, 0));

    // Not in collision
    {
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectoryState(contacts, *manager, tmap, default_collision_check_config.contact_request);
      EXPECT_TRUE(contacts.empty());
    }
    // In collision if manager->applyContactManagerConfig works correctly
    {
      contact_manager_config.default_margin = 0.1;
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectoryState(contacts, *manager, tmap, default_collision_check_config.contact_request);
      EXPECT_FALSE(contacts.empty());
    }
    // Not collision if checkTrajectoryState applies the config
    {
      contact_manager_config.default_margin = 0.0;
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectoryState(contacts, *manager, tmap, default_collision_check_config.contact_request);
      EXPECT_TRUE(contacts.empty());
    }
    // In collision if checkTrajectoryState applies the config
    {
      contact_manager_config.default_margin = 0.1;
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectoryState(contacts, *manager, tmap, default_collision_check_config.contact_request);
      EXPECT_FALSE(contacts.empty());
    }
  }

  // Check Continuous
  {
    auto contact_manager_config = default_contact_manager_config;
    ContinuousContactManager::Ptr manager = env->getContinuousContactManager();
    std::vector<tesseract::common::LinkId> active_links = { "boxbot_link", "test_box_link" };
    manager->setActiveCollisionObjects(active_links);

    // Put the swept volume of the boxes 0.05m away from each other
    tesseract::common::LinkIdTransformMap tmap1;
    tmap1["boxbot_link"] = Eigen::Isometry3d::Identity();
    tmap1["test_box_link"] = Eigen::Isometry3d::Identity();
    tmap1["test_box_link"].translate(Eigen::Vector3d(1.05, 2, 0));

    tesseract::common::LinkIdTransformMap tmap2;
    tmap2["boxbot_link"] = Eigen::Isometry3d::Identity();
    tmap2["test_box_link"] = Eigen::Isometry3d::Identity();
    tmap2["test_box_link"].translate(Eigen::Vector3d(1.05, -2, 0));

    // Not in collision
    {
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectorySegment(contacts, *manager, tmap1, tmap2, default_collision_check_config.contact_request);
      EXPECT_TRUE(contacts.empty());
    }
    // In collision if manager->applyContactManagerConfig works correctly
    {
      contact_manager_config.default_margin = 0.1;
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectorySegment(contacts, *manager, tmap1, tmap2, default_collision_check_config.contact_request);
      EXPECT_FALSE(contacts.empty());
    }
    // Not collision if checkTrajectoryState applies the config
    {
      contact_manager_config.default_margin = 0.0;
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectorySegment(contacts, *manager, tmap1, tmap2, default_collision_check_config.contact_request);
      EXPECT_TRUE(contacts.empty());
    }
    // In collision if checkTrajectoryState applies the config
    {
      contact_manager_config.default_margin = 0.1;
      manager->applyContactManagerConfig(contact_manager_config);
      contacts.clear();
      checkTrajectorySegment(contacts, *manager, tmap1, tmap2, default_collision_check_config.contact_request);
      EXPECT_FALSE(contacts.empty());
    }
  }
}

TEST(TesseractEnvironmentUtils, emptyActiveSetUpdatesTrajectoryTransforms)  // NOLINT
{
  tesseract::common::GeneralResourceLocator locator;
  auto scene_graph = getSceneGraph(locator);
  ASSERT_NE(scene_graph, nullptr);
  Environment env;
  ASSERT_TRUE(env.init(*scene_graph, getSRDFModel(*scene_graph, locator)));

  // Two unit boxes. Both endpoints are free, but the sweep crosses the box at the origin.
  tesseract::common::LinkIdTransformMap overlap;
  overlap["boxbot_link"] = Eigen::Isometry3d::Identity();
  overlap["test_box_link"] = Eigen::Isometry3d::Identity();
  overlap["test_box_link"].translation().x() = 0.5;
  auto start = overlap;
  auto finish = overlap;
  start["test_box_link"].translation().y() = 2;
  finish["test_box_link"].translation().y() = -2;

  const ContactRequest request;
  const auto check_states = [&](auto& manager) {
    const auto collides = [&](const auto& state) {
      ContactResultMap contacts;
      checkTrajectoryState(contacts, manager, state, request);
      return !contacts.empty();
    };
    manager.setActiveCollisionObjects({ "test_box_link" });
    EXPECT_TRUE(collides(overlap));
    EXPECT_FALSE(collides(start));
    manager.setActiveCollisionObjects({ "boxbot_link" });
    EXPECT_FALSE(collides(overlap));  // test_box_link is static at y = 2
    manager.setActiveCollisionObjects({});
    EXPECT_TRUE(collides(overlap));
    EXPECT_FALSE(collides(finish));
    EXPECT_FALSE(collides(start));
  };

  for (const char* name : { "BulletDiscreteBVHManager", "BulletDiscreteSimpleManager", "FCLDiscreteBVHManager" })
  {
    SCOPED_TRACE(name);
    auto manager = env.getDiscreteContactManager(name);
    ASSERT_NE(manager, nullptr);
    check_states(*manager);
  }
  for (const char* name : { "BulletCastBVHManager", "BulletCastSimpleManager" })
  {
    SCOPED_TRACE(name);
    auto manager = env.getContinuousContactManager(name);
    ASSERT_NE(manager, nullptr);
    check_states(*manager);

    ContactResultMap contacts;
    manager->setActiveCollisionObjects({ "boxbot_link" });
    checkTrajectorySegment(contacts, *manager, start, finish, request);
    ASSERT_TRUE(contacts.empty());
    manager->setActiveCollisionObjects({});
    checkTrajectorySegment(contacts, *manager, start, finish, request);
    EXPECT_FALSE(contacts.empty());
    contacts.clear();
    checkTrajectoryState(contacts, *manager, start, request);
    EXPECT_TRUE(contacts.empty());  // The preceding sweep must be gone.
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
