#ifndef TESSERACT_COLLISION_COLLISION_BOX_BOX_UNIT_HPP
#define TESSERACT_COLLISION_COLLISION_BOX_BOX_UNIT_HPP

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/convex_hull_utils.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/common.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/common/ply_io.h>

#include <unordered_set>

namespace tesseract::collision::test_suite
{
namespace detail
{
inline void addCollisionObjects(DiscreteContactManager& checker, bool use_convex_mesh = false)
{
  //////////////////////
  // Add box to checker
  //////////////////////
  CollisionShapePtr box = std::make_shared<tesseract::geometry::Box>(1, 1, 1);
  Eigen::Isometry3d box_pose;
  box_pose.setIdentity();

  CollisionShapesConst obj1_shapes;
  tesseract::common::VectorIsometry3d obj1_poses;
  obj1_shapes.push_back(box);
  obj1_poses.push_back(box_pose);

  checker.addCollisionObject("box_link", 0, obj1_shapes, obj1_poses, false);
  checker.enableCollisionObject("box_link");

  /////////////////////////////////////////////
  // Add thin box to checker which is disabled
  /////////////////////////////////////////////
  CollisionShapePtr thin_box = std::make_shared<tesseract::geometry::Box>(0.1, 1, 1);
  Eigen::Isometry3d thin_box_pose;
  thin_box_pose.setIdentity();

  CollisionShapesConst obj2_shapes;
  tesseract::common::VectorIsometry3d obj2_poses;
  obj2_shapes.push_back(thin_box);
  obj2_poses.push_back(thin_box_pose);

  checker.addCollisionObject("thin_box_link", 0, obj2_shapes, obj2_poses);
  checker.disableCollisionObject("thin_box_link");

  /////////////////////////////////////////////////////////////////
  // Add second box to checker. If use_convex_mesh = true then this
  // box will be added as a convex hull mesh.
  /////////////////////////////////////////////////////////////////
  CollisionShapePtr second_box;

  if (use_convex_mesh)
  {
    auto mesh_vertices = std::make_shared<tesseract::common::VectorVector3d>();
    auto mesh_faces = std::make_shared<Eigen::VectorXi>();
    // TODO: Need to figure out why this test not pass of bullet when using the box_2m.ply mesh
    tesseract::common::GeneralResourceLocator locator;
    EXPECT_GT(tesseract::common::loadSimplePlyFile(
                  locator.locateResource("package://tesseract/support/meshes/box2_2m.ply")->getFilePath(),
                  *mesh_vertices,
                  *mesh_faces,
                  true),
              0);

    auto mesh = std::make_shared<tesseract::geometry::Mesh>(mesh_vertices, mesh_faces);
    second_box = makeConvexMesh(*mesh);
  }
  else
  {
    second_box = std::make_shared<tesseract::geometry::Box>(2, 2, 2);
  }

  Eigen::Isometry3d second_box_pose;
  second_box_pose.setIdentity();

  CollisionShapesConst obj3_shapes;
  tesseract::common::VectorIsometry3d obj3_poses;
  obj3_shapes.push_back(second_box);
  obj3_poses.push_back(second_box_pose);

  checker.addCollisionObject("second_box_link", 0, obj3_shapes, obj3_poses);

  /////////////////////////////////////////////
  // Add box and remove
  /////////////////////////////////////////////
  Eigen::Isometry3d remove_box_pose;
  remove_box_pose.setIdentity();

  CollisionShapesConst obj4_shapes;
  tesseract::common::VectorIsometry3d obj4_poses;
  obj4_shapes.push_back(thin_box);
  obj4_poses.push_back(remove_box_pose);

  checker.addCollisionObject("remove_box_link", 0, obj4_shapes, obj4_poses);
  EXPECT_TRUE(checker.getCollisionObjects().size() == 4);
  EXPECT_TRUE(checker.hasCollisionObject("remove_box_link"));
  checker.removeCollisionObject("remove_box_link");
  EXPECT_FALSE(checker.hasCollisionObject("remove_box_link"));

  /////////////////////////////////////////////
  // Try functions on a link that does not exist
  /////////////////////////////////////////////
  EXPECT_FALSE(checker.removeCollisionObject("link_does_not_exist"));
  EXPECT_FALSE(checker.enableCollisionObject("link_does_not_exist"));
  EXPECT_FALSE(checker.disableCollisionObject("link_does_not_exist"));

  /////////////////////////////////////////////
  // Try to add empty Collision Object
  /////////////////////////////////////////////
  EXPECT_FALSE(
      checker.addCollisionObject("empty_link", 0, CollisionShapesConst(), tesseract::common::VectorIsometry3d()));

  /////////////////////////////////////////////
  // Check sizes
  /////////////////////////////////////////////
  EXPECT_TRUE(checker.getCollisionObjects().size() == 3);
  for (const auto& co : checker.getCollisionObjects())
  {
    EXPECT_TRUE(checker.getCollisionObjectGeometries(co).size() == 1);
    EXPECT_TRUE(checker.getCollisionObjectGeometriesTransforms(co).size() == 1);
    for (const auto& cgt : checker.getCollisionObjectGeometriesTransforms(co))
    {
      EXPECT_TRUE(cgt.isApprox(Eigen::Isometry3d::Identity(), 1e-5));
    }
  }
}

inline void runTestTyped(DiscreteContactManager& checker, ContactTestType test_type)
{
  //////////////////////////////////////
  // Test when object is inside another
  //////////////////////////////////////
  std::vector<tesseract::common::LinkId> active_links{ "box_link", "second_box_link" };
  checker.setActiveCollisionObjects(active_links);
  EXPECT_EQ(checker.getActiveCollisionObjects(),
            std::unordered_set<tesseract::common::LinkId>(active_links.begin(), active_links.end()));

  EXPECT_TRUE(checker.getContactAllowedValidator() == nullptr);

  checker.setCollisionMarginData(CollisionMarginData(0.1));
  EXPECT_NEAR(checker.getCollisionMarginData().getCollisionMargin("box_link", "second_box_link"), 0.1, 1e-5);

  // Set the collision object transforms
  tesseract::common::LinkIdTransformMap location;
  location["box_link"] = Eigen::Isometry3d::Identity();
  location["box_link"].translation()(0) = 0.2;
  location["box_link"].translation()(1) = 0.1;
  location["second_box_link"] = Eigen::Isometry3d::Identity();

  checker.setCollisionObjectsTransform(location);

  // Perform collision check
  ContactResultMap result;
  checker.contactTest(result, ContactRequest(test_type));

  ContactResultVector result_vector;
  result.flattenMoveResults(result_vector);

  EXPECT_TRUE(!result_vector.empty());
  EXPECT_NEAR(result_vector[0].distance, -1.30, 0.001);
  EXPECT_NEAR(result_vector[0].nearest_points[0][1], result_vector[0].nearest_points[1][1], 0.001);
  EXPECT_NEAR(result_vector[0].nearest_points[0][2], result_vector[0].nearest_points[1][2], 0.001);

  std::vector<int> idx = { 0, 1, 1 };
  if (result_vector[0].link_ids[0] != "box_link")
    idx = { 1, 0, -1 };

  if (result_vector[0].single_contact_point)
  {
    EXPECT_NEAR(result_vector[0].nearest_points[0][0], result_vector[0].nearest_points[1][0], 0.001);
    EXPECT_FALSE(std::abs(result_vector[0].nearest_points[0][0] - (-0.3)) > 0.001 &&
                 std::abs(result_vector[0].nearest_points[0][0] - (1.0)) > 0.001);
  }
  else
  {
    EXPECT_NEAR(result_vector[0].nearest_points[static_cast<size_t>(idx[0])][0], -0.3, 0.001);
    EXPECT_NEAR(result_vector[0].nearest_points[static_cast<size_t>(idx[1])][0], 1.0, 0.001);
  }

  EXPECT_NEAR(result_vector[0].normal[0], idx[2] * -1.0, 0.001);
  EXPECT_NEAR(result_vector[0].normal[1], idx[2] * 0.0, 0.001);
  EXPECT_NEAR(result_vector[0].normal[2], idx[2] * 0.0, 0.001);

  ////////////////////////////////////////////////
  // Test object is outside the contact distance
  ////////////////////////////////////////////////
  {
    location["box_link"].translation() = Eigen::Vector3d(1.60, 0, 0);
    result.clear();
    result_vector.clear();

    // Use different method for setting transforms
    std::vector<tesseract::common::LinkId> link_ids = { "box_link" };
    tesseract::common::VectorIsometry3d transforms = { location["box_link"] };
    checker.setCollisionObjectsTransform(link_ids, transforms);
    checker.contactTest(result, test_type);
    result.flattenCopyResults(result_vector);

    EXPECT_TRUE(result_vector.empty());
  }
  ////////////////////////////////////////////////
  // Test object is outside the contact distance only for this link pair
  ////////////////////////////////////////////////
  {
    CollisionMarginData data = checker.getCollisionMarginData();
    data.setCollisionMargin("not_box_link", "also_not_box_link", 1.7);
    checker.setCollisionMarginData(data);

    EXPECT_EQ(checker.getCollisionMarginData().getMaxCollisionMargin(), 1.7);
    EXPECT_NEAR(checker.getCollisionMarginData().getCollisionMargin("box_link", "second_box_link"), 0.1, 1e-5);
    location["box_link"].translation() = Eigen::Vector3d(1.60, 0, 0);
    result.clear();
    result_vector.clear();

    // Use different method for setting transforms
    std::vector<tesseract::common::LinkId> link_ids = { "box_link" };
    tesseract::common::VectorIsometry3d transforms = { location["box_link"] };
    checker.setCollisionObjectsTransform(link_ids, transforms);
    checker.contactTest(result, test_type);
    result.flattenMoveResults(result_vector);

    EXPECT_TRUE(result_vector.empty());
  }
  /////////////////////////////////////////////
  // Test object inside the contact distance only for this link pair
  /////////////////////////////////////////////
  {
    result.clear();
    result_vector.clear();

    CollisionMarginData data(0.1);
    data.setCollisionMargin("box_link", "second_box_link", 0.25);

    checker.setCollisionMarginData(data);
    EXPECT_NEAR(checker.getCollisionMarginData().getCollisionMargin("box_link", "second_box_link"), 0.25, 1e-5);
    EXPECT_NEAR(checker.getCollisionMarginData().getMaxCollisionMargin(), 0.25, 1e-5);
    checker.contactTest(result, ContactRequest(test_type));
    result.flattenCopyResults(result_vector);

    EXPECT_TRUE(!result_vector.empty());
    EXPECT_NEAR(result_vector[0].distance, 0.1, 0.001);
    EXPECT_NEAR(result_vector[0].nearest_points[0][1], result_vector[0].nearest_points[1][1], 0.001);
    EXPECT_NEAR(result_vector[0].nearest_points[0][2], result_vector[0].nearest_points[1][2], 0.001);

    idx = { 0, 1, 1 };
    if (result_vector[0].link_ids[0] != "box_link")
      idx = { 1, 0, -1 };

    if (result_vector[0].single_contact_point)
    {
      EXPECT_NEAR(result_vector[0].nearest_points[0][0], result_vector[0].nearest_points[1][0], 0.001);
      EXPECT_FALSE(std::abs(result_vector[0].nearest_points[0][0] - (1.1)) > 0.001 &&
                   std::abs(result_vector[0].nearest_points[0][0] - (1.0)) > 0.001);
    }
    else
    {
      EXPECT_NEAR(result_vector[0].nearest_points[static_cast<size_t>(idx[0])][0], 1.1, 0.001);
      EXPECT_NEAR(result_vector[0].nearest_points[static_cast<size_t>(idx[1])][0], 1.0, 0.001);
    }

    EXPECT_NEAR(result_vector[0].normal[0], idx[2] * -1.0, 0.001);
    EXPECT_NEAR(result_vector[0].normal[1], idx[2] * 0.0, 0.001);
    EXPECT_NEAR(result_vector[0].normal[2], idx[2] * 0.0, 0.001);
  }
  /////////////////////////////////////////////
  // Test object inside the contact distance
  /////////////////////////////////////////////
  {
    result.clear();
    result_vector.clear();

    checker.setCollisionMarginData(CollisionMarginData(0.25));
    EXPECT_NEAR(checker.getCollisionMarginData().getMaxCollisionMargin(), 0.25, 1e-5);
    checker.contactTest(result, ContactRequest(test_type));
    result.flattenMoveResults(result_vector);

    EXPECT_TRUE(!result_vector.empty());
    EXPECT_NEAR(result_vector[0].distance, 0.1, 0.001);
    EXPECT_NEAR(result_vector[0].nearest_points[0][1], result_vector[0].nearest_points[1][1], 0.001);
    EXPECT_NEAR(result_vector[0].nearest_points[0][2], result_vector[0].nearest_points[1][2], 0.001);

    idx = { 0, 1, 1 };
    if (result_vector[0].link_ids[0] != "box_link")
      idx = { 1, 0, -1 };

    if (result_vector[0].single_contact_point)
    {
      EXPECT_NEAR(result_vector[0].nearest_points[0][0], result_vector[0].nearest_points[1][0], 0.001);
      EXPECT_FALSE(std::abs(result_vector[0].nearest_points[0][0] - (1.1)) > 0.001 &&
                   std::abs(result_vector[0].nearest_points[0][0] - (1.0)) > 0.001);
    }
    else
    {
      EXPECT_NEAR(result_vector[0].nearest_points[static_cast<size_t>(idx[0])][0], 1.1, 0.001);
      EXPECT_NEAR(result_vector[0].nearest_points[static_cast<size_t>(idx[1])][0], 1.0, 0.001);
    }

    EXPECT_NEAR(result_vector[0].normal[0], idx[2] * -1.0, 0.001);
    EXPECT_NEAR(result_vector[0].normal[1], idx[2] * 0.0, 0.001);
    EXPECT_NEAR(result_vector[0].normal[2], idx[2] * 0.0, 0.001);
  }
}
}  // namespace detail

inline void runTest(DiscreteContactManager& checker, bool use_convex_mesh = false)
{
  // Add collision objects
  detail::addCollisionObjects(checker, use_convex_mesh);

  // Call it again to test adding same object
  detail::addCollisionObjects(checker, use_convex_mesh);

  detail::runTestTyped(checker, ContactTestType::FIRST);
  detail::runTestTyped(checker, ContactTestType::CLOSEST);
  detail::runTestTyped(checker, ContactTestType::ALL);
}

/**
 * @brief Two boxes with parallel faces 3 mm apart, at a state where the x-overlap / gap ratio equals a ratio of the
 * box half-extents (issue #1397). Both pair orders and several margins must report the 3 mm gap.
 */
inline void runExactRatioGapTest(DiscreteContactManager& checker)
{
  // a's +y face at y = 0.020, b's -y face at y = 0.023
  constexpr double expected_distance = 0.003;
  const Eigen::Vector3d a_translation(0.0655, 0.0, 1.6400000000000001);
  const Eigen::Vector3d b_translation(0.0, 0.033, 1.64);

  // Pair order differs between managers (name vs. insertion order), so permute both
  for (const bool a_first : { true, false })
  {
    for (const auto& [a_name, b_name] : std::vector<std::pair<std::string, std::string>>{ { "a", "b" }, { "b", "a" } })
    {
      SCOPED_TRACE("a = " + a_name + ", b = " + b_name + ", a added first = " + std::to_string(a_first));
      auto manager = checker.clone();

      CollisionShapesConst a_shapes{ std::make_shared<tesseract::geometry::Box>(0.04, 0.04, 0.15) };
      CollisionShapesConst b_shapes{ std::make_shared<tesseract::geometry::Box>(0.10, 0.02, 0.06) };
      const tesseract::common::VectorIsometry3d identity{ Eigen::Isometry3d::Identity() };
      if (a_first)
      {
        manager->addCollisionObject(a_name, 0, a_shapes, identity);
        manager->addCollisionObject(b_name, 0, b_shapes, identity);
      }
      else
      {
        manager->addCollisionObject(b_name, 0, b_shapes, identity);
        manager->addCollisionObject(a_name, 0, a_shapes, identity);
      }
      manager->setActiveCollisionObjects({ a_name, b_name });

      tesseract::common::LinkIdTransformMap location;
      location[a_name] = Eigen::Isometry3d::Identity();
      location[a_name].translation() = a_translation;
      location[b_name] = Eigen::Isometry3d::Identity();
      location[b_name].translation() = b_translation;
      manager->setCollisionObjectsTransform(location);

      for (const double margin : { 0.01, 0.05 })
      {
        SCOPED_TRACE("margin = " + std::to_string(margin));
        manager->setCollisionMarginData(CollisionMarginData(margin));

        ContactResultMap result;
        manager->contactTest(result, ContactRequest(ContactTestType::ALL));
        ContactResultVector result_vector;
        result.flattenMoveResults(result_vector);

        ASSERT_EQ(result_vector.size(), 1);
        const ContactResult& cr = result_vector[0];
        EXPECT_NEAR(cr.distance, expected_distance, 1e-6);

        const std::size_t ia = (cr.link_ids[0] == a_name) ? 0 : 1;
        const std::size_t ib = 1 - ia;
        EXPECT_NEAR(cr.nearest_points[ia].y(), 0.020, 1e-6);
        EXPECT_NEAR(cr.nearest_points[ib].y(), 0.023, 1e-6);
        EXPECT_NEAR((cr.nearest_points[ib] - cr.nearest_points[ia]).norm(), expected_distance, 1e-6);
      }
    }
  }
}

}  // namespace tesseract::collision::test_suite
#endif  // COLLISION_BOX_BOX_UNIT_HPP
