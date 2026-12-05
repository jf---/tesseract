#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/test_suite/collision_octomap_mesh_unit.hpp>
#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>
#include <tesseract/collision/common.h>
#include <tesseract/common/utils.h>

using namespace tesseract::collision;

TEST(TesseractCollisionUnit, BulletDiscreteSimpleCollisionOctomapSphereMeshUnit)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  test_suite::runTest(checker,
                      tesseract::common::getTempPath() + "BulletDiscreteSimpleCollisionOctomapSphereMeshUnit.ply");
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHCollisionOctomapSphereMeshUnit)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  test_suite::runTest(checker,
                      tesseract::common::getTempPath() + "BulletDiscreteBVHCollisionOctomapSphereMeshUnit.ply");
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionOctomapSphereMeshUnit)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  test_suite::runTest(checker, tesseract::common::getTempPath() + "FCLDiscreteBVHCollisionOctomapSphereMeshUnit.ply");
}

namespace
{
/** @brief Distance (m) below which the scene's pairs touch: they sit exactly on each other, Bullet reports -0 */
constexpr double TOUCHING_DISTANCE = 1e-6;

/** @brief A contact's distance and its normal pointing from the octree to the mesh */
struct LeafTriangleContact
{
  double distance;
  Eigen::Vector3d normal;
};

/** @brief The ALL contacts of upstream's octree and plane scene, by (octree leaf, mesh triangle) */
std::map<std::pair<int, int>, LeafTriangleContact> leafTriangleContacts(DiscreteContactManager& checker)
{
  test_suite::detail::addCollisionObjects(checker);
  checker.setActiveCollisionObjects({ "octomap_link", "plane_link" });
  checker.setCollisionMarginData(CollisionMarginData(0.5));
  checker.setCollisionMarginPair("octomap_link", "plane_link", 0.1);

  tesseract::common::LinkIdTransformMap location;
  location["octomap_link"] = Eigen::Isometry3d::Identity();
  location["plane_link"] = Eigen::Isometry3d::Identity();
  checker.setCollisionObjectsTransform(location);

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  ContactResultVector result_vector;
  result.flattenMoveResults(result_vector);

  std::map<std::pair<int, int>, LeafTriangleContact> pairs;
  for (const auto& r : result_vector)
  {
    const std::size_t octree_index = (r.link_ids[0] == "octomap_link") ? 0 : 1;
    const std::pair<int, int> key{ r.subshape_id[octree_index], r.subshape_id[1 - octree_index] };
    const Eigen::Vector3d normal = (octree_index == 0) ? r.normal : Eigen::Vector3d(-r.normal);
    EXPECT_TRUE(pairs.emplace(key, LeafTriangleContact{ r.distance, normal }).second)
        << "leaf " << key.first << " triangle " << key.second;
    EXPECT_TRUE(r.nearest_points[0].allFinite() && r.nearest_points[1].allFinite());
    EXPECT_NEAR(r.normal.norm(), 1.0, 1e-6) << "leaf " << key.first << " triangle " << key.second;
  }
  return pairs;
}
}  // namespace

/**
 * @brief FCL reports a contact for every (octree leaf, triangle) pair within the margin that Bullet reports, at
 * Bullet's distance and with its normal
 */
TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionOctomapMeshLeafTriangleContactsUnit)  // NOLINT
{
  BulletDiscreteBVHManager bullet_checker;
  FCLDiscreteBVHManager fcl_checker;
  const auto bullet_pairs = leafTriangleContacts(bullet_checker);
  const auto fcl_pairs = leafTriangleContacts(fcl_checker);

  ASSERT_EQ(fcl_pairs.size(), bullet_pairs.size());
  for (const auto& [key, bullet_contact] : bullet_pairs)
  {
    ASSERT_EQ(fcl_pairs.count(key), 1) << "leaf " << key.first << " triangle " << key.second;
    const LeafTriangleContact& fcl_contact = fcl_pairs.at(key);
    EXPECT_NEAR(fcl_contact.distance, bullet_contact.distance, 0.001)
        << "leaf " << key.first << " triangle " << key.second;
    // A touching pair's normal is any plane both touch (a leaf's edge on the plane has many), so only a pair apart
    // has one normal
    if (bullet_contact.distance > TOUCHING_DISTANCE)
    {
      EXPECT_GT(fcl_contact.normal.dot(bullet_contact.normal), 0.999)
          << "leaf " << key.first << " triangle " << key.second << " FCL normal " << fcl_contact.normal.transpose()
          << " Bullet normal " << bullet_contact.normal.transpose();
    }
  }
}

/** @brief This is to test the shape id and sub-shape id of the contact results. */
int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
