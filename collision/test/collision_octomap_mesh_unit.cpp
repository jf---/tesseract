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

/**
 * @brief Where the plane of upstream's scene is moved to for a test without a margin: off the octree's 0.5 m leaf grid,
 * which upstream's plane lies on, so each leaf and triangle either penetrate or are apart. A touching pair is a tie at
 * margin 0, settled by rounding (FCL's GJK gives 1e-17 to 4e-9 m where Bullet gives -0).
 */
const Eigen::Vector3d PLANE_OFF_LEAF_GRID(0.0123, 0.0321, 0.1);

/**
 * @brief The ALL contacts of upstream's octree and plane scene, by (octree leaf, mesh triangle)
 * @param default_margin The default collision margin
 * @param pair_margin The collision margin of the octree and plane pair
 * @param plane_position The plane's position
 */
std::map<std::pair<int, int>, LeafTriangleContact> leafTriangleContacts(DiscreteContactManager& checker,
                                                                        double default_margin,
                                                                        double pair_margin,
                                                                        const Eigen::Vector3d& plane_position)
{
  test_suite::detail::addCollisionObjects(checker);
  checker.setActiveCollisionObjects({ "octomap_link", "plane_link" });
  checker.setCollisionMarginData(CollisionMarginData(default_margin));
  checker.setCollisionMarginPair("octomap_link", "plane_link", pair_margin);

  tesseract::common::LinkIdTransformMap location;
  location["octomap_link"] = Eigen::Isometry3d::Identity();
  location["plane_link"] = Eigen::Isometry3d::Identity();
  location["plane_link"].translation() = plane_position;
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
  const auto bullet_pairs = leafTriangleContacts(bullet_checker, 0.5, 0.1, Eigen::Vector3d::Zero());
  const auto fcl_pairs = leafTriangleContacts(fcl_checker, 0.5, 0.1, Eigen::Vector3d::Zero());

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

/**
 * @brief Without a margin too, FCL reports the (octree leaf, triangle) pairs Bullet reports, the leaf named by Bullet's
 * ordinal (the collision query reported FCL's octree node offset instead, tesseract#1356), each as FCL reports it with
 * a margin.
 *
 * The depth is not Bullet's: FCL's for a leaf and a triangle is libccd MPR's estimate, up to 0.047 m deeper than the
 * exact one Bullet's EPA finds here (measured on macOS arm64).
 */
TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionOctomapMeshLeafTriangleContactsMarginZeroUnit)  // NOLINT
{
  BulletDiscreteBVHManager bullet_checker;
  FCLDiscreteBVHManager fcl_checker;
  FCLDiscreteBVHManager fcl_margin_checker;
  const auto bullet_pairs = leafTriangleContacts(bullet_checker, 0, 0, PLANE_OFF_LEAF_GRID);
  const auto fcl_pairs = leafTriangleContacts(fcl_checker, 0, 0, PLANE_OFF_LEAF_GRID);
  const auto fcl_margin_pairs = leafTriangleContacts(fcl_margin_checker, 0.1, 0.1, PLANE_OFF_LEAF_GRID);

  ASSERT_GT(bullet_pairs.size(), 1);
  ASSERT_EQ(fcl_pairs.size(), bullet_pairs.size());
  for (const auto& [key, bullet_contact] : bullet_pairs)
  {
    // Off the leaf grid every pair penetrates: none is a touching tie
    ASSERT_LT(bullet_contact.distance, -TOUCHING_DISTANCE) << "leaf " << key.first << " triangle " << key.second;
    ASSERT_EQ(fcl_pairs.count(key), 1) << "leaf " << key.first << " triangle " << key.second;
    ASSERT_EQ(fcl_margin_pairs.count(key), 1) << "leaf " << key.first << " triangle " << key.second;
    const LeafTriangleContact& fcl_contact = fcl_pairs.at(key);
    const LeafTriangleContact& fcl_margin_contact = fcl_margin_pairs.at(key);
    EXPECT_DOUBLE_EQ(fcl_contact.distance, fcl_margin_contact.distance)
        << "leaf " << key.first << " triangle " << key.second;
    EXPECT_TRUE(fcl_contact.normal.isApprox(fcl_margin_contact.normal))
        << "leaf " << key.first << " triangle " << key.second;
  }
}

/** @brief This is to test the shape id and sub-shape id of the contact results. */
int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
