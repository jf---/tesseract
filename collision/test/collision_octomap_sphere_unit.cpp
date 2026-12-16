#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/test_suite/collision_octomap_sphere_unit.hpp>
#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>

using namespace tesseract::collision;

namespace
{
/** @brief A contact's distance and its normal pointing from the octree to the sphere */
struct LeafContact
{
  double distance;
  Eigen::Vector3d normal;
};

/** @brief The ALL contacts of the monkey octree and the sphere at @p margin, by octree leaf (subshape id) */
std::map<int, LeafContact> leafContacts(DiscreteContactManager& checker, double margin)
{
  test_suite::detail::addCollisionObjects(checker, false);
  checker.setActiveCollisionObjects({ "octomap_link", "sphere_link" });
  checker.setDefaultCollisionMargin(margin);

  tesseract::common::LinkIdTransformMap location;
  location["octomap_link"] = Eigen::Isometry3d::Identity();
  location["sphere_link"] = Eigen::Isometry3d::Identity();
  location["sphere_link"].translation() = Eigen::Vector3d(0, 0, 1);
  checker.setCollisionObjectsTransform(location);

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  ContactResultVector result_vector;
  result.flattenMoveResults(result_vector);

  std::map<int, LeafContact> leaves;
  for (const auto& r : result_vector)
  {
    const std::size_t octree_index = (r.link_ids[0] == "octomap_link") ? 0 : 1;
    const Eigen::Vector3d normal = (octree_index == 0) ? r.normal : Eigen::Vector3d(-r.normal);
    EXPECT_TRUE(leaves.emplace(r.subshape_id[octree_index], LeafContact{ r.distance, normal }).second)
        << "leaf " << r.subshape_id[octree_index] << " reported twice";
  }
  return leaves;
}

/** @brief FCL reports at @p margin the leaves Bullet reports, at its distances and with its normals */
void expectBulletLeafContacts(double margin)
{
  BulletDiscreteBVHManager bullet_checker;
  FCLDiscreteBVHManager fcl_checker;
  const std::map<int, LeafContact> bullet_leaves = leafContacts(bullet_checker, margin);
  const std::map<int, LeafContact> fcl_leaves = leafContacts(fcl_checker, margin);

  ASSERT_GT(bullet_leaves.size(), 1);
  ASSERT_EQ(fcl_leaves.size(), bullet_leaves.size());
  for (const auto& [leaf, bullet_contact] : bullet_leaves)
  {
    ASSERT_EQ(fcl_leaves.count(leaf), 1) << "leaf " << leaf;
    const LeafContact& fcl_contact = fcl_leaves.at(leaf);
    EXPECT_NEAR(fcl_contact.distance, bullet_contact.distance, 0.001) << "leaf " << leaf;
    // Only apart: four leaves have a face within 4e-5 m of the sphere's centre (depth 0.24996 against radius 0.25),
    // where FCL's closed form gives that face's normal and Bullet's EPA one 30 to 35 degrees off it
    if (bullet_contact.distance > 0)
    {
      EXPECT_GT(fcl_contact.normal.dot(bullet_contact.normal), 0.999)
          << "leaf " << leaf << " at distance " << bullet_contact.distance << " FCL normal "
          << fcl_contact.normal.transpose() << " Bullet normal " << bullet_contact.normal.transpose();
    }
  }
}
}  // namespace

TEST(TesseractCollisionUnit, BulletDiscreteSimpleCollisionOctomapSphereUnit)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  test_suite::runTest(checker, 0.001, false);
}

TEST(TesseractCollisionUnit, BulletDiscreteSimpleCollisionOctomapSphereConvexHullUnit)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  test_suite::runTest(checker, 0.02, true);
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHCollisionOctomapSphereUnit)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  test_suite::runTest(checker, 0.001, false);
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHCollisionOctomapSphereConvexHullUnit)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  test_suite::runTest(checker, 0.02, true);
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionOctomapSphereUnit)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  test_suite::runTest(checker, 0.001, false);
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionOctomapSphereConvexHullUnit)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  test_suite::runTest(checker, 0.02, true);
}

/**
 * @brief With a margin, FCL reports one contact per octree leaf within it: the leaves Bullet reports, at its distances
 * and with its normals
 */
TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionOctomapSphereLeafContactsUnit)  // NOLINT
{
  expectBulletLeafContacts(0.1);
}

/**
 * @brief Without a margin too, FCL reports one contact per penetrating octree leaf, named by the leaf ordinal Bullet
 * gives it (the collision query reported FCL's octree node offset instead, tesseract#1356)
 */
TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionOctomapSphereLeafContactsMarginZeroUnit)  // NOLINT
{
  expectBulletLeafContacts(0);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
