#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/test_suite/collision_octomap_octomap_unit.hpp>
#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_cast_simple_manager.h>
#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_utils.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>

using namespace tesseract::collision;

TEST(TesseractCollisionUnit, BulletOctreePreservesRotatedLeafOffset)  // NOLINT
{
  // The long offset makes the small rotation visible even with single-precision Bullet.
  const Eigen::Vector3d center(24576.5, -0.5, 0.5);
  auto tree = std::make_shared<octomap::OcTree>(1.0);
  tree->updateNode(center.x(), center.y(), center.z(), true);
  auto voxel = std::make_shared<tesseract::geometry::Octree>(tree, tesseract::geometry::OctreeSubType::SPHERE_OUTSIDE);
  for (double angle : { 0.0, 0x1p-40, 0x1p-39 })
  {
    const Eigen::Isometry3d local(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
    bullet_internal::CollisionObjectWrapper cow("voxel", 0, { voxel }, { local });
    const auto* shape = cow.getCollisionShape();
    btTransform tf = btTransform::getIdentity();
    while (shape->isCompound())
    {
      const auto* compound = static_cast<const btCompoundShape*>(shape);
      ASSERT_EQ(compound->getNumChildShapes(), 1);
      tf *= compound->getChildTransform(0);
      shape = compound->getChildShape(0);
    }
    EXPECT_EQ(tf.getOrigin().y(), static_cast<btScalar>((local * center).y()));
  }
}

TEST(TesseractCollisionUnit, BulletDiscreteSimpleCollisionOctomapOctomapUnit)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  test_suite::runTest(checker);
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHCollisionOctomapOctomapUnit)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  test_suite::runTest(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousSimpleCollisionOctomapOctomapUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTest(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousBVHCollisionOctomapOctomapUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTest(checker);
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionOctomapOctomapUnit)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  test_suite::runTest(checker);
}

// This tests the octomap subshape types SPHERE_INSIDE and SPHERE_OUTSIDE (FCL has no continuous manager)
int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
