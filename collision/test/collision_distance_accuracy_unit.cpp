#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/test_suite/collision_distance_accuracy_unit.hpp>
#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>

using namespace tesseract::collision;

namespace
{
/// [m] Bullet's depth of two spheres is exact but for rounding. Worst seen over the test's poses: 2.8e-17.
constexpr double BULLET_SPHERE_DEPTH_TOLERANCE = 1e-12;
/// [m] FCL finds the depth of two spheres by iteration (EPA), to 1e-6 by default. Worst seen over the test's poses:
/// 9.9e-7.
constexpr double FCL_SPHERE_DEPTH_TOLERANCE = 2e-6;
/// [m] Bullet's distance to an octree leaf is always on the large side. Worst seen over the test's poses: 4.4e-7.
constexpr double BULLET_OCTREE_DISTANCE_TOLERANCE = 1e-6;
/// [m] As for FCL's other pairs. Without the tight distance tolerance for leaves, the worst seen was 7.3e-6.
constexpr double FCL_OCTREE_DISTANCE_TOLERANCE = 1e-7;
}  // namespace

TEST(TesseractCollisionUnit, BulletDiscreteSimpleDistanceAccuracySphereAboveTableUnit)  // NOLINT
{
  test_suite::runSphereAboveTableTest(BulletDiscreteSimpleManager());
}

TEST(TesseractCollisionUnit, BulletDiscreteSimpleDistanceAccuracyBoxCornerAboveTableUnit)  // NOLINT
{
  test_suite::runBoxCornerAboveTableTest(BulletDiscreteSimpleManager());
}

TEST(TesseractCollisionUnit, BulletDiscreteSimpleDistanceAccuracyTiltedCylinderAboveTableUnit)  // NOLINT
{
  test_suite::runTiltedCylinderAboveTableTest(BulletDiscreteSimpleManager());
}

TEST(TesseractCollisionUnit, BulletDiscreteSimpleDistanceAccuracyTiltedCylinderAboveOctreeTableUnit)  // NOLINT
{
  test_suite::runTiltedCylinderAboveOctreeTableTest(BulletDiscreteSimpleManager(), BULLET_OCTREE_DISTANCE_TOLERANCE);
}

TEST(TesseractCollisionUnit, BulletDiscreteSimpleDistanceAccuracyOverlappingShapesUnit)  // NOLINT
{
  test_suite::runOverlappingShapesTest(BulletDiscreteSimpleManager(), BULLET_SPHERE_DEPTH_TOLERANCE);
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHDistanceAccuracySphereAboveTableUnit)  // NOLINT
{
  test_suite::runSphereAboveTableTest(BulletDiscreteBVHManager());
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHDistanceAccuracyBoxCornerAboveTableUnit)  // NOLINT
{
  test_suite::runBoxCornerAboveTableTest(BulletDiscreteBVHManager());
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHDistanceAccuracyTiltedCylinderAboveTableUnit)  // NOLINT
{
  test_suite::runTiltedCylinderAboveTableTest(BulletDiscreteBVHManager());
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHDistanceAccuracyTiltedCylinderAboveOctreeTableUnit)  // NOLINT
{
  test_suite::runTiltedCylinderAboveOctreeTableTest(BulletDiscreteBVHManager(), BULLET_OCTREE_DISTANCE_TOLERANCE);
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHDistanceAccuracyOverlappingShapesUnit)  // NOLINT
{
  test_suite::runOverlappingShapesTest(BulletDiscreteBVHManager(), BULLET_SPHERE_DEPTH_TOLERANCE);
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHDistanceAccuracySphereAboveTableUnit)  // NOLINT
{
  test_suite::runSphereAboveTableTest(FCLDiscreteBVHManager());
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHDistanceAccuracyBoxCornerAboveTableUnit)  // NOLINT
{
  test_suite::runBoxCornerAboveTableTest(FCLDiscreteBVHManager());
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHDistanceAccuracyTiltedCylinderAboveTableUnit)  // NOLINT
{
  test_suite::runTiltedCylinderAboveTableTest(FCLDiscreteBVHManager());
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHDistanceAccuracyTiltedCylinderAboveOctreeTableUnit)  // NOLINT
{
  test_suite::runTiltedCylinderAboveOctreeTableTest(FCLDiscreteBVHManager(), FCL_OCTREE_DISTANCE_TOLERANCE);
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHDistanceAccuracyOverlappingShapesUnit)  // NOLINT
{
  test_suite::runOverlappingShapesTest(FCLDiscreteBVHManager(), FCL_SPHERE_DEPTH_TOLERANCE);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
