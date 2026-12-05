#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/test_suite/collision_deep_penetration_unit.hpp>
#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_cast_simple_manager.h>
#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>

using namespace tesseract::collision;

TEST(TesseractCollisionDeepPenetrationUnit, BulletDiscreteSimpleFlatBox)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  test_suite::runTestFlatBox(checker);
}

TEST(TesseractCollisionDeepPenetrationUnit, BulletDiscreteBVHFlatBox)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  test_suite::runTestFlatBox(checker);
}

TEST(TesseractCollisionDeepPenetrationUnit, FCLDiscreteBVHFlatBox)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  test_suite::runTestFlatBox(checker);
}

TEST(TesseractCollisionDeepPenetrationUnit, BulletDiscreteSimpleSweptHull)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  test_suite::runTestSweptHull(checker);
}

TEST(TesseractCollisionDeepPenetrationUnit, BulletDiscreteBVHSweptHull)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  test_suite::runTestSweptHull(checker);
}

TEST(TesseractCollisionDeepPenetrationUnit, FCLDiscreteBVHSweptHull)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  test_suite::runTestSweptHull(checker);
}

TEST(TesseractCollisionDeepPenetrationUnit, BulletDiscreteSimpleFaceAlignedBoxes)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  test_suite::runTestFaceAlignedBoxes(checker);
}

TEST(TesseractCollisionDeepPenetrationUnit, BulletDiscreteBVHFaceAlignedBoxes)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  test_suite::runTestFaceAlignedBoxes(checker);
}

TEST(TesseractCollisionDeepPenetrationUnit, FCLDiscreteBVHFaceAlignedBoxes)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  test_suite::runTestFaceAlignedBoxes(checker);
}

TEST(TesseractCollisionDeepPenetrationUnit, BulletCastSimpleSweptCube)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestSweptCube(checker);
}

TEST(TesseractCollisionDeepPenetrationUnit, BulletCastBVHSweptCube)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestSweptCube(checker);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
