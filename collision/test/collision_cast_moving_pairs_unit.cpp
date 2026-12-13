#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_cast_simple_manager.h>
#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/collision/test_suite/collision_cast_moving_pairs_unit.hpp>

using namespace tesseract::collision;

TEST(TesseractCollisionUnit, BulletCastSimpleMovingPairCoMovingTranslationUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCoMovingTranslation(checker);
}

TEST(TesseractCollisionUnit, BulletCastSimpleMovingPairCoMovingRotationUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCoMovingRotation(checker);
}

TEST(TesseractCollisionUnit, BulletCastSimpleMovingPairCrossingAtDifferentTimesUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCrossingAtDifferentTimes(checker);
}

TEST(TesseractCollisionUnit, BulletCastSimpleMovingPairApproachingUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestApproaching(checker);
}

TEST(TesseractCollisionUnit, BulletCastBVHMovingPairCoMovingTranslationUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCoMovingTranslation(checker);
}

TEST(TesseractCollisionUnit, BulletCastBVHMovingPairCoMovingRotationUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCoMovingRotation(checker);
}

TEST(TesseractCollisionUnit, BulletCastBVHMovingPairCrossingAtDifferentTimesUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCrossingAtDifferentTimes(checker);
}

TEST(TesseractCollisionUnit, BulletCastBVHMovingPairApproachingUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestApproaching(checker);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
