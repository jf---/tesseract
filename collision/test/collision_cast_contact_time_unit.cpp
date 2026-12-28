#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <BulletCollision/CollisionShapes/btConvexHullShape.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_cast_simple_manager.h>
#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_utils.h>
#include <tesseract/collision/test_suite/collision_cast_contact_time_unit.hpp>

using namespace tesseract::collision;
using namespace tesseract::collision::test_suite::detail;

TEST(TesseractCollisionUnit, BulletCastOffCentreEdgeSupport)  // NOLINT
{
  using namespace tesseract::collision::bullet_internal;
  btConvexHullShape hull;
  for (const auto& vertex : { btVector3(1, 0, -0.75), btVector3(1, 0, 0.75), btVector3(0, 2, 1), btVector3(0, 0, 0) })
    hull.addPoint(vertex);
  hull.setMargin(0);
  const btMatrix3x3 turn(0, 0, 1, 0, 1, 0, -1, 0, 0);
  CastHullShape cast(&hull, btTransform(turn, btVector3(0, 0, 0)));
  const btTransform start = btTransform::getIdentity();
  btCollisionObject object;
  const btCollisionObjectWrapper wrapper(nullptr, &cast, &object, start, -1, -1);
  // A contact at y=1 is halfway from the edge to the final tip at y=2.
  for (const double height : { -0.25, 0.0, 0.25 })
  {
    ContactResult contact;
    contact.transform[1].setIdentity();
    calculateContinuousData(&contact, &wrapper, btVector3(1, 1, btScalar(height)), btVector3(1, 0, 0), start, 1);
    EXPECT_EQ(contact.cc_time[1], 0.5);
    ASSERT_TRUE(contact.cc_supports[1]);
    EXPECT_DOUBLE_EQ(contact.cc_supports[1]->start_local.z(), 2 * height);
    EXPECT_EQ(contact.cc_supports[1]->end_local, Eigen::Vector3d(0, 2, 1));
  }
}

TEST(TesseractCollisionUnit, BulletCastSupportsInLinkFrame)  // NOLINT
{
  using namespace tesseract::collision::bullet_internal;
  // The sphere is two units along link X. A quarter turn maps world +X to local -Y at the end.
  btSphereShape sphere(1);
  const btMatrix3x3 turn(0, -1, 0, 1, 0, 0, 0, 0, 1);
  CastHullShape cast(&sphere, btTransform(turn, btVector3(0, 4, 0)));
  const btTransform link(btMatrix3x3::getIdentity(), btVector3(8, 0, 0));
  const btTransform shape(btMatrix3x3::getIdentity(), btVector3(10, 0, 0));
  btCollisionObject object;
  const btCollisionObjectWrapper wrapper(nullptr, &cast, &object, shape, -1, -1);
  ContactResult contact;
  contact.transform[1] = convertBtToEigen(link);
  calculateContinuousData(&contact, &wrapper, btVector3(11, 2, 0), btVector3(1, 0, 0), link.inverse(), 1);

  EXPECT_EQ(contact.cc_time[1], 0.5);
  EXPECT_EQ(contact.nearest_points_local[1], Eigen::Vector3d(2.5, -0.5, 0));
  EXPECT_FALSE(contact.cc_supports[0]);
  ASSERT_TRUE(contact.cc_supports[1]);
  EXPECT_EQ(contact.cc_supports[1]->start_local, Eigen::Vector3d(3, 0, 0));
  EXPECT_EQ(contact.cc_supports[1]->end_local, Eigen::Vector3d(2, -1, 0));
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeCylinderUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCylinder(checker, 0.0);
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeCylinderRisingUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCylinder(checker, SWEEP_RISE);
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeCapsuleUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCapsule(checker, 0.0);
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeCapsuleRisingUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCapsule(checker, SWEEP_RISE);
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeBoxUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestBox(checker, 0.0, CONTACT_TIME);
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeBoxRisingUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestBox(checker, SWEEP_RISE, CONTACT_TIME);
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeBoxPastEndUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestBox(checker, 0.0, CONTACT_TIME_PAST_END);
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeBoxBeforeStartUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestBox(checker, 0.0, CONTACT_TIME_BEFORE_START);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeCylinderUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCylinder(checker, 0.0);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeCylinderRisingUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCylinder(checker, SWEEP_RISE);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeCapsuleUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCapsule(checker, 0.0);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeCapsuleRisingUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCapsule(checker, SWEEP_RISE);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeBoxUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestBox(checker, 0.0, CONTACT_TIME);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeBoxRisingUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestBox(checker, SWEEP_RISE, CONTACT_TIME);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeBoxPastEndUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestBox(checker, 0.0, CONTACT_TIME_PAST_END);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeBoxBeforeStartUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestBox(checker, 0.0, CONTACT_TIME_BEFORE_START);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
