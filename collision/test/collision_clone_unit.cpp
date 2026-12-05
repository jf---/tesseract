#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <LinearMath/btPoolAllocator.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/test_suite/collision_clone_unit.hpp>
#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_cast_simple_manager.h>
#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_utils.h>
#include <tesseract/collision/bullet/tesseract_collision_configuration.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>
#include <tesseract/common/allowed_collision_matrix.h>
#include <tesseract/common/contact_allowed_validator.h>
#include <tesseract/geometry/impl/box.h>
#include <tesseract/geometry/impl/sphere.h>

using namespace tesseract::collision;
using namespace tesseract::collision::bullet_internal;

namespace
{
/** @brief Build a unit box collision object at the origin, as the managers do */
COW::Ptr makeBoxCow()
{
  CollisionShapesConst shapes{ std::make_shared<tesseract::geometry::Box>(1, 1, 1) };
  tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  return createCollisionObject("box_link", 0, shapes, poses);
}

/** @brief Radius of the two spheres of the independence test [m] */
const double SPHERE_RADIUS{ 0.25 };
/** @brief x of the moving sphere where it penetrates the static one at the origin by 0.1 m [m] */
const double PENETRATING_X{ 0.4 };
/** @brief x of the moving sphere where it is 0.5 m clear of the static one, AABBs apart [m] */
const double CLEAR_X{ 1.0 };
/** @brief A contact margin that reaches the sphere at CLEAR_X (0.5 m away) [m] */
const double WIDE_MARGIN{ 1.0 };

Eigen::Isometry3d poseAtX(double x)
{
  Eigen::Isometry3d pose{ Eigen::Isometry3d::Identity() };
  pose.translation().x() = x;
  return pose;
}

void placeMovingSphere(DiscreteContactManager& manager, double x)
{
  manager.setCollisionObjectsTransform("moving", poseAtX(x));
}

void placeMovingSphere(ContinuousContactManager& manager, double x)
{
  manager.setCollisionObjectsTransform("moving", poseAtX(x), poseAtX(x));
}

template <typename ManagerType>
std::size_t contactPairs(ManagerType& manager)
{
  ContactResultMap results;
  manager.contactTest(results, ContactRequest(ContactTestType::ALL));
  return results.size();
}

/**
 * @brief Change transforms, enabled state, margin and ACM on a clone and check the original does not see them, then
 * destroy the original and check the clone still answers, forming new broadphase pairs from its pools.
 */
template <typename ManagerType>
void runCloneIndependenceTest(bool share_pool_allocators)
{
  SCOPED_TRACE(share_pool_allocators ? "shared pools" : "own pools");
  auto original =
      std::make_unique<ManagerType>("original", TesseractCollisionConfigurationInfo(true, share_pool_allocators));
  for (const std::string name : { "static", "moving" })
  {
    const CollisionShapesConst shapes{ std::make_shared<tesseract::geometry::Sphere>(SPHERE_RADIUS) };
    const tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
    ASSERT_TRUE(original->addCollisionObject(name, 0, shapes, poses));
  }
  original->setActiveCollisionObjects({ "moving" });
  original->setCollisionMarginData(CollisionMarginData(0));
  placeMovingSphere(*original, PENETRATING_X);
  ASSERT_EQ(contactPairs(*original), 1);

  auto clone = original->clone();
  EXPECT_EQ(contactPairs(*clone), 1);

  // Transforms, both ways
  placeMovingSphere(*clone, CLEAR_X);
  EXPECT_EQ(contactPairs(*clone), 0);
  EXPECT_EQ(contactPairs(*original), 1);
  EXPECT_TRUE(original->getCollisionObjectsTransform("moving").isApprox(poseAtX(PENETRATING_X)));
  placeMovingSphere(*original, CLEAR_X);
  placeMovingSphere(*clone, PENETRATING_X);
  EXPECT_EQ(contactPairs(*original), 0);
  EXPECT_EQ(contactPairs(*clone), 1);
  placeMovingSphere(*original, PENETRATING_X);

  // Margin: the clone reaches the sphere at CLEAR_X, the original does not
  placeMovingSphere(*clone, CLEAR_X);
  clone->setDefaultCollisionMargin(WIDE_MARGIN);
  EXPECT_EQ(contactPairs(*clone), 1);
  EXPECT_DOUBLE_EQ(original->getCollisionMarginData().getMaxCollisionMargin(), 0);
  placeMovingSphere(*original, CLEAR_X);
  EXPECT_EQ(contactPairs(*original), 0);
  placeMovingSphere(*original, PENETRATING_X);
  clone->setDefaultCollisionMargin(0);
  placeMovingSphere(*clone, PENETRATING_X);

  // Enabled state
  clone->disableCollisionObject("moving");
  EXPECT_EQ(contactPairs(*clone), 0);
  EXPECT_TRUE(original->isCollisionObjectEnabled("moving"));
  EXPECT_EQ(contactPairs(*original), 1);
  clone->enableCollisionObject("moving");
  EXPECT_EQ(contactPairs(*clone), 1);

  // ACM
  tesseract::common::AllowedCollisionMatrix acm;
  acm.addAllowedCollision("static", "moving", "test");
  clone->setContactAllowedValidator(std::make_shared<tesseract::common::ACMContactAllowedValidator>(acm));
  EXPECT_EQ(contactPairs(*clone), 0);
  EXPECT_EQ(contactPairs(*original), 1);
  clone->setContactAllowedValidator(nullptr);
  EXPECT_EQ(contactPairs(*clone), 1);

  // The original's destruction: moving apart and back drops and re-forms the broadphase pair
  original.reset();
  placeMovingSphere(*clone, CLEAR_X);
  EXPECT_EQ(contactPairs(*clone), 0);
  placeMovingSphere(*clone, PENETRATING_X);
  EXPECT_EQ(contactPairs(*clone), 1);
}
}  // namespace

TEST(TesseractCollisionUnit, BulletDiscreteSimpleCollisionCloneUnit)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  test_suite::runTest(checker, 0.001, 0.001, 0.001);
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHCollisionCloneUnit)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  test_suite::runTest(checker, 0.001, 0.001, 0.001);
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionCloneUnit)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  test_suite::runTest(checker, 0.001, 0.001, 0.001);
}

TEST(TesseractCollisionUnit, BulletDiscreteSimpleCollisionCloneOrderUnit)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  test_suite::runCloneOrderTest(checker);
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHCollisionCloneOrderUnit)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  test_suite::runCloneOrderTest(checker);
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionCloneOrderUnit)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  test_suite::runCloneOrderTest(checker);
}

TEST(TesseractCollisionUnit, BulletCastSimpleCollisionCloneOrderUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runCloneOrderTest(checker);
}

TEST(TesseractCollisionUnit, BulletCastBVHCollisionCloneOrderUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runCloneOrderTest(checker);
}

/**
 * The contact processing threshold is what getAABB() pads the broadphase box with, so a clone that
 * loses it enters the broadphase with a box sized by btCollisionObject's BT_LARGE_FLOAT default.
 */
TEST(TesseractCollisionUnit, BulletCollisionObjectWrapperCloneThresholdUnit)  // NOLINT
{
  const btScalar margin{ 0.05 };

  COW::Ptr cow = makeBoxCow();
  cow->setContactProcessingThreshold(margin);

  const COW::Ptr clone = cow->clone();

  EXPECT_NEAR(clone->getContactProcessingThreshold(), margin, 1e-6);
}

/**
 * The cast object is built by cloning, and it is the one whose proxy goes into the broadphase for
 * every active link. With an identity cast transform its AABB must match the object it was built
 * from - CastHullShape::getAabb unions the shape at t0 and t01, which for an identity t01 is just
 * the shape's own AABB.
 */
TEST(TesseractCollisionUnit, BulletCastCollisionObjectCloneAABBUnit)  // NOLINT
{
  const btScalar margin{ 0.05 };

  COW::Ptr cow = makeBoxCow();
  cow->setContactProcessingThreshold(margin);

  const COW::Ptr cast_cow = makeCastCollisionObject(cow);

  btVector3 aabb_min;
  btVector3 aabb_max;
  cow->getAABB(aabb_min, aabb_max);

  btVector3 cast_aabb_min;
  btVector3 cast_aabb_max;
  cast_cow->getAABB(cast_aabb_min, cast_aabb_max);

  for (int i = 0; i < 3; ++i)
  {
    EXPECT_NEAR(cast_aabb_min[i], aabb_min[i], 1e-6) << "axis " << i;
    EXPECT_NEAR(cast_aabb_max[i], aabb_max[i], 1e-6) << "axis " << i;
  }
}

TEST(TesseractCollisionUnit, BulletDiscreteSimpleCloneIndependenceUnit)  // NOLINT
{
  runCloneIndependenceTest<BulletDiscreteSimpleManager>(false);
  runCloneIndependenceTest<BulletDiscreteSimpleManager>(true);
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHCloneIndependenceUnit)  // NOLINT
{
  runCloneIndependenceTest<BulletDiscreteBVHManager>(false);
  runCloneIndependenceTest<BulletDiscreteBVHManager>(true);
}

TEST(TesseractCollisionUnit, BulletCastSimpleCloneIndependenceUnit)  // NOLINT
{
  runCloneIndependenceTest<BulletCastSimpleManager>(false);
  runCloneIndependenceTest<BulletCastSimpleManager>(true);
}

TEST(TesseractCollisionUnit, BulletCastBVHCloneIndependenceUnit)  // NOLINT
{
  runCloneIndependenceTest<BulletCastBVHManager>(false);
  runCloneIndependenceTest<BulletCastBVHManager>(true);
}

/**
 * Every manager and every clone of it allocates and initializes its own pools (unless shared). At Bullet's default
 * capacity of 4096 that is about 7 MB and 0.4 ms per clone, for pools the managers' contact tests do not need.
 */
TEST(TesseractCollisionUnit, BulletCollisionConfigurationPoolSizeUnit)  // NOLINT
{
  const btDefaultCollisionConstructionInfo bullet_default;
  for (const bool share_pool_allocators : { false, true })
  {
    const TesseractCollisionConfigurationInfo info(true, share_pool_allocators);
    const TesseractCollisionConfigurationInfo clone = info.clone();
    for (const TesseractCollisionConfigurationInfo* config : { &info, &clone })
    {
      EXPECT_LT(config->m_persistentManifoldPool->getMaxCount(), bullet_default.m_defaultMaxPersistentManifoldPoolSize);
      EXPECT_LT(config->m_collisionAlgorithmPool->getMaxCount(), bullet_default.m_defaultMaxCollisionAlgorithmPoolSize);
    }
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
