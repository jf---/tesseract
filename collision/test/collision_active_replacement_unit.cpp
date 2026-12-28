#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <unordered_set>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_cast_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>
#include <tesseract/geometry/impl/sphere.h>

using namespace tesseract::collision;
using tesseract::common::LinkId;

namespace
{
// Only the replacement a reaches c. Their centres are 0.75 m apart, both radii 0.5 m.
constexpr double RADIUS_M = 0.5;
constexpr double SEPARATION_M = 0.75;
// Allow 32 single-precision epsilons over a sphere diameter for Bullet's contact arithmetic.
constexpr double DISTANCE_TOL_M = 32 * std::numeric_limits<float>::epsilon() * (2 * RADIUS_M);
const std::unordered_set<LinkId> ACTIVE{ "a", "b" };
const std::unordered_set<LinkId> EXCLUDED_PAIR{ "b" };
const std::vector<LinkId> REPLACED_ORDER{ "b", "c", "a" };

CollisionObjectSpec sphere(const LinkId& id, double centre_x_m)
{
  CollisionObjectSpec spec;
  spec.id = id;
  spec.shapes = { std::make_shared<tesseract::geometry::Sphere>(RADIUS_M) };
  spec.shape_poses = { Eigen::Isometry3d::Identity() };
  spec.shape_poses.front().translation().x() = centre_x_m;
  return spec;
}

template <typename Manager>
void checkScene(Manager& manager, const std::unordered_set<LinkId>& active, bool expect_contact)
{
  EXPECT_EQ(manager.getActiveCollisionObjects(), active);
  EXPECT_EQ(manager.getCollisionObjects(), REPLACED_ORDER);
  ContactResultMap results;
  manager.contactTest(results, ContactRequest(ContactTestType::ALL));
  if (!expect_contact)
  {
    EXPECT_TRUE(results.empty());
    return;
  }
  ASSERT_EQ(results.count(), 1);
  const auto pair = results.find(tesseract::common::LinkIdPair("a", "c"));
  ASSERT_NE(pair, results.end());
  ASSERT_EQ(pair->second.size(), 1U);
  EXPECT_NEAR(pair->second.front().distance, SEPARATION_M - 2 * RADIUS_M, DISTANCE_TOL_M);
}

template <typename Manager>
void checkReplacement(const std::unordered_set<LinkId>& active, bool expect_contact)
{
  const auto old = sphere("a", -4);
  const auto b = sphere("b", 4);
  const auto c = sphere("c", SEPARATION_M);
  const auto replacement = sphere("a", 0);

  Manager scalar;
  scalar.setActiveCollisionObjects(active);
  for (const auto& spec : { old, b, c, replacement })
    ASSERT_TRUE(scalar.addCollisionObject(spec.id, spec.mask_id, spec.shapes, spec.shape_poses));
  checkScene(scalar, active, expect_contact);
  checkScene(*scalar.clone(), active, expect_contact);

  Manager repeated;
  repeated.setActiveCollisionObjects(active);
  ASSERT_TRUE(repeated.addCollisionObjects({ old, b, c, replacement }));
  checkScene(repeated, active, expect_contact);
  checkScene(*repeated.clone(), active, expect_contact);

  Manager resident;
  ASSERT_TRUE(resident.addCollisionObjects({ old, b, c }));
  resident.setActiveCollisionObjects(active);
  ASSERT_TRUE(resident.addCollisionObjects({ replacement }));
  checkScene(resident, active, expect_contact);
}

template <typename Manager>
void checkBorrowedArguments()
{
  Manager manager;
  manager.setActiveCollisionObjects(ACTIVE);
  ASSERT_TRUE(manager.addCollisionObjects({ sphere("a", 0), sphere("b", 4), sphere("c", SEPARATION_M) }));
  // Both the ID in the order vector and the shape data in its wrapper belong to the manager.
  const LinkId& first = manager.getCollisionObjects().front();
  ASSERT_TRUE(manager.addCollisionObject(
      first, 0, manager.getCollisionObjectGeometries(first), manager.getCollisionObjectGeometriesTransforms(first)));
  checkScene(manager, ACTIVE, true);
  ASSERT_TRUE(manager.removeCollisionObject(manager.getCollisionObjects().front()));
  EXPECT_EQ(manager.getActiveCollisionObjects(), std::unordered_set<LinkId>{ "a" });
  EXPECT_EQ(manager.getCollisionObjects(), std::vector<LinkId>({ "c", "a" }));
}

template <typename Manager>
void checkFailedReplacement()
{
  CollisionObjectSpec invalid;
  invalid.id = LinkId("a");
  const auto replacement = sphere("a", 0);
  Manager manager;
  manager.setActiveCollisionObjects(ACTIVE);
  ASSERT_TRUE(manager.addCollisionObjects({ sphere("a", -4), sphere("b", 4), sphere("c", SEPARATION_M) }));
  EXPECT_FALSE(manager.addCollisionObjects({ invalid }));
  EXPECT_FALSE(manager.hasCollisionObject("a"));
  EXPECT_EQ(manager.getCollisionObjects(), std::vector<LinkId>({ "b", "c" }));
  EXPECT_EQ(manager.getActiveCollisionObjects(), ACTIVE);

  // A failed entry leaves no geometry. Later entries still apply, in order, under the configured list.
  EXPECT_FALSE(manager.addCollisionObjects({ sphere("a", -4), invalid, replacement }));
  checkScene(manager, ACTIVE, true);
}

template <typename Manager>
void checkExplicitRemoval()
{
  for (bool bulk : { false, true })
  {
    SCOPED_TRACE(bulk ? "removeCollisionObjects" : "removeCollisionObject");
    Manager manager;
    manager.setActiveCollisionObjects(ACTIVE);
    ASSERT_TRUE(manager.addCollisionObjects({ sphere("a", -4), sphere("b", 4), sphere("c", SEPARATION_M) }));
    ASSERT_TRUE(bulk ? manager.removeCollisionObjects({ "a" }) : manager.removeCollisionObject("a"));
    EXPECT_EQ(manager.getActiveCollisionObjects(), EXCLUDED_PAIR);
    ASSERT_TRUE(manager.addCollisionObjects({ sphere("a", 0) }));
    checkScene(manager, EXCLUDED_PAIR, false);
  }
}

template <typename Manager>
void checkActiveMembership()
{
  checkReplacement<Manager>(ACTIVE, true);
  checkReplacement<Manager>(EXCLUDED_PAIR, false);
  checkReplacement<Manager>({}, true);
  checkFailedReplacement<Manager>();
  checkExplicitRemoval<Manager>();
  checkBorrowedArguments<Manager>();
}

template <typename Manager>
void checkSurvivors(Manager& manager, const std::vector<LinkId>& order, double separation_m)
{
  EXPECT_TRUE(manager.getActiveCollisionObjects().empty());
  EXPECT_EQ(manager.getCollisionObjects(), order);
  ContactResultMap results;
  manager.contactTest(results, ContactRequest(ContactTestType::ALL));
  ASSERT_EQ(results.count(), 1);
  const auto pair = results.find(tesseract::common::LinkIdPair("b", "c"));
  ASSERT_NE(pair, results.end());
  ASSERT_EQ(pair->second.size(), 1U);
  EXPECT_NEAR(pair->second.front().distance, separation_m - 2 * RADIUS_M, DISTANCE_TOL_M);
}

template <typename Manager>
class ActiveRemovalUnit : public testing::Test
{
};
using RemovalManagers = testing::Types<BulletDiscreteSimpleManager,
                                       BulletDiscreteBVHManager,
                                       BulletCastSimpleManager,
                                       BulletCastBVHManager,
                                       FCLDiscreteBVHManager>;
TYPED_TEST_SUITE(ActiveRemovalUnit, RemovalManagers);

TYPED_TEST(ActiveRemovalUnit, LastNamedLink)  // NOLINT
{
  const auto b = sphere("b", 0);
  const auto c = sphere("c", SEPARATION_M);
  TypeParam fresh;
  ASSERT_TRUE(fresh.addCollisionObjects({ b, c }));
  checkSurvivors(fresh, { "b", "c" }, SEPARATION_M);

  for (bool bulk : { false, true })
  {
    SCOPED_TRACE(bulk ? "removeCollisionObjects" : "removeCollisionObject");
    TypeParam manager;
    manager.setActiveCollisionObjects({ "a" });
    ASSERT_TRUE(manager.addCollisionObjects({ sphere("a", 4), b, c }));
    ContactResultMap before;
    manager.contactTest(before, ContactRequest(ContactTestType::ALL));
    EXPECT_TRUE(before.empty());

    ASSERT_TRUE(bulk ? manager.removeCollisionObjects({ "a" }) : manager.removeCollisionObject("a"));
    checkSurvivors(manager, { "b", "c" }, SEPARATION_M);
    checkSurvivors(*manager.clone(), { "b", "c" }, SEPARATION_M);
    manager.setActiveCollisionObjects({});
    checkSurvivors(manager, { "b", "c" }, SEPARATION_M);
  }
}

TYPED_TEST(ActiveRemovalUnit, PartialBatch)  // NOLINT
{
  for (const auto& ids : { std::vector<LinkId>{ "missing", "a" }, std::vector<LinkId>{ "a", "a" } })
  {
    SCOPED_TRACE(ids.front().name());
    TypeParam manager;
    manager.setActiveCollisionObjects({ "a", "d" });
    auto off = sphere("off", RADIUS_M);
    off.enabled = false;
    ASSERT_TRUE(manager.addCollisionObjects({ sphere("a", 4), sphere("b", 0), off, sphere("d", -4), sphere("c", 0) }));
    // A positive gap checks that both the link pose and the pair margin survive.
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation().x() = 2 * RADIUS_M + 0.125;
    manager.setCollisionObjectsTransform("c", pose);
    manager.setCollisionMarginPair("b", "c", 0.25);

    EXPECT_FALSE(manager.removeCollisionObjects({ "missing", "d" }));
    EXPECT_EQ(manager.getActiveCollisionObjects(), std::unordered_set<LinkId>{ "a" });
    ContactResultMap before;
    manager.contactTest(before, ContactRequest(ContactTestType::ALL));
    EXPECT_TRUE(before.empty());

    EXPECT_FALSE(manager.removeCollisionObjects(ids));
    checkSurvivors(manager, { "b", "off", "c" }, pose.translation().x());
    EXPECT_FALSE(manager.isCollisionObjectEnabled("off"));
    EXPECT_DOUBLE_EQ(manager.getCollisionMarginData().getCollisionMargin("b", "c"), 0.25);
  }
}

TEST(FCLActiveRemovalUnit, PairMarginBeforeAdd)  // NOLINT
{
  FCLDiscreteBVHManager manager;
  manager.setActiveCollisionObjects({ "a", "d" });
  manager.setCollisionMarginPair("b", "c", 0.25);
  auto off = sphere("off", RADIUS_M);
  off.enabled = false;
  ASSERT_TRUE(manager.addCollisionObjects({ sphere("a", 4), sphere("b", 0), off, sphere("d", -4), sphere("c", 0) }));
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation().x() = 2 * RADIUS_M + 0.125;
  manager.setCollisionObjectsTransform("c", pose);

  EXPECT_FALSE(manager.removeCollisionObjects({ "missing", "d" }));
  ContactResultMap before;
  manager.contactTest(before, ContactRequest(ContactTestType::ALL));
  EXPECT_TRUE(before.empty());

  EXPECT_FALSE(manager.removeCollisionObjects({ "missing", "a" }));
  ContactResultMap after;
  manager.contactTest(after, ContactRequest(ContactTestType::ALL));
  ASSERT_EQ(after.count(), 1);
  const auto& contacts = after.at(tesseract::common::LinkIdPair("b", "c"));
  ASSERT_EQ(contacts.size(), 1U);
  EXPECT_EQ(contacts.front().distance, 0.125);
}
}  // namespace

TEST(ActiveReplacementUnit, BulletDiscreteSimple)  // NOLINT
{
  checkActiveMembership<BulletDiscreteSimpleManager>();
}
TEST(ActiveReplacementUnit, BulletDiscreteBVH)  // NOLINT
{
  checkActiveMembership<BulletDiscreteBVHManager>();
}
TEST(ActiveReplacementUnit, BulletCastSimple)  // NOLINT
{
  checkActiveMembership<BulletCastSimpleManager>();
}
TEST(ActiveReplacementUnit, BulletCastBVH)  // NOLINT
{
  checkActiveMembership<BulletCastBVHManager>();
}
TEST(ActiveReplacementUnit, FCLDiscreteBVH)  // NOLINT
{
  checkActiveMembership<FCLDiscreteBVHManager>();
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
