#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <array>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_cast_simple_manager.h>
#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/geometry/geometries.h>

using namespace tesseract::collision;

namespace
{
// A swept CompoundMesh of (concave) Mesh members must be checked like each member swept as its own link: Bullet
// builds one cast hull per triangle, nested two compounds deep (compound mesh, then mesh), three when the link has
// more than one shape or a shape pose.

const std::string STATIC_LINK = "static_box_link";
const std::string SWEPT_LINK = "swept_link";

// [m] Static box at the origin; its top face is at z = STATIC_BOX_EDGE / 2.
constexpr double STATIC_BOX_EDGE = 0.5;
// [m] Edge of each cube member of the swept compound.
constexpr double MEMBER_EDGE = 0.2;
// [m] Centre of the member that passes above the box, and of the one that stays 0.65 m beside it in x.
const Eigen::Vector3d NEAR_CENTRE(0, 0, 0);
const Eigen::Vector3d FAR_CENTRE(1.0, 0, 0);
// [m] The swept link drops from START_Z to END_Z; the near member's bottom ends 0.05 m above the box.
constexpr double START_Z = 1.0;
constexpr double END_Z = 0.4;
constexpr double END_DISTANCE = END_Z - (MEMBER_EDGE / 2) - (STATIC_BOX_EDGE / 2);
// [m] Contact margin: above END_DISTANCE, below the far member's 0.65 m gap.
constexpr double MARGIN = 0.1;
// [m] Shape pose of the compound in the multi-shape link; the link poses are lowered by it.
constexpr double SHAPE_OFFSET_Z = 0.5;
// [m] GJK on cast hulls, as collision_box_box_cast_unit.hpp bounds it.
constexpr double DISTANCE_TOL = 1e-3;
constexpr double TIME_TOL = 1e-6;
constexpr double POSE_TOL = 1e-9;

// A closed cube mesh of edge `edge` centred at `centre`, as twelve triangles.
std::shared_ptr<tesseract::geometry::Mesh> makeCubeMesh(const Eigen::Vector3d& centre, double edge)
{
  const double h = edge / 2;
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  for (int i = 0; i < 8; ++i)
    vertices->push_back(centre + Eigen::Vector3d((i & 1) ? h : -h, (i & 2) ? h : -h, (i & 4) ? h : -h));

  const std::vector<std::array<int, 3>> triangles{ { 0, 2, 1 }, { 1, 2, 3 }, { 4, 5, 6 }, { 5, 7, 6 },
                                                   { 0, 1, 4 }, { 1, 5, 4 }, { 2, 6, 3 }, { 3, 6, 7 },
                                                   { 0, 4, 2 }, { 2, 4, 6 }, { 1, 3, 5 }, { 3, 7, 5 } };
  auto faces = std::make_shared<Eigen::VectorXi>(4 * static_cast<Eigen::Index>(triangles.size()));
  Eigen::Index k = 0;
  for (const auto& t : triangles)
  {
    (*faces)[k++] = 3;
    for (int v : t)
      (*faces)[k++] = v;
  }
  return std::make_shared<tesseract::geometry::Mesh>(vertices, faces);
}

std::shared_ptr<tesseract::geometry::CompoundMesh> makeCompound()
{
  return std::make_shared<tesseract::geometry::CompoundMesh>(std::vector<std::shared_ptr<tesseract::geometry::Mesh>>{
      makeCubeMesh(NEAR_CENTRE, MEMBER_EDGE), makeCubeMesh(FAR_CENTRE, MEMBER_EDGE) });
}

Eigen::Isometry3d translation(double x, double y, double z)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(x, y, z);
  return pose;
}

// A link of a sphere 2 m away and the compound at a shape pose: link compound -> compound mesh -> mesh -> triangles.
constexpr int NESTED_COMPOUND_INDEX = 1;
CollisionShapesConst nestedShapes()
{
  return { std::make_shared<tesseract::geometry::Sphere>(MEMBER_EDGE / 2), makeCompound() };
}
tesseract::common::VectorIsometry3d nestedPoses()
{
  return { translation(0, 2, 0), translation(0, 0, SHAPE_OFFSET_Z) };
}

// Add the static box and a link of `shapes` swept from `start` to `end`; return the closest contact per pair.
template <typename Manager>
ContactResultVector sweep(const CollisionShapesConst& shapes,
                          const tesseract::common::VectorIsometry3d& shape_poses,
                          const Eigen::Isometry3d& start,
                          const Eigen::Isometry3d& end)
{
  Manager checker;
  CollisionShapesConst box_shapes{ std::make_shared<tesseract::geometry::Box>(
      STATIC_BOX_EDGE, STATIC_BOX_EDGE, STATIC_BOX_EDGE) };
  EXPECT_TRUE(checker.addCollisionObject(STATIC_LINK, 0, box_shapes, { Eigen::Isometry3d::Identity() }));
  EXPECT_TRUE(checker.addCollisionObject(SWEPT_LINK, 0, shapes, shape_poses));
  checker.setActiveCollisionObjects({ SWEPT_LINK });
  checker.setDefaultCollisionMargin(MARGIN);
  checker.setCollisionObjectsTransform(STATIC_LINK, Eigen::Isometry3d::Identity());
  checker.setCollisionObjectsTransform(SWEPT_LINK, start, end);

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  ContactResultVector results;
  result.flattenMoveResults(results);
  return results;
}

std::size_t sweptIndex(const ContactResult& contact) { return contact.link_ids[0] == SWEPT_LINK ? 0 : 1; }

// The contact of a link swept from `start` to `end` whose near member ends `END_DISTANCE` above the box
// (`descending`) or starts there.
void expectEndContact(const ContactResultVector& results,
                      bool descending,
                      const Eigen::Isometry3d& start,
                      const Eigen::Isometry3d& end)
{
  ASSERT_EQ(results.size(), 1);
  const ContactResult& contact = results[0];
  const std::size_t s = sweptIndex(contact);
  EXPECT_NEAR(contact.distance, END_DISTANCE, DISTANCE_TOL);
  EXPECT_NEAR(contact.normal.norm(), 1.0, DISTANCE_TOL);
  EXPECT_NEAR(std::abs(contact.normal.z()), 1.0, DISTANCE_TOL);
  EXPECT_EQ(contact.cc_type[s],
            descending ? ContinuousCollisionType::CCType_Time1 : ContinuousCollisionType::CCType_Time0);
  EXPECT_NEAR(contact.cc_time[s], descending ? 1.0 : 0.0, TIME_TOL);
  EXPECT_NEAR(contact.nearest_points[s].z(), END_Z - (MEMBER_EDGE / 2), DISTANCE_TOL);
  EXPECT_NEAR(contact.nearest_points[1 - s].z(), STATIC_BOX_EDGE / 2, DISTANCE_TOL);
  EXPECT_TRUE(contact.transform[s].isApprox(start, POSE_TOL));
  EXPECT_TRUE(contact.cc_transform[s].isApprox(end, POSE_TOL));
}

void expectSame(const ContactResultVector& a, const ContactResultVector& b)
{
  ASSERT_EQ(a.size(), 1);
  ASSERT_EQ(b.size(), 1);
  const std::size_t sa = sweptIndex(a[0]);
  const std::size_t sb = sweptIndex(b[0]);
  EXPECT_NEAR(a[0].distance, b[0].distance, DISTANCE_TOL);
  EXPECT_EQ(a[0].cc_type[sa], b[0].cc_type[sb]);
  EXPECT_NEAR(a[0].cc_time[sa], b[0].cc_time[sb], TIME_TOL);
  EXPECT_TRUE(a[0].nearest_points[sa].isApprox(b[0].nearest_points[sb], DISTANCE_TOL));
  EXPECT_TRUE(a[0].nearest_points[1 - sa].isApprox(b[0].nearest_points[1 - sb], DISTANCE_TOL));
}

template <typename Manager>
void runTest()
{
  const Eigen::Isometry3d high = translation(0, 0, START_Z);
  const Eigen::Isometry3d low = translation(0, 0, END_Z);
  const Eigen::Isometry3d identity = Eigen::Isometry3d::Identity();

  // The members swept as separate links: the near one ends END_DISTANCE above the box, the far one is never near it.
  const ContactResultVector near_member =
      sweep<Manager>({ makeCubeMesh(NEAR_CENTRE, MEMBER_EDGE) }, { identity }, high, low);
  expectEndContact(near_member, true, high, low);
  EXPECT_TRUE(sweep<Manager>({ makeCubeMesh(FAR_CENTRE, MEMBER_EDGE) }, { identity }, high, low).empty());

  // The compound of both, the link's only shape at the identity pose: compound mesh -> mesh -> triangle cast hulls.
  const ContactResultVector compound = sweep<Manager>({ makeCompound() }, { identity }, high, low);
  expectEndContact(compound, true, high, low);
  expectSame(compound, near_member);

  // Swept up: the contact is at the start.
  const ContactResultVector compound_up = sweep<Manager>({ makeCompound() }, { identity }, low, high);
  expectEndContact(compound_up, false, low, high);
  expectSame(compound_up, sweep<Manager>({ makeCubeMesh(NEAR_CENTRE, MEMBER_EDGE) }, { identity }, low, high));

  // The compound at a shape pose, beside a second shape: the link poses are lowered by the shape pose.
  const Eigen::Isometry3d high_link = translation(0, 0, START_Z - SHAPE_OFFSET_Z);
  const Eigen::Isometry3d low_link = translation(0, 0, END_Z - SHAPE_OFFSET_Z);
  const ContactResultVector nested = sweep<Manager>(nestedShapes(), nestedPoses(), high_link, low_link);
  expectEndContact(nested, true, high_link, low_link);
  expectSame(nested, near_member);
  ASSERT_EQ(nested.size(), 1);
  EXPECT_EQ(nested[0].shape_id[sweptIndex(nested[0])], NESTED_COMPOUND_INDEX);
}

// The shape a contact names is the link's shape, not a triangle index from deeper in the nesting.
template <typename Manager>
void runDiscreteShapeIdTest()
{
  Manager checker;
  CollisionShapesConst box_shapes{ std::make_shared<tesseract::geometry::Box>(
      STATIC_BOX_EDGE, STATIC_BOX_EDGE, STATIC_BOX_EDGE) };
  EXPECT_TRUE(checker.addCollisionObject(STATIC_LINK, 0, box_shapes, { Eigen::Isometry3d::Identity() }));
  EXPECT_TRUE(checker.addCollisionObject(SWEPT_LINK, 0, nestedShapes(), nestedPoses()));
  checker.setActiveCollisionObjects({ STATIC_LINK, SWEPT_LINK });
  checker.setDefaultCollisionMargin(MARGIN);
  checker.setCollisionObjectsTransform(STATIC_LINK, Eigen::Isometry3d::Identity());
  checker.setCollisionObjectsTransform(SWEPT_LINK, translation(0, 0, END_Z - SHAPE_OFFSET_Z));

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  ContactResultVector results;
  result.flattenMoveResults(results);
  ASSERT_EQ(results.size(), 1);
  EXPECT_NEAR(results[0].distance, END_DISTANCE, DISTANCE_TOL);
  EXPECT_EQ(results[0].shape_id[sweptIndex(results[0])], NESTED_COMPOUND_INDEX);
}
}  // namespace

TEST(TesseractCollisionUnit, BulletCastSimpleCollisionCompoundMeshUnit)  // NOLINT
{
  runTest<BulletCastSimpleManager>();
}

TEST(TesseractCollisionUnit, BulletCastBVHCollisionCompoundMeshUnit)  // NOLINT
{
  runTest<BulletCastBVHManager>();
}

TEST(TesseractCollisionUnit, BulletDiscreteSimpleCollisionNestedCompoundShapeIdUnit)  // NOLINT
{
  runDiscreteShapeIdTest<BulletDiscreteSimpleManager>();
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHCollisionNestedCompoundShapeIdUnit)  // NOLINT
{
  runDiscreteShapeIdTest<BulletDiscreteBVHManager>();
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
