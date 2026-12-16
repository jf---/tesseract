#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <array>
#include <cmath>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_cast_simple_manager.h>
#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/geometry/geometries.h>

using namespace tesseract::collision;

namespace
{
// A swept mesh whose shape pose is not identity must be checked like the same mesh at the identity pose on a link
// swept by the composed poses. Bullet makes the mesh a compound of triangle cast hulls and wraps it in the link's
// compound for the shape pose (two compounds deep); a CompoundMesh of it is three deep. The scenes are the cases of
// tesseract#1371 (an offset origin swept through a wall; a rotated ring origin near a post in and beside its hole)
// and its lever-arm case (an offset ring on a link that yaws).

const std::string OBSTACLE_LINK = "obstacle_link";
const std::string SWEPT_LINK = "swept_link";

// [m] Contact margin of #1371's repro: only overlapping swept hulls report.
constexpr double MARGIN = 0.0;
// [m] GJK/EPA on cast hulls, as collision_box_box_cast_unit.hpp bounds it.
constexpr double DISTANCE_TOL = 1e-3;
constexpr double TIME_TOL = 1e-6;
constexpr double POSE_TOL = 1e-9;

// #1371 case 1: a 0.2 m cube mesh, origin offset 0.05 m in z, swept along x from -1 m to 1 m through a 0.1 m wall.
constexpr double CUBE_HALF = 0.1;
constexpr double CUBE_OFFSET_Z = 0.05;
constexpr double WALL_START_X = -1.0;
constexpr double WALL_END_X = 1.0;
const Eigen::Vector3d WALL_SIZE(0.1, 2.0, 2.0);
// [m] Case 1 closed form: the cube's bottom triangles (z = 0.05 - 0.1) sweep a thin slab through the wall, shallowest
// out through the wall's bottom face (z = -1). #1371 reports this 0.95 for the baked mesh.
constexpr double CUBE_BOTTOM_Z = CUBE_OFFSET_Z - CUBE_HALF;
const double WALL_DEPTH = CUBE_BOTTOM_Z + (WALL_SIZE.z() / 2);

// #1371 cases 2 and 3: a square ring (outer half-width 0.5, hole half-width 0.3, 0.1 thick), origin rotated 90 deg
// about z, translated 0.1 m along -x. A 0.06 x 0.06 x 0.4 post stands 0.02 m inside the hole, by the +x bar (case 2)
// or by the +y bar (case 3).
constexpr double RING_OUTER = 0.5;
constexpr double RING_INNER = 0.3;
constexpr double RING_HALF_THICKNESS = 0.05;
constexpr double RING_STEP_X = -0.1;
const Eigen::Vector3d POST_SIZE(0.06, 0.06, 0.4);
const Eigen::Vector3d POST_IN_PATH(0.25, 0, 0);
const Eigen::Vector3d POST_OFF_PATH(0, 0.25, 0);
// [m] Case 2 closed form: the +x bar's inner face (x = 0.3) sweeps to x = 0.2, through the post's far face at x = 0.28.
const double RING_POST_DEPTH = (POST_IN_PATH.x() + (POST_SIZE.x() / 2)) - (RING_INNER + RING_STEP_X);

// The lever-arm case: the ring 1 m out along x on a link that yaws 0.1 rad, the post 0.02 m inside the -y bar. The
// bar's inner face moves about 0.1 m in y, almost all of it from the lever arm.
constexpr double LEVER_ARM = 1.0;
constexpr double LEVER_YAW = 0.1;  // [rad]
const Eigen::Vector3d POST_LEVER(LEVER_ARM, -0.25, 0);
// The -y bar's inner face ends on the plane n . p = RING_INNER, n = (sin yaw, -cos yaw, 0) its outward normal; the
// post's deepest corner past it is (x + half, y - half).
const Eigen::Vector3d LEVER_NORMAL(std::sin(LEVER_YAW), -std::cos(LEVER_YAW), 0);
const double LEVER_DEPTH =
    LEVER_NORMAL.dot(POST_LEVER + Eigen::Vector3d(POST_SIZE.x() / 2, -POST_SIZE.y() / 2, 0)) - RING_INNER;

// [m] A second CompoundMesh member, 5 m above the first in the mesh frame: never near an obstacle (walls reach 1 m).
const Eigen::Vector3d FAR_MEMBER_OFFSET(0, 0, 5.0);

using Box = std::pair<Eigen::Vector3d, Eigen::Vector3d>;

// One closed mesh of the outward triangles of each axis-aligned box [lo, hi].
std::shared_ptr<tesseract::geometry::Mesh> makeBoxesMesh(const std::vector<Box>& boxes)
{
  // #1371's face list, on the corners numbered (x0,y0,z0) (x1,y0,z0) (x1,y1,z0) (x0,y1,z0), then the same at z1.
  const std::vector<std::array<int, 3>> triangles{ { 0, 2, 1 }, { 0, 3, 2 }, { 4, 5, 6 }, { 4, 6, 7 },
                                                   { 0, 1, 5 }, { 0, 5, 4 }, { 1, 2, 6 }, { 1, 6, 5 },
                                                   { 2, 3, 7 }, { 2, 7, 6 }, { 3, 0, 4 }, { 3, 4, 7 } };
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  auto faces = std::make_shared<Eigen::VectorXi>(4 * static_cast<Eigen::Index>(triangles.size() * boxes.size()));
  Eigen::Index k = 0;
  for (const auto& [lo, hi] : boxes)
  {
    const int first = static_cast<int>(vertices->size());
    for (const double z : { lo.z(), hi.z() })
    {
      vertices->emplace_back(lo.x(), lo.y(), z);
      vertices->emplace_back(hi.x(), lo.y(), z);
      vertices->emplace_back(hi.x(), hi.y(), z);
      vertices->emplace_back(lo.x(), hi.y(), z);
    }
    for (const auto& t : triangles)
    {
      (*faces)[k++] = 3;
      for (int v : t)
        (*faces)[k++] = first + v;
    }
  }
  return std::make_shared<tesseract::geometry::Mesh>(vertices, faces);
}

std::vector<Box> cubeBoxes(const Eigen::Vector3d& centre)
{
  const Eigen::Vector3d h = Eigen::Vector3d::Constant(CUBE_HALF);
  return { { centre - h, centre + h } };
}

std::vector<Box> ringBoxes(const Eigen::Vector3d& centre)
{
  const double o = RING_OUTER;
  const double i = RING_INNER;
  const double t = RING_HALF_THICKNESS;
  std::vector<Box> bars{ { { i, -o, -t }, { o, o, t } },
                         { { -o, -o, -t }, { -i, o, t } },
                         { { -i, i, -t }, { i, o, t } },
                         { { -i, -o, -t }, { i, -i, t } } };
  for (auto& [lo, hi] : bars)
  {
    lo += centre;
    hi += centre;
  }
  return bars;
}

Eigen::Isometry3d pose(const Eigen::Vector3d& translation, double yaw)
{
  Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
  p.translation() = translation;
  p.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return p;
}

// One of #1371's scenes: a mesh at `shape_pose` on a link swept from `start` to `end` past a static box obstacle.
struct Scene
{
  std::vector<Box> (*boxes)(const Eigen::Vector3d&);
  Eigen::Isometry3d shape_pose;
  Eigen::Isometry3d start;
  Eigen::Isometry3d end;
  Eigen::Vector3d obstacle_centre;
  Eigen::Vector3d obstacle_size;
};

// The obstacle and a link of `shapes` swept from `start` to `end`; return the closest contact.
template <typename Manager>
ContactResultVector sweep(const Scene& scene,
                          const CollisionShapesConst& shapes,
                          const tesseract::common::VectorIsometry3d& shape_poses,
                          const Eigen::Isometry3d& start,
                          const Eigen::Isometry3d& end)
{
  Manager checker;
  const Eigen::Vector3d& size = scene.obstacle_size;
  CollisionShapesConst obstacle{ std::make_shared<tesseract::geometry::Box>(size.x(), size.y(), size.z()) };
  EXPECT_TRUE(checker.addCollisionObject(OBSTACLE_LINK, 0, obstacle, { pose(scene.obstacle_centre, 0) }));
  EXPECT_TRUE(checker.addCollisionObject(SWEPT_LINK, 0, shapes, shape_poses));
  checker.setActiveCollisionObjects({ SWEPT_LINK });
  checker.setDefaultCollisionMargin(MARGIN);
  checker.setCollisionObjectsTransform(OBSTACLE_LINK, Eigen::Isometry3d::Identity());
  checker.setCollisionObjectsTransform(SWEPT_LINK, start, end);

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  ContactResultVector results;
  result.flattenMoveResults(results);
  return results;
}

std::size_t sweptIndex(const ContactResult& contact) { return contact.link_ids[0] == SWEPT_LINK ? 0 : 1; }

// `nested` and `flat` report the same contact; each names its own link's start and end pose.
void expectSame(const ContactResultVector& nested,
                const ContactResultVector& flat,
                const Eigen::Isometry3d& nested_start,
                const Eigen::Isometry3d& nested_end,
                const Eigen::Isometry3d& flat_start,
                const Eigen::Isometry3d& flat_end)
{
  ASSERT_EQ(nested.size(), flat.size());
  if (flat.empty())
    return;
  ASSERT_EQ(flat.size(), 1);
  const ContactResult& a = nested[0];
  const ContactResult& b = flat[0];
  const std::size_t sa = sweptIndex(a);
  const std::size_t sb = sweptIndex(b);
  EXPECT_NEAR(a.distance, b.distance, DISTANCE_TOL);
  EXPECT_EQ(a.cc_type[sa], b.cc_type[sb]);
  EXPECT_NEAR(a.cc_time[sa], b.cc_time[sb], TIME_TOL);
  EXPECT_TRUE(a.nearest_points[sa].isApprox(b.nearest_points[sb], DISTANCE_TOL));
  EXPECT_TRUE(a.nearest_points[1 - sa].isApprox(b.nearest_points[1 - sb], DISTANCE_TOL));
  EXPECT_TRUE(a.transform[sa].isApprox(nested_start, POSE_TOL));
  EXPECT_TRUE(a.cc_transform[sa].isApprox(nested_end, POSE_TOL));
  EXPECT_TRUE(b.transform[sb].isApprox(flat_start, POSE_TOL));
  EXPECT_TRUE(b.cc_transform[sb].isApprox(flat_end, POSE_TOL));
}

/**
 * @brief Sweep the scene's mesh three ways and return the flat result: the mesh at the identity pose on a link swept
 * by the composed poses (flat), the mesh at the shape pose (two compounds deep), and a CompoundMesh of it and a far
 * member at the shape pose (three deep). The nested ones must match the flat one.
 */
template <typename Manager>
ContactResultVector runScene(const Scene& scene)
{
  const Eigen::Isometry3d identity = Eigen::Isometry3d::Identity();
  const Eigen::Isometry3d flat_start = scene.start * scene.shape_pose;
  const Eigen::Isometry3d flat_end = scene.end * scene.shape_pose;
  auto mesh = makeBoxesMesh(scene.boxes(Eigen::Vector3d::Zero()));
  auto far = makeBoxesMesh(scene.boxes(FAR_MEMBER_OFFSET));

  const ContactResultVector flat = sweep<Manager>(scene, { mesh }, { identity }, flat_start, flat_end);
  EXPECT_TRUE(sweep<Manager>(scene, { far }, { identity }, flat_start, flat_end).empty());

  const ContactResultVector posed = sweep<Manager>(scene, { mesh }, { scene.shape_pose }, scene.start, scene.end);
  expectSame(posed, flat, scene.start, scene.end, flat_start, flat_end);

  auto compound = std::make_shared<tesseract::geometry::CompoundMesh>(
      std::vector<std::shared_ptr<tesseract::geometry::Mesh>>{ mesh, far });
  const ContactResultVector posed_compound =
      sweep<Manager>(scene, { compound }, { scene.shape_pose }, scene.start, scene.end);
  expectSame(posed_compound, flat, scene.start, scene.end, flat_start, flat_end);
  return flat;
}

template <typename Manager>
void runOffsetThroughWallTest()
{
  const Scene scene{ cubeBoxes,
                     pose(Eigen::Vector3d(0, 0, CUBE_OFFSET_Z), 0),
                     pose(Eigen::Vector3d(WALL_START_X, 0, 0), 0),
                     pose(Eigen::Vector3d(WALL_END_X, 0, 0), 0),
                     Eigen::Vector3d::Zero(),
                     WALL_SIZE };
  const ContactResultVector flat = runScene<Manager>(scene);
  ASSERT_EQ(flat.size(), 1);
  const std::size_t s = sweptIndex(flat[0]);
  EXPECT_NEAR(flat[0].distance, -WALL_DEPTH, DISTANCE_TOL);
  EXPECT_NEAR(std::abs(flat[0].normal.z()), 1.0, DISTANCE_TOL);
  EXPECT_NEAR(flat[0].nearest_points[s].z(), CUBE_BOTTOM_Z, DISTANCE_TOL);
  EXPECT_NEAR(flat[0].nearest_points[1 - s].z(), -WALL_SIZE.z() / 2, DISTANCE_TOL);
  EXPECT_EQ(flat[0].cc_type[s], ContinuousCollisionType::CCType_Between);
}

template <typename Manager>
void runRotatedPostInPathTest()
{
  const Scene scene{ ringBoxes,
                     pose(Eigen::Vector3d::Zero(), M_PI / 2),
                     Eigen::Isometry3d::Identity(),
                     pose(Eigen::Vector3d(RING_STEP_X, 0, 0), 0),
                     POST_IN_PATH,
                     POST_SIZE };
  const ContactResultVector flat = runScene<Manager>(scene);
  ASSERT_EQ(flat.size(), 1);
  const std::size_t s = sweptIndex(flat[0]);
  EXPECT_NEAR(flat[0].distance, -RING_POST_DEPTH, DISTANCE_TOL);
  EXPECT_NEAR(std::abs(flat[0].normal.x()), 1.0, DISTANCE_TOL);
  EXPECT_NEAR(flat[0].nearest_points[s].x(), RING_INNER + RING_STEP_X, DISTANCE_TOL);
  EXPECT_NEAR(flat[0].nearest_points[1 - s].x(), POST_IN_PATH.x() + (POST_SIZE.x() / 2), DISTANCE_TOL);
  EXPECT_EQ(flat[0].cc_type[s], ContinuousCollisionType::CCType_Time1);
  EXPECT_NEAR(flat[0].cc_time[s], 1.0, TIME_TOL);
}

template <typename Manager>
void runRotatedPostOffPathTest()
{
  const Scene scene{ ringBoxes,
                     pose(Eigen::Vector3d::Zero(), M_PI / 2),
                     Eigen::Isometry3d::Identity(),
                     pose(Eigen::Vector3d(RING_STEP_X, 0, 0), 0),
                     POST_OFF_PATH,
                     POST_SIZE };
  EXPECT_TRUE(runScene<Manager>(scene).empty());
}

template <typename Manager>
void runLeverArmTest()
{
  const Scene scene{ ringBoxes,
                     pose(Eigen::Vector3d(LEVER_ARM, 0, 0), 0),
                     Eigen::Isometry3d::Identity(),
                     pose(Eigen::Vector3d::Zero(), LEVER_YAW),
                     POST_LEVER,
                     POST_SIZE };
  const ContactResultVector flat = runScene<Manager>(scene);
  ASSERT_EQ(flat.size(), 1);
  const std::size_t s = sweptIndex(flat[0]);
  EXPECT_NEAR(flat[0].distance, -LEVER_DEPTH, DISTANCE_TOL);
  EXPECT_NEAR(std::abs(flat[0].normal.dot(LEVER_NORMAL)), 1.0, DISTANCE_TOL);
  EXPECT_NEAR(LEVER_NORMAL.dot(flat[0].nearest_points[s]), RING_INNER, DISTANCE_TOL);
  EXPECT_EQ(flat[0].cc_type[s], ContinuousCollisionType::CCType_Time1);
  EXPECT_NEAR(flat[0].cc_time[s], 1.0, TIME_TOL);
}
}  // namespace

TEST(TesseractCollisionUnit, BulletCastSimpleMeshOffsetOriginThroughWallUnit)  // NOLINT
{
  runOffsetThroughWallTest<BulletCastSimpleManager>();
}

TEST(TesseractCollisionUnit, BulletCastBVHMeshOffsetOriginThroughWallUnit)  // NOLINT
{
  runOffsetThroughWallTest<BulletCastBVHManager>();
}

TEST(TesseractCollisionUnit, BulletCastSimpleMeshRotatedOriginPostInPathUnit)  // NOLINT
{
  runRotatedPostInPathTest<BulletCastSimpleManager>();
}

TEST(TesseractCollisionUnit, BulletCastBVHMeshRotatedOriginPostInPathUnit)  // NOLINT
{
  runRotatedPostInPathTest<BulletCastBVHManager>();
}

TEST(TesseractCollisionUnit, BulletCastSimpleMeshRotatedOriginPostOffPathUnit)  // NOLINT
{
  runRotatedPostOffPathTest<BulletCastSimpleManager>();
}

TEST(TesseractCollisionUnit, BulletCastBVHMeshRotatedOriginPostOffPathUnit)  // NOLINT
{
  runRotatedPostOffPathTest<BulletCastBVHManager>();
}

TEST(TesseractCollisionUnit, BulletCastSimpleMeshOffsetOriginLeverArmUnit)  // NOLINT
{
  runLeverArmTest<BulletCastSimpleManager>();
}

TEST(TesseractCollisionUnit, BulletCastBVHMeshOffsetOriginLeverArmUnit)  // NOLINT
{
  runLeverArmTest<BulletCastBVHManager>();
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
