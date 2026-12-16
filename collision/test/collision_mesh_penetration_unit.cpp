#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/common/ply_io.h>

using namespace tesseract::collision;

namespace
{
/** @brief Radius of the probe sphere and half extent of the probe box (m) */
constexpr double PROBE_RADIUS = 0.1;
/** @brief Height of the probe center that puts it 0.05 m into the 0.25 m sphere mesh (0.25 + 0.1 - 0.30) */
constexpr double PENETRATING_HEIGHT = 0.30;
/** @brief Height of the probe center that leaves 0.02 m to the sphere mesh (0.37 - 0.1 - 0.25) */
constexpr double SEPARATED_HEIGHT = 0.37;
/** @brief The penetration depth of the probe at PENETRATING_HEIGHT (m) */
constexpr double PENETRATION_DEPTH = 0.05;
/** @brief The gap of the probe at SEPARATED_HEIGHT (m) */
constexpr double SEPARATION = 0.02;
/** @brief A margin larger than the depth and the gap (m) */
constexpr double MARGIN = 0.05;
/** @brief Offset of the second mesh in the mesh-mesh case: the 0.25 m spheres overlap by 0.3 m */
constexpr double MESH_OFFSET = 0.2;
/** @brief Offset of the far mesh of the compound, clear of the probe (m) */
constexpr double FAR_OFFSET = 2.0;
/** @brief The sphere mesh is a tessellation: its surface lies within this of the 0.25 m sphere (m) */
constexpr double TESSELLATION_TOLERANCE = 1e-3;

tesseract::geometry::Mesh::Ptr loadSphereMesh(const Eigen::Vector3d& offset = Eigen::Vector3d::Zero())
{
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  auto faces = std::make_shared<Eigen::VectorXi>();
  tesseract::common::GeneralResourceLocator locator;
  int num_faces = tesseract::common::loadSimplePlyFile(
      locator.locateResource("package://tesseract/support/meshes/sphere_p25m.ply")->getFilePath(),
      *vertices,
      *faces,
      true);
  EXPECT_GT(num_faces, 0);
  for (auto& v : *vertices)
    v += offset;
  return std::make_shared<tesseract::geometry::Mesh>(vertices, faces);
}

/** @brief The CLOSEST distance between `shape` at the origin and `other` at `other_pose`, or NaN without a contact */
double closestDistance(DiscreteContactManager& checker,
                       const CollisionShapePtr& shape,
                       const CollisionShapePtr& other,
                       const Eigen::Isometry3d& other_pose,
                       double margin)
{
  checker.addCollisionObject("shape_link", 0, { shape }, { Eigen::Isometry3d::Identity() });
  checker.addCollisionObject("other_link", 0, { other }, { Eigen::Isometry3d::Identity() });
  checker.setActiveCollisionObjects({ "shape_link", "other_link" });
  checker.setCollisionMarginData(CollisionMarginData(margin));
  checker.setCollisionObjectsTransform("other_link", other_pose);

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  ContactResultVector result_vector;
  result.flattenMoveResults(result_vector);
  if (result_vector.empty())
    return std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(result_vector.size(), 1);
  return result_vector[0].distance;
}

Eigen::Isometry3d probePose(double height)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation().z() = height;
  return pose;
}

template <typename Manager>
void runPrimitiveTest(const CollisionShapePtr& mesh)
{
  // A sphere, which FCL collides with a triangle by sphereTriangleIntersect, and a box of the same half extent, which
  // it collides by GJK/EPA.
  std::vector<CollisionShapePtr> probes{ std::make_shared<tesseract::geometry::Sphere>(PROBE_RADIUS),
                                         std::make_shared<tesseract::geometry::Box>(
                                             2 * PROBE_RADIUS, 2 * PROBE_RADIUS, 2 * PROBE_RADIUS) };
  for (const auto& probe : probes)
  {
    const auto probe_name = tesseract::geometry::GeometryTypeStrings.at(static_cast<std::size_t>(probe->getType()));
    for (double margin : { 0.0, MARGIN })
    {
      Manager checker;
      EXPECT_NEAR(closestDistance(checker, mesh, probe, probePose(PENETRATING_HEIGHT), margin),
                  -PENETRATION_DEPTH,
                  TESSELLATION_TOLERANCE)
          << probe_name << ", margin " << margin;
    }

    Manager checker;
    EXPECT_NEAR(
        closestDistance(checker, mesh, probe, probePose(SEPARATED_HEIGHT), MARGIN), SEPARATION, TESSELLATION_TOLERANCE)
        << probe_name;
  }
}

template <typename Manager>
void runMeshMeshTest()
{
  for (double margin : { 0.0, MARGIN })
  {
    Manager checker;
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation().x() = MESH_OFFSET;
    // A triangle mesh is a surface: its depth is per triangle pair and differs between backends, so only its sign
    // is asserted.
    EXPECT_LT(closestDistance(checker, loadSphereMesh(), loadSphereMesh(), pose, margin), 0.0) << "margin " << margin;
  }
}

CollisionShapePtr compoundMesh()
{
  std::vector<tesseract::geometry::Mesh::Ptr> meshes{ loadSphereMesh(),
                                                      loadSphereMesh(Eigen::Vector3d(FAR_OFFSET, 0, 0)) };
  return std::make_shared<tesseract::geometry::CompoundMesh>(meshes);
}
}  // namespace

TEST(TesseractCollisionUnit, BulletDiscreteBVHCollisionMeshPrimitivePenetrationUnit)  // NOLINT
{
  runPrimitiveTest<BulletDiscreteBVHManager>(loadSphereMesh());
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionMeshPrimitivePenetrationUnit)  // NOLINT
{
  runPrimitiveTest<FCLDiscreteBVHManager>(loadSphereMesh());
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHCollisionCompoundMeshPrimitivePenetrationUnit)  // NOLINT
{
  runPrimitiveTest<BulletDiscreteBVHManager>(compoundMesh());
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionCompoundMeshPrimitivePenetrationUnit)  // NOLINT
{
  runPrimitiveTest<FCLDiscreteBVHManager>(compoundMesh());
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHCollisionMeshMeshPenetrationUnit)  // NOLINT
{
  runMeshMeshTest<BulletDiscreteBVHManager>();
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionMeshMeshPenetrationUnit)  // NOLINT
{
  runMeshMeshTest<FCLDiscreteBVHManager>();
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
