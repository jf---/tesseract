#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <octomap/OcTree.h>
#include <fcl/geometry/shape/box.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>
#include <tesseract/collision/fcl/fcl_collision_object_wrapper.h>
#include <tesseract/collision/fcl/fcl_utils.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/common/types.h>

#include <map>

using namespace tesseract::collision;

TEST(TesseractCollisionUnit, FCLBoundsContainSlightlyRotatedBox)  // NOLINT
{
  const auto box = std::make_shared<fcl::Box<double>>(2, 1, 1);
  fcl_internal::FCLCollisionObjectWrapper object(box);
  // Straddle Eigen's approximate identity threshold with representable Z rotations.
  for (const double angle : { 0.0, 0x1p-40, 0x1p-39 })
  {
    const Eigen::Isometry3d pose(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
    object.setTransform(pose);
    object.setContactDistanceThreshold(0);
    const auto corner = pose * Eigen::Vector3d(1, 0.5, 0.5);
    EXPECT_GE(object.getAABB().max_.y(), corner.y());
  }
}

namespace
{
/// Octree leaf edge [m], and the centres of the two occupied leaves of the test octree.
constexpr double LEAF = 0.1;
const tesseract::common::VectorVector3d LEAF_CENTRES{ Eigen::Vector3d(0.05, 0.05, 0.05),
                                                      Eigen::Vector3d(0.55, -0.25, 0.15) };
constexpr double TOL = 1e-12;
/// Gap [m] between each box leaf and the sphere leaf above it (the SPHERE_INSIDE radius is half the leaf edge), and a
/// margin that holds it but not the 0.6 m between different leaves.
constexpr double BOX_SPHERE_GAP = 0.02;
constexpr double BOX_SPHERE_MARGIN = 0.05;
/// Bullet's box-sphere distance carries its collision margin's rounding [m].
constexpr double BULLET_TOL = 1e-4;

std::shared_ptr<tesseract::geometry::Octree> makeSphereOctree(tesseract::geometry::OctreeSubType sub_type)
{
  auto tree = std::make_shared<octomap::OcTree>(LEAF);
  for (const auto& centre : LEAF_CENTRES)
    tree->updateNode(centre.x(), centre.y(), centre.z(), true);
  return std::make_shared<tesseract::geometry::Octree>(tree, sub_type);
}

std::shared_ptr<tesseract::geometry::PolygonMesh> makePolygonMesh()
{
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  vertices->emplace_back(0, 0, 0);
  vertices->emplace_back(1, 0, 0);
  vertices->emplace_back(0, 1, 0);
  auto faces = std::make_shared<Eigen::VectorXi>(4);
  (*faces) << 3, 0, 1, 2;
  return std::make_shared<tesseract::geometry::PolygonMesh>(vertices, faces, 1);
}

std::shared_ptr<tesseract::geometry::Mesh> makeEmptyMesh()
{
  return std::make_shared<tesseract::geometry::Mesh>(
      std::make_shared<tesseract::common::VectorVector3d>(), std::make_shared<Eigen::VectorXi>(), 0);
}

/// Add @p geometry to @p checker as link @p link and expect a refusal naming the link and the type.
void expectRefused(FCLDiscreteBVHManager& checker,
                   const std::string& link,
                   const CollisionShapePtr& geometry,
                   const std::string& type_name)
{
  try
  {
    checker.addCollisionObject(link, 0, { geometry }, { Eigen::Isometry3d::Identity() });
    ADD_FAILURE() << "adding a link with " << type_name << " geometry did not throw";
  }
  catch (const std::runtime_error& e)
  {
    EXPECT_NE(std::string(e.what()).find("'" + link + "'"), std::string::npos) << e.what();
    EXPECT_NE(std::string(e.what()).find(type_name), std::string::npos) << e.what();
  }
  EXPECT_FALSE(checker.hasCollisionObject(link));
}
}  // namespace

TEST(FCLGeometrySupportUnit, SphereOctreeBecomesOneSpherePerOccupiedLeaf)  // NOLINT
{
  // A leaf's inscribed sphere touches the face, its circumscribed sphere a corner.
  const double corner_distance = Eigen::Vector3d::Constant(LEAF / 2.0).norm();
  using tesseract::geometry::OctreeSubType;
  for (const auto& [sub_type, radius] : { std::pair{ OctreeSubType::SPHERE_INSIDE, LEAF / 2.0 },
                                          std::pair{ OctreeSubType::SPHERE_OUTSIDE, corner_distance } })
  {
    Eigen::Isometry3d shape_pose = Eigen::Isometry3d::Identity();
    shape_pose.translation() = Eigen::Vector3d(1, 2, 3);
    shape_pose.linear() = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    auto cow =
        fcl_internal::createFCLCollisionObject("octree_link", 0, { makeSphereOctree(sub_type) }, { shape_pose }, true);
    ASSERT_NE(cow, nullptr);

    Eigen::Isometry3d link_pose = Eigen::Isometry3d::Identity();
    link_pose.translation() = Eigen::Vector3d(-0.5, 0.25, 1.0);
    cow->setCollisionObjectsTransform(link_pose);

    const auto& objects = cow->getCollisionObjects();
    ASSERT_EQ(objects.size(), LEAF_CENTRES.size());
    std::vector<bool> seen(LEAF_CENTRES.size(), false);
    for (std::size_t i = 0; i < objects.size(); ++i)
    {
      const auto* sphere = dynamic_cast<const fcl::Sphered*>(objects[i]->collisionGeometry().get());
      ASSERT_NE(sphere, nullptr);
      EXPECT_NEAR(sphere->radius, radius, TOL);
      EXPECT_EQ(objects[i]->getShapeIndex(), 0);
      EXPECT_EQ(objects[i]->getSubshapeIndex(), static_cast<int>(i));

      // Each sphere sits at a leaf centre, carried by the shape pose and then the link pose.
      const Eigen::Vector3d local = objects[i]->getLocalOffset();
      const auto match = std::find_if(
          LEAF_CENTRES.begin(), LEAF_CENTRES.end(), [&](const Eigen::Vector3d& c) { return (c - local).norm() < TOL; });
      ASSERT_NE(match, LEAF_CENTRES.end()) << local.transpose();
      seen[static_cast<std::size_t>(std::distance(LEAF_CENTRES.begin(), match))] = true;
      const Eigen::Vector3d world = link_pose * shape_pose * local;
      EXPECT_TRUE(objects[i]->getTranslation().isApprox(world, TOL)) << objects[i]->getTranslation().transpose();
    }
    EXPECT_TRUE(std::all_of(seen.begin(), seen.end(), [](bool s) { return s; }));
  }
}

TEST(FCLGeometrySupportUnit, SphereOctreeContactReportsTheLeafAsSubshape)  // NOLINT
{
  // A probe sphere touching only the second leaf: the contact names that leaf's ordinal.
  FCLDiscreteBVHManager checker;
  auto octree = makeSphereOctree(tesseract::geometry::OctreeSubType::SPHERE_INSIDE);
  checker.addCollisionObject("octree_link", 0, { octree }, { Eigen::Isometry3d::Identity() });
  Eigen::Isometry3d probe_pose = Eigen::Isometry3d::Identity();
  probe_pose.translation() = LEAF_CENTRES[1] + Eigen::Vector3d(0, 0, LEAF);
  checker.addCollisionObject(
      "probe_link", 0, { std::make_shared<tesseract::geometry::Sphere>(LEAF / 2.0) }, { probe_pose });
  checker.setActiveCollisionObjects({ "octree_link", "probe_link" });
  checker.setDefaultCollisionMargin(0.0);

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  ContactResultVector contacts;
  result.flattenMoveResults(contacts);
  ASSERT_EQ(contacts.size(), 1);
  const std::size_t octree_slot = (contacts[0].link_ids[0] == "octree_link") ? 0 : 1;
  const auto& objects = checker.getCollisionObjectGeometries("octree_link");
  ASSERT_EQ(objects.size(), 1);

  // The leaf order is the octree's; find the touched leaf's ordinal the same way the wrapper numbers them.
  int ordinal = -1;
  int index = 0;
  const auto& tree = *octree->getOctree();
  for (auto it = tree.begin(static_cast<unsigned char>(tree.getTreeDepth())), end = tree.end(); it != end; ++it)
  {
    if (it->getOccupancy() < tree.getOccupancyThres())
      continue;
    if ((Eigen::Vector3d(it.getX(), it.getY(), it.getZ()) - LEAF_CENTRES[1]).norm() < TOL)
      ordinal = index;
    ++index;
  }
  ASSERT_GE(ordinal, 0);
  EXPECT_EQ(contacts[0].subshape_id[octree_slot], ordinal);
}

namespace
{
/// The (box leaf, sphere leaf) subshape pairs and distances of a box octree and a sphere octree above it, at a margin.
std::map<std::pair<int, int>, double> boxOctreeSphereOctreeContacts(DiscreteContactManager& checker)
{
  checker.addCollisionObject(
      "box_link", 0, { makeSphereOctree(tesseract::geometry::OctreeSubType::BOX) }, { Eigen::Isometry3d::Identity() });
  Eigen::Isometry3d sphere_pose = Eigen::Isometry3d::Identity();
  sphere_pose.translation() = Eigen::Vector3d(0, 0, LEAF + BOX_SPHERE_GAP);
  checker.addCollisionObject(
      "sphere_link", 0, { makeSphereOctree(tesseract::geometry::OctreeSubType::SPHERE_INSIDE) }, { sphere_pose });
  checker.setActiveCollisionObjects({ "box_link", "sphere_link" });
  checker.setDefaultCollisionMargin(BOX_SPHERE_MARGIN);

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  ContactResultVector contacts;
  result.flattenMoveResults(contacts);
  std::map<std::pair<int, int>, double> leaves;
  for (const auto& c : contacts)
  {
    const std::size_t box_slot = (c.link_ids[0] == "box_link") ? 0 : 1;
    leaves[{ c.subshape_id[box_slot], c.subshape_id[1 - box_slot] }] = c.distance;
  }
  return leaves;
}
}  // namespace

TEST(FCLGeometrySupportUnit, BoxOctreeAgainstSphereOctreeReportsBothLeavesAsBulletDoes)  // NOLINT
{
  // A box octree goes through the octree leaf table, a sphere octree is one object per leaf: each contact must name
  // the box leaf from the table and the sphere leaf from its object, the pairs Bullet reports.
  BulletDiscreteBVHManager bullet;
  FCLDiscreteBVHManager fcl;
  const auto expected = boxOctreeSphereOctreeContacts(bullet);
  const auto measured = boxOctreeSphereOctreeContacts(fcl);
  ASSERT_EQ(expected.size(), LEAF_CENTRES.size());
  ASSERT_EQ(measured.size(), expected.size());
  for (const auto& [leaves, distance] : expected)
  {
    EXPECT_EQ(leaves.first, leaves.second);
    EXPECT_NEAR(distance, BOX_SPHERE_GAP, BULLET_TOL);
    ASSERT_EQ(measured.count(leaves), 1) << "leaf pair " << leaves.first << ", " << leaves.second;
    EXPECT_NEAR(measured.at(leaves), BOX_SPHERE_GAP, TOL);
  }
}

TEST(FCLGeometrySupportUnit, ManagerRefusesGeometryWithoutAnFCLShape)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  expectRefused(checker, "polygon_link", makePolygonMesh(), "POLYGON_MESH");
  expectRefused(checker, "empty_mesh_link", makeEmptyMesh(), "MESH");
}

TEST(FCLGeometrySupportUnit, ACompoundMemberWithoutAnFCLShapeRefusesTheLink)  // NOLINT
{
  std::vector<tesseract::geometry::PolygonMesh::Ptr> members{ makePolygonMesh(), makeEmptyMesh() };
  FCLDiscreteBVHManager checker;
  expectRefused(checker, "compound_link", std::make_shared<tesseract::geometry::CompoundMesh>(members), "MESH");
}

TEST(FCLGeometrySupportUnit, ARefusedSpecAddsNothingFromItsBatch)  // NOLINT
{
  CollisionObjectSpec good{
    "good_link", 0, { std::make_shared<tesseract::geometry::Sphere>(0.1) }, { Eigen::Isometry3d::Identity() }
  };
  CollisionObjectSpec bad{ "polygon_link", 0, { makePolygonMesh() }, { Eigen::Isometry3d::Identity() } };

  FCLDiscreteBVHManager checker;
  EXPECT_THROW(checker.addCollisionObjects({ good, bad }), std::runtime_error);  // NOLINT
  EXPECT_FALSE(checker.hasCollisionObject("good_link"));
  EXPECT_FALSE(checker.hasCollisionObject("polygon_link"));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
