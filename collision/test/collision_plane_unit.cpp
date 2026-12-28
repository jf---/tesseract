#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <octomap/octomap.h>
#include <map>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/plane_contact.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_cast_simple_manager.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/geometry/impl/signed_distance_field_utils.h>

using namespace tesseract::collision;

namespace
{
/** @brief [m] Height of the plane under test: Plane(0, 0, 2, 0.5) in a link frame raised by PLANE_LINK_Z */
const double PLANE_Z = 0.5;
/** @brief [m] Height of the plane link's frame; the plane sits PLANE_Z - PLANE_LINK_Z above it */
const double PLANE_LINK_Z = 0.25;
/** @brief [m] Radius of the probe sphere */
const double PROBE_RADIUS = 0.1;
/** @brief [m] Gaps the probe is placed at: penetrating, inside the margin past half of it, beyond the margin */
const double OVERLAP_GAP = -0.05;
const double NEAR_GAP = 0.04;
const double APART_GAP = 0.2;
/** @brief [m] Contact margin of the margin checks; NEAR_GAP lies past half of it, where FCL missed planes */
const double MARGIN = 0.05;
/** @brief [m] Bound on a reported distance or point; exact closed forms, so only rounding is allowed */
const double TOL = 1e-6;

/** @brief Plane(0, 0, 2, 2 * (PLANE_Z - PLANE_LINK_Z)): a non-unit normal, normalized with its offset */
tesseract::geometry::Plane::Ptr makePlane()
{
  return std::make_shared<tesseract::geometry::Plane>(0, 0, 2, 2 * (PLANE_Z - PLANE_LINK_Z));
}

Eigen::Isometry3d translation(double x, double y, double z)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(x, y, z);
  return pose;
}

template <typename Manager>
void addLink(Manager& checker, const std::string& name, const CollisionShapePtr& shape)
{
  CollisionShapesConst shapes{ shape };
  tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  EXPECT_TRUE(checker.addCollisionObject(name, 0, shapes, poses));
}

template <typename Manager>
ContactResultVector contacts(Manager& checker, double margin)
{
  checker.setCollisionMarginData(CollisionMarginData(margin));
  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  ContactResultVector result_vector;
  result.flattenMoveResults(result_vector);
  return result_vector;
}

/** @brief The one contact; its distance, normal and nearest points are checked */
void checkPlaneContact(const ContactResultVector& result, double gap, double side)
{
  SCOPED_TRACE("gap " + std::to_string(gap) + ", side " + std::to_string(side));
  ASSERT_EQ(result.size(), 1);
  const ContactResult& contact = result.front();
  EXPECT_NEAR(contact.distance, gap, TOL);
  const std::size_t plane = (contact.link_ids[0] == "plane_link") ? 0 : 1;
  EXPECT_NEAR(contact.nearest_points[plane].z(), PLANE_Z, TOL);
  EXPECT_NEAR(contact.nearest_points[1 - plane].z(), PLANE_Z + side * gap, TOL);
  // The normal points from link 0 to link 1: from the plane toward the probe's side when the plane is link 0.
  const double toward_probe = (plane == 0) ? side : -side;
  EXPECT_NEAR(contact.normal.z(), toward_probe, TOL);
}

/** @brief A sphere above (side +1) or below (side -1) the plane at gaps that hit, graze and miss it */
void runDiscretePlaneTest(DiscreteContactManager& checker)
{
  addLink(checker, "plane_link", makePlane());
  addLink(checker, "probe_link", std::make_shared<tesseract::geometry::Sphere>(PROBE_RADIUS));

  const std::vector<std::vector<std::string>> active_sets{ { "plane_link", "probe_link" }, { "probe_link" } };
  for (const auto& active : active_sets)
  {
    SCOPED_TRACE(std::to_string(active.size()) + " active links");
    checker.setActiveCollisionObjects(std::vector<tesseract::common::LinkId>(active.begin(), active.end()));
    checker.setCollisionObjectsTransform("plane_link", translation(0, 0, PLANE_LINK_Z));
    for (const double side : { 1.0, -1.0 })
    {
      const auto place = [&](double gap) {
        checker.setCollisionObjectsTransform("probe_link",
                                             translation(0.3, -0.2, PLANE_Z + (side * (PROBE_RADIUS + gap))));
      };
      place(OVERLAP_GAP);
      checkPlaneContact(contacts(checker, 0.0), OVERLAP_GAP, side);
      checkPlaneContact(contacts(checker, MARGIN), OVERLAP_GAP, side);
      place(NEAR_GAP);
      EXPECT_TRUE(contacts(checker, 0.0).empty());
      checkPlaneContact(contacts(checker, MARGIN), NEAR_GAP, side);
      place(APART_GAP);
      EXPECT_TRUE(contacts(checker, MARGIN).empty());
    }
  }
}

/** @brief A box turned 45 degrees about x reaches the plane with an edge, half its face diagonal from its centre */
void runDiscretePlaneBoxTest(DiscreteContactManager& checker)
{
  const double edge = 0.2;
  addLink(checker, "plane_link", makePlane());
  addLink(checker, "probe_link", std::make_shared<tesseract::geometry::Box>(edge, edge, edge));
  checker.setActiveCollisionObjects({ "probe_link" });
  checker.setCollisionObjectsTransform("plane_link", translation(0, 0, PLANE_LINK_Z));

  const double reach = edge / std::sqrt(2.0);
  Eigen::Isometry3d pose(Eigen::AngleAxisd(M_PI / 4, Eigen::Vector3d::UnitX()));
  pose.translation() = Eigen::Vector3d(0, 0, PLANE_Z - (reach + NEAR_GAP));
  checker.setCollisionObjectsTransform("probe_link", pose);
  checkPlaneContact(contacts(checker, MARGIN), NEAR_GAP, -1.0);

  pose.translation() = Eigen::Vector3d(0, 0, PLANE_Z - (reach + OVERLAP_GAP));
  checker.setCollisionObjectsTransform("probe_link", pose);
  checkPlaneContact(contacts(checker, MARGIN), OVERLAP_GAP, -1.0);
}

/** @brief [m] Leaf size of the octree under test */
const double OCTREE_RESOLUTION = 0.1;
/**
 * @brief [m] Height of the octree link's frame: off the leaf grid by less than MARGIN, so one layer of leaves crosses
 * the plane, the layer above lies inside the margin and none touches it exactly (a tie at margin 0)
 */
const double OCTREE_LINK_Z = 0.013;

/** @brief A 3 x 3 x 4 block of occupied cells spanning z 0.3 to 0.7 in its frame, across PLANE_Z */
CollisionShapePtr makeOctree(tesseract::geometry::OctreeSubType sub_type)
{
  auto tree = std::make_shared<octomap::OcTree>(OCTREE_RESOLUTION);
  for (const double x : { 0.05, 0.15, 0.25 })
    for (const double y : { 0.05, 0.15, 0.25 })
      for (const double z : { 0.35, 0.45, 0.55, 0.65 })
        tree->updateNode(octomap::point3d(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)), true);
  return std::make_shared<tesseract::geometry::Octree>(tree, sub_type);
}

/** @brief A contact of an octree leaf with the plane, oriented from the octree to the plane */
struct LeafPlaneContact
{
  double distance;
  Eigen::Vector3d normal;
  Eigen::Vector3d point_on_leaf;
  Eigen::Vector3d point_on_plane;
};

/** @brief The plane's ALL contacts with the octree at @p margin, by octree leaf (subshape id) */
std::map<int, LeafPlaneContact> planeOctreeContacts(DiscreteContactManager& checker,
                                                    tesseract::geometry::OctreeSubType sub_type,
                                                    double margin)
{
  addLink(checker, "plane_link", makePlane());
  addLink(checker, "octree_link", makeOctree(sub_type));
  checker.setActiveCollisionObjects({ "octree_link" });
  checker.setCollisionObjectsTransform("plane_link", translation(0, 0, PLANE_LINK_Z));
  checker.setCollisionObjectsTransform("octree_link", translation(0, 0, OCTREE_LINK_Z));

  std::map<int, LeafPlaneContact> leaves;
  for (const ContactResult& contact : contacts(checker, margin))
  {
    const std::size_t octree = (contact.link_ids[0] == "octree_link") ? 0 : 1;
    EXPECT_EQ(contact.subshape_id[1 - octree], -1);
    const LeafPlaneContact leaf_contact{ contact.distance,
                                         (octree == 0) ? contact.normal : Eigen::Vector3d(-contact.normal),
                                         contact.nearest_points[octree],
                                         contact.nearest_points[1 - octree] };
    EXPECT_TRUE(leaves.emplace(contact.subshape_id[octree], leaf_contact).second)
        << "leaf " << contact.subshape_id[octree] << " reported twice";
  }
  return leaves;
}

/**
 * @brief FCL reports a plane's contact with each octree leaf Bullet reports, named by the leaf's ordinal, at the same
 * distance, points and normal, at margin 0 and above it
 */
void runPlaneOctreeLeafContactsTest(tesseract::geometry::OctreeSubType sub_type)
{
  for (const double margin : { 0.0, MARGIN })
  {
    SCOPED_TRACE("margin " + std::to_string(margin));
    BulletDiscreteBVHManager bullet_checker;
    FCLDiscreteBVHManager fcl_checker;
    const std::map<int, LeafPlaneContact> bullet_leaves = planeOctreeContacts(bullet_checker, sub_type, margin);
    const std::map<int, LeafPlaneContact> fcl_leaves = planeOctreeContacts(fcl_checker, sub_type, margin);

    ASSERT_GT(bullet_leaves.size(), 1);
    ASSERT_EQ(fcl_leaves.size(), bullet_leaves.size());
    for (const auto& [leaf, bullet_contact] : bullet_leaves)
    {
      ASSERT_EQ(fcl_leaves.count(leaf), 1) << "leaf " << leaf;
      const LeafPlaneContact& fcl_contact = fcl_leaves.at(leaf);
      EXPECT_NEAR(fcl_contact.distance, bullet_contact.distance, TOL) << "leaf " << leaf;
      EXPECT_TRUE(fcl_contact.normal.isApprox(bullet_contact.normal, TOL)) << "leaf " << leaf;
      EXPECT_NEAR(fcl_contact.point_on_leaf.z(), bullet_contact.point_on_leaf.z(), TOL) << "leaf " << leaf;
      EXPECT_NEAR(fcl_contact.point_on_plane.z(), bullet_contact.point_on_plane.z(), TOL) << "leaf " << leaf;
    }
  }
}

/** @brief A 0.5 m sphere as a signed distance field sampled over [-1, 1]^3, as collision_signed_distance_field_unit */
CollisionShapePtr makeSphereField()
{
  const tesseract::geometry::SignedDistanceFunction sphere = [](const Eigen::Vector3d& p) { return p.norm() - 0.5; };
  return tesseract::geometry::createDiscreteSignedDistanceField(
      sphere, Eigen::Vector3d(-1, -1, -1), Eigen::Vector3d(1, 1, 1), Eigen::Vector3i(16, 16, 16));
}

/**
 * @brief A plane against a shape no backend collides it with (another plane, a field) is refused, never ignored
 *
 * The pair raises from contactTest, and the manager is usable after.
 */
void runDiscretePlaneRefusedTest(DiscreteContactManager& checker, const CollisionShapePtr& other)
{
  addLink(checker, "plane_link", makePlane());
  addLink(checker, "other_link", other);
  addLink(checker, "probe_link", std::make_shared<tesseract::geometry::Sphere>(PROBE_RADIUS));
  checker.setActiveCollisionObjects({ "plane_link", "other_link", "probe_link" });
  checker.setCollisionObjectsTransform("probe_link", translation(2, 2, 2));
  EXPECT_THROW(contacts(checker, MARGIN), std::runtime_error);  // NOLINT

  checker.removeCollisionObject("other_link");
  checker.setCollisionObjectsTransform("plane_link", translation(0, 0, PLANE_LINK_Z));
  checker.setCollisionObjectsTransform("probe_link", translation(0, 0, PLANE_Z - (PROBE_RADIUS + NEAR_GAP)));
  checkPlaneContact(contacts(checker, MARGIN), NEAR_GAP, -1.0);
}

/** @brief A sphere swept along x past a static plane, below it at gaps that hit, graze and miss it */
void runCastStaticPlaneTest(ContinuousContactManager& checker)
{
  addLink(checker, "plane_link", makePlane());
  addLink(checker, "probe_link", std::make_shared<tesseract::geometry::Sphere>(PROBE_RADIUS));
  checker.setActiveCollisionObjects({ "probe_link" });
  checker.setCollisionObjectsTransform("plane_link", translation(0, 0, PLANE_LINK_Z));

  const auto sweep = [&](double gap) {
    const double z = PLANE_Z - (PROBE_RADIUS + gap);
    checker.setCollisionObjectsTransform("probe_link", translation(-0.5, 0, z), translation(0.5, 0, z));
  };
  sweep(OVERLAP_GAP);
  checkPlaneContact(contacts(checker, 0.0), OVERLAP_GAP, -1.0);
  sweep(NEAR_GAP);
  checkPlaneContact(contacts(checker, MARGIN), NEAR_GAP, -1.0);
  sweep(APART_GAP);
  EXPECT_TRUE(contacts(checker, MARGIN).empty());
}

/** @brief A plane cannot be swept: the cast manager refuses, naming the link */
void runCastSweptPlaneTest(ContinuousContactManager& checker)
{
  addLink(checker, "plane_link", makePlane());
  addLink(checker, "probe_link", std::make_shared<tesseract::geometry::Sphere>(PROBE_RADIUS));
  checker.setActiveCollisionObjects({ "plane_link" });
  try
  {
    checker.setCollisionObjectsTransform("plane_link", translation(-0.5, 0, 0), translation(0.5, 0, 0));
    ADD_FAILURE() << "sweeping a plane did not raise";
  }
  catch (const std::runtime_error& e)
  {
    EXPECT_NE(std::string(e.what()).find("Link 'plane_link'"), std::string::npos) << e.what();
  }

  // A plane moved without a sweep still collides as a plane, with a static probe and with a swept one.
  checker.setCollisionObjectsTransform("plane_link", translation(0, 0, PLANE_LINK_Z));
  const double z = PLANE_Z - (PROBE_RADIUS + NEAR_GAP);
  checker.setCollisionObjectsTransform("probe_link", translation(0, 0, z));
  checkPlaneContact(contacts(checker, MARGIN), NEAR_GAP, -1.0);

  checker.setActiveCollisionObjects({ "plane_link", "probe_link" });
  checker.setCollisionObjectsTransform("probe_link", translation(-0.5, 0, z), translation(0.5, 0, z));
  checkPlaneContact(contacts(checker, MARGIN), NEAR_GAP, -1.0);
}

tesseract::geometry::PolygonMesh::Ptr makePolygonMesh()
{
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  vertices->emplace_back(0, 0, 0);
  vertices->emplace_back(1, 0, 0);
  vertices->emplace_back(0, 1, 0);
  auto faces = std::make_shared<Eigen::VectorXi>(4);
  *faces << 3, 0, 1, 2;
  return std::make_shared<tesseract::geometry::PolygonMesh>(vertices, faces);
}

/** @brief A bare PolygonMesh has no Bullet shape: adding it raises, naming the link and the type */
template <typename Manager>
void runPolygonMeshRefusedTest(Manager& checker)
{
  const std::vector<CollisionShapesConst> links{
    { makePolygonMesh() },
    { std::make_shared<tesseract::geometry::Box>(1, 1, 1), makePolygonMesh() },
  };
  for (const auto& shapes : links)
  {
    const tesseract::common::VectorIsometry3d poses(shapes.size(), translation(0, 0, 1));
    try
    {
      checker.addCollisionObject("polygon_link", 0, shapes, poses);
      ADD_FAILURE() << "adding a PolygonMesh did not raise";
    }
    catch (const std::runtime_error& e)
    {
      const std::string what = e.what();
      EXPECT_NE(what.find("Link 'polygon_link'"), std::string::npos) << what;
      EXPECT_NE(what.find("POLYGON_MESH"), std::string::npos) << what;
    }
    EXPECT_FALSE(checker.hasCollisionObject("polygon_link"));
  }
}
}  // namespace

TEST(TesseractPlaneContactUnit, ComputePlaneContact)  // NOLINT
{
  const Eigen::Vector3d n = Eigen::Vector3d::UnitZ();
  // Clear of the plane above, then below: the gap, measured from the nearer extreme.
  PlaneContact above = computePlaneContact(n, 1.0, Eigen::Vector3d(0, 0, 3), Eigen::Vector3d(2, 0, 1.5));
  EXPECT_NEAR(above.distance, 0.5, TOL);
  EXPECT_TRUE(above.normal.isApprox(n));
  EXPECT_TRUE(above.point_on_shape.isApprox(Eigen::Vector3d(2, 0, 1.5)));
  EXPECT_TRUE(above.point_on_plane.isApprox(Eigen::Vector3d(2, 0, 1)));

  PlaneContact below = computePlaneContact(n, 1.0, Eigen::Vector3d(0, 1, 0.75), Eigen::Vector3d(0, 0, -2));
  EXPECT_NEAR(below.distance, 0.25, TOL);
  EXPECT_TRUE(below.normal.isApprox(-n));
  EXPECT_TRUE(below.point_on_plane.isApprox(Eigen::Vector3d(0, 1, 1)));

  // Crossing it: the shallower side, 0.25 above against 2 below.
  PlaneContact crossing = computePlaneContact(n, 1.0, Eigen::Vector3d(0, 0, 1.25), Eigen::Vector3d(0, 0, -1));
  EXPECT_NEAR(crossing.distance, -0.25, TOL);
  EXPECT_TRUE(crossing.normal.isApprox(-n));
  EXPECT_TRUE(crossing.point_on_plane.isApprox(Eigen::Vector3d(0, 0, 1)));
}

TEST(TesseractPlaneContactUnit, BulletDiscreteBVHPlane)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runDiscretePlaneTest(checker);
}

TEST(TesseractPlaneContactUnit, BulletDiscreteSimplePlane)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  runDiscretePlaneTest(checker);
}

TEST(TesseractPlaneContactUnit, FCLDiscreteBVHPlane)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runDiscretePlaneTest(checker);
}

TEST(TesseractPlaneContactUnit, BulletDiscreteBVHPlaneBox)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runDiscretePlaneBoxTest(checker);
}

TEST(TesseractPlaneContactUnit, BulletDiscreteSimplePlaneBox)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  runDiscretePlaneBoxTest(checker);
}

TEST(TesseractPlaneContactUnit, FCLDiscreteBVHPlaneBox)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runDiscretePlaneBoxTest(checker);
}

/** @brief A box octree's leaves against a plane: FCL named the octree by a node offset at margin 0, not at all above */
TEST(TesseractPlaneContactUnit, FCLDiscreteBVHPlaneOctreeLeafContacts)  // NOLINT
{
  runPlaneOctreeLeafContactsTest(tesseract::geometry::OctreeSubType::BOX);
}

/** @brief A sphere octree's leaves against a plane: FCL named no leaf above margin 0 */
TEST(TesseractPlaneContactUnit, FCLDiscreteBVHPlaneSphereOctreeLeafContacts)  // NOLINT
{
  runPlaneOctreeLeafContactsTest(tesseract::geometry::OctreeSubType::SPHERE_INSIDE);
}

TEST(TesseractPlaneContactUnit, BulletDiscreteBVHPlanePlane)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runDiscretePlaneRefusedTest(checker, std::make_shared<tesseract::geometry::Plane>(1, 0, 0, 0));
}

TEST(TesseractPlaneContactUnit, BulletDiscreteSimplePlanePlane)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  runDiscretePlaneRefusedTest(checker, std::make_shared<tesseract::geometry::Plane>(1, 0, 0, 0));
}

TEST(TesseractPlaneContactUnit, FCLDiscreteBVHPlanePlane)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runDiscretePlaneRefusedTest(checker, std::make_shared<tesseract::geometry::Plane>(1, 0, 0, 0));
}

TEST(TesseractPlaneContactUnit, BulletDiscreteBVHPlaneField)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runDiscretePlaneRefusedTest(checker, makeSphereField());
}

TEST(TesseractPlaneContactUnit, BulletDiscreteSimplePlaneField)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  runDiscretePlaneRefusedTest(checker, makeSphereField());
}

TEST(TesseractPlaneContactUnit, FCLDiscreteBVHPlaneField)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runDiscretePlaneRefusedTest(checker, makeSphereField());
}

TEST(TesseractPlaneContactUnit, BulletCastBVHStaticPlane)  // NOLINT
{
  BulletCastBVHManager checker;
  runCastStaticPlaneTest(checker);
}

TEST(TesseractPlaneContactUnit, BulletCastSimpleStaticPlane)  // NOLINT
{
  BulletCastSimpleManager checker;
  runCastStaticPlaneTest(checker);
}

TEST(TesseractPlaneContactUnit, BulletCastBVHSweptPlane)  // NOLINT
{
  BulletCastBVHManager checker;
  runCastSweptPlaneTest(checker);
}

TEST(TesseractPlaneContactUnit, BulletCastSimpleSweptPlane)  // NOLINT
{
  BulletCastSimpleManager checker;
  runCastSweptPlaneTest(checker);
}

TEST(TesseractPlaneContactUnit, InterpolateOnlySweptWitnesses)  // NOLINT
{
  BulletCastSimpleManager checker;
  addLink(checker, "plane_link", makePlane());
  addLink(checker, "probe_link", std::make_shared<tesseract::geometry::Sphere>(PROBE_RADIUS));
  checker.setCollisionObjectsTransform("plane_link", translation(0, 0, PLANE_LINK_Z));
  const auto clear = translation(0, 0, PLANE_Z + PROBE_RADIUS + APART_GAP);
  const auto hit = translation(0, 0, PLANE_Z + PROBE_RADIUS + OVERLAP_GAP);
  checker.setCollisionObjectsTransform("probe_link", clear, hit);
  ContactResultMap raw;
  checker.contactTest(raw, ContactRequest(ContactTestType::ALL));
  ASSERT_EQ(raw.count(), 1);
  const ContactResultMap::KeyType key("plane_link", "probe_link");
  const auto& witness = raw.at(key).front();
  const std::size_t plane = witness.link_ids[0] == "plane_link" ? 0 : 1;
  ASSERT_EQ(witness.cc_type[plane], ContinuousCollisionType::CCType_None);
  ASSERT_EQ(witness.cc_type[1 - plane], ContinuousCollisionType::CCType_Time1);

  // 93 casts round above one with two products. Even one product rounds below one for 49.
  for (const long count : { 2L, 49L, 93L })
  {
    auto input = raw;
    ContactResultMap result;
    result.addInterpolatedCollisionResults(input, count - 1, count - 1, {}, 1.0 / static_cast<double>(count), false);
    const auto& contact = result.at(key).front();
    EXPECT_EQ(contact.cc_type[plane], ContinuousCollisionType::CCType_None);
    EXPECT_EQ(contact.cc_time[plane], -1.0);
    EXPECT_EQ(contact.cc_type[1 - plane], ContinuousCollisionType::CCType_Time1);
    EXPECT_EQ(contact.cc_time[1 - plane], 1.0);
  }
}

TEST(TesseractPlaneContactUnit, StationaryPlaneAndRefusedBatch)  // NOLINT
{
  using namespace tesseract::common;
  BulletCastBVHManager bvh;
  BulletCastSimpleManager simple;
  for (ContinuousContactManager* manager : std::vector<ContinuousContactManager*>{ &bvh, &simple })
  {
    SCOPED_TRACE(manager->getName());
    addLink(*manager, "plane_link", makePlane());
    addLink(*manager, "probe_link", std::make_shared<tesseract::geometry::Sphere>(PROBE_RADIUS));
    manager->setActiveCollisionObjects({ "plane_link", "probe_link" });
    const auto plane = translation(0, 0, PLANE_LINK_Z);
    const auto clear = translation(0, 0, PLANE_Z + PROBE_RADIUS + APART_GAP);
    const auto hit = translation(0, 0, PLANE_Z + PROBE_RADIUS + OVERLAP_GAP);
    manager->setCollisionObjectsTransform("plane_link", plane);
    manager->setCollisionObjectsTransform("probe_link", clear, hit);
    ASSERT_FALSE(contacts(*manager, MARGIN).empty());
    manager->setCollisionObjectsTransform("probe_link", clear);
    EXPECT_TRUE(contacts(*manager, MARGIN).empty());

    // The inactive probe still owns the cast hull that will be used on reactivation.
    manager->setCollisionObjectsTransform("probe_link", clear, hit);
    ASSERT_FALSE(contacts(*manager, MARGIN).empty());
    manager->setActiveCollisionObjects({ "plane_link" });
    manager->setCollisionObjectsTransform("probe_link", clear);
    manager->setActiveCollisionObjects({ "plane_link", "probe_link" });
    EXPECT_TRUE(contacts(*manager, MARGIN).empty());

    manager->setCollisionObjectsTransform("probe_link", clear, hit);
    ASSERT_FALSE(contacts(*manager, MARGIN).empty());
    ASSERT_TRUE(manager->disableCollisionObject("probe_link"));
    manager->setCollisionObjectsTransform("probe_link", clear);
    ASSERT_TRUE(manager->enableCollisionObject("probe_link"));
    EXPECT_TRUE(contacts(*manager, MARGIN).empty());

    const std::vector<LinkId> ids{ "probe_link", "plane_link" };
    const VectorIsometry3d starts{ hit, plane };
    const VectorIsometry3d ends{ hit, clear };
    EXPECT_THROW(manager->setCollisionObjectsTransform(ids, starts, ends), std::runtime_error);
    EXPECT_TRUE(manager->getCollisionObjectsTransform("probe_link").isApprox(clear, TOL));
    EXPECT_TRUE(manager->getCollisionObjectsTransform("plane_link").isApprox(plane, TOL));

    const LinkIdTransformMap first{ { "probe_link", hit }, { "plane_link", plane } };
    const LinkIdTransformMap wrong{ { "probe_link", hit }, { "unknown", plane } };
    EXPECT_THROW(manager->setCollisionObjectsTransform(first, wrong), std::runtime_error);
    EXPECT_TRUE(manager->getCollisionObjectsTransform("probe_link").isApprox(clear, TOL));
    EXPECT_NO_THROW(manager->setCollisionObjectsTransform(first, first));
    EXPECT_FALSE(contacts(*manager, MARGIN).empty());
  }
}

TEST(TesseractPlaneContactUnit, BulletPolygonMeshRefused)  // NOLINT
{
  BulletDiscreteBVHManager discrete_bvh;
  runPolygonMeshRefusedTest(discrete_bvh);
  BulletDiscreteSimpleManager discrete_simple;
  runPolygonMeshRefusedTest(discrete_simple);
  BulletCastBVHManager cast_bvh;
  runPolygonMeshRefusedTest(cast_bvh);
  BulletCastSimpleManager cast_simple;
  runPolygonMeshRefusedTest(cast_simple);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
