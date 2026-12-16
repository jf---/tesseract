#ifndef TESSERACT_COLLISION_COLLISION_DEEP_PENETRATION_UNIT_HPP
#define TESSERACT_COLLISION_COLLISION_DEEP_PENETRATION_UNIT_HPP

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/convex_hull_utils.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/common.h>
#include <tesseract/geometry/geometries.h>

/**
 * Convex shapes deep inside a box. The minimum translational distance is along z in every case: the shape spans
 * z in [-0.1, 0.1] inside an obstacle cube spanning z in [-0.25, 0.25], so the penetration is 0.25 + 0.1 = 0.35 and
 * the next best axis needs at least 0.45. These are polyhedra with parallel faces, on which Bullet 3.25's EPA
 * (btGjkEpa2.cpp) aborts its expansion and reports a face of the unfinished polytope (0.246 to 0.304 with a tilted
 * normal). The Bullet cases pass on a Bullet with that expansion fixed.
 */
namespace tesseract::collision::test_suite
{
namespace detail
{
/** @brief The penetration depth every case must report (m): obstacle half height 0.25 + shape half height 0.1 */
constexpr double DEEP_PENETRATION_DEPTH = 0.35;
/** @brief Tolerance on depth and normal: EPA converges to 1e-12 in double precision; 1e-6 leaves room for rounding */
constexpr double DEEP_PENETRATION_TOLERANCE = 1e-6;
/** @brief The obstacle is a cube of this side (m) */
constexpr double OBSTACLE_SIDE = 0.5;

/** @brief The swept volume of a 0.2 m cube moving from (1, 0, 0) to (0, 1, 0), as a convex mesh */
inline CollisionShapePtr createSweptCubeHull()
{
  const double half = 0.1;
  tesseract::common::VectorVector3d points;
  for (const Eigen::Vector3d& center : { Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(0, 1, 0) })
    for (double sx : { -half, half })
      for (double sy : { -half, half })
        for (double sz : { -half, half })
          points.emplace_back(center + Eigen::Vector3d(sx, sy, sz));

  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  auto faces = std::make_shared<Eigen::VectorXi>();
  const int num_faces = createConvexHull(*vertices, *faces, points);
  EXPECT_GT(num_faces, 0);
  return std::make_shared<tesseract::geometry::ConvexMesh>(vertices, faces);
}

template <typename ManagerType>
inline void addObstacle(ManagerType& checker, const Eigen::Isometry3d& pose)
{
  CollisionShapesConst shapes{ std::make_shared<tesseract::geometry::Box>(
      OBSTACLE_SIDE, OBSTACLE_SIDE, OBSTACLE_SIDE) };
  tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("obstacle_link", 0, shapes, poses, false);
  checker.enableCollisionObject("obstacle_link");
  checker.setCollisionObjectsTransform("obstacle_link", pose);
}

inline void checkDeepContact(ContactResultMap& result)
{
  ContactResultVector result_vector;
  result.flattenMoveResults(result_vector);

  ASSERT_EQ(result_vector.size(), 1);
  const ContactResult& contact = result_vector.front();
  EXPECT_NEAR(contact.distance, -DEEP_PENETRATION_DEPTH, DEEP_PENETRATION_TOLERANCE);
  EXPECT_NEAR(std::abs(contact.normal.z()), 1.0, DEEP_PENETRATION_TOLERANCE);
  EXPECT_NEAR((contact.nearest_points[0] - contact.nearest_points[1]).norm(),
              DEEP_PENETRATION_DEPTH,
              DEEP_PENETRATION_TOLERANCE);
}

inline void runDeepPenetrationTest(DiscreteContactManager& checker,
                                   const CollisionShapePtr& shape,
                                   const Eigen::Isometry3d& shape_pose,
                                   const Eigen::Isometry3d& obstacle_pose)
{
  addObstacle(checker, obstacle_pose);

  CollisionShapesConst shapes{ shape };
  tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("shape_link", 0, shapes, poses);
  checker.setCollisionObjectsTransform("shape_link", shape_pose);

  checker.setActiveCollisionObjects({ "shape_link", "obstacle_link" });
  checker.setCollisionMarginData(CollisionMarginData(0.05));

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  checkDeepContact(result);
}
}  // namespace detail

/** @brief A 0.6 x 0.6 x 0.2 box centred in the obstacle cube */
inline void runTestFlatBox(DiscreteContactManager& checker)
{
  detail::runDeepPenetrationTest(checker,
                                 std::make_shared<tesseract::geometry::Box>(0.6, 0.6, 0.2),
                                 Eigen::Isometry3d::Identity(),
                                 Eigen::Isometry3d::Identity());
}

/** @brief The swept hull of a cube, as a static convex mesh, with the obstacle at (0.5, 0.5, 0) */
inline void runTestSweptHull(DiscreteContactManager& checker)
{
  detail::runDeepPenetrationTest(checker,
                                 detail::createSweptCubeHull(),
                                 Eigen::Isometry3d::Identity(),
                                 Eigen::Isometry3d(Eigen::Translation3d(0.5, 0.5, 0)));
}

/** @brief The same swept volume as a cast: a 0.2 m cube translating from (1, 0, 0) to (0, 1, 0) */
inline void runTestSweptCube(ContinuousContactManager& checker)
{
  detail::addObstacle(checker, Eigen::Isometry3d(Eigen::Translation3d(0.5, 0.5, 0)));

  CollisionShapesConst shapes{ std::make_shared<tesseract::geometry::Box>(0.2, 0.2, 0.2) };
  tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("shape_link", 0, shapes, poses);
  checker.setActiveCollisionObjects({ "shape_link" });
  checker.setCollisionMarginData(CollisionMarginData(0.05));
  checker.setCollisionObjectsTransform(
      "shape_link", Eigen::Isometry3d(Eigen::Translation3d(1, 0, 0)), Eigen::Isometry3d(Eigen::Translation3d(0, 1, 0)));

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  detail::checkDeepContact(result);
}

/**
 * @brief Two 1 m cubes, axis aligned, the second at x = 0.5: faces overlap by 0.5 m along x
 *
 * The minimum translational distance is 0.5 along x (1 m along y and z). Bullet 3.25's EPA reports 0.5 / sqrt(3) with
 * a diagonal normal here, a face of the unfinished polytope.
 */
inline void runTestFaceAlignedBoxes(DiscreteContactManager& checker)
{
  const double edge = 1.0;
  const double offset = 0.5;
  const double depth = edge - offset;

  for (const char* link : { "a", "b" })
  {
    CollisionShapesConst shapes{ std::make_shared<tesseract::geometry::Box>(edge, edge, edge) };
    tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
    checker.addCollisionObject(link, 0, shapes, poses);
  }
  checker.setActiveCollisionObjects({ "a", "b" });
  checker.setCollisionObjectsTransform("a", Eigen::Isometry3d::Identity());
  checker.setCollisionObjectsTransform("b", Eigen::Isometry3d(Eigen::Translation3d(offset, 0, 0)));

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  ContactResultVector result_vector;
  result.flattenMoveResults(result_vector);

  // FCL's box-box reports the face contact as a manifold of several points, each at the full depth.
  ASSERT_FALSE(result_vector.empty());
  for (const ContactResult& contact : result_vector)
  {
    EXPECT_NEAR(contact.distance, -depth, detail::DEEP_PENETRATION_TOLERANCE);
    EXPECT_NEAR(std::abs(contact.normal.x()), 1.0, detail::DEEP_PENETRATION_TOLERANCE);
  }
}
}  // namespace tesseract::collision::test_suite

#endif  // TESSERACT_COLLISION_COLLISION_DEEP_PENETRATION_UNIT_HPP
