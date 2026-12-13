#ifndef TESSERACT_COLLISION_COLLISION_CAST_MOVING_PAIRS_UNIT_H
#define TESSERACT_COLLISION_COLLISION_CAST_MOVING_PAIRS_UNIT_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <cmath>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/geometry/geometries.h>

namespace tesseract::collision::test_suite
{
namespace detail
{
/**
 * Two links that both move over one cast step. A pair of moving links is in contact only where the two are close at
 * the same time, so links carried rigidly together keep their gap, and links whose paths cross at different times
 * are as far apart as they get at their nearest moment.
 */

/** @brief Radius of the spheres (m) */
inline constexpr double MOVING_PAIR_RADIUS = 0.25;
/** @brief Edge length of the boxes (m) */
inline constexpr double MOVING_PAIR_BOX_SIZE = 0.2;
/** @brief Gap between two links carried rigidly together (m) */
inline constexpr double MOVING_PAIR_GAP = 0.05;
/** @brief Contact margin of the checks (m): above every expected distance, so each contact is reported */
inline constexpr double MOVING_PAIR_MARGIN = 0.5;
/** @brief Tolerance on a contact distance (m) */
inline constexpr double MOVING_PAIR_DISTANCE_TOLERANCE = 1e-4;
/** @brief Tolerance on a contact time, a fraction of the step */
inline constexpr double MOVING_PAIR_TIME_TOLERANCE = 1e-3;
/** @brief Tolerance on a contact point (m) */
inline constexpr double MOVING_PAIR_POINT_TOLERANCE = 1e-3;

/** @brief Add two links of one shape each, both active, and set the margin */
inline void addMovingPair(ContinuousContactManager& checker,
                          const CollisionShapePtr& shape_a,
                          const CollisionShapePtr& shape_b)
{
  const tesseract::common::VectorIsometry3d identity{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("link_a", 0, CollisionShapesConst{ shape_a }, identity);
  checker.addCollisionObject("link_b", 0, CollisionShapesConst{ shape_b }, identity);
  checker.setActiveCollisionObjects({ "link_a", "link_b" });
  checker.setDefaultCollisionMargin(MOVING_PAIR_MARGIN);
}

/** @brief Sweep link_a and link_b each from its start pose to its end pose */
inline void setPairSweep(ContinuousContactManager& checker,
                         const Eigen::Isometry3d& a_start,
                         const Eigen::Isometry3d& b_start,
                         const Eigen::Isometry3d& a_end,
                         const Eigen::Isometry3d& b_end)
{
  const std::vector<tesseract::common::LinkId> ids{ "link_a", "link_b" };
  const tesseract::common::VectorIsometry3d start{ a_start, b_start };
  const tesseract::common::VectorIsometry3d end{ a_end, b_end };
  checker.setCollisionObjectsTransform(ids, start, end);
}

/** @brief Run a check of every type, each of which must report one contact, and return those contacts */
inline std::vector<ContactResult> contactsOfEveryType(ContinuousContactManager& checker)
{
  std::vector<ContactResult> contacts;
  for (const auto& test_type : { ContactTestType::ALL, ContactTestType::CLOSEST, ContactTestType::FIRST })
  {
    ContactResultMap result;
    checker.contactTest(result, ContactRequest(test_type));

    ContactResultVector result_vector;
    result.flattenMoveResults(result_vector);
    EXPECT_EQ(result_vector.size(), 1U);
    if (!result_vector.empty())
      contacts.push_back(result_vector[0]);
  }
  return contacts;
}

/** @brief Index of link_a in a contact */
inline std::size_t slotOfA(const ContactResult& contact) { return (contact.link_ids[0] == "link_a") ? 0U : 1U; }

/**
 * @brief Two links carried rigidly together by one motion keep their gap at every time
 * @param checker The continuous contact manager
 * @param shape The shape of both links
 * @param offset_b Pose of link_b relative to link_a, fixed over the motion
 * @param start Pose of link_a at the start of the step
 * @param end Pose of link_a at the end of the step
 */
inline void runCoMoving(ContinuousContactManager& checker,
                        const CollisionShapePtr& shape,
                        const Eigen::Isometry3d& offset_b,
                        const Eigen::Isometry3d& start,
                        const Eigen::Isometry3d& end)
{
  addMovingPair(checker, shape, shape);
  setPairSweep(checker, start, start * offset_b, end, end * offset_b);

  for (const ContactResult& contact : contactsOfEveryType(checker))
  {
    EXPECT_NEAR(contact.distance, MOVING_PAIR_GAP, MOVING_PAIR_DISTANCE_TOLERANCE) << "links carried rigidly together "
                                                                                      "must not read as penetrating";
    EXPECT_NEAR(contact.cc_time[0], contact.cc_time[1], MOVING_PAIR_TIME_TOLERANCE) << "one time for both links";
  }
}
}  // namespace detail

/**
 * @brief Two spheres carried together along a translation much longer than the gap between them
 * @param checker The continuous contact manager
 */
inline void runTestCoMovingTranslation(ContinuousContactManager& checker)
{
  Eigen::Isometry3d offset_b{ Eigen::Isometry3d::Identity() };
  offset_b.translation() = Eigen::Vector3d(2 * detail::MOVING_PAIR_RADIUS + detail::MOVING_PAIR_GAP, 0, 0);
  Eigen::Isometry3d end{ Eigen::Isometry3d::Identity() };
  end.translation() = Eigen::Vector3d(1.0, 0, 0);
  detail::runCoMoving(checker,
                      std::make_shared<tesseract::geometry::Sphere>(detail::MOVING_PAIR_RADIUS),
                      offset_b,
                      Eigen::Isometry3d::Identity(),
                      end);
}

/**
 * @brief Two boxes carried together by a turn about an axis away from both, as by a mobile base
 * @param checker The continuous contact manager
 */
inline void runTestCoMovingRotation(ContinuousContactManager& checker)
{
  Eigen::Isometry3d offset_b{ Eigen::Isometry3d::Identity() };
  offset_b.translation() = Eigen::Vector3d(detail::MOVING_PAIR_BOX_SIZE + detail::MOVING_PAIR_GAP, 0, 0);
  Eigen::Isometry3d start{ Eigen::Isometry3d::Identity() };
  start.translation() = Eigen::Vector3d(1.0, 0, 0);
  const Eigen::Isometry3d end = Eigen::AngleAxisd(M_PI / 3, Eigen::Vector3d::UnitZ()) * start;
  detail::runCoMoving(checker,
                      std::make_shared<tesseract::geometry::Box>(
                          detail::MOVING_PAIR_BOX_SIZE, detail::MOVING_PAIR_BOX_SIZE, detail::MOVING_PAIR_BOX_SIZE),
                      offset_b,
                      start,
                      end);
}

/**
 * @brief Two spheres whose paths cross, at different times: they are nearest a quarter into the step
 * @details link_a moves from (-1, 0, 0) to (1, 0, 0) and link_b from the origin to (0, 2, 0). The centres are
 * (2t - 1, -2t, 0) apart at time t, nearest at t = 1/4, sqrt(1/2) apart.
 * @param checker The continuous contact manager
 */
inline void runTestCrossingAtDifferentTimes(ContinuousContactManager& checker)
{
  auto sphere = std::make_shared<tesseract::geometry::Sphere>(detail::MOVING_PAIR_RADIUS);
  detail::addMovingPair(checker, sphere, sphere);

  const Eigen::Isometry3d a_start(Eigen::Translation3d(-1, 0, 0));
  const Eigen::Isometry3d a_end(Eigen::Translation3d(1, 0, 0));
  const Eigen::Isometry3d b_start(Eigen::Translation3d(0, 0, 0));
  const Eigen::Isometry3d b_end(Eigen::Translation3d(0, 2, 0));
  detail::setPairSweep(checker, a_start, b_start, a_end, b_end);

  const double time = 0.25;
  const double distance = std::sqrt(0.5) - 2 * detail::MOVING_PAIR_RADIUS;
  for (const ContactResult& contact : detail::contactsOfEveryType(checker))
  {
    EXPECT_NEAR(contact.distance, distance, detail::MOVING_PAIR_DISTANCE_TOLERANCE) << "paths that cross at different "
                                                                                       "times are not a contact";
    EXPECT_NEAR(contact.cc_time[0], time, detail::MOVING_PAIR_TIME_TOLERANCE);
    EXPECT_NEAR(contact.cc_time[1], time, detail::MOVING_PAIR_TIME_TOLERANCE);
    EXPECT_EQ(contact.cc_type[0], ContinuousCollisionType::CCType_Between);
    EXPECT_EQ(contact.cc_type[1], ContinuousCollisionType::CCType_Between);
  }
}

/**
 * @brief Two spheres that pass each other half way through the step, close enough to overlap
 * @details link_a moves from (-1, 0, 0) to (1, 0, 0) and link_b from (1, 0.3, 0) to (-1, 0.3, 0). At t = 1/2 both
 * centres are on the y axis, 0.3 apart, so the spheres overlap by 0.2.
 * @param checker The continuous contact manager
 */
inline void runTestApproaching(ContinuousContactManager& checker)
{
  auto sphere = std::make_shared<tesseract::geometry::Sphere>(detail::MOVING_PAIR_RADIUS);
  detail::addMovingPair(checker, sphere, sphere);

  const double offset = 0.3;
  const Eigen::Isometry3d a_start(Eigen::Translation3d(-1, 0, 0));
  const Eigen::Isometry3d a_end(Eigen::Translation3d(1, 0, 0));
  const Eigen::Isometry3d b_start(Eigen::Translation3d(1, offset, 0));
  const Eigen::Isometry3d b_end(Eigen::Translation3d(-1, offset, 0));
  detail::setPairSweep(checker, a_start, b_start, a_end, b_end);

  for (const ContactResult& contact : detail::contactsOfEveryType(checker))
  {
    const std::size_t a = detail::slotOfA(contact);
    const std::size_t b = 1U - a;
    // The normal points from the first link of the contact to the second
    const double sign = (a == 0U) ? 1.0 : -1.0;

    EXPECT_NEAR(contact.distance, offset - 2 * detail::MOVING_PAIR_RADIUS, detail::MOVING_PAIR_DISTANCE_TOLERANCE);
    EXPECT_NEAR(contact.cc_time[a], 0.5, detail::MOVING_PAIR_TIME_TOLERANCE);
    EXPECT_NEAR(contact.cc_time[b], 0.5, detail::MOVING_PAIR_TIME_TOLERANCE);
    EXPECT_EQ(contact.cc_type[a], ContinuousCollisionType::CCType_Between);
    EXPECT_EQ(contact.cc_type[b], ContinuousCollisionType::CCType_Between);

    // Where the two spheres are at that time
    EXPECT_LT((contact.nearest_points[a] - Eigen::Vector3d(0, detail::MOVING_PAIR_RADIUS, 0)).norm(),
              detail::MOVING_PAIR_POINT_TOLERANCE);
    EXPECT_LT((contact.nearest_points[b] - Eigen::Vector3d(0, offset - detail::MOVING_PAIR_RADIUS, 0)).norm(),
              detail::MOVING_PAIR_POINT_TOLERANCE);
    EXPECT_LT((contact.nearest_points_local[a] - Eigen::Vector3d(0, detail::MOVING_PAIR_RADIUS, 0)).norm(),
              detail::MOVING_PAIR_POINT_TOLERANCE);
    EXPECT_LT((contact.nearest_points_local[b] - Eigen::Vector3d(0, -detail::MOVING_PAIR_RADIUS, 0)).norm(),
              detail::MOVING_PAIR_POINT_TOLERANCE);
    EXPECT_LT((contact.normal - sign * Eigen::Vector3d::UnitY()).norm(), detail::MOVING_PAIR_POINT_TOLERANCE);

    EXPECT_TRUE(contact.transform[a].isApprox(a_start));
    EXPECT_TRUE(contact.transform[b].isApprox(b_start));
    EXPECT_TRUE(contact.cc_transform[a].isApprox(a_end));
    EXPECT_TRUE(contact.cc_transform[b].isApprox(b_end));
  }
}
}  // namespace tesseract::collision::test_suite

#endif  // TESSERACT_COLLISION_COLLISION_CAST_MOVING_PAIRS_UNIT_H
