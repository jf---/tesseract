#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <map>
#include <random>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/common.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>
#include <tesseract/geometry/geometries.h>

using namespace tesseract::collision;

namespace
{
// FCL's broad phase hands a pair over in an order that depends on its tree, so on the states checked before, and GJK
// and EPA answer (a, b) and (b, a) differently in the last digits. One state must have one answer: the manager walks the
// same states forwards and backwards, and every contact has to be the same to the last bit.

constexpr int NUM_LINKS = 8;
constexpr int NUM_STATES = 200;
constexpr unsigned SEED = 1;
constexpr double WORKSPACE = 1.0;  // [m] Half edge of the cube the links move in.

using State = tesseract::common::LinkIdTransformMap;
using Answer = std::map<tesseract::common::LinkIdPair, ContactResult>;

std::vector<tesseract::common::LinkId> linkIds()
{
  std::vector<tesseract::common::LinkId> ids;
  for (int i = 0; i < NUM_LINKS; ++i)
    ids.emplace_back("link_" + std::to_string(i));
  return ids;
}

void addLinks(tesseract::collision::FCLDiscreteBVHManager& checker)
{
  const auto ids = linkIds();
  for (std::size_t i = 0; i < ids.size(); ++i)
  {
    CollisionShapePtr shape;
    if (i % 2 == 0)
      shape = std::make_shared<tesseract::geometry::Cylinder>(0.15, 0.4);
    else
      shape = std::make_shared<tesseract::geometry::Box>(0.2, 0.3, 0.4);
    ASSERT_TRUE(checker.addCollisionObject(ids[i], 0, { shape }, { Eigen::Isometry3d::Identity() }));
  }
}

std::vector<State> randomStates()
{
  std::mt19937 rng(SEED);
  std::uniform_real_distribution<double> position(-WORKSPACE, WORKSPACE);
  std::normal_distribution<double> quaternion;
  std::vector<State> states(NUM_STATES);
  for (State& state : states)
  {
    for (const auto& id : linkIds())
    {
      Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
      for (int axis = 0; axis < 3; ++axis)
        pose.translation()[axis] = position(rng);
      Eigen::Vector4d coeffs;
      for (int k = 0; k < 4; ++k)
        coeffs[k] = quaternion(rng);
      pose.linear() = Eigen::Quaterniond(coeffs).normalized().toRotationMatrix();
      state[id] = pose;
    }
  }
  return states;
}

Answer check(tesseract::collision::FCLDiscreteBVHManager& checker, const State& state)
{
  checker.setCollisionObjectsTransform(state);
  ContactResultMap contacts;
  checker.contactTest(contacts, ContactRequest(ContactTestType::CLOSEST));
  Answer answer;
  for (const auto& [pair, results] : contacts)
  {
    if (!results.empty())
      answer.emplace(pair, results.front());
  }
  return answer;
}

// Walks the states in both directions at `margin` and returns how many contacts it compared.
std::size_t expectSameAnswers(double margin)
{
  tesseract::collision::FCLDiscreteBVHManager checker;
  addLinks(checker);
  checker.setActiveCollisionObjects(linkIds());
  checker.setDefaultCollisionMargin(margin);

  const std::vector<State> states = randomStates();
  std::vector<Answer> forwards;
  for (const State& state : states)
    forwards.push_back(check(checker, state));

  std::size_t compared = 0;
  for (std::size_t i = states.size(); i-- > 0;)
  {
    const Answer backwards = check(checker, states[i]);
    EXPECT_EQ(backwards.size(), forwards[i].size()) << "state " << i;
    for (const auto& [pair, contact] : backwards)
    {
      const auto it = forwards[i].find(pair);
      if (it == forwards[i].end())
      {
        ADD_FAILURE() << "state " << i << ": " << pair.first().name() << ", " << pair.second().name();
        continue;
      }
      const ContactResult& other = it->second;
      ++compared;
      EXPECT_EQ(contact.link_ids[0], pair.first());
      EXPECT_EQ(contact.link_ids[1], pair.second());
      EXPECT_EQ(contact.link_ids[0], other.link_ids[0]);
      EXPECT_EQ(contact.distance, other.distance);
      EXPECT_EQ(contact.normal, other.normal);
      EXPECT_EQ(contact.nearest_points[0], other.nearest_points[0]);
      EXPECT_EQ(contact.nearest_points[1], other.nearest_points[1]);
    }
  }
  return compared;
}
}  // namespace

TEST(TesseractCollisionUnit, FCLDistanceDoesNotDependOnEarlierStatesUnit)  // NOLINT
{
  EXPECT_GT(expectSameAnswers(0.5), 0U);
}

TEST(TesseractCollisionUnit, FCLCollisionDoesNotDependOnEarlierStatesUnit)  // NOLINT
{
  EXPECT_GT(expectSameAnswers(0.0), 0U);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
