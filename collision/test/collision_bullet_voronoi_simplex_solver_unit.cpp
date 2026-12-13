#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <cmath>

#include <tesseract/collision/bullet/tesseract_voronoi_simplex_solver.h>

using namespace tesseract::collision::bullet_internal;

/**
 * Triangle from the GJK run of issue #1397. The origin projects exactly onto edge BC, so the edge-BC Voronoi value va
 * is zero in exact arithmetic but rounds to +1.8e-21. The face region is then selected, and its barycentric coordinates
 * must still be non-negative so that closest() succeeds.
 */
TEST(TesseractCollisionUnit, BulletVoronoiSimplexSolverTriangleEdgeTieUnit)  // NOLINT
{
  const btVector3 a(0.035500000000000004, -0.063, 0.04500000000000022);
  const btVector3 b(-0.0045000000000000005, -0.0029999999999999992, -0.10499999999999977);
  const btVector3 c(-0.0045000000000000005, -0.0029999999999999992, 0.10500000000000022);
  const btVector3 zero(0, 0, 0);

  TesseractVoronoiSimplexSolver solver;
  solver.reset();
  solver.addVertex(a, a, zero);
  solver.addVertex(b, b, zero);
  solver.addVertex(c, c, zero);

  btVector3 v;
  EXPECT_TRUE(solver.closest(v));
  EXPECT_NEAR(v.x(), -0.0045, 1e-12);
  EXPECT_NEAR(v.y(), -0.003, 1e-12);
  EXPECT_NEAR(v.z(), 0.0, 1e-12);
  EXPECT_NEAR(v.length(), std::sqrt((0.0045 * 0.0045) + (0.003 * 0.003)), 1e-12);
  for (int i = 0; i < 3; ++i)
  {
    EXPECT_GE(solver.m_cachedBC.m_barycentricCoords[i], 0.0);
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
