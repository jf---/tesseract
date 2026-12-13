/*
Bullet Continuous Collision Detection and Physics Library
Copyright (c) 2003-2006 Erwin Coumans  https://bulletphysics.org

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If
you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not
required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original
software.
3. This notice may not be removed or altered from any source distribution.
*/
#ifndef TESSERACT_COLLISION_TESSERACT_VORONOI_SIMPLEX_SOLVER_H
#define TESSERACT_COLLISION_TESSERACT_VORONOI_SIMPLEX_SOLVER_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <BulletCollision/NarrowPhaseCollision/btVoronoiSimplexSolver.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

namespace tesseract::collision::bullet_internal
{
/**
 * @brief Altered copy of Bullet's btVoronoiSimplexSolver (Bullet 3.25), used by TesseractGjkPairDetector
 *
 * It closes the GJK simplex to the origin for 1-4 points, as in Bullet. The only change is in closestPtPointTriangle:
 * the face-region barycentric coordinates are computed from the same Voronoi-region quantities (va, vb, vc) that
 * select the region, as in Ericson, Real-Time Collision Detection, section 5.1.5. Bullet computes u = 1 - v - w,
 * which can round below zero when the closest point lies on an edge; closest() then reports an invalid simplex and
 * GJK stops with a stale, too large distance (issue #1397). The btUsageBitfield and btSubSimplexClosestResult types
 * and the VORONOI_* constants are reused from Bullet.
 */
ATTRIBUTE_ALIGNED16(class) TesseractVoronoiSimplexSolver
{
public:
  BT_DECLARE_ALIGNED_ALLOCATOR();

  int m_numVertices{ 0 };

  btVector3 m_simplexVectorW[VORONOI_SIMPLEX_MAX_VERTS];  // NOLINT(*-avoid-c-arrays)
  btVector3 m_simplexPointsP[VORONOI_SIMPLEX_MAX_VERTS];  // NOLINT(*-avoid-c-arrays)
  btVector3 m_simplexPointsQ[VORONOI_SIMPLEX_MAX_VERTS];  // NOLINT(*-avoid-c-arrays)

  btVector3 m_cachedP1;
  btVector3 m_cachedP2;
  btVector3 m_cachedV;
  btVector3 m_lastW;

  btScalar m_equalVertexThreshold{ VORONOI_DEFAULT_EQUAL_VERTEX_THRESHOLD };
  bool m_cachedValidClosest{ false };

  btSubSimplexClosestResult m_cachedBC;

  bool m_needsUpdate{ true };

  void removeVertex(int index);
  void reduceVertices(const btUsageBitfield& usedVerts);
  bool updateClosestVectorAndPoints();

  static bool closestPtPointTetrahedron(const btVector3& p,
                                        const btVector3& a,
                                        const btVector3& b,
                                        const btVector3& c,
                                        const btVector3& d,
                                        btSubSimplexClosestResult& finalResult);
  static int pointOutsideOfPlane(
      const btVector3& p, const btVector3& a, const btVector3& b, const btVector3& c, const btVector3& d);
  static bool closestPtPointTriangle(const btVector3& p,
                                     const btVector3& a,
                                     const btVector3& b,
                                     const btVector3& c,
                                     btSubSimplexClosestResult& result);

  void reset();

  void addVertex(const btVector3& w, const btVector3& p, const btVector3& q);

  void setEqualVertexThreshold(btScalar threshold) { m_equalVertexThreshold = threshold; }

  btScalar getEqualVertexThreshold() const { return m_equalVertexThreshold; }

  bool closest(btVector3 & v);

  btScalar maxVertex() const;

  bool fullSimplex() const { return (m_numVertices == 4); }

  int getSimplex(btVector3 * pBuf, btVector3 * qBuf, btVector3 * yBuf) const;

  bool inSimplex(const btVector3& w) const;

  void backup_closest(btVector3 & v) const;  // NOLINT(readability-identifier-naming)

  bool emptySimplex() const;

  void compute_points(btVector3 & p1, btVector3 & p2);  // NOLINT(readability-identifier-naming)

  int numVertices() const { return m_numVertices; }
};
}  // namespace tesseract::collision::bullet_internal

#endif  // TESSERACT_COLLISION_TESSERACT_VORONOI_SIMPLEX_SOLVER_H
