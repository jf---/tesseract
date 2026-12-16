/**
 * @file fcl_octree_contacts.cpp
 * @brief The contacts within the margin of a pair of FCL collision objects of which one is an octree.
 *
 * @copyright Copyright (c) 2026, Tesseract Robotics
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 */
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <fcl/geometry/bvh/BVH_model-inl.h>
#include <fcl/geometry/octree/octree-inl.h>
#include <fcl/geometry/shape/box-inl.h>
#include <fcl/geometry/shape/convex-inl.h>
#include <fcl/geometry/shape/plane-inl.h>
#include <fcl/narrowphase/detail/gjk_solver_libccd-inl.h>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/fcl/fcl_octree_contacts.h>
#include <tesseract/collision/fcl/fcl_utils.h>
#include <tesseract/collision/plane_contact.h>

namespace tesseract::collision::fcl_internal
{
namespace
{
/**
 * @brief The part of a collision object a contact against an octree is reported for: one occupied leaf of an octree,
 * one triangle of a mesh, or the whole geometry otherwise. Bullet reports a contact per such pair.
 */
struct OctreePairPiece
{
  /** @brief The piece's shape, null for a triangle */
  const fcl::CollisionGeometryd* geometry{ nullptr };
  /** @brief A mesh triangle's vertices, in the frame of transform */
  std::optional<std::array<Eigen::Vector3d, 3>> triangle;
  Eigen::Isometry3d transform;
  fcl::AABBd aabb;
  int subshape_id{ -1 };
};

/**
 * @brief The signed distance libccd's EPA returns when it fails (FCL's ccdGJKSignedDist,
 * fcl/narrowphase/detail/convexity_based_algorithm/gjk_libccd-inl.h), without witness points.
 */
constexpr double LIBCCD_EPA_FAILED = -1.0;

/** @brief How two pieces sit: their distance if apart, else minus their penetration depth */
struct OctreePairPieceContact
{
  double distance{ 0 };
  std::array<Eigen::Vector3d, 2> nearest_points;
  /** @brief From the first piece to the second */
  Eigen::Vector3d normal;
};

/**
 * @brief The unit normal, pointing from the box to the polytope, of the plane that best separates a box from a convex
 * polytope: the separating axis test over the box's faces, the polytope's faces and the cross products of their edges.
 *
 * For a touching pair the best separation is zero, and this is the normal of the plane both touch. Face axes are tried
 * first and only a strictly larger separation replaces one, so a face contact gets the face's normal.
 * @param vertices The polytope's vertices, in the world frame
 * @param face_normals The polytope's face normals (any length), in the world frame
 * @param edges The polytope's edge directions (any length), in the world frame
 */
Eigen::Vector3d separatingNormal(const fcl::Boxd& box,
                                 const Eigen::Isometry3d& box_tf,
                                 const std::vector<Eigen::Vector3d>& vertices,
                                 const std::vector<Eigen::Vector3d>& face_normals,
                                 const std::vector<Eigen::Vector3d>& edges)
{
  const Eigen::Matrix3d& box_axes = box_tf.linear();
  const Eigen::Vector3d half = 0.5 * box.side;
  std::vector<Eigen::Vector3d> candidates = face_normals;
  for (Eigen::Index i = 0; i < 3; ++i)
    candidates.emplace_back(box_axes.col(i));
  for (Eigen::Index i = 0; i < 3; ++i)
    for (const Eigen::Vector3d& edge : edges)
      candidates.emplace_back(box_axes.col(i).cross(edge));

  double best_separation = -std::numeric_limits<double>::infinity();
  Eigen::Vector3d normal = Eigen::Vector3d::Zero();
  for (const Eigen::Vector3d& candidate : candidates)
  {
    // A parallel pair of edges has no cross product; every other axis, however short, is a valid one
    const double length = candidate.norm();
    if (length == 0)
      continue;
    const Eigen::Vector3d axis = candidate / length;
    const double center = box_tf.translation().dot(axis);
    const double radius = (box_axes.transpose() * axis).cwiseAbs().dot(half);
    double low = std::numeric_limits<double>::infinity();
    double high = -std::numeric_limits<double>::infinity();
    for (const Eigen::Vector3d& vertex : vertices)
    {
      low = std::min(low, vertex.dot(axis));
      high = std::max(high, vertex.dot(axis));
    }
    if (low - (center + radius) > best_separation)
    {
      best_separation = low - (center + radius);
      normal = axis;
    }
    if ((center - radius) - high > best_separation)
    {
      best_separation = (center - radius) - high;
      normal = -axis;
    }
  }
  return normal;
}

/**
 * @brief The centroid of the part of a triangle inside a closed box, found by clipping the triangle against the box's
 * six faces (Sutherland-Hodgman), or nothing if no part of it is inside.
 * @param vertices The triangle's vertices, in the world frame
 */
std::optional<Eigen::Vector3d> boxTriangleOverlapCentroid(const fcl::Boxd& box,
                                                          const Eigen::Isometry3d& box_tf,
                                                          const std::vector<Eigen::Vector3d>& vertices)
{
  const Eigen::Vector3d half = 0.5 * box.side;
  const Eigen::Isometry3d box_tf_inv = box_tf.inverse();
  std::vector<Eigen::Vector3d> polygon;
  for (const Eigen::Vector3d& vertex : vertices)
    polygon.emplace_back(box_tf_inv * vertex);

  for (Eigen::Index axis = 0; axis < 3; ++axis)
  {
    for (const double side : { -1.0, 1.0 })
    {
      // Keep side * x[axis] <= half[axis]
      std::vector<Eigen::Vector3d> clipped;
      for (std::size_t i = 0; i < polygon.size(); ++i)
      {
        const Eigen::Vector3d& current = polygon[i];
        const Eigen::Vector3d& next = polygon[(i + 1) % polygon.size()];
        const double current_out = (side * current[axis]) - half[axis];
        const double next_out = (side * next[axis]) - half[axis];
        if (current_out <= 0)
          clipped.push_back(current);
        if ((current_out < 0 && next_out > 0) || (current_out > 0 && next_out < 0))
          clipped.emplace_back(current + ((current_out / (current_out - next_out)) * (next - current)));
      }
      if (clipped.empty())
        return std::nullopt;
      polygon = std::move(clipped);
    }
  }

  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const Eigen::Vector3d& point : polygon)
    centroid += point;
  return box_tf * (centroid / static_cast<double>(polygon.size()));
}

/**
 * @brief The contact of an octree leaf @p box with a mesh triangle @p triangle, by the queries FCL's own octree-mesh
 * traversal makes (fcl::distance has no entry for a triangle shape).
 */
OctreePairPieceContact boxTriangleContact(const OctreePairPiece& box, const OctreePairPiece& triangle)
{
  if (box.geometry == nullptr || box.geometry->getNodeType() != fcl::GEOM_BOX)
    throw std::logic_error("FCL octree contact: a mesh triangle can only be paired with an octree leaf box");

  const auto& shape = static_cast<const fcl::Boxd&>(*box.geometry);
  const auto& [a, b, c] = *triangle.triangle;
  const std::vector<Eigen::Vector3d> vertices{ triangle.transform * a, triangle.transform * b, triangle.transform * c };
  const fcl::detail::GJKSolver_libccd<double> solver;
  OctreePairPieceContact contact;

  // Apart: GJK's distance and witness points. It reports a touching pair as intersecting.
  const bool apart = solver.shapeTriangleDistance(shape,
                                                  box.transform,
                                                  a,
                                                  b,
                                                  c,
                                                  triangle.transform,
                                                  &contact.distance,
                                                  &contact.nearest_points[0],
                                                  &contact.nearest_points[1]) &&
                     contact.distance > 0;
  if (apart)
  {
    contact.normal = (contact.nearest_points[1] - contact.nearest_points[0]).normalized();
  }
  else
  {
    // Penetrating: MPR's depth, point and normal. It reports a touching pair with a zero normal, or as apart.
    double depth{ 0 };
    Eigen::Vector3d point;
    const bool intersect = solver.shapeTriangleIntersect(
        shape, box.transform, a, b, c, triangle.transform, &point, &depth, &contact.normal);
    if (intersect && contact.normal.squaredNorm() > 0)
    {
      contact.distance = -depth;
      contact.nearest_points = { point, point };
      return contact;
    }

    // Touching: GJK finds a common point and MPR no depth. The contact sits on the part of the triangle in the
    // (closed) leaf, at its centroid where MPR gives no point.
    contact.distance = 0;
    if (!intersect)
    {
      const std::optional<Eigen::Vector3d> centroid = boxTriangleOverlapCentroid(shape, box.transform, vertices);
      if (!centroid)
        throw std::runtime_error("FCL octree contact: GJK finds an octree leaf touching a triangle, but no part of "
                                 "the triangle lies in the leaf");
      point = *centroid;
    }
    contact.nearest_points = { point, point };
    contact.normal = Eigen::Vector3d::Zero();
  }

  // A touching pair's witness points coincide (or nearly: GJK can report a 1e-17 distance), giving no normal
  if (contact.normal.squaredNorm() == 0)
  {
    const std::vector<Eigen::Vector3d> edges{ vertices[1] - vertices[0],
                                              vertices[2] - vertices[1],
                                              vertices[0] - vertices[2] };
    contact.normal = separatingNormal(shape, box.transform, vertices, { edges[0].cross(edges[1]) }, edges);
  }
  return contact;
}

/**
 * @brief The normal, from the leaf @p box to @p other, of a touching pair whose witness points coincide: the
 * separating axis of a box or a convex mesh, else the leaf's own face normal at @p point.
 */
Eigen::Vector3d touchingNormal(const OctreePairPiece& box, const OctreePairPiece& other, const Eigen::Vector3d& point)
{
  const auto& shape = static_cast<const fcl::Boxd&>(*box.geometry);
  if (other.geometry->getNodeType() == fcl::GEOM_BOX)
  {
    const Eigen::Matrix3d& other_axes = other.transform.linear();
    const Eigen::Vector3d half = 0.5 * static_cast<const fcl::Boxd&>(*other.geometry).side;
    std::vector<Eigen::Vector3d> vertices;
    for (int corner = 0; corner < 8; ++corner)
    {
      const Eigen::Vector3d sign((corner & 1) ? 1.0 : -1.0, (corner & 2) ? 1.0 : -1.0, (corner & 4) ? 1.0 : -1.0);
      vertices.emplace_back(other.transform * sign.cwiseProduct(half));
    }
    const std::vector<Eigen::Vector3d> axes{ other_axes.col(0), other_axes.col(1), other_axes.col(2) };
    return separatingNormal(shape, box.transform, vertices, axes, axes);
  }

  if (other.geometry->getNodeType() == fcl::GEOM_CONVEX)
  {
    const auto& convex = static_cast<const fcl::Convexd&>(*other.geometry);
    std::vector<Eigen::Vector3d> vertices;
    for (const Eigen::Vector3d& vertex : convex.getVertices())
      vertices.emplace_back(other.transform * vertex);
    std::vector<Eigen::Vector3d> face_normals;
    std::vector<Eigen::Vector3d> edges;
    const std::vector<int>& faces = convex.getFaces();
    for (std::size_t f = 0; f < faces.size(); f += static_cast<std::size_t>(faces[f]) + 1)
    {
      const auto count = static_cast<std::size_t>(faces[f]);
      for (std::size_t k = 0; k < count; ++k)
        edges.emplace_back(vertices[static_cast<std::size_t>(faces[f + 1 + ((k + 1) % count)])] -
                           vertices[static_cast<std::size_t>(faces[f + 1 + k])]);
      face_normals.emplace_back(edges[edges.size() - count].cross(edges[edges.size() - count + 1]));
    }
    return separatingNormal(shape, box.transform, vertices, face_normals, edges);
  }

  // A curved shape touches a leaf on one of its faces (anywhere else is a single point of the leaf's edges)
  const Eigen::Vector3d local = box.transform.linear().transpose() * (point - box.transform.translation());
  Eigen::Index face{ 0 };
  local.cwiseQuotient(0.5 * shape.side).cwiseAbs().maxCoeff(&face);
  return std::copysign(1.0, local[face]) * box.transform.linear().col(face);
}

/** @brief The contact of two pieces neither of which is a triangle */
OctreePairPieceContact shapeContact(const OctreePairPiece& piece1, const OctreePairPiece& piece2)
{
  OctreePairPieceContact contact;
  fcl::DistanceRequestd separation_request(true, false);
  separation_request.distance_tolerance = DISTANCE_TOLERANCE;
  fcl::DistanceResultd distance_result;
  fcl::distance(
      piece1.geometry, piece1.transform, piece2.geometry, piece2.transform, separation_request, distance_result);
  if (distance_result.min_distance > 0)
  {
    contact.distance = distance_result.min_distance;
    contact.nearest_points = { distance_result.nearest_points[0], distance_result.nearest_points[1] };
    contact.normal = (contact.nearest_points[1] - contact.nearest_points[0]).normalized();
  }
  else
  {
    // Penetrating: fcl::collide's depth, point and normal. MPR reports a touching pair with a zero normal, or as apart.
    fcl::CollisionResultd collision_result;
    const bool intersect = fcl::collide(piece1.geometry,
                                        piece1.transform,
                                        piece2.geometry,
                                        piece2.transform,
                                        fcl::CollisionRequestd(1, true),
                                        collision_result) > 0;
    if (intersect && collision_result.getContact(0).normal.squaredNorm() > 0)
    {
      const fcl::Contactd& fcl_contact = collision_result.getContact(0);
      contact.distance = -fcl_contact.penetration_depth;
      contact.nearest_points = { fcl_contact.pos, fcl_contact.pos };
      contact.normal = fcl_contact.normal;
      return contact;
    }

    // Touching: in contact for the distance, without depth for fcl::collide. Its point, else the signed distance's
    // (EPA) witness points.
    contact.distance = 0;
    if (intersect)
    {
      contact.nearest_points = { collision_result.getContact(0).pos, collision_result.getContact(0).pos };
    }
    else
    {
      distance_result = fcl::DistanceResultd();
      fcl::distance(piece1.geometry,
                    piece1.transform,
                    piece2.geometry,
                    piece2.transform,
                    fcl::DistanceRequestd(true, true),
                    distance_result);
      if (distance_result.min_distance == LIBCCD_EPA_FAILED)
        throw std::runtime_error("FCL octree contact: no witness points for an octree leaf touching a shape");
      contact.nearest_points = { distance_result.nearest_points[0], distance_result.nearest_points[1] };
    }
    contact.normal = Eigen::Vector3d::Zero();
  }

  // A touching pair's witness points coincide (or nearly), giving no normal
  if (contact.normal.squaredNorm() > 0)
    return contact;
  if (piece1.geometry->getNodeType() == fcl::GEOM_BOX)
    contact.normal = touchingNormal(piece1, piece2, contact.nearest_points[0]);
  else
    contact.normal = -touchingNormal(piece2, piece1, contact.nearest_points[1]);
  return contact;
}

/**
 * @brief The contact of two pieces of an octree pair.
 *
 * The unsigned distance (closed form for a box and a sphere, GJK otherwise) settles the pairs that are apart; a pair
 * it finds penetrating gets its depth as fcl::collide computes it (closed form for a box and a sphere or two boxes, MPR
 * otherwise), the depth the collision callback reports; a touching pair gets distance zero. The signed distance's EPA
 * would cost about 1.5 ms per leaf against a sphere.
 */
OctreePairPieceContact pieceContact(const OctreePairPiece& piece1, const OctreePairPiece& piece2)
{
  if (piece2.triangle)
    return boxTriangleContact(piece1, piece2);

  if (piece1.triangle)
  {
    OctreePairPieceContact contact = boxTriangleContact(piece2, piece1);
    std::swap(contact.nearest_points[0], contact.nearest_points[1]);
    contact.normal = -contact.normal;
    return contact;
  }

  return shapeContact(piece1, piece2);
}

/** @brief The AABB, in the frame @p tf, of the box with centre @p center, axes @p axes and half extents @p half */
fcl::AABBd transformedAABB(const Eigen::Vector3d& center,
                           const Eigen::Matrix3d& axes,
                           const Eigen::Vector3d& half,
                           const Eigen::Isometry3d& tf)
{
  const Eigen::Vector3d tf_center = tf * center;
  const Eigen::Vector3d tf_half = (tf.linear() * axes).cwiseAbs() * half;
  return { tf_center - tf_half, tf_center + tf_half };
}

fcl::AABBd transformedAABB(const fcl::AABBd& aabb, const Eigen::Isometry3d& tf)
{
  return transformedAABB(aabb.center(), Eigen::Matrix3d::Identity(), 0.5 * (aabb.max_ - aabb.min_), tf);
}

fcl::AABBd inflated(const fcl::AABBd& aabb, double margin)
{
  const Eigen::Vector3d grow = Eigen::Vector3d::Constant(margin);
  return { aabb.min_ - grow, aabb.max_ + grow };
}

/**
 * @brief The occupied leaves of an fcl::OcTree as a flat depth-first node array, built once per octree.
 *
 * Every node whose subtree holds an occupied leaf is stored in pre-order with the index of the node after its subtree
 * (skip), so a query walks the array without a stack and jumps over each subtree whose AABB misses the query region.
 * Leaves are numbered in the same depth-first order (children 0 to 7) Bullet adds them to its compound shape, so a
 * contact's subshape id names the same leaf in both managers.
 */
class OctreeLeafTree
{
public:
  explicit OctreeLeafTree(const fcl::OcTreed& tree) { build(tree, tree.getRoot(), tree.getRootBV()); }

  /** @brief Call @p visit(piece) for every leaf whose world AABB overlaps @p region; stop when it returns true */
  template <typename Visit>
  bool query(const Eigen::Isometry3d& tf, const fcl::AABBd& region, Visit&& visit) const
  {
    // Cull in the octree's frame, against the region's AABB there, then check each leaf's own world AABB
    const fcl::AABBd local_region = transformedAABB(region, tf.inverse());
    return walk(
        tf,
        [&](const fcl::AABBd& aabb) { return aabb.overlap(local_region); },
        [&](const OctreePairPiece& piece) { return piece.aabb.overlap(region) && visit(piece); });
  }

  /**
   * @brief Call @p visit(piece) for every leaf that may lie within @p margin of the plane normal.dot(x) == offset (in
   * the world frame), on either side; stop when it returns true
   */
  template <typename Visit>
  bool queryNearPlane(const Eigen::Isometry3d& tf,
                      const Eigen::Vector3d& normal,
                      double offset,
                      double margin,
                      Visit&& visit) const
  {
    // Cull in the octree's frame: a node whose AABB lies farther than the margin from the plane holds no such leaf
    const Eigen::Vector3d local_normal = tf.linear().transpose() * normal;
    const double local_offset = offset - normal.dot(tf.translation());
    return walk(
        tf,
        [&](const fcl::AABBd& aabb) {
          const double radius = local_normal.cwiseAbs().dot(0.5 * (aabb.max_ - aabb.min_));
          return std::abs(local_normal.dot(aabb.center()) - local_offset) - radius <= margin;
        },
        visit);
  }

private:
  /**
   * @brief Call @p visit(piece) for every leaf in a subtree whose node AABB (in the octree's frame) @p near accepts;
   * stop when it returns true
   */
  template <typename Near, typename Visit>
  bool walk(const Eigen::Isometry3d& tf, Near&& near, Visit&& visit) const
  {
    std::size_t i = 0;
    while (i < nodes_.size())
    {
      const Node& node = nodes_[i];
      if (!near(node.aabb))
      {
        i = node.skip;
        continue;
      }
      if (node.leaf >= 0)
      {
        OctreePairPiece piece;
        piece.geometry = shapes_.at(node.shape).get();
        piece.transform = tf * Eigen::Translation3d(node.aabb.center());
        piece.aabb = transformedAABB(node.aabb, tf);
        piece.subshape_id = node.leaf;
        if (visit(piece))
          return true;
      }
      ++i;
    }
    return false;
  }

  struct Node
  {
    fcl::AABBd aabb;        /**< @brief In the octree's frame */
    std::size_t skip{ 0 };  /**< @brief The index of the first node after this one's subtree */
    int leaf{ -1 };         /**< @brief The leaf ordinal, -1 for an inner node */
    std::size_t shape{ 0 }; /**< @brief For a leaf, the index of its box in shapes_ */
  };

  void build(const fcl::OcTreed& tree, const fcl::OcTreed::OcTreeNode* node, const fcl::AABBd& bv)
  {
    const std::size_t index = nodes_.size();
    nodes_.push_back({ bv, 0, -1, 0 });
    if (!tree.nodeHasChildren(node))
    {
      if (!tree.isNodeOccupied(node))
      {
        nodes_.pop_back();
        return;
      }
      nodes_[index].leaf = leaf_count_++;
      nodes_[index].shape = boxIndex(bv.width());
    }
    else
    {
      // Every child is visited whatever the inner node's occupancy, so the leaf ordinals match Bullet's
      for (unsigned int i = 0; i < 8; ++i)
      {
        if (!tree.nodeChildExists(node, i))
          continue;
        fcl::AABBd child_bv;
        fcl::computeChildBV(bv, i, child_bv);
        build(tree, tree.getNodeChild(node, i), child_bv);
      }
      if (nodes_.size() == index + 1)
      {
        nodes_.pop_back();
        return;
      }
    }
    nodes_[index].skip = nodes_.size();
  }

  std::size_t boxIndex(double size)
  {
    for (std::size_t i = 0; i < shapes_.size(); ++i)
      if (shapes_[i]->side.x() == size)
        return i;
    shapes_.push_back(std::make_shared<const fcl::Boxd>(size, size, size));
    return shapes_.size() - 1;
  }

  std::vector<Node> nodes_;
  /** @brief One box per leaf size (per tree depth) */
  std::vector<std::shared_ptr<const fcl::Boxd>> shapes_;
  int leaf_count_{ 0 };
};

/** @brief The leaf tree of @p octree, built on first use and kept while the octree lives */
std::shared_ptr<const OctreeLeafTree> getOctreeLeafTree(const std::shared_ptr<const fcl::CollisionGeometryd>& octree)
{
  using Entry = std::pair<std::weak_ptr<const fcl::CollisionGeometryd>, std::shared_ptr<const OctreeLeafTree>>;
  static std::mutex mutex;
  static std::map<const fcl::CollisionGeometryd*, Entry> cache;

  {
    const std::scoped_lock lock(mutex);
    const auto it = cache.find(octree.get());
    if (it != cache.end() && it->second.first.lock() == octree)
      return it->second.second;
  }

  auto leaf_tree = std::make_shared<const OctreeLeafTree>(static_cast<const fcl::OcTreed&>(*octree));
  const std::scoped_lock lock(mutex);
  for (auto it = cache.begin(); it != cache.end();)
    it = it->second.first.expired() ? cache.erase(it) : std::next(it);
  cache[octree.get()] = Entry(octree, leaf_tree);
  return leaf_tree;
}

/**
 * @brief Call @p visit(piece) for every piece of @p object whose world AABB overlaps @p region; stop when it returns
 * true.
 *
 * The pieces are the occupied leaves of an octree, the triangles of a mesh (numbered by face index), or else the whole
 * geometry. A piece's geometry lives only for the call to @p visit.
 */
template <typename Visit>
bool forEachOctreePairPiece(const fcl::CollisionObjectd& object, const fcl::AABBd& region, Visit&& visit)
{
  const std::shared_ptr<const fcl::CollisionGeometryd>& geometry = object.collisionGeometry();
  const Eigen::Isometry3d& tf = object.getTransform();

  if (geometry->getNodeType() == fcl::GEOM_OCTREE)
    return getOctreeLeafTree(geometry)->query(tf, region, visit);

  if (geometry->getNodeType() == fcl::BV_OBBRSS)
  {
    const auto& mesh = static_cast<const fcl::BVHModel<fcl::OBBRSSd>&>(*geometry);
    std::vector<int> stack{ 0 };
    while (!stack.empty())
    {
      const fcl::BVNode<fcl::OBBRSSd>& node = mesh.getBV(stack.back());
      stack.pop_back();
      const fcl::OBBd& obb = node.bv.obb;
      if (!transformedAABB(obb.To, obb.axis, obb.extent, tf).overlap(region))
        continue;
      if (!node.isLeaf())
      {
        stack.push_back(node.rightChild());
        stack.push_back(node.leftChild());
        continue;
      }

      const fcl::Triangle& triangle = mesh.tri_indices[node.primitiveId()];
      OctreePairPiece piece;
      piece.triangle = { mesh.vertices[triangle[0]], mesh.vertices[triangle[1]], mesh.vertices[triangle[2]] };
      piece.aabb = fcl::AABBd(tf * (*piece.triangle)[0], tf * (*piece.triangle)[1], tf * (*piece.triangle)[2]);
      if (!piece.aabb.overlap(region))
        continue;
      piece.transform = tf;
      piece.subshape_id = node.primitiveId();
      if (visit(piece))
        return true;
    }
    return false;
  }

  OctreePairPiece piece;
  piece.geometry = geometry.get();
  piece.transform = tf;
  piece.aabb = transformedAABB(geometry->aabb_local, tf);
  // A sphere octree's leaf is a collision object of its own, which carries its leaf ordinal
  piece.subshape_id = CollisionObjectWrapper::getSubshapeIndex(&object, -1);
  return piece.aabb.overlap(region) && visit(piece);
}

bool isPlane(const fcl::CollisionObjectd& object)
{
  return object.collisionGeometry()->getNodeType() == fcl::GEOM_PLANE;
}

/**
 * @brief An octree against a plane: the two-sided plane contact of each leaf, from the leaf box's extreme points along
 * the plane normal (computePlaneContact, as for any shape against a plane; FCL's distance query has no plane support)
 */
bool processOctreePlanePair(const CollisionObjectWrapper& cow1,
                            const fcl::CollisionObjectd* object1,
                            const CollisionObjectWrapper& cow2,
                            const fcl::CollisionObjectd* object2,
                            const tesseract::common::LinkIdPair& link_pair,
                            ContactTestData& cdata)
{
  const bool plane_first = isPlane(*object1);
  const fcl::CollisionObjectd& plane_object = plane_first ? *object1 : *object2;
  const fcl::CollisionObjectd& octree_object = plane_first ? *object2 : *object1;

  const auto& plane = static_cast<const fcl::Planed&>(*plane_object.collisionGeometry());
  const fcl::Transform3d& plane_tf = plane_object.getTransform();
  const Eigen::Vector3d normal = plane_tf.linear() * plane.n;
  const double offset = plane.d + normal.dot(plane_tf.translation());

  const double security_margin = cdata.collision_margin_data.getCollisionMargin(link_pair);
  const Eigen::Isometry3d& tf1 = cow1.getCollisionObjectsTransform();
  const Eigen::Isometry3d& tf2 = cow2.getCollisionObjectsTransform();
  const Eigen::Isometry3d tf1_inv = tf1.inverse();
  const Eigen::Isometry3d tf2_inv = tf2.inverse();

  return getOctreeLeafTree(octree_object.collisionGeometry())
      ->queryNearPlane(octree_object.getTransform(), normal, offset, security_margin, [&](const OctreePairPiece& leaf) {
        const auto& box = static_cast<const fcl::Boxd&>(*leaf.geometry);
        const Eigen::Matrix3d& axes = leaf.transform.linear();
        const Eigen::Vector3d sign = (axes.transpose() * normal).unaryExpr([](double v) { return v < 0 ? -1.0 : 1.0; });
        const Eigen::Vector3d reach = axes * (0.5 * box.side).cwiseProduct(sign);
        const PlaneContact plane_contact = computePlaneContact(
            normal, offset, leaf.transform.translation() + reach, leaf.transform.translation() - reach);
        if (plane_contact.distance > security_margin)
          return false;

        ContactResult contact;
        contact.link_ids = { cow1.getLinkId(), cow2.getLinkId() };
        contact.shape_id = { CollisionObjectWrapper::getShapeIndex(object1),
                             CollisionObjectWrapper::getShapeIndex(object2) };
        contact.subshape_id =
            plane_first ? std::array<int, 2>{ -1, leaf.subshape_id } : std::array<int, 2>{ leaf.subshape_id, -1 };
        contact.nearest_points =
            plane_first ? std::array<Eigen::Vector3d, 2>{ plane_contact.point_on_plane, plane_contact.point_on_shape } :
                          std::array<Eigen::Vector3d, 2>{ plane_contact.point_on_shape, plane_contact.point_on_plane };
        contact.nearest_points_local = { tf1_inv * contact.nearest_points[0], tf2_inv * contact.nearest_points[1] };
        contact.transform = { tf1, tf2 };
        contact.type_id = { cow1.getTypeID(), cow2.getTypeID() };
        contact.distance = plane_contact.distance;
        // From link 0 toward link 1; computePlaneContact's normal points from the plane toward the leaf
        contact.normal = plane_first ? plane_contact.normal : Eigen::Vector3d(-plane_contact.normal);

        const auto it = cdata.res->find(link_pair);
        const bool found = (it != cdata.res->end() && !it->second.empty());
        processResult(cdata, contact, link_pair, security_margin, found);
        return cdata.done;
      });
}
}  // namespace

bool isOctreePair(const fcl::CollisionObjectd* object1, const fcl::CollisionObjectd* object2)
{
  return object1->collisionGeometry()->getNodeType() == fcl::GEOM_OCTREE ||
         object2->collisionGeometry()->getNodeType() == fcl::GEOM_OCTREE;
}

bool processOctreePair(const CollisionObjectWrapper& cow1,
                       const fcl::CollisionObjectd* object1,
                       const CollisionObjectWrapper& cow2,
                       const fcl::CollisionObjectd* object2,
                       const tesseract::common::LinkIdPair& link_pair,
                       ContactTestData& cdata)
{
  if (isPlane(*object1) || isPlane(*object2))
    return processOctreePlanePair(cow1, object1, cow2, object2, link_pair, cdata);

  const double security_margin = cdata.collision_margin_data.getCollisionMargin(link_pair);
  const Eigen::Isometry3d& tf1 = cow1.getCollisionObjectsTransform();
  const Eigen::Isometry3d& tf2 = cow2.getCollisionObjectsTransform();
  const Eigen::Isometry3d tf1_inv = tf1.inverse();
  const Eigen::Isometry3d tf2_inv = tf2.inverse();

  // The pieces of object 1 near object 2, then for each the pieces of object 2 near it
  const fcl::AABBd region1 =
      inflated(transformedAABB(object2->collisionGeometry()->aabb_local, object2->getTransform()), security_margin);
  forEachOctreePairPiece(*object1, region1, [&](const OctreePairPiece& piece1) {
    return forEachOctreePairPiece(*object2, inflated(piece1.aabb, security_margin), [&](const OctreePairPiece& piece2) {
      const OctreePairPieceContact piece_contact = pieceContact(piece1, piece2);
      if (piece_contact.distance > security_margin)
        return false;

      ContactResult contact;
      contact.distance = piece_contact.distance;
      contact.nearest_points = piece_contact.nearest_points;
      contact.normal = piece_contact.normal;
      contact.link_ids = { cow1.getLinkId(), cow2.getLinkId() };
      contact.shape_id = { CollisionObjectWrapper::getShapeIndex(object1),
                           CollisionObjectWrapper::getShapeIndex(object2) };
      contact.subshape_id = { piece1.subshape_id, piece2.subshape_id };
      contact.nearest_points_local = { tf1_inv * contact.nearest_points[0], tf2_inv * contact.nearest_points[1] };
      contact.transform = { tf1, tf2 };
      contact.type_id = { cow1.getTypeID(), cow2.getTypeID() };

      const auto it = cdata.res->find(link_pair);
      const bool found = (it != cdata.res->end() && !it->second.empty());
      processResult(cdata, contact, link_pair, security_margin, found);
      return cdata.done;
    });
  });
  return cdata.done;
}
}  // namespace tesseract::collision::fcl_internal
