/**
 * @file fcl_octree_contacts.h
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
#ifndef TESSERACT_COLLISION_FCL_OCTREE_CONTACTS_H
#define TESSERACT_COLLISION_FCL_OCTREE_CONTACTS_H

#include <tesseract/collision/fcl/fcl_utils.h>

namespace tesseract::collision::fcl_internal
{
/** @brief True if either object's geometry is an octree */
bool isOctreePair(const fcl::CollisionObjectd* object1, const fcl::CollisionObjectd* object2);

/**
 * @brief Report the contacts within the margin of a pair with an octree, one per pair of pieces: an occupied leaf of
 * an octree, a triangle of a mesh, or else the whole geometry (the pairs Bullet and Coal report a contact for).
 *
 * fcl::distance cannot be used on the whole octree: it returns one result per object pair; once a leaf penetrates, its
 * octree traversal prunes every other node (their AABB distance, zero, is not below the negative minimum); and its
 * signed-distance step re-runs fcl::collide with num_max_contacts = 1, which stops at the first penetrating leaf. So
 * CLOSEST got the first contact found, not the deepest, and ALL got one contact. Nor can fcl::collide, at margin 0: it
 * names the octree's side of a contact by an offset between node pointers, not a leaf, and in the other object's slot
 * when it takes the octree first.
 *
 * Against a plane, each leaf gets the two-sided plane contact any shape gets (computePlaneContact).
 *
 * A leaf's subshape id is its ordinal among the octree's occupied leaves in depth-first order, the index Bullet gives
 * it in its compound shape; a triangle's is its face index.
 * @return True if the contact test is done
 */
bool processOctreePair(const CollisionObjectWrapper& cow1,
                       const fcl::CollisionObjectd* object1,
                       const CollisionObjectWrapper& cow2,
                       const fcl::CollisionObjectd* object2,
                       const tesseract::common::LinkIdPair& link_pair,
                       ContactTestData& cdata);
}  // namespace tesseract::collision::fcl_internal

#endif  // TESSERACT_COLLISION_FCL_OCTREE_CONTACTS_H
