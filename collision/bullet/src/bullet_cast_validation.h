#pragma once

#include <tesseract/collision/bullet/bullet_utils.h>
#include <stdexcept>

namespace tesseract::collision::bullet_internal
{
// Unlike a point pose, a nonzero sweep must have a swept representation.
// Test in input precision before conversion to Bullet's scalar type.
inline void validateCastMotion(const Link2Cow& objects,
                               const tesseract::common::LinkId& id,
                               const Eigen::Isometry3d& start,
                               const Eigen::Isometry3d& end)
{
  const auto it = objects.find(id);
  if (it != objects.end() && start.matrix() != end.matrix())
    checkSweepable(*it->second);
}

// Validate the entire batch before changing any pose, broadphase proxy or cached sweep.
inline void validateCastBatch(const Link2Cow& objects,
                              const tesseract::common::LinkIdTransformMap& starts,
                              const tesseract::common::LinkIdTransformMap& ends)
{
  if (starts.size() != ends.size())
    throw std::runtime_error("setCollisionObjectsTransform received " + std::to_string(starts.size()) +
                             " start poses and " + std::to_string(ends.size()) + " end poses!");
  for (const auto& [id, start] : starts)
  {
    const auto end = ends.find(id);
    if (end == ends.end())
      throw std::runtime_error("setCollisionObjectsTransform received a start pose for link '" + id.name() +
                               "' with no matching end pose!");
    validateCastMotion(objects, id, start, end->second);
  }
}

inline void validateCastBatch(const Link2Cow& objects,
                              const std::vector<tesseract::common::LinkId>& ids,
                              const tesseract::common::VectorIsometry3d& starts,
                              const tesseract::common::VectorIsometry3d& ends)
{
  if (ids.size() != starts.size() || ids.size() != ends.size())
    throw std::runtime_error("setCollisionObjectsTransform received " + std::to_string(ids.size()) + " ids but " +
                             std::to_string(starts.size()) + " start poses and " + std::to_string(ends.size()) +
                             " end poses!");
  for (std::size_t i = 0; i < ids.size(); ++i)
    validateCastMotion(objects, ids[i], starts[i], ends[i]);
}
}  // namespace tesseract::collision::bullet_internal
