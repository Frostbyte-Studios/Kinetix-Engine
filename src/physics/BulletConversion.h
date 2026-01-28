#pragma once

#include "../kernel/Geometry.h"
#include <btBulletDynamicsCommon.h>
#include <glm/glm.hpp>

namespace kinetix {

/**
 * @brief Utility functions to convert between Kinetix and Bullet types.
 */
namespace BulletConversion {

/// Convert glm::vec3 to btVector3
inline btVector3 toBullet(const glm::vec3 &v) {
  return btVector3(v.x, v.y, v.z);
}

/// Convert btVector3 to glm::vec3
inline glm::vec3 fromBullet(const btVector3 &v) {
  return glm::vec3(v.x(), v.y(), v.z());
}

/// Create a convex hull collision shape from geometry point cloud.
btCollisionShape *createConvexHull(const Geometry &geo);

/// Create a box collision shape from geometry bounding box.
btCollisionShape *createBoxShape(const Geometry &geo);

/// Update geometry point positions from a rigid body transform.
void updateGeometryFromTransform(Geometry &geo, const btTransform &transform);

} // namespace BulletConversion

} // namespace kinetix
