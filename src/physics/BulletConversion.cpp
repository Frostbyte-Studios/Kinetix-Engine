#include "BulletConversion.h"
#include <spdlog/spdlog.h>

namespace kinetix {
namespace BulletConversion {

btCollisionShape *createConvexHull(const Geometry &geo) {
  if (geo.P.empty()) {
    spdlog::warn("Cannot create convex hull from empty geometry");
    return nullptr;
  }

  auto *hull = new btConvexHullShape();

  // Add all points to the convex hull
  for (const auto &p : geo.P) {
    hull->addPoint(btVector3(p.x, p.y, p.z), false);
  }

  // Recalculate local AABB after adding all points
  hull->recalcLocalAabb();

  spdlog::debug("Created convex hull with {} vertices", geo.P.size());
  return hull;
}

btCollisionShape *createBoxShape(const Geometry &geo) {
  if (geo.P.empty()) {
    spdlog::warn("Cannot create box shape from empty geometry");
    // Return a default unit box
    return new btBoxShape(btVector3(0.5, 0.5, 0.5));
  }

  // Compute bounding box
  float minX = geo.P[0].x, maxX = geo.P[0].x;
  float minY = geo.P[0].y, maxY = geo.P[0].y;
  float minZ = geo.P[0].z, maxZ = geo.P[0].z;

  for (const auto &p : geo.P) {
    minX = std::min(minX, p.x);
    maxX = std::max(maxX, p.x);
    minY = std::min(minY, p.y);
    maxY = std::max(maxY, p.y);
    minZ = std::min(minZ, p.z);
    maxZ = std::max(maxZ, p.z);
  }

  // Box shape takes half-extents
  btVector3 halfExtents((maxX - minX) / 2.0f, (maxY - minY) / 2.0f,
                        (maxZ - minZ) / 2.0f);

  spdlog::debug("Created box shape with half-extents ({}, {}, {})",
                halfExtents.x(), halfExtents.y(), halfExtents.z());

  return new btBoxShape(halfExtents);
}

void updateGeometryFromTransform(Geometry &geo, const btTransform &transform) {
  if (geo.P.empty())
    return;

  // Extract translation from transform
  btVector3 origin = transform.getOrigin();
  btMatrix3x3 rotation = transform.getBasis();

  // Compute geometry centroid to use as pivot
  glm::vec3 centroid(0, 0, 0);
  for (const auto &p : geo.P) {
    centroid += p;
  }
  centroid /= static_cast<float>(geo.P.size());

  // Transform all points
  for (auto &p : geo.P) {
    // Translate to origin (relative to centroid)
    btVector3 localPos(p.x - centroid.x, p.y - centroid.y, p.z - centroid.z);

    // Apply rotation
    btVector3 rotated = rotation * localPos;

    // Apply translation
    btVector3 worldPos = origin + rotated;

    // Write back
    p.x = worldPos.x();
    p.y = worldPos.y();
    p.z = worldPos.z();
  }

  spdlog::debug("Updated {} vertices from rigid body transform", geo.P.size());
}

} // namespace BulletConversion
} // namespace kinetix
