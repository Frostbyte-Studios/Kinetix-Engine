#pragma once

#include "Attribute.h"
#include <glm/glm.hpp>
#include <string>
#include <vector>

namespace kinetix {

/**
 * @brief Core geometry container.
 *
 * Stores points, primitives, and attributes in a GPU-friendly format.
 * Inspired by Houdini's GU_Detail.
 *
 * Provides both:
 * - Legacy access: geo.P, geo.N, geo.uv (for convenience)
 * - Dynamic attributes: geo.attribs.create<T>("Cd", Point, numPoints)
 */
class Geometry {
public:
  // --- Point Data (Position) - Always present ---
  std::vector<glm::vec3> P;  // Point positions
  std::vector<glm::vec3> N;  // Normals
  std::vector<glm::vec2> uv; // Texture coordinates
  std::vector<glm::vec3> Cd; // Point colors

  // --- Topology ---
  std::vector<uint32_t> indices; // Face indices (triangles)

  // --- Dynamic Attributes ---
  AttributeSet pointAttribs;  // Per-point attributes
  AttributeSet primAttribs;   // Per-primitive attributes
  AttributeSet vertexAttribs; // Per-vertex attributes
  AttributeSet detailAttribs; // Global (detail) attributes

  // --- Factory Methods ---

  /// Creates a unit box centered at origin.
  static Geometry createBox(float size = 1.0f);

  /// Creates a grid on the XZ plane.
  static Geometry createGrid(int rows, int cols, float spacing = 1.0f);

  // --- Query Methods ---

  /// Returns the number of points.
  size_t numPoints() const { return P.size(); }

  /// Returns the number of triangles.
  size_t numFaces() const { return indices.size() / 3; }

  // --- Attribute Convenience Methods ---

  /// Creates a point attribute and returns a reference to its data.
  template <typename T>
  std::vector<T> &createPointAttrib(const std::string &name) {
    pointAttribs.create<T>(name, AttributeScope::Point, P.size());
    return pointAttribs.get(name, AttributeScope::Point).data<T>();
  }

  /// Gets a point attribute by name.
  template <typename T>
  std::vector<T> &getPointAttrib(const std::string &name) {
    return pointAttribs.get(name, AttributeScope::Point).data<T>();
  }

  /// Checks if a point attribute exists.
  bool hasPointAttrib(const std::string &name) const {
    return pointAttribs.has(name, AttributeScope::Point);
  }

  /// Merges another geometry into this one.
  void merge(const Geometry &other);

  /// Clears all data.
  void clear();
};

} // namespace kinetix
