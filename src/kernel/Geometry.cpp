#include "Geometry.h"

namespace kinetix {

Geometry Geometry::createBox(float size) {
  Geometry geo;
  float h = size / 2.0f;

  // 8 vertices of a cube
  geo.P = {
      {-h, -h, -h}, {h, -h, -h}, {h, h, -h}, {-h, h, -h}, // Front
      {-h, -h, h},  {h, -h, h},  {h, h, h},  {-h, h, h}   // Back
  };

  // 12 triangles (2 per face)
  geo.indices = {
      0, 1, 2, 2, 3, 0, // Front
      4, 5, 6, 6, 7, 4, // Back
      0, 4, 7, 7, 3, 0, // Left
      1, 5, 6, 6, 2, 1, // Right
      3, 2, 6, 6, 7, 3, // Top
      0, 1, 5, 5, 4, 0  // Bottom
  };

  // Add basic normals (pointing away from origin)
  for (const auto &p : geo.P) {
    geo.N.push_back(glm::normalize(p));
  }

  return geo;
}

Geometry Geometry::createGrid(int rows, int cols, float spacing) {
  Geometry geo;

  for (int z = 0; z <= rows; ++z) {
    for (int x = 0; x <= cols; ++x) {
      geo.P.push_back({x * spacing, 0.0f, z * spacing});
      geo.N.push_back({0.0f, 1.0f, 0.0f});
      geo.uv.push_back(
          {static_cast<float>(x) / cols, static_cast<float>(z) / rows});
    }
  }

  // Generate triangle indices
  int width = cols + 1;
  for (int z = 0; z < rows; ++z) {
    for (int x = 0; x < cols; ++x) {
      uint32_t tl = z * width + x;
      uint32_t tr = tl + 1;
      uint32_t bl = (z + 1) * width + x;
      uint32_t br = bl + 1;

      geo.indices.insert(geo.indices.end(), {tl, bl, tr, tr, bl, br});
    }
  }

  return geo;
}

void Geometry::merge(const Geometry &other) {
  // Offset indices by current point count
  uint32_t offset = static_cast<uint32_t>(P.size());

  // Append point data
  P.insert(P.end(), other.P.begin(), other.P.end());
  N.insert(N.end(), other.N.begin(), other.N.end());
  uv.insert(uv.end(), other.uv.begin(), other.uv.end());

  // Append face indices with offset
  for (uint32_t idx : other.indices) {
    indices.push_back(idx + offset);
  }

  // TODO: Merge dynamic attributes when needed
}

void Geometry::clear() {
  P.clear();
  N.clear();
  uv.clear();
  indices.clear();
  pointAttribs.clear();
  primAttribs.clear();
  vertexAttribs.clear();
  detailAttribs.clear();
}

} // namespace kinetix
