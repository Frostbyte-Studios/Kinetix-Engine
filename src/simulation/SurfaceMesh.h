#pragma once

#include "../graph/Node.h"
#include "../kernel/Geometry.h"
#include <functional>
#include <glm/glm.hpp>
#include <vector>

namespace kinetix {

/**
 * @brief Level Set representation for fluid surface tracking.
 *
 * Stores signed distance field (SDF) where:
 * - Negative values = inside fluid
 * - Zero = surface
 * - Positive values = outside fluid (air)
 */
class LevelSet {
public:
  LevelSet();
  LevelSet(int nx, int ny, int nz, float cellSize);

  /// Resize the grid
  void resize(int nx, int ny, int nz);

  /// Initialize from particles (negative inside)
  void initFromParticles(const std::vector<glm::vec3> &particles,
                         float particleRadius);

  /// Reinitialize to proper signed distance field
  void reinitialize(int iterations = 10);

  /// Get signed distance at a grid point
  float &phi(int i, int j, int k);
  const float &phi(int i, int j, int k) const;

  /// Interpolate signed distance at any position
  float interpolate(const glm::vec3 &pos) const;

  /// Get gradient (surface normal direction)
  glm::vec3 gradient(int i, int j, int k) const;
  glm::vec3 gradientInterp(const glm::vec3 &pos) const;

  /// Get curvature at a point (for surface tension)
  float curvature(int i, int j, int k) const;

  /// Grid dimensions and properties
  int nx = 0, ny = 0, nz = 0;
  float cellSize = 1.0f;
  glm::vec3 origin = {0, 0, 0};

  /// SDF values
  std::vector<float> values;

private:
  int index(int i, int j, int k) const { return i + j * nx + k * nx * ny; }
  bool isValid(int i, int j, int k) const {
    return i >= 0 && i < nx && j >= 0 && j < ny && k >= 0 && k < nz;
  }
};

/**
 * @brief Marching Cubes lookup tables and algorithm.
 */
class MarchingCubes {
public:
  MarchingCubes();

  /// Extract mesh from level set at isovalue (typically 0)
  Geometry extract(const LevelSet &levelSet, float isovalue = 0.0f);

  /// Extract with vertex interpolation for smoother surface
  Geometry extractSmooth(const LevelSet &levelSet, float isovalue = 0.0f);

private:
  // Edge table: for each of 256 cube configurations, which edges are
  // intersected
  static const int edgeTable[256];

  // Triangle table: for each configuration, which edge triplets form triangles
  static const int triTable[256][16];

  // Edge vertex indices
  static const int edgeVertices[12][2];

  /// Interpolate vertex position along edge
  glm::vec3 interpolateVertex(const glm::vec3 &p1, const glm::vec3 &p2,
                              float v1, float v2, float isovalue);
};

/**
 * @brief Surface mesh extractor node.
 */
class SurfaceMeshNode : public Node {
public:
  SurfaceMeshNode();

  float isovalue = 0.0f;
  int levelSetPadding = 2; // Extra cells around particles
  float particleRadius = 0.05f;
  bool smoothNormals = true;

protected:
  void doCook() override;

private:
  LevelSet m_levelSet;
  MarchingCubes m_marchingCubes;
};

} // namespace kinetix
