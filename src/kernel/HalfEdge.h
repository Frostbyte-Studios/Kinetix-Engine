#pragma once

#include <cstdint>
#include <vector>

namespace kinetix {

/**
 * @brief GPU-friendly Half-Edge data structure.
 *
 * Uses index-based arrays (SoA) instead of pointers for Vulkan/CUDA
 * compatibility. Based on research from escholarship.org on GPU mesh
 * processing.
 */
struct HalfEdge {
  uint32_t vertexIdx; // Index of destination vertex
  uint32_t twinIdx;   // Index of opposite half-edge (UINT32_MAX if boundary)
  uint32_t nextIdx;   // Index of next half-edge in the face loop
  uint32_t faceIdx;   // Index of incident face
};

/**
 * @brief Container for the Half-Edge mesh representation.
 */
class HalfEdgeMesh {
public:
  std::vector<HalfEdge> halfEdges;
  std::vector<uint32_t> vertexToHalfEdge; // First outgoing half-edge per vertex
  std::vector<uint32_t> faceToHalfEdge;   // First half-edge per face

  /// Builds the half-edge structure from indexed triangle data.
  void buildFromTriangles(const std::vector<uint32_t> &indices,
                          size_t numVertices);
};

} // namespace kinetix
