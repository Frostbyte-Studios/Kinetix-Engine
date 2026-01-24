#include "HalfEdge.h"
#include <algorithm>
#include <unordered_map>

namespace kinetix {

void HalfEdgeMesh::buildFromTriangles(const std::vector<uint32_t> &indices,
                                      size_t numVertices) {
  halfEdges.clear();
  vertexToHalfEdge.clear();
  faceToHalfEdge.clear();

  vertexToHalfEdge.resize(numVertices, UINT32_MAX);

  size_t numFaces = indices.size() / 3;
  halfEdges.reserve(indices.size());
  faceToHalfEdge.reserve(numFaces);

  // Helper to create a unique edge key from two vertex indices
  auto makeEdgeKey = [](uint32_t v0, uint32_t v1) -> uint64_t {
    if (v0 > v1)
      std::swap(v0, v1);
    return (static_cast<uint64_t>(v0) << 32) | v1;
  };

  // Map from edge key to half-edge index (for finding twins)
  std::unordered_map<uint64_t, uint32_t> edgeToHalfEdge;

  // Pass 1: Create all half-edges
  for (size_t f = 0; f < numFaces; ++f) {
    uint32_t firstHE = static_cast<uint32_t>(halfEdges.size());
    faceToHalfEdge.push_back(firstHE);

    for (int i = 0; i < 3; ++i) {
      uint32_t v0 = indices[f * 3 + i];
      uint32_t v1 = indices[f * 3 + (i + 1) % 3];

      HalfEdge he;
      he.vertexIdx = v1;       // Destination vertex
      he.twinIdx = UINT32_MAX; // Will be set in pass 2
      he.nextIdx = firstHE + ((i + 1) % 3);
      he.faceIdx = static_cast<uint32_t>(f);

      uint32_t heIdx = static_cast<uint32_t>(halfEdges.size());
      halfEdges.push_back(he);

      // Record first outgoing half-edge for each vertex
      if (vertexToHalfEdge[v0] == UINT32_MAX) {
        vertexToHalfEdge[v0] = heIdx;
      }

      // Record this half-edge for twin lookup
      uint64_t key = makeEdgeKey(v0, v1);
      if (edgeToHalfEdge.find(key) != edgeToHalfEdge.end()) {
        // Twin already exists, link them
        uint32_t twinIdx = edgeToHalfEdge[key];
        halfEdges[heIdx].twinIdx = twinIdx;
        halfEdges[twinIdx].twinIdx = heIdx;
      } else {
        edgeToHalfEdge[key] = heIdx;
      }
    }
  }
}

} // namespace kinetix
