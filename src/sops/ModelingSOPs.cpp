#include "ModelingSOPs.h"
#include <algorithm>
#include <cmath>
#include <spdlog/spdlog.h>
#include <unordered_set>

namespace kinetix {

// --- SubdivideNode ---

SubdivideNode::SubdivideNode() : Node("Subdivide") {}

void SubdivideNode::subdivideOnce(Geometry &geo) {
  if (geo.indices.empty() || geo.P.empty())
    return;

  Geometry result;
  int numFaces = geo.indices.size() / 3;
  int numPoints = geo.P.size();

  // Step 1: Create face points (centroid of each face)
  std::vector<glm::vec3> facePoints(numFaces);
  for (int f = 0; f < numFaces; ++f) {
    glm::vec3 center(0);
    for (int i = 0; i < 3; ++i) {
      center += geo.P[geo.indices[f * 3 + i]];
    }
    facePoints[f] = center / 3.0f;
  }

  // Step 2: Create edge points
  // Map edge -> (point index, list of adjacent face indices)
  std::map<std::pair<int, int>, std::pair<int, std::vector<int>>> edgeData;

  for (int f = 0; f < numFaces; ++f) {
    for (int i = 0; i < 3; ++i) {
      int a = geo.indices[f * 3 + i];
      int b = geo.indices[f * 3 + ((i + 1) % 3)];
      auto edge = std::make_pair(std::min(a, b), std::max(a, b));
      edgeData[edge].second.push_back(f);
    }
  }

  std::vector<glm::vec3> edgePoints;
  int edgeIdx = 0;
  for (auto &[edge, data] : edgeData) {
    data.first = edgeIdx++;

    glm::vec3 edgeMid = (geo.P[edge.first] + geo.P[edge.second]) * 0.5f;

    // Average with adjacent face points
    if (data.second.size() == 2) {
      glm::vec3 faceMid =
          (facePoints[data.second[0]] + facePoints[data.second[1]]) * 0.5f;
      edgePoints.push_back((edgeMid + faceMid) * 0.5f);
    } else {
      // Boundary edge
      edgePoints.push_back(edgeMid);
    }
  }

  // Step 3: Move original vertices
  std::vector<glm::vec3> newVertexPositions(numPoints);
  std::vector<int> vertexFaceCount(numPoints, 0);
  std::vector<glm::vec3> vertexFaceSum(numPoints, glm::vec3(0));
  std::vector<glm::vec3> vertexEdgeMidSum(numPoints, glm::vec3(0));
  std::vector<int> vertexEdgeCount(numPoints, 0);

  // Accumulate face point contributions
  for (int f = 0; f < numFaces; ++f) {
    for (int i = 0; i < 3; ++i) {
      int v = geo.indices[f * 3 + i];
      vertexFaceSum[v] += facePoints[f];
      vertexFaceCount[v]++;
    }
  }

  // Accumulate edge midpoint contributions
  for (const auto &[edge, data] : edgeData) {
    glm::vec3 mid = (geo.P[edge.first] + geo.P[edge.second]) * 0.5f;
    vertexEdgeMidSum[edge.first] += mid;
    vertexEdgeCount[edge.first]++;
    vertexEdgeMidSum[edge.second] += mid;
    vertexEdgeCount[edge.second]++;
  }

  // Compute new positions
  for (int v = 0; v < numPoints; ++v) {
    int n = vertexFaceCount[v];
    if (n == 0) {
      newVertexPositions[v] = geo.P[v];
      continue;
    }

    glm::vec3 F = vertexFaceSum[v] / static_cast<float>(n);
    glm::vec3 R = vertexEdgeMidSum[v] / static_cast<float>(vertexEdgeCount[v]);
    glm::vec3 P = geo.P[v];

    // Catmull-Clark formula: (F + 2R + (n-3)P) / n
    newVertexPositions[v] =
        (F + 2.0f * R + static_cast<float>(n - 3) * P) / static_cast<float>(n);
  }

  // Step 4: Build new geometry
  // Add moved original vertices
  for (int v = 0; v < numPoints; ++v) {
    result.P.push_back(newVertexPositions[v]);
  }

  // Add edge points
  int edgePointOffset = result.P.size();
  for (const auto &ep : edgePoints) {
    result.P.push_back(ep);
  }

  // Add face points
  int facePointOffset = result.P.size();
  for (const auto &fp : facePoints) {
    result.P.push_back(fp);
  }

  // Create new triangles (4 per original triangle)
  for (int f = 0; f < numFaces; ++f) {
    int v0 = geo.indices[f * 3];
    int v1 = geo.indices[f * 3 + 1];
    int v2 = geo.indices[f * 3 + 2];

    // Get edge indices
    auto getEdgeIdx = [&](int a, int b) -> int {
      auto edge = std::make_pair(std::min(a, b), std::max(a, b));
      return edgePointOffset + edgeData[edge].first;
    };

    int e01 = getEdgeIdx(v0, v1);
    int e12 = getEdgeIdx(v1, v2);
    int e20 = getEdgeIdx(v2, v0);
    int fc = facePointOffset + f;

    // Create 4 triangles from the 3 corner triangles and 1 center
    // Corner triangles
    result.indices.push_back(v0);
    result.indices.push_back(e01);
    result.indices.push_back(fc);
    result.indices.push_back(v0);
    result.indices.push_back(fc);
    result.indices.push_back(e20);

    result.indices.push_back(v1);
    result.indices.push_back(e12);
    result.indices.push_back(fc);
    result.indices.push_back(v1);
    result.indices.push_back(fc);
    result.indices.push_back(e01);

    result.indices.push_back(v2);
    result.indices.push_back(e20);
    result.indices.push_back(fc);
    result.indices.push_back(v2);
    result.indices.push_back(fc);
    result.indices.push_back(e12);
  }

  // Initialize normals
  result.N.resize(result.P.size(), glm::vec3(0, 1, 0));

  geo = result;
}

void SubdivideNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  m_output = *m_inputs[0]->cook();

  for (int i = 0; i < iterations; ++i) {
    subdivideOnce(m_output);
  }

  spdlog::debug("Subdivide: {} iterations, {} vertices, {} faces", iterations,
                m_output.P.size(), m_output.numFaces());
}

// --- BooleanNode ---

BooleanNode::BooleanNode() : Node("Boolean") {}

bool BooleanNode::pointInMesh(const glm::vec3 &point, const Geometry &mesh) {
  // Ray casting algorithm
  int intersections = 0;
  glm::vec3 rayDir(1, 0.0001f,
                   0.0001f); // Slightly off-axis to avoid edge cases

  for (size_t f = 0; f < mesh.indices.size(); f += 3) {
    glm::vec3 v0 = mesh.P[mesh.indices[f]];
    glm::vec3 v1 = mesh.P[mesh.indices[f + 1]];
    glm::vec3 v2 = mesh.P[mesh.indices[f + 2]];

    // Möller–Trumbore intersection
    glm::vec3 e1 = v1 - v0;
    glm::vec3 e2 = v2 - v0;
    glm::vec3 h = glm::cross(rayDir, e2);
    float a = glm::dot(e1, h);

    if (std::abs(a) < 1e-8f)
      continue;

    float f_ = 1.0f / a;
    glm::vec3 s = point - v0;
    float u = f_ * glm::dot(s, h);

    if (u < 0 || u > 1)
      continue;

    glm::vec3 q = glm::cross(s, e1);
    float v = f_ * glm::dot(rayDir, q);

    if (v < 0 || u + v > 1)
      continue;

    float t = f_ * glm::dot(e2, q);
    if (t > 0)
      intersections++;
  }

  return (intersections % 2) == 1;
}

void BooleanNode::doCook() {
  if (m_inputs.size() < 2) {
    if (!m_inputs.empty())
      m_output = *m_inputs[0]->cook();
    return;
  }

  Geometry geoA = *m_inputs[0]->cook();
  Geometry geoB = *m_inputs[1]->cook();
  m_output.clear();

  // Simplified boolean: classify and keep/reject faces based on containment
  // Real implementation would use proper CSG with intersection detection

  auto classifyAndCopy = [this](const Geometry &source, const Geometry &test,
                                Geometry &dest, bool keepInside) {
    for (size_t f = 0; f < source.indices.size(); f += 3) {
      glm::vec3 center =
          (source.P[source.indices[f]] + source.P[source.indices[f + 1]] +
           source.P[source.indices[f + 2]]) /
          3.0f;

      bool inside = pointInMesh(center, test);

      if (inside == keepInside) {
        uint32_t base = dest.P.size();
        dest.P.push_back(source.P[source.indices[f]]);
        dest.P.push_back(source.P[source.indices[f + 1]]);
        dest.P.push_back(source.P[source.indices[f + 2]]);
        dest.indices.push_back(base);
        dest.indices.push_back(base + 1);
        dest.indices.push_back(base + 2);
      }
    }
  };

  switch (operation) {
  case Operation::Union:
    classifyAndCopy(geoA, geoB, m_output, false);
    classifyAndCopy(geoB, geoA, m_output, false);
    break;
  case Operation::Intersection:
    classifyAndCopy(geoA, geoB, m_output, true);
    classifyAndCopy(geoB, geoA, m_output, true);
    break;
  case Operation::Subtract:
    classifyAndCopy(geoA, geoB, m_output, false);
    // Flip normals of B's inside faces
    size_t beforeB = m_output.indices.size();
    classifyAndCopy(geoB, geoA, m_output, true);
    // Flip winding of added faces
    for (size_t i = beforeB; i < m_output.indices.size(); i += 3) {
      std::swap(m_output.indices[i + 1], m_output.indices[i + 2]);
    }
    break;
  }

  m_output.N.resize(m_output.P.size(), glm::vec3(0, 1, 0));
  spdlog::debug("Boolean: {} result faces", m_output.numFaces());
}

// --- PolyExtrudeNode ---

PolyExtrudeNode::PolyExtrudeNode() : Node("PolyExtrude") {}

glm::vec3 PolyExtrudeNode::computeFaceNormal(const Geometry &geo,
                                             size_t faceIdx) {
  size_t i = faceIdx * 3;
  glm::vec3 v0 = geo.P[geo.indices[i]];
  glm::vec3 v1 = geo.P[geo.indices[i + 1]];
  glm::vec3 v2 = geo.P[geo.indices[i + 2]];
  return glm::normalize(glm::cross(v1 - v0, v2 - v0));
}

void PolyExtrudeNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  Geometry input = *m_inputs[0]->cook();
  m_output.clear();

  int numFaces = input.numFaces();

  for (int f = 0; f < numFaces; ++f) {
    size_t bi = f * 3;
    glm::vec3 v0 = input.P[input.indices[bi]];
    glm::vec3 v1 = input.P[input.indices[bi + 1]];
    glm::vec3 v2 = input.P[input.indices[bi + 2]];

    glm::vec3 normal = computeFaceNormal(input, f);
    glm::vec3 offset = normal * distance;

    // Apply inset
    glm::vec3 center = (v0 + v1 + v2) / 3.0f;
    if (inset > 0) {
      v0 = glm::mix(v0, center, inset);
      v1 = glm::mix(v1, center, inset);
      v2 = glm::mix(v2, center, inset);
    }

    // Extruded positions
    glm::vec3 v0e = v0 + offset;
    glm::vec3 v1e = v1 + offset;
    glm::vec3 v2e = v2 + offset;

    uint32_t base = m_output.P.size();

    if (outputBack) {
      // Original face (flipped)
      m_output.P.push_back(v0);
      m_output.P.push_back(v2);
      m_output.P.push_back(v1);
      m_output.indices.push_back(base);
      m_output.indices.push_back(base + 1);
      m_output.indices.push_back(base + 2);
      base += 3;
    }

    if (outputFront) {
      // Extruded face
      m_output.P.push_back(v0e);
      m_output.P.push_back(v1e);
      m_output.P.push_back(v2e);
      m_output.indices.push_back(base);
      m_output.indices.push_back(base + 1);
      m_output.indices.push_back(base + 2);
      base += 3;
    }

    if (outputSide) {
      // Side faces (3 quads = 6 triangles)
      auto addQuad = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d) {
        uint32_t b_ = m_output.P.size();
        m_output.P.push_back(a);
        m_output.P.push_back(b);
        m_output.P.push_back(c);
        m_output.P.push_back(d);
        m_output.indices.push_back(b_);
        m_output.indices.push_back(b_ + 1);
        m_output.indices.push_back(b_ + 2);
        m_output.indices.push_back(b_);
        m_output.indices.push_back(b_ + 2);
        m_output.indices.push_back(b_ + 3);
      };

      addQuad(v0, v1, v1e, v0e);
      addQuad(v1, v2, v2e, v1e);
      addQuad(v2, v0, v0e, v2e);
    }
  }

  m_output.N.resize(m_output.P.size(), glm::vec3(0, 1, 0));
  spdlog::debug("PolyExtrude: {} faces extruded, {} result faces", numFaces,
                m_output.numFaces());
}

// --- FuseNode ---

FuseNode::FuseNode() : Node("Fuse") {}

void FuseNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  Geometry input = *m_inputs[0]->cook();
  m_output.clear();

  // Build point groups (fused sets)
  std::vector<int> pointMapping(input.P.size(), -1);
  std::vector<glm::vec3> fusedPoints;

  for (size_t i = 0; i < input.P.size(); ++i) {
    if (pointMapping[i] >= 0)
      continue;

    glm::vec3 pos = input.P[i];
    int fusedIdx = fusedPoints.size();
    pointMapping[i] = fusedIdx;

    glm::vec3 avgPos = pos;
    int count = 1;

    // Find all nearby points
    for (size_t j = i + 1; j < input.P.size(); ++j) {
      if (pointMapping[j] >= 0)
        continue;

      if (glm::distance(pos, input.P[j]) < tolerance) {
        pointMapping[j] = fusedIdx;
        if (!snapToFirst) {
          avgPos += input.P[j];
          count++;
        }
      }
    }

    if (snapToFirst) {
      fusedPoints.push_back(pos);
    } else {
      fusedPoints.push_back(avgPos / static_cast<float>(count));
    }
  }

  m_output.P = fusedPoints;

  // Remap indices
  for (uint32_t idx : input.indices) {
    m_output.indices.push_back(pointMapping[idx]);
  }

  // Remove degenerate triangles (where all vertices map to same point)
  std::vector<uint32_t> cleanIndices;
  for (size_t i = 0; i < m_output.indices.size(); i += 3) {
    int a = m_output.indices[i];
    int b = m_output.indices[i + 1];
    int c = m_output.indices[i + 2];
    if (a != b && b != c && c != a) {
      cleanIndices.push_back(a);
      cleanIndices.push_back(b);
      cleanIndices.push_back(c);
    }
  }
  m_output.indices = cleanIndices;

  m_output.N.resize(m_output.P.size(), glm::vec3(0, 1, 0));
  spdlog::debug("Fuse: {} -> {} points", input.P.size(), m_output.P.size());
}

// --- CleanNode ---

CleanNode::CleanNode() : Node("Clean") {}

void CleanNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  m_output = *m_inputs[0]->cook();

  // Remove NaN positions
  if (removeNaN) {
    for (auto &p : m_output.P) {
      if (std::isnan(p.x) || std::isnan(p.y) || std::isnan(p.z)) {
        p = glm::vec3(0);
      }
    }
  }

  // Remove degenerate faces
  if (removeDegenerate) {
    std::vector<uint32_t> cleanIndices;
    for (size_t i = 0; i < m_output.indices.size(); i += 3) {
      glm::vec3 v0 = m_output.P[m_output.indices[i]];
      glm::vec3 v1 = m_output.P[m_output.indices[i + 1]];
      glm::vec3 v2 = m_output.P[m_output.indices[i + 2]];

      float area = 0.5f * glm::length(glm::cross(v1 - v0, v2 - v0));
      if (area > degenerateThreshold) {
        cleanIndices.push_back(m_output.indices[i]);
        cleanIndices.push_back(m_output.indices[i + 1]);
        cleanIndices.push_back(m_output.indices[i + 2]);
      }
    }
    m_output.indices = cleanIndices;
  }

  // Remove unused points
  if (removeUnused) {
    std::unordered_set<uint32_t> usedPoints;
    for (uint32_t idx : m_output.indices) {
      usedPoints.insert(idx);
    }

    std::vector<glm::vec3> newP;
    std::vector<int> mapping(m_output.P.size(), -1);

    for (size_t i = 0; i < m_output.P.size(); ++i) {
      if (usedPoints.count(i)) {
        mapping[i] = newP.size();
        newP.push_back(m_output.P[i]);
      }
    }

    for (auto &idx : m_output.indices) {
      idx = mapping[idx];
    }

    m_output.P = newP;
  }

  m_output.N.resize(m_output.P.size(), glm::vec3(0, 1, 0));
  spdlog::debug("Clean: {} faces, {} points", m_output.numFaces(),
                m_output.P.size());
}

// --- NormalNode ---

NormalNode::NormalNode() : Node("Normal") {}

void NormalNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  m_output = *m_inputs[0]->cook();
  m_output.N.resize(m_output.P.size(), glm::vec3(0));

  // Accumulate face normals to vertices
  for (size_t f = 0; f < m_output.indices.size(); f += 3) {
    uint32_t i0 = m_output.indices[f];
    uint32_t i1 = m_output.indices[f + 1];
    uint32_t i2 = m_output.indices[f + 2];

    glm::vec3 v0 = m_output.P[i0];
    glm::vec3 v1 = m_output.P[i1];
    glm::vec3 v2 = m_output.P[i2];

    glm::vec3 faceNormal = glm::cross(v1 - v0, v2 - v0);

    float weight = 1.0f;
    if (method == Method::FaceArea) {
      weight = glm::length(faceNormal) * 0.5f;
    } else if (method == Method::Angle) {
      // Use angle at each vertex
    }

    faceNormal = glm::normalize(faceNormal);

    m_output.N[i0] += faceNormal * weight;
    m_output.N[i1] += faceNormal * weight;
    m_output.N[i2] += faceNormal * weight;
  }

  // Normalize
  for (auto &n : m_output.N) {
    float len = glm::length(n);
    if (len > 1e-6f) {
      n /= len;
    } else {
      n = glm::vec3(0, 1, 0);
    }

    if (flipNormals) {
      n = -n;
    }
  }

  spdlog::debug("Normal: computed {} normals", m_output.N.size());
}

// --- UVProjectNode ---

UVProjectNode::UVProjectNode() : Node("UVProject") {}

void UVProjectNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  m_output = *m_inputs[0]->cook();
  m_output.uv.resize(m_output.P.size());

  for (size_t i = 0; i < m_output.P.size(); ++i) {
    glm::vec3 p = m_output.P[i] - center;
    glm::vec2 uv;

    switch (projection) {
    case ProjectionType::Planar:
      // Project along Y axis by default
      uv = glm::vec2(p.x, p.z);
      break;

    case ProjectionType::Cylindrical: {
      float theta = std::atan2(p.z, p.x);
      uv.x = (theta + 3.14159f) / (2.0f * 3.14159f);
      uv.y = p.y;
      break;
    }

    case ProjectionType::Spherical: {
      float r = glm::length(p);
      if (r > 1e-6f) {
        float theta = std::atan2(p.z, p.x);
        float phi = std::acos(p.y / r);
        uv.x = (theta + 3.14159f) / (2.0f * 3.14159f);
        uv.y = phi / 3.14159f;
      }
      break;
    }

    case ProjectionType::Box: {
      // Use dominant axis
      glm::vec3 absP = glm::abs(p);
      if (absP.x > absP.y && absP.x > absP.z) {
        uv = glm::vec2(p.z, p.y) * (p.x > 0 ? 1.0f : -1.0f);
      } else if (absP.y > absP.z) {
        uv = glm::vec2(p.x, p.z) * (p.y > 0 ? 1.0f : -1.0f);
      } else {
        uv = glm::vec2(p.x, p.y) * (p.z > 0 ? 1.0f : -1.0f);
      }
      break;
    }
    }

    m_output.uv[i] = uv * scale;
  }

  spdlog::debug("UVProject: {} UVs computed", m_output.uv.size());
}

// --- UVUnwrapNode ---

UVUnwrapNode::UVUnwrapNode() : Node("UVUnwrap") {}

void UVUnwrapNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  m_output = *m_inputs[0]->cook();

  // Simplified: just use planar projection for now
  // Real implementation would use LSCM/ABF algorithms
  m_output.uv.resize(m_output.P.size());

  // Compute bounding box
  glm::vec3 minB = m_output.P[0], maxB = m_output.P[0];
  for (const auto &p : m_output.P) {
    minB = glm::min(minB, p);
    maxB = glm::max(maxB, p);
  }
  glm::vec3 size = maxB - minB;

  // Find largest extent for projection
  int axis1 = 0, axis2 = 2; // XZ by default
  if (size.y > size.x && size.y > size.z) {
    axis1 = 0;
    axis2 = 2; // XZ
  } else if (size.x > size.z) {
    axis1 = 1;
    axis2 = 2; // YZ
  } else {
    axis1 = 0;
    axis2 = 1; // XY
  }

  for (size_t i = 0; i < m_output.P.size(); ++i) {
    glm::vec3 p = m_output.P[i] - minB;
    m_output.uv[i] = glm::vec2(size[axis1] > 0 ? p[axis1] / size[axis1] : 0,
                               size[axis2] > 0 ? p[axis2] / size[axis2] : 0);
  }

  spdlog::debug("UVUnwrap: {} UVs generated", m_output.uv.size());
}

// --- PolyBevelNode ---

PolyBevelNode::PolyBevelNode() : Node("PolyBevel") {}

void PolyBevelNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  // Simplified bevel: offset vertices along edge normals
  m_output = *m_inputs[0]->cook();

  // TODO: Implement proper edge beveling
  spdlog::debug("PolyBevel: placeholder implementation");
}

} // namespace kinetix
