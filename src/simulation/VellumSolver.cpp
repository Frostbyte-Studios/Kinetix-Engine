#include "VellumSolver.h"
#include <algorithm>
#include <cmath>
#include <set>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- DistanceConstraint ---

void DistanceConstraint::solve(std::vector<glm::vec3> &positions,
                               const std::vector<float> &invMass, float dt) {
  glm::vec3 &x1 = positions[p1];
  glm::vec3 &x2 = positions[p2];
  float w1 = invMass[p1];
  float w2 = invMass[p2];

  if (w1 + w2 < 1e-8f)
    return; // Both pinned

  glm::vec3 delta = x2 - x1;
  float dist = glm::length(delta);

  if (dist < 1e-6f)
    return;

  float C = dist - restLength; // Constraint value
  glm::vec3 gradC = delta / dist;

  // XPBD compliance
  float alpha = compliance / (dt * dt);
  float lambda = -C / (w1 + w2 + alpha);

  // Apply corrections
  x1 -= w1 * lambda * gradC;
  x2 += w2 * lambda * gradC;
}

// --- BendingConstraint ---

void BendingConstraint::solve(std::vector<glm::vec3> &positions,
                              const std::vector<float> &invMass, float dt) {
  glm::vec3 &x1 = positions[p1];
  glm::vec3 &x2 = positions[p2];
  glm::vec3 &x3 = positions[p3];
  glm::vec3 &x4 = positions[p4];

  // Edge vector
  glm::vec3 e = x2 - x1;
  float eLen = glm::length(e);
  if (eLen < 1e-6f)
    return;

  // Triangle normals
  glm::vec3 n1 = glm::cross(e, x3 - x1);
  glm::vec3 n2 = glm::cross(x4 - x1, e);

  float n1Len = glm::length(n1);
  float n2Len = glm::length(n2);
  if (n1Len < 1e-6f || n2Len < 1e-6f)
    return;

  n1 /= n1Len;
  n2 /= n2Len;

  // Dihedral angle
  float cosAngle = glm::clamp(glm::dot(n1, n2), -1.0f, 1.0f);
  float angle = std::acos(cosAngle);

  // Constraint value
  float C = angle - restAngle;
  if (std::abs(C) < 1e-6f)
    return;

  // Simplified gradient-based correction
  float w = invMass[p1] + invMass[p2] + invMass[p3] + invMass[p4];
  if (w < 1e-8f)
    return;

  float alpha = compliance / (dt * dt);
  float lambda = -C / (w + alpha);

  // Apply corrections to opposite vertices
  glm::vec3 correction1 = lambda * n1 * 0.5f;
  glm::vec3 correction2 = lambda * n2 * 0.5f;

  x3 += invMass[p3] * correction1;
  x4 += invMass[p4] * correction2;
}

// --- CollisionConstraint ---

void CollisionConstraint::solve(std::vector<glm::vec3> &positions,
                                const std::vector<float> &invMass, float dt) {
  glm::vec3 &x1 = positions[p1];
  glm::vec3 &x2 = positions[p2];
  float w1 = invMass[p1];
  float w2 = invMass[p2];

  if (w1 + w2 < 1e-8f)
    return;

  glm::vec3 delta = x2 - x1;
  float dist = glm::length(delta);

  if (dist >= minDistance || dist < 1e-6f)
    return;

  float C = dist - minDistance; // Negative when overlapping
  glm::vec3 gradC = delta / dist;

  float lambda = -C / (w1 + w2);

  x1 -= w1 * lambda * gradC;
  x2 += w2 * lambda * gradC;
}

// --- GroundPlaneConstraint ---

void GroundPlaneConstraint::solve(std::vector<glm::vec3> &positions,
                                  const std::vector<float> &invMass, float dt) {
  glm::vec3 &x = positions[particle];

  if (invMass[particle] < 1e-8f)
    return; // Pinned

  if (x.y < planeY) {
    x.y = planeY;
    // Could add friction here
  }
}

// --- SpatialHash ---

SpatialHash::SpatialHash(float cellSize) : m_cellSize(cellSize) {}

int64_t SpatialHash::hashPosition(const glm::vec3 &pos) const {
  int x = static_cast<int>(std::floor(pos.x / m_cellSize));
  int y = static_cast<int>(std::floor(pos.y / m_cellSize));
  int z = static_cast<int>(std::floor(pos.z / m_cellSize));

  // Simple hash combining
  return static_cast<int64_t>(x) * 73856093 ^
         static_cast<int64_t>(y) * 19349663 ^
         static_cast<int64_t>(z) * 83492791;
}

void SpatialHash::build(const std::vector<glm::vec3> &positions) {
  m_cells.clear();
  m_positions = positions;

  for (size_t i = 0; i < positions.size(); ++i) {
    int64_t hash = hashPosition(positions[i]);
    m_cells[hash].push_back(static_cast<int>(i));
  }
}

std::vector<int> SpatialHash::queryRadius(const glm::vec3 &pos,
                                          float radius) const {
  std::vector<int> result;

  int cellRadius = static_cast<int>(std::ceil(radius / m_cellSize));
  glm::vec3 center = pos;

  for (int dx = -cellRadius; dx <= cellRadius; ++dx) {
    for (int dy = -cellRadius; dy <= cellRadius; ++dy) {
      for (int dz = -cellRadius; dz <= cellRadius; ++dz) {
        glm::vec3 cellPos = center + glm::vec3(dx, dy, dz) * m_cellSize;
        int64_t hash = hashPosition(cellPos);

        auto it = m_cells.find(hash);
        if (it != m_cells.end()) {
          for (int idx : it->second) {
            float dist = glm::distance(m_positions[idx], center);
            if (dist <= radius) {
              result.push_back(idx);
            }
          }
        }
      }
    }
  }

  return result;
}

std::vector<std::pair<int, int>>
SpatialHash::queryAllPairs(float radius) const {
  std::set<std::pair<int, int>> pairs;

  for (const auto &[hash, indices] : m_cells) {
    // Check within same cell
    for (size_t i = 0; i < indices.size(); ++i) {
      for (size_t j = i + 1; j < indices.size(); ++j) {
        float dist =
            glm::distance(m_positions[indices[i]], m_positions[indices[j]]);
        if (dist <= radius) {
          pairs.insert({std::min(indices[i], indices[j]),
                        std::max(indices[i], indices[j])});
        }
      }
    }

    // Check neighboring cells (simplified - just check all)
    for (int idx : indices) {
      auto neighbors = queryRadius(m_positions[idx], radius);
      for (int neighbor : neighbors) {
        if (neighbor != idx) {
          pairs.insert({std::min(idx, neighbor), std::max(idx, neighbor)});
        }
      }
    }
  }

  return std::vector<std::pair<int, int>>(pairs.begin(), pairs.end());
}

// --- VellumSolverNode ---

VellumSolverNode::VellumSolverNode() : Node("VellumSolver") {}

void VellumSolverNode::initialize() {
  if (m_inputs.empty()) {
    spdlog::warn("VellumSolver requires input geometry");
    return;
  }

  Geometry *inputGeo = m_inputs[0]->cook();

  // Copy positions
  positions = inputGeo->P;
  prevPositions = positions;
  velocities.resize(positions.size(), glm::vec3(0));
  invMass.resize(positions.size(), 1.0f);

  // Create constraints from mesh topology
  createDistanceConstraints();
  createBendingConstraints();

  m_initialized = true;
  m_accumulatedTime = 0.0f;

  spdlog::info("VellumSolver initialized: {} particles, {} distance "
               "constraints, {} bending constraints",
               positions.size(), distanceConstraints.size(),
               bendingConstraints.size());
}

void VellumSolverNode::reset() {
  if (!m_inputs.empty()) {
    Geometry *inputGeo = m_inputs[0]->cook();
    positions = inputGeo->P;
  }
  prevPositions = positions;
  std::fill(velocities.begin(), velocities.end(), glm::vec3(0));
  m_accumulatedTime = 0.0f;
}

void VellumSolverNode::createDistanceConstraints(float stiffness) {
  distanceConstraints.clear();

  if (m_inputs.empty())
    return;
  Geometry *geo = m_inputs[0]->cook();

  // Create edge set from triangles
  std::set<std::pair<int, int>> edges;
  for (size_t i = 0; i < geo->indices.size(); i += 3) {
    int a = geo->indices[i];
    int b = geo->indices[i + 1];
    int c = geo->indices[i + 2];

    edges.insert({std::min(a, b), std::max(a, b)});
    edges.insert({std::min(b, c), std::max(b, c)});
    edges.insert({std::min(c, a), std::max(c, a)});
  }

  // Create constraints
  for (const auto &[a, b] : edges) {
    float len = glm::distance(geo->P[a], geo->P[b]);
    auto c = std::make_unique<DistanceConstraint>(a, b, len);
    c->compliance = 1.0f / stiffness;
    distanceConstraints.push_back(std::move(c));
  }
}

void VellumSolverNode::createBendingConstraints(float stiffness) {
  bendingConstraints.clear();

  if (m_inputs.empty())
    return;
  Geometry *geo = m_inputs[0]->cook();

  // Build edge-to-triangle map
  std::unordered_map<int64_t, std::vector<int>> edgeTriangles;

  auto edgeHash = [](int a, int b) -> int64_t {
    return static_cast<int64_t>(std::min(a, b)) << 32 | std::max(a, b);
  };

  int numTris = geo->indices.size() / 3;
  for (int t = 0; t < numTris; ++t) {
    int a = geo->indices[t * 3];
    int b = geo->indices[t * 3 + 1];
    int c = geo->indices[t * 3 + 2];

    edgeTriangles[edgeHash(a, b)].push_back(t);
    edgeTriangles[edgeHash(b, c)].push_back(t);
    edgeTriangles[edgeHash(c, a)].push_back(t);
  }

  // Find shared edges (edges with 2 triangles)
  for (const auto &[hash, tris] : edgeTriangles) {
    if (tris.size() != 2)
      continue;

    int t1 = tris[0];
    int t2 = tris[1];

    // Get shared edge vertices
    int e1 = static_cast<int>(hash >> 32);
    int e2 = static_cast<int>(hash & 0xFFFFFFFF);

    // Find opposite vertices
    auto findOpposite = [&](int triIdx, int ea, int eb) -> int {
      int a = geo->indices[triIdx * 3];
      int b = geo->indices[triIdx * 3 + 1];
      int c = geo->indices[triIdx * 3 + 2];
      if (a != ea && a != eb)
        return a;
      if (b != ea && b != eb)
        return b;
      return c;
    };

    int opp1 = findOpposite(t1, e1, e2);
    int opp2 = findOpposite(t2, e1, e2);

    // Calculate rest angle
    glm::vec3 edge = geo->P[e2] - geo->P[e1];
    glm::vec3 n1 = glm::normalize(glm::cross(edge, geo->P[opp1] - geo->P[e1]));
    glm::vec3 n2 = glm::normalize(glm::cross(geo->P[opp2] - geo->P[e1], edge));
    float angle = std::acos(glm::clamp(glm::dot(n1, n2), -1.0f, 1.0f));

    auto c = std::make_unique<BendingConstraint>(e1, e2, opp1, opp2, angle);
    c->compliance = 1.0f / stiffness;
    bendingConstraints.push_back(std::move(c));
  }
}

void VellumSolverNode::pinPoints(const std::vector<int> &indices) {
  for (int idx : indices) {
    if (idx >= 0 && idx < invMass.size()) {
      invMass[idx] = 0.0f;
    }
  }
}

void VellumSolverNode::step(float deltaTime) {
  if (!m_initialized) {
    initialize();
  }

  float subDt = deltaTime / static_cast<float>(substeps);

  for (int s = 0; s < substeps; ++s) {
    predictPositions(subDt);
    detectCollisions();

    for (int iter = 0; iter < constraintIterations; ++iter) {
      solveConstraints();
    }

    updateVelocities(subDt);
  }
}

void VellumSolverNode::predictPositions(float dt) {
  for (size_t i = 0; i < positions.size(); ++i) {
    if (invMass[i] > 0) {
      velocities[i] += gravity * dt;
      prevPositions[i] = positions[i];
      positions[i] += velocities[i] * dt;
    }
  }
}

void VellumSolverNode::solveConstraints() {
  float dt = this->dt / substeps;

  // Distance constraints
  for (auto &c : distanceConstraints) {
    c->solve(positions, invMass, dt);
  }

  // Bending constraints
  for (auto &c : bendingConstraints) {
    c->solve(positions, invMass, dt);
  }

  // Collision constraints
  for (auto &c : collisionConstraints) {
    c->solve(positions, invMass, dt);
  }

  // Ground constraints
  for (auto &c : groundConstraints) {
    c->solve(positions, invMass, dt);
  }
}

void VellumSolverNode::detectCollisions() {
  collisionConstraints.clear();

  if (useGroundPlane) {
    groundConstraints.clear();
    for (size_t i = 0; i < positions.size(); ++i) {
      if (positions[i].y < groundY + collisionRadius) {
        groundConstraints.push_back(
            std::make_unique<GroundPlaneConstraint>(i, groundY));
      }
    }
  }

  if (enableSelfCollision) {
    m_spatialHash.build(positions);
    auto pairs = m_spatialHash.queryAllPairs(collisionRadius * 2);

    for (const auto &[a, b] : pairs) {
      collisionConstraints.push_back(
          std::make_unique<CollisionConstraint>(a, b, collisionRadius * 2));
    }
  }
}

void VellumSolverNode::updateVelocities(float dt) {
  for (size_t i = 0; i < positions.size(); ++i) {
    if (invMass[i] > 0) {
      velocities[i] = (positions[i] - prevPositions[i]) / dt;
      velocities[i] *= (1.0f - damping);
    }
  }
}

void VellumSolverNode::updateGeometry() {
  m_output.P = positions;

  // Copy normals and other data from input if available
  if (!m_inputs.empty()) {
    Geometry *inputGeo = m_inputs[0]->cook();
    m_output.N = inputGeo->N;
    m_output.indices = inputGeo->indices;
    m_output.uv = inputGeo->uv;
  }

  // Add velocity attribute
  auto &vel = m_output.createPointAttrib<glm::vec3>("v");
  for (size_t i = 0; i < velocities.size(); ++i) {
    vel[i] = velocities[i];
  }
}

void VellumSolverNode::doCook() {
  step(dt);
  updateGeometry();
  spdlog::debug("VellumSolver: {} particles simulated", positions.size());
}

// --- VellumConstraintsNode ---

VellumConstraintsNode::VellumConstraintsNode() : Node("VellumConstraints") {}

void VellumConstraintsNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  m_output = *m_inputs[0]->cook();
  spdlog::debug("VellumConstraints: {} type configured",
                type == ConstraintType::Cloth ? "Cloth" : "Other");
}

} // namespace kinetix
