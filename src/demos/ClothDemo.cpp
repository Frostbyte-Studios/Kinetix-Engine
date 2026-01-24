#include "ClothDemo.h"
#include <cmath>
#include <set>
#include <spdlog/spdlog.h>
#include <utility>

namespace kinetix {

// --- ClothDemoNode ---

ClothDemoNode::ClothDemoNode() : Node("ClothDemo") {
  // Default cotton preset
  applyPreset();
}

void ClothDemoNode::createClothMesh() {
  Geometry clothMesh;

  float dx = width / (resolutionX - 1);
  float dy = height / (resolutionY - 1);

  // Create vertices in grid pattern
  for (int j = 0; j < resolutionY; ++j) {
    for (int i = 0; i < resolutionX; ++i) {
      float x = position.x - width / 2 + i * dx;
      float y = position.y;
      float z = position.z - height / 2 + j * dy;

      clothMesh.P.push_back(glm::vec3(x, y, z));
      clothMesh.N.push_back(glm::vec3(0, 1, 0));

      // UV coordinates
      clothMesh.uv.push_back(
          glm::vec2(static_cast<float>(i) / (resolutionX - 1),
                    static_cast<float>(j) / (resolutionY - 1)));
    }
  }

  // Create triangles (quads split into two triangles)
  for (int j = 0; j < resolutionY - 1; ++j) {
    for (int i = 0; i < resolutionX - 1; ++i) {
      uint32_t idx = i + j * resolutionX;

      // First triangle
      clothMesh.indices.push_back(idx);
      clothMesh.indices.push_back(idx + 1);
      clothMesh.indices.push_back(idx + resolutionX);

      // Second triangle
      clothMesh.indices.push_back(idx + 1);
      clothMesh.indices.push_back(idx + resolutionX + 1);
      clothMesh.indices.push_back(idx + resolutionX);
    }
  }

  m_output = clothMesh;
}

void ClothDemoNode::applyPreset() {
  switch (preset) {
  case ClothPreset::Silk:
    m_solver.substeps = 12;
    m_solver.constraintIterations = 6;
    m_solver.damping = 0.005f;
    // Very compliant (stretchy, flowing)
    for (auto &c : m_solver.distanceConstraints) {
      c->compliance = 1.0f / 500.0f;
    }
    for (auto &c : m_solver.bendingConstraints) {
      c->compliance = 1.0f / 1.0f; // Very bendy
    }
    break;

  case ClothPreset::Cotton:
    m_solver.substeps = 8;
    m_solver.constraintIterations = 4;
    m_solver.damping = 0.01f;
    for (auto &c : m_solver.distanceConstraints) {
      c->compliance = 1.0f / 1000.0f;
    }
    for (auto &c : m_solver.bendingConstraints) {
      c->compliance = 1.0f / 10.0f;
    }
    break;

  case ClothPreset::Denim:
    m_solver.substeps = 6;
    m_solver.constraintIterations = 4;
    m_solver.damping = 0.02f;
    for (auto &c : m_solver.distanceConstraints) {
      c->compliance = 1.0f / 5000.0f;
    }
    for (auto &c : m_solver.bendingConstraints) {
      c->compliance = 1.0f / 100.0f;
    }
    break;

  case ClothPreset::Leather:
    m_solver.substeps = 4;
    m_solver.constraintIterations = 6;
    m_solver.damping = 0.05f;
    for (auto &c : m_solver.distanceConstraints) {
      c->compliance = 1.0f / 10000.0f;
    }
    for (auto &c : m_solver.bendingConstraints) {
      c->compliance = 1.0f / 500.0f;
    }
    break;

  case ClothPreset::Rubber:
    m_solver.substeps = 10;
    m_solver.constraintIterations = 4;
    m_solver.damping = 0.02f;
    for (auto &c : m_solver.distanceConstraints) {
      c->compliance = 1.0f / 2000.0f;
    }
    for (auto &c : m_solver.bendingConstraints) {
      c->compliance = 1.0f / 50.0f;
    }
    break;
  }
}

void ClothDemoNode::setupPins() {
  std::vector<int> pinnedVertices;

  if (pinTopEdge) {
    // Pin top edge (first row, with skip)
    for (int i = 0; i < resolutionX; i += pinSkip) {
      pinnedVertices.push_back(i);
    }
    // Always pin corners if pinning edge
    pinnedVertices.push_back(0);
    pinnedVertices.push_back(resolutionX - 1);
  } else if (pinCorners) {
    // Just corners
    pinnedVertices.push_back(0);               // Top-left
    pinnedVertices.push_back(resolutionX - 1); // Top-right
  }

  m_solver.pinPoints(pinnedVertices);
}

void ClothDemoNode::addSphereCollision() {
  if (!useSphere)
    return;

  // Add sphere collision constraints
  // For each point near the sphere, add constraint to push it out
  for (size_t i = 0; i < m_solver.positions.size(); ++i) {
    glm::vec3 &pos = m_solver.positions[i];
    glm::vec3 toCenter = pos - sphereCenter;
    float dist = glm::length(toCenter);

    if (dist < sphereRadius) {
      // Push point outside sphere
      if (dist > 1e-6f) {
        pos = sphereCenter + glm::normalize(toCenter) * (sphereRadius + 0.01f);
      } else {
        pos = sphereCenter + glm::vec3(0, sphereRadius + 0.01f, 0);
      }
    }
  }
}

void ClothDemoNode::initialize() {
  createClothMesh();

  // Setup input for solver
  m_solver.getInputs().clear();
  m_solver.getOutput() = m_output;

  // Initialize solver with our mesh
  m_solver.positions = m_output.P;
  m_solver.prevPositions = m_output.P;
  m_solver.velocities.resize(m_output.P.size(), glm::vec3(0));
  m_solver.invMass.resize(m_output.P.size(), 1.0f);

  // Create constraints from mesh topology
  m_solver.distanceConstraints.clear();
  m_solver.bendingConstraints.clear();

  // Distance constraints from edges
  std::set<std::pair<int, int>> edges;
  for (size_t i = 0; i < m_output.indices.size(); i += 3) {
    int a = m_output.indices[i];
    int b = m_output.indices[i + 1];
    int c = m_output.indices[i + 2];

    edges.insert({std::min(a, b), std::max(a, b)});
    edges.insert({std::min(b, c), std::max(b, c)});
    edges.insert({std::min(c, a), std::max(c, a)});
  }

  for (const auto &[a, b] : edges) {
    float len = glm::distance(m_output.P[a], m_output.P[b]);
    auto c = std::make_unique<DistanceConstraint>(a, b, len);
    m_solver.distanceConstraints.push_back(std::move(c));
  }

  // Ground plane
  m_solver.useGroundPlane = useGround;
  m_solver.groundY = groundY;

  // Apply preset physics
  applyPreset();

  // Setup pins
  setupPins();

  m_initialized = true;

  spdlog::info("ClothDemo initialized: {}x{} grid, {} vertices, {} constraints",
               resolutionX, resolutionY, m_output.P.size(),
               m_solver.distanceConstraints.size());
}

void ClothDemoNode::reset() {
  m_initialized = false;
  initialize();
}

void ClothDemoNode::doCook() {
  if (!m_initialized) {
    initialize();
  }

  // Add sphere collision during simulation
  if (useSphere) {
    addSphereCollision();
  }

  // Step simulation
  m_solver.step(m_solver.dt);

  // Update output geometry
  m_output.P = m_solver.positions;

  // Recompute normals based on deformed mesh
  for (size_t i = 0; i < m_output.P.size(); ++i) {
    m_output.N[i] = glm::vec3(0);
  }

  for (size_t i = 0; i < m_output.indices.size(); i += 3) {
    int a = m_output.indices[i];
    int b = m_output.indices[i + 1];
    int c = m_output.indices[i + 2];

    glm::vec3 ab = m_output.P[b] - m_output.P[a];
    glm::vec3 ac = m_output.P[c] - m_output.P[a];
    glm::vec3 normal = glm::normalize(glm::cross(ab, ac));

    m_output.N[a] += normal;
    m_output.N[b] += normal;
    m_output.N[c] += normal;
  }

  for (auto &n : m_output.N) {
    n = glm::normalize(n);
  }

  spdlog::debug("ClothDemo: {} vertices simulated", m_output.P.size());
}

// --- GridMeshNode ---

GridMeshNode::GridMeshNode() : Node("GridMesh") {}

void GridMeshNode::doCook() {
  m_output.clear();

  float dx = width / columns;
  float dz = height / rows;

  // Create grid vertices
  for (int j = 0; j <= rows; ++j) {
    for (int i = 0; i <= columns; ++i) {
      glm::vec3 pos;

      switch (orientation) {
      case Orientation::XY:
        pos = center + glm::vec3(-width / 2 + i * dx, -height / 2 + j * dz, 0);
        break;
      case Orientation::XZ:
        pos = center + glm::vec3(-width / 2 + i * dx, 0, -height / 2 + j * dz);
        break;
      case Orientation::YZ:
        pos = center + glm::vec3(0, -width / 2 + i * dx, -height / 2 + j * dz);
        break;
      }

      m_output.P.push_back(pos);
      m_output.N.push_back(glm::vec3(0, 1, 0));
      m_output.uv.push_back(glm::vec2(static_cast<float>(i) / columns,
                                      static_cast<float>(j) / rows));
    }
  }

  // Create triangles
  int vertsPerRow = columns + 1;
  for (int j = 0; j < rows; ++j) {
    for (int i = 0; i < columns; ++i) {
      uint32_t idx = i + j * vertsPerRow;

      m_output.indices.push_back(idx);
      m_output.indices.push_back(idx + 1);
      m_output.indices.push_back(idx + vertsPerRow);

      m_output.indices.push_back(idx + 1);
      m_output.indices.push_back(idx + vertsPerRow + 1);
      m_output.indices.push_back(idx + vertsPerRow);
    }
  }

  spdlog::debug("GridMesh: {} vertices, {} faces", m_output.P.size(),
                m_output.numFaces());
}

} // namespace kinetix
