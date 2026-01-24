#include "FEM.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- StressTensor ---

void StressTensor::computePrincipal() {
  float trace = stress[0][0] + stress[1][1] + stress[2][2];
  float I1 = trace;
  float I2 = stress[0][0] * stress[1][1] + stress[1][1] * stress[2][2] +
             stress[2][2] * stress[0][0] - stress[0][1] * stress[1][0] -
             stress[1][2] * stress[2][1] - stress[2][0] * stress[0][2];
  float I3 = glm::determinant(stress);

  float p = I1 / 3.0f;
  float q = (I1 * I1 / 3.0f - I2) / 2.0f;
  float r = (I1 * I1 * I1 / 27.0f - I1 * I2 / 6.0f + I3 / 2.0f);

  float discriminant = q * q * q - r * r;

  if (discriminant >= 0) {
    float theta = std::acos(r / std::pow(q, 1.5f)) / 3.0f;
    float sqrtQ = std::sqrt(q);

    float s1 = 2 * sqrtQ * std::cos(theta) + p;
    float s2 = 2 * sqrtQ * std::cos(theta - 2.0f * 3.14159f / 3.0f) + p;
    float s3 = 2 * sqrtQ * std::cos(theta + 2.0f * 3.14159f / 3.0f) + p;

    maxPrincipal = std::max({s1, s2, s3});
  } else {
    maxPrincipal = trace / 3.0f;
  }

  vonMises = std::sqrt(0.5f * (std::pow(stress[0][0] - stress[1][1], 2) +
                               std::pow(stress[1][1] - stress[2][2], 2) +
                               std::pow(stress[2][2] - stress[0][0], 2) +
                               6.0f * (stress[0][1] * stress[0][1] +
                                       stress[1][2] * stress[1][2] +
                                       stress[2][0] * stress[2][0])));
}

// --- FEMSolver ---

FEMSolver::FEMSolver() { materials.push_back(FEMMaterial()); }

void FEMSolver::initializeFromMesh(const Geometry &mesh) {
  nodes.clear();
  for (const auto &p : mesh.P) {
    FEMNode node;
    node.position = p;
    node.mass = 1.0f;
    nodes.push_back(node);
  }

  tetrahedralize();
  computeRestState();

  spdlog::info("FEMSolver: initialized with {} nodes, {} elements",
               nodes.size(), elements.size());
}

void FEMSolver::tetrahedralize() {
  elements.clear();

  if (nodes.size() < 4)
    return;

  glm::vec3 minP(1e10f), maxP(-1e10f);
  for (const auto &node : nodes) {
    minP = glm::min(minP, node.position);
    maxP = glm::max(maxP, node.position);
  }
  glm::vec3 center = (minP + maxP) * 0.5f;
  glm::vec3 size = maxP - minP;

  int gridX = std::max(2, static_cast<int>(size.x / 0.5f));
  int gridY = std::max(2, static_cast<int>(size.y / 0.5f));
  int gridZ = std::max(2, static_cast<int>(size.z / 0.5f));

  for (size_t i = 0; i + 3 < nodes.size(); i += 4) {
    FEMElement elem;
    elem.nodeIndices = {static_cast<int>(i), static_cast<int>(i + 1),
                        static_cast<int>(i + 2), static_cast<int>(i + 3)};
    elem.materialId = 0;
    elements.push_back(elem);
  }

  if (elements.empty() && nodes.size() >= 4) {
    FEMElement elem;
    elem.nodeIndices = {0, 1, 2, 3};
    elem.materialId = 0;
    elements.push_back(elem);
  }
}

void FEMSolver::computeRestState() {
  elementStress.resize(elements.size());

  for (auto &elem : elements) {
    if (elem.nodeIndices.size() < 4)
      continue;

    glm::vec3 p0 = nodes[elem.nodeIndices[0]].position;
    glm::vec3 p1 = nodes[elem.nodeIndices[1]].position;
    glm::vec3 p2 = nodes[elem.nodeIndices[2]].position;
    glm::vec3 p3 = nodes[elem.nodeIndices[3]].position;

    elem.Dm = glm::mat3(p1 - p0, p2 - p0, p3 - p0);
    elem.DmInv = glm::inverse(elem.Dm);

    elem.restVolume = std::abs(glm::determinant(elem.Dm)) / 6.0f;
  }

  float totalMass = 0;
  for (auto &node : nodes) {
    node.mass = 0;
  }

  for (const auto &elem : elements) {
    const auto &mat = materials[elem.materialId];
    float elemMass = elem.restVolume * mat.density;

    for (int idx : elem.nodeIndices) {
      nodes[idx].mass += elemMass / elem.nodeIndices.size();
    }
    totalMass += elemMass;
  }

  spdlog::debug("FEMSolver: total mass = {}", totalMass);
}

void FEMSolver::addMaterial(const FEMMaterial &mat) {
  materials.push_back(mat);
}

void FEMSolver::setMaterialRegion(int elementStart, int elementEnd,
                                  int materialId) {
  for (int i = elementStart; i < elementEnd && i < elements.size(); ++i) {
    elements[i].materialId = materialId;
  }
}

glm::mat3 FEMSolver::computeDeformationGradient(const FEMElement &elem) const {
  glm::vec3 p0 = nodes[elem.nodeIndices[0]].position;
  glm::vec3 p1 = nodes[elem.nodeIndices[1]].position;
  glm::vec3 p2 = nodes[elem.nodeIndices[2]].position;
  glm::vec3 p3 = nodes[elem.nodeIndices[3]].position;

  glm::mat3 Ds(p1 - p0, p2 - p0, p3 - p0);
  return Ds * elem.DmInv;
}

glm::mat3 FEMSolver::computePiolaKirchhoff(const glm::mat3 &F,
                                           const FEMMaterial &mat) const {
  float mu = mat.mu();
  float lambda = mat.lambda();

  float J = glm::determinant(F);
  glm::mat3 Finv = glm::inverse(F);
  glm::mat3 FinvT = glm::transpose(Finv);

  glm::mat3 P = mu * (F - FinvT) + lambda * std::log(J) * FinvT;

  return P;
}

void FEMSolver::computeForces() {
  for (auto &node : nodes) {
    node.force = glm::vec3(0);
    if (!node.fixed) {
      node.force = gravity * node.mass;
    }
  }

  for (size_t e = 0; e < elements.size(); ++e) {
    const auto &elem = elements[e];
    if (elem.nodeIndices.size() < 4)
      continue;

    const auto &mat = materials[elem.materialId];

    glm::mat3 F = computeDeformationGradient(elem);
    glm::mat3 P = computePiolaKirchhoff(F, mat);

    elementStress[e].stress = P * glm::transpose(F) / glm::determinant(F);
    elementStress[e].computePrincipal();

    glm::mat3 H = -elem.restVolume * P * glm::transpose(elem.DmInv);

    glm::vec3 f1 = glm::vec3(H[0]);
    glm::vec3 f2 = glm::vec3(H[1]);
    glm::vec3 f3 = glm::vec3(H[2]);
    glm::vec3 f0 = -(f1 + f2 + f3);

    nodes[elem.nodeIndices[0]].force += f0;
    nodes[elem.nodeIndices[1]].force += f1;
    nodes[elem.nodeIndices[2]].force += f2;
    nodes[elem.nodeIndices[3]].force += f3;
  }
}

void FEMSolver::computeStress() {
  for (size_t e = 0; e < elements.size(); ++e) {
    const auto &elem = elements[e];
    if (elem.nodeIndices.size() < 4)
      continue;

    glm::mat3 F = computeDeformationGradient(elem);
    glm::mat3 P = computePiolaKirchhoff(F, materials[elem.materialId]);

    elementStress[e].stress = P * glm::transpose(F) / glm::determinant(F);
    elementStress[e].computePrincipal();
  }
}

void FEMSolver::integratePositions(float dt) {
  for (auto &node : nodes) {
    if (node.fixed)
      continue;

    glm::vec3 acceleration = node.force / node.mass;
    node.velocity += acceleration * dt;
    node.velocity *= (1.0f - damping);
    node.position += node.velocity * dt;
  }
}

void FEMSolver::step(float dt) {
  float subDt = dt / substeps;

  for (int s = 0; s < substeps; ++s) {
    computeForces();
    integratePositions(subDt);

    if (enableFracture) {
      auto fractured = findFracturedElements();
      for (int idx : fractured) {
        fracture(idx);
      }
    }
  }
}

void FEMSolver::applyGroundConstraint(float groundY) {
  for (auto &node : nodes) {
    if (node.position.y < groundY) {
      node.position.y = groundY;
      node.velocity.y = std::max(0.0f, node.velocity.y);
    }
  }
}

void FEMSolver::fixNodes(const std::vector<int> &nodeIndices) {
  for (int idx : nodeIndices) {
    if (idx >= 0 && idx < nodes.size()) {
      nodes[idx].fixed = true;
    }
  }
}

void FEMSolver::applyForce(int nodeIndex, const glm::vec3 &force) {
  if (nodeIndex >= 0 && nodeIndex < nodes.size()) {
    nodes[nodeIndex].force += force;
  }
}

bool FEMSolver::checkFracture(int elementIndex) const {
  if (elementIndex < 0 || elementIndex >= elements.size())
    return false;

  const auto &elem = elements[elementIndex];
  const auto &mat = materials[elem.materialId];
  const auto &stress = elementStress[elementIndex];

  return stress.vonMises > mat.fractureThreshold ||
         stress.maxPrincipal > mat.fractureThreshold;
}

void FEMSolver::fracture(int elementIndex) {
  if (elementIndex < 0 || elementIndex >= elements.size())
    return;

  elements.erase(elements.begin() + elementIndex);
  elementStress.erase(elementStress.begin() + elementIndex);

  spdlog::debug("FEMSolver: fractured element {}", elementIndex);
}

std::vector<int> FEMSolver::findFracturedElements() const {
  std::vector<int> fractured;
  for (size_t i = 0; i < elements.size(); ++i) {
    if (checkFracture(i)) {
      fractured.push_back(i);
    }
  }
  return fractured;
}

Geometry FEMSolver::toGeometry() const {
  Geometry geo;

  for (const auto &node : nodes) {
    geo.P.push_back(node.position);
  }

  for (const auto &elem : elements) {
    if (elem.nodeIndices.size() >= 4) {
      int i0 = elem.nodeIndices[0];
      int i1 = elem.nodeIndices[1];
      int i2 = elem.nodeIndices[2];
      int i3 = elem.nodeIndices[3];

      geo.indices.push_back(i0);
      geo.indices.push_back(i1);
      geo.indices.push_back(i2);
      geo.indices.push_back(i0);
      geo.indices.push_back(i2);
      geo.indices.push_back(i3);
      geo.indices.push_back(i0);
      geo.indices.push_back(i1);
      geo.indices.push_back(i3);
      geo.indices.push_back(i1);
      geo.indices.push_back(i2);
      geo.indices.push_back(i3);
    }
  }

  geo.N.resize(geo.P.size(), glm::vec3(0, 1, 0));
  return geo;
}

Geometry FEMSolver::toStressVisualization() const {
  Geometry geo = toGeometry();
  geo.Cd.resize(geo.P.size(), glm::vec3(0));

  std::vector<int> nodeCount(nodes.size(), 0);

  for (size_t e = 0; e < elements.size(); ++e) {
    const auto &elem = elements[e];
    float stress = elementStress[e].vonMises /
                   materials[elem.materialId].fractureThreshold;
    stress = std::clamp(stress, 0.0f, 1.0f);

    glm::vec3 color = glm::mix(glm::vec3(0, 0, 1), glm::vec3(1, 0, 0), stress);

    for (int idx : elem.nodeIndices) {
      geo.Cd[idx] += color;
      nodeCount[idx]++;
    }
  }

  for (size_t i = 0; i < geo.Cd.size(); ++i) {
    if (nodeCount[i] > 0) {
      geo.Cd[i] /= static_cast<float>(nodeCount[i]);
    }
  }

  return geo;
}

// --- FEMPresets ---

void FEMPresets::setupSoftBody(FEMSolver &solver) {
  if (solver.materials.empty())
    solver.addMaterial(FEMMaterial());
  auto &mat = solver.materials[0];
  mat.youngModulus = 500.0f;
  mat.poissonRatio = 0.45f;
  mat.density = 500.0f;
  mat.damping = 0.2f;
}

void FEMPresets::setupRubber(FEMSolver &solver) {
  if (solver.materials.empty())
    solver.addMaterial(FEMMaterial());
  auto &mat = solver.materials[0];
  mat.youngModulus = 1000.0f;
  mat.poissonRatio = 0.49f;
  mat.density = 1100.0f;
  mat.damping = 0.1f;
}

void FEMPresets::setupMetal(FEMSolver &solver) {
  if (solver.materials.empty())
    solver.addMaterial(FEMMaterial());
  auto &mat = solver.materials[0];
  mat.youngModulus = 200000.0f;
  mat.poissonRatio = 0.3f;
  mat.density = 7800.0f;
  mat.damping = 0.01f;
  mat.fractureThreshold = 500.0f;
}

void FEMPresets::setupGlass(FEMSolver &solver) {
  if (solver.materials.empty())
    solver.addMaterial(FEMMaterial());
  auto &mat = solver.materials[0];
  mat.youngModulus = 70000.0f;
  mat.poissonRatio = 0.22f;
  mat.density = 2500.0f;
  mat.damping = 0.001f;
  mat.fractureThreshold = 50.0f;
}

void FEMPresets::setupJelly(FEMSolver &solver) {
  if (solver.materials.empty())
    solver.addMaterial(FEMMaterial());
  auto &mat = solver.materials[0];
  mat.youngModulus = 100.0f;
  mat.poissonRatio = 0.48f;
  mat.density = 800.0f;
  mat.damping = 0.3f;
}

// --- FracturePattern ---

std::vector<glm::vec3>
FracturePattern::generateVoronoiPoints(const Geometry &mesh) {
  std::vector<glm::vec3> points;
  std::mt19937 rng(seed);

  glm::vec3 minP(1e10f), maxP(-1e10f);
  for (const auto &p : mesh.P) {
    minP = glm::min(minP, p);
    maxP = glm::max(maxP, p);
  }

  std::uniform_real_distribution<float> distX(minP.x, maxP.x);
  std::uniform_real_distribution<float> distY(minP.y, maxP.y);
  std::uniform_real_distribution<float> distZ(minP.z, maxP.z);

  for (int i = 0; i < numPieces; ++i) {
    points.push_back(glm::vec3(distX(rng), distY(rng), distZ(rng)));
  }

  return points;
}

Geometry FracturePattern::clipMeshByPlane(const Geometry &mesh,
                                          const glm::vec4 &plane) {
  Geometry result;

  for (const auto &p : mesh.P) {
    float dist = glm::dot(glm::vec3(plane), p) + plane.w;
    if (dist >= 0) {
      result.P.push_back(p);
    }
  }

  result.N.resize(result.P.size(), glm::vec3(0, 1, 0));
  return result;
}

std::vector<Geometry> FracturePattern::fracture(const Geometry &mesh) {
  std::vector<Geometry> pieces;

  if (type == Type::Voronoi) {
    auto sites = generateVoronoiPoints(mesh);

    for (size_t i = 0; i < sites.size(); ++i) {
      Geometry piece;
      piece.P = mesh.P;
      piece.indices = mesh.indices;
      piece.N = mesh.N;

      for (size_t j = 0; j < sites.size(); ++j) {
        if (i == j)
          continue;

        glm::vec3 midpoint = (sites[i] + sites[j]) * 0.5f;
        glm::vec3 normal = glm::normalize(sites[j] - sites[i]);
        glm::vec4 plane(normal, -glm::dot(normal, midpoint));

        piece = clipMeshByPlane(piece, plane);
      }

      if (!piece.P.empty()) {
        pieces.push_back(piece);
      }
    }
  }

  spdlog::info("FracturePattern: created {} pieces", pieces.size());
  return pieces;
}

} // namespace kinetix
