#pragma once

#include "../kernel/Geometry.h"
#include <glm/glm.hpp>
#include <memory>
#include <string>
#include <vector>

namespace kinetix {

/**
 * @brief FEM element for finite element analysis.
 */
struct FEMElement {
  std::vector<int> nodeIndices;
  glm::mat3 Dm;
  glm::mat3 DmInv;
  float restVolume = 0.0f;
  int materialId = 0;
};

/**
 * @brief FEM material properties.
 */
struct FEMMaterial {
  std::string name;
  float youngModulus = 1000.0f;
  float poissonRatio = 0.3f;
  float density = 1000.0f;
  float damping = 0.1f;
  float fractureThreshold = 1e10f;

  float lambda() const {
    return youngModulus * poissonRatio /
           ((1 + poissonRatio) * (1 - 2 * poissonRatio));
  }
  float mu() const { return youngModulus / (2 * (1 + poissonRatio)); }
};

/**
 * @brief Stress tensor for fracture analysis.
 */
struct StressTensor {
  glm::mat3 stress;
  float vonMises = 0.0f;
  float maxPrincipal = 0.0f;
  glm::vec3 principalDirections[3];

  void computePrincipal();
};

/**
 * @brief FEM node with physical properties.
 */
struct FEMNode {
  glm::vec3 position;
  glm::vec3 velocity = {0, 0, 0};
  glm::vec3 force = {0, 0, 0};
  float mass = 1.0f;
  bool fixed = false;
};

/**
 * @brief Finite Element Method solver.
 */
class FEMSolver {
public:
  FEMSolver();

  std::vector<FEMNode> nodes;
  std::vector<FEMElement> elements;
  std::vector<FEMMaterial> materials;
  std::vector<StressTensor> elementStress;

  glm::vec3 gravity = {0, -9.81f, 0};
  float damping = 0.1f;
  int substeps = 10;
  bool enableFracture = false;

  void initializeFromMesh(const Geometry &mesh);
  void tetrahedralize();
  void computeRestState();

  void addMaterial(const FEMMaterial &mat);
  void setMaterialRegion(int elementStart, int elementEnd, int materialId);

  void step(float dt);
  void computeForces();
  void computeStress();
  void integratePositions(float dt);

  void applyGroundConstraint(float groundY = 0.0f);
  void fixNodes(const std::vector<int> &nodeIndices);
  void applyForce(int nodeIndex, const glm::vec3 &force);

  bool checkFracture(int elementIndex) const;
  void fracture(int elementIndex);
  std::vector<int> findFracturedElements() const;

  Geometry toGeometry() const;
  Geometry toStressVisualization() const;

private:
  glm::mat3 computeDeformationGradient(const FEMElement &elem) const;
  glm::mat3 computePiolaKirchhoff(const glm::mat3 &F,
                                  const FEMMaterial &mat) const;
};

/**
 * @brief Presets for common FEM setups.
 */
class FEMPresets {
public:
  static void setupSoftBody(FEMSolver &solver);
  static void setupRubber(FEMSolver &solver);
  static void setupMetal(FEMSolver &solver);
  static void setupGlass(FEMSolver &solver);
  static void setupJelly(FEMSolver &solver);
};

/**
 * @brief Fracture pattern generator.
 */
class FracturePattern {
public:
  enum class Type { Voronoi, Radial, Grid, Custom };
  Type type = Type::Voronoi;

  int numPieces = 10;
  glm::vec3 impactPoint = {0, 0, 0};
  float impactRadius = 1.0f;
  int seed = 0;

  std::vector<Geometry> fracture(const Geometry &mesh);

private:
  std::vector<glm::vec3> generateVoronoiPoints(const Geometry &mesh);
  Geometry clipMeshByPlane(const Geometry &mesh, const glm::vec4 &plane);
};

} // namespace kinetix
