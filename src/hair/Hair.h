#pragma once

#include "../kernel/Geometry.h"
#include <glm/glm.hpp>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace kinetix {

/**
 * @brief Single hair strand represented as a curve.
 */
struct HairStrand {
  std::vector<glm::vec3> points;
  std::vector<glm::vec3> velocities;
  std::vector<float> thickness;
  glm::vec3 rootPosition;
  glm::vec3 rootNormal;
  int rootPrimID = -1;
  float length = 1.0f;
  float stiffness = 0.5f;
  float damping = 0.1f;
};

/**
 * @brief Guide curve for hair generation.
 */
struct GuideCurve {
  std::vector<glm::vec3> points;
  glm::vec3 rootPosition;
  glm::vec3 rootNormal;
  float influence = 1.0f;
};

/**
 * @brief Hair groom parameters.
 */
struct GroomParams {
  int segments = 10;
  float length = 1.0f;
  float lengthVariance = 0.2f;
  float thickness = 0.01f;
  float thicknessTip = 0.001f;
  float density = 100.0f;
  float stiffness = 0.5f;
  float stiffnessVariance = 0.1f;

  float clumpStrength = 0.3f;
  int clumpCount = 10;
  float clumpRadius = 0.5f;

  float frizz = 0.1f;
  float frizzFrequency = 10.0f;

  float curlStrength = 0.0f;
  float curlFrequency = 3.0f;

  glm::vec3 gravity = {0, -9.81f, 0};
};

/**
 * @brief Hair generation and grooming system.
 */
class HairSystem {
public:
  HairSystem();

  std::vector<HairStrand> strands;
  std::vector<GuideCurve> guides;
  GroomParams params;

  Geometry *scalp = nullptr;

  void generateFromScalp(const Geometry &scalpMesh, int numStrands);
  void generateFromGuides(const std::vector<GuideCurve> &guides,
                          int strandsPerGuide);

  void applyClumping();
  void applyFrizz(float seed = 0.0f);
  void applyCurl();
  void applyBrush(const glm::vec3 &position, const glm::vec3 &direction,
                  float radius, float strength);
  void applyLengthScale(float scale);
  void applyThicknessScale(float scale);

  void interpolateFromGuides();

  Geometry toGeometry() const;
  Geometry toRenderCurves() const;

private:
  std::mt19937 m_rng;

  glm::vec3 randomPointOnTriangle(const glm::vec3 &a, const glm::vec3 &b,
                                  const glm::vec3 &c);
  float noise1D(float x) const;
};

/**
 * @brief Hair dynamics solver.
 */
class HairSolver {
public:
  HairSolver();

  HairSystem *hairSystem = nullptr;

  glm::vec3 gravity = {0, -9.81f, 0};
  glm::vec3 wind = {0, 0, 0};
  float windTurbulence = 0.3f;

  float globalStiffness = 0.5f;
  float globalDamping = 0.1f;
  float friction = 0.5f;

  int constraintIterations = 4;
  int substeps = 4;

  Geometry *collisionMesh = nullptr;
  float collisionPadding = 0.01f;

  void initialize();
  void step(float dt);
  void reset();

private:
  std::vector<std::vector<float>> m_restLengths;
  std::mt19937 m_rng;
  float m_time = 0.0f;

  void applyExternalForces(float dt);
  void integrate(float dt);
  void solveConstraints();
  void handleCollisions();

  bool pointInMesh(const glm::vec3 &point, const Geometry &mesh);
  glm::vec3 closestPointOnMesh(const glm::vec3 &point, const Geometry &mesh);
};

/**
 * @brief Hair rendering utilities.
 */
class HairRenderer {
public:
  HairRenderer();

  int widthSegments = 3;
  bool generateUVs = true;
  bool generateNormals = true;

  Geometry generateRibbons(const HairSystem &hair,
                           const glm::vec3 &cameraPos) const;
  Geometry generateTubes(const HairSystem &hair, int radialSegments = 4) const;
  Geometry generateCards(const HairSystem &hair, float cardWidth = 0.05f) const;
};

} // namespace kinetix
