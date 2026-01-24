#pragma once

#include "../graph/Node.h"
#include <glm/glm.hpp>
#include <memory>
#include <unordered_map>
#include <vector>

namespace kinetix {

/**
 * @brief A constraint in the XPBD system.
 */
class Constraint {
public:
  virtual ~Constraint() = default;

  /// Solve the constraint, modifying particle positions
  virtual void solve(std::vector<glm::vec3> &positions,
                     const std::vector<float> &invMass, float dt) = 0;

  /// Get constraint type name
  virtual const char *typeName() const = 0;

  float compliance = 0.0f; // Stiffness^-1 (0 = infinitely stiff)
};

/**
 * @brief Distance constraint - maintains edge length.
 */
class DistanceConstraint : public Constraint {
public:
  int p1 = 0;
  int p2 = 0;
  float restLength = 1.0f;

  DistanceConstraint(int a, int b, float length)
      : p1(a), p2(b), restLength(length) {}

  void solve(std::vector<glm::vec3> &positions,
             const std::vector<float> &invMass, float dt) override;

  const char *typeName() const override { return "Distance"; }
};

/**
 * @brief Bending constraint - limits angle between triangles.
 * Uses dihedral angle between two triangles sharing an edge.
 */
class BendingConstraint : public Constraint {
public:
  int p1 = 0; // Shared edge vertex 1
  int p2 = 0; // Shared edge vertex 2
  int p3 = 0; // Triangle 1 opposite vertex
  int p4 = 0; // Triangle 2 opposite vertex
  float restAngle = 0.0f;

  BendingConstraint(int a, int b, int c, int d, float angle)
      : p1(a), p2(b), p3(c), p4(d), restAngle(angle) {}

  void solve(std::vector<glm::vec3> &positions,
             const std::vector<float> &invMass, float dt) override;

  const char *typeName() const override { return "Bending"; }
};

/**
 * @brief Collision constraint - separates overlapping particles.
 */
class CollisionConstraint : public Constraint {
public:
  int p1 = 0;
  int p2 = 0;
  float minDistance = 0.1f;

  CollisionConstraint(int a, int b, float dist)
      : p1(a), p2(b), minDistance(dist) {}

  void solve(std::vector<glm::vec3> &positions,
             const std::vector<float> &invMass, float dt) override;

  const char *typeName() const override { return "Collision"; }
};

/**
 * @brief Ground plane constraint - keeps particles above a plane.
 */
class GroundPlaneConstraint : public Constraint {
public:
  int particle = 0;
  float planeY = 0.0f;
  float friction = 0.5f;

  GroundPlaneConstraint(int p, float y) : particle(p), planeY(y) {}

  void solve(std::vector<glm::vec3> &positions,
             const std::vector<float> &invMass, float dt) override;

  const char *typeName() const override { return "GroundPlane"; }
};

/**
 * @brief Spatial hash grid for fast collision detection.
 */
class SpatialHash {
public:
  SpatialHash(float cellSize = 0.5f);

  /// Clear and rebuild the hash
  void build(const std::vector<glm::vec3> &positions);

  /// Query neighbors within radius
  std::vector<int> queryRadius(const glm::vec3 &pos, float radius) const;

  /// Query all pairs within distance
  std::vector<std::pair<int, int>> queryAllPairs(float radius) const;

private:
  float m_cellSize;
  std::unordered_map<int64_t, std::vector<int>> m_cells;
  std::vector<glm::vec3> m_positions;

  int64_t hashPosition(const glm::vec3 &pos) const;
};

/**
 * @brief Vellum Solver Node - XPBD cloth/soft body simulation.
 *
 * Equivalent to Houdini's Vellum Solver.
 */
class VellumSolverNode : public Node {
public:
  VellumSolverNode();

  // Simulation settings
  float dt = 1.0f / 60.0f;
  int substeps = 8;
  int constraintIterations = 4;

  // Physics
  glm::vec3 gravity = {0, -9.81f, 0};
  float damping = 0.01f;
  float sleepThreshold = 0.001f;

  // Collision
  bool enableSelfCollision = true;
  float collisionRadius = 0.05f;

  // Ground plane
  bool useGroundPlane = true;
  float groundY = 0.0f;
  float groundFriction = 0.5f;

  // Particle data
  std::vector<glm::vec3> positions;
  std::vector<glm::vec3> prevPositions;
  std::vector<glm::vec3> velocities;
  std::vector<float> invMass; // 0 = pinned

  // Constraints
  std::vector<std::unique_ptr<DistanceConstraint>> distanceConstraints;
  std::vector<std::unique_ptr<BendingConstraint>> bendingConstraints;
  std::vector<std::unique_ptr<CollisionConstraint>> collisionConstraints;
  std::vector<std::unique_ptr<GroundPlaneConstraint>> groundConstraints;

  /// Initialize from input geometry
  void initialize();

  /// Step the simulation
  void step(float deltaTime);

  /// Reset to initial state
  void reset();

  /// Create distance constraints from mesh edges
  void createDistanceConstraints(float stiffness = 1.0f);

  /// Create bending constraints from adjacent triangles
  void createBendingConstraints(float stiffness = 0.1f);

  /// Pin specific points (make them immovable)
  void pinPoints(const std::vector<int> &indices);

protected:
  void doCook() override;

private:
  bool m_initialized = false;
  float m_accumulatedTime = 0.0f;
  SpatialHash m_spatialHash;

  void predictPositions(float dt);
  void solveConstraints();
  void updateVelocities(float dt);
  void detectCollisions();
  void updateGeometry();
};

/**
 * @brief Creates Vellum constraints from geometry.
 */
class VellumConstraintsNode : public Node {
public:
  VellumConstraintsNode();

  enum class ConstraintType { Cloth, SoftBody, Hair, Grain };
  ConstraintType type = ConstraintType::Cloth;

  float stretchStiffness = 1000.0f;
  float bendStiffness = 10.0f;

protected:
  void doCook() override;
};

} // namespace kinetix
