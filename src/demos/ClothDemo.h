#pragma once

#include "../graph/Node.h"
#include "../simulation/VellumSolver.h"
#include <glm/glm.hpp>
#include <vector>

namespace kinetix {

/**
 * @brief Cloth preset configurations.
 */
enum class ClothPreset {
  Silk,    // Light, flowing
  Cotton,  // Medium weight
  Denim,   // Heavy, stiff
  Leather, // Very stiff
  Rubber   // Elastic
};

/**
 * @brief Cloth simulation demo node.
 * Creates a piece of cloth and simulates it falling/draping.
 */
class ClothDemoNode : public Node {
public:
  ClothDemoNode();

  // Cloth dimensions
  int resolutionX = 30;
  int resolutionY = 30;
  float width = 2.0f;
  float height = 2.0f;

  // Initial position
  glm::vec3 position = {0, 3, 0};

  // Physics presets
  ClothPreset preset = ClothPreset::Cotton;

  // Pin settings
  bool pinTopEdge = true;
  bool pinCorners = false;
  int pinSkip = 5; // Pin every N vertices on edge

  // Ground collision
  bool useGround = true;
  float groundY = 0.0f;

  // Sphere obstacle
  bool useSphere = false;
  glm::vec3 sphereCenter = {0, 1, 0};
  float sphereRadius = 0.5f;

  /// Initialize the cloth mesh
  void initialize();

  /// Reset to initial state
  void reset();

  /// Get the internal solver (for UI access)
  VellumSolverNode &solver() { return m_solver; }

protected:
  void doCook() override;

private:
  VellumSolverNode m_solver;
  bool m_initialized = false;

  void createClothMesh();
  void applyPreset();
  void setupPins();
  void addSphereCollision();
};

/**
 * @brief Creates a grid mesh suitable for cloth simulation.
 */
class GridMeshNode : public Node {
public:
  GridMeshNode();

  int rows = 10;
  int columns = 10;
  float width = 1.0f;
  float height = 1.0f;
  glm::vec3 center = {0, 0, 0};

  enum class Orientation { XY, XZ, YZ };
  Orientation orientation = Orientation::XZ;

protected:
  void doCook() override;
};

} // namespace kinetix
