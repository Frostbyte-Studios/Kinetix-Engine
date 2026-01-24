#pragma once

#include "../graph/Node.h"
#include <glm/glm.hpp>
#include <memory>
#include <vector>

namespace kinetix {

/**
 * @brief 3D grid index helper.
 */
struct GridIndex {
  int i = 0, j = 0, k = 0;

  GridIndex() = default;
  GridIndex(int _i, int _j, int _k) : i(_i), j(_j), k(_k) {}

  bool operator==(const GridIndex &other) const {
    return i == other.i && j == other.j && k == other.k;
  }
};

/**
 * @brief MAC (Marker-and-Cell) Grid for FLIP simulation.
 *
 * Staggered grid where:
 * - Pressure is at cell centers
 * - Velocities are on cell faces (u on x-faces, v on y-faces, w on z-faces)
 */
class MACGrid {
public:
  MACGrid();
  MACGrid(int nx, int ny, int nz, float cellSize);

  /// Resize the grid
  void resize(int nx, int ny, int nz);

  /// Clear all data to zero
  void clear();

  // Grid dimensions
  int nx = 0, ny = 0, nz = 0;
  float cellSize = 1.0f;
  glm::vec3 origin = {0, 0, 0};

  // Velocity components (staggered)
  std::vector<float> u; // X-velocity on x-faces: (nx+1) * ny * nz
  std::vector<float> v; // Y-velocity on y-faces: nx * (ny+1) * nz
  std::vector<float> w; // Z-velocity on z-faces: nx * ny * (nz+1)

  // Weights for particle-to-grid transfer
  std::vector<float> uWeight, vWeight, wWeight;

  // Cell properties
  std::vector<float> pressure; // Cell centers
  std::vector<int> cellType;   // 0=air, 1=fluid, 2=solid

  // Accessors
  float &U(int i, int j, int k);
  float &V(int i, int j, int k);
  float &W(int i, int j, int k);
  float &P(int i, int j, int k);
  int &type(int i, int j, int k);

  const float &U(int i, int j, int k) const;
  const float &V(int i, int j, int k) const;
  const float &W(int i, int j, int k) const;
  const float &P(int i, int j, int k) const;
  const int &type(int i, int j, int k) const;

  // Index calculation
  int uIndex(int i, int j, int k) const {
    return i + j * (nx + 1) + k * (nx + 1) * ny;
  }
  int vIndex(int i, int j, int k) const {
    return i + j * nx + k * nx * (ny + 1);
  }
  int wIndex(int i, int j, int k) const { return i + j * nx + k * nx * ny; }
  int cellIndex(int i, int j, int k) const { return i + j * nx + k * nx * ny; }

  // Coordinate conversion
  glm::vec3 cellCenter(int i, int j, int k) const;
  glm::vec3 uPosition(int i, int j, int k) const;
  glm::vec3 vPosition(int i, int j, int k) const;
  glm::vec3 wPosition(int i, int j, int k) const;
  GridIndex positionToCell(const glm::vec3 &pos) const;

  // Interpolation
  glm::vec3 interpolateVelocity(const glm::vec3 &pos) const;
  float interpolateU(const glm::vec3 &pos) const;
  float interpolateV(const glm::vec3 &pos) const;
  float interpolateW(const glm::vec3 &pos) const;

  // Boundary handling
  bool isValidCell(int i, int j, int k) const;
  bool isSolid(int i, int j, int k) const;
  bool isFluid(int i, int j, int k) const;
};

/**
 * @brief FLIP particle for fluid simulation.
 */
struct FLIPParticle {
  glm::vec3 position = {0, 0, 0};
  glm::vec3 velocity = {0, 0, 0};
  float mass = 1.0f;
  float density = 1000.0f; // Water
};

/**
 * @brief Pressure solver using Conjugate Gradient.
 */
class PressureSolver {
public:
  /// Solve for pressure to make velocity field divergence-free
  void solve(MACGrid &grid, int maxIterations = 100, float tolerance = 1e-6f);

  /// Make velocity field divergence-free using computed pressure
  void project(MACGrid &grid);

private:
  std::vector<float> m_divergence;
  std::vector<float> m_residual;
  std::vector<float> m_search;
  std::vector<float> m_temp;

  float computeDivergence(const MACGrid &grid, int i, int j, int k);
  void applyPressureGradient(MACGrid &grid);
};

/**
 * @brief FLIP Solver Node - Hybrid particle-grid fluid simulation.
 *
 * Equivalent to Houdini's FLIP Solver.
 */
class FLIPSolverNode : public Node {
public:
  FLIPSolverNode();

  // Grid settings
  int gridResolution = 50;
  float cellSize = 0.1f;
  glm::vec3 gridOrigin = {-2.5f, 0, -2.5f};

  // Simulation settings
  float dt = 1.0f / 60.0f;
  int substeps = 1;
  float flipRatio = 0.95f; // 1.0 = pure FLIP, 0.0 = pure PIC

  // Physics
  glm::vec3 gravity = {0, -9.81f, 0};

  // Particles
  std::vector<FLIPParticle> particles;
  float particleRadius = 0.025f;

  /// Initialize simulation
  void initialize();

  /// Step the simulation
  void step(float deltaTime);

  /// Reset to initial state
  void reset();

  /// Add particles in a box region
  void addParticlesInBox(const glm::vec3 &min, const glm::vec3 &max,
                         int particlesPerCell = 8);

protected:
  void doCook() override;

private:
  MACGrid m_grid;
  MACGrid m_prevGrid; // For FLIP velocity transfer
  PressureSolver m_pressureSolver;
  bool m_initialized = false;
  float m_accumulatedTime = 0.0f;

  void transferParticlesToGrid();
  void addForces(float dt);
  void enforceBoundary();
  void pressureSolve();
  void transferGridToParticles();
  void advectParticles(float dt);
  void markFluidCells();
  void updateGeometry();
};

/**
 * @brief Creates FLIP particles from geometry.
 */
class FLIPSourceNode : public Node {
public:
  FLIPSourceNode();

  int particlesPerCell = 8;
  float initialVelocityY = 0.0f;

protected:
  void doCook() override;
};

} // namespace kinetix
