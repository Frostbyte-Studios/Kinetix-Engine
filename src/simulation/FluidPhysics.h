#pragma once

#include "FLIPSolver.h"
#include "SurfaceMesh.h"
#include <glm/glm.hpp>

namespace kinetix {

struct RigidBodyPiece;
class LevelSet;
class MACGrid;

/**
 * @brief Advanced fluid physics calculations.
 *
 * Implements surface tension, viscosity, and other advanced forces.
 */
class FluidPhysics {
public:
  // --- Surface Tension ---

  /**
   * @brief Apply surface tension force to particles near the surface.
   *
   * Uses level set curvature to compute tension force:
   * F = sigma * kappa * n
   * where sigma = surface tension coefficient, kappa = curvature, n = normal
   */
  static void applySurfaceTension(std::vector<FLIPParticle> &particles,
                                  const LevelSet &levelSet,
                                  float surfaceTension, float dt);

  /**
   * @brief Apply cohesion forces between nearby particles.
   * Uses SPH-style kernel weighting.
   */
  static void applyCohesion(std::vector<FLIPParticle> &particles,
                            float cohesionStrength, float kernelRadius,
                            float dt);

  // --- Viscosity ---

  /**
   * @brief Apply implicit viscosity to the velocity field.
   * Uses conjugate gradient solver.
   */
  static void applyImplicitViscosity(MACGrid &grid, float viscosity, float dt);

  /**
   * @brief Apply explicit viscosity (diffusion) - simpler but less stable.
   */
  static void applyExplicitViscosity(MACGrid &grid, float viscosity, float dt);

  /**
   * @brief Apply XSPH viscosity to particles (smoother motion).
   */
  static void applyXSPHViscosity(std::vector<FLIPParticle> &particles,
                                 float xsphFactor, float kernelRadius);

  // --- Vorticity Confinement ---

  /**
   * @brief Restore lost vorticity (curl) in the flow.
   * Helps maintain turbulent detail.
   */
  static void applyVorticityConfinement(MACGrid &grid, float vorticityStrength,
                                        float dt);

  // --- SPH Kernel Functions ---

  /// Poly6 kernel for density calculation
  static float kernelPoly6(float r, float h);

  /// Spiky kernel gradient for pressure
  static glm::vec3 kernelSpikyGrad(const glm::vec3 &r, float h);

  /// Viscosity kernel laplacian
  static float kernelViscosityLaplacian(float r, float h);
};

/**
 * @brief Sparse octree for adaptive FLIP resolution.
 */
class OctreeNode {
public:
  OctreeNode(const glm::vec3 &min, const glm::vec3 &max, int depth = 0);

  /// Subdivide this node into 8 children
  void subdivide();

  /// Check if this node should be subdivided based on particle count
  bool shouldSubdivide(int particleCount, int maxPerNode = 8) const;

  /// Check if point is inside this node
  bool contains(const glm::vec3 &point) const;

  /// Get leaf node containing point
  OctreeNode *getLeaf(const glm::vec3 &point);

  glm::vec3 minBound, maxBound;
  glm::vec3 center;
  float size;
  int depth;
  int maxDepth = 8;

  bool isLeaf = true;
  std::unique_ptr<OctreeNode> children[8];
  std::vector<int> particleIndices;
};

/**
 * @brief Adaptive FLIP solver with octree-based refinement.
 */
class AdaptiveFLIPSolver {
public:
  AdaptiveFLIPSolver();

  /// Build octree from particle positions
  void buildOctree(const std::vector<FLIPParticle> &particles);

  /// Query neighbors using octree
  std::vector<int> queryNeighbors(const glm::vec3 &pos, float radius);

  /// Adaptive particle sampling (add/remove based on density)
  void adaptParticles(std::vector<FLIPParticle> &particles, float targetSpacing,
                      float densityThreshold);

private:
  std::unique_ptr<OctreeNode> m_root;
  float m_kernelRadius = 0.1f;
};

/**
 * @brief Two-way coupling between FLIP and RBD.
 */
class FluidRBDCoupling {
public:
  /**
   * @brief Transfer fluid velocity to rigid body.
   * Accumulates momentum from particles inside/near the body.
   */
  static void fluidToRigidBody(const std::vector<FLIPParticle> &particles,
                               RigidBodyPiece &body, float particleMass);

  /**
   * @brief Transfer rigid body velocity to fluid.
   * Sets particle velocities near the body to match.
   */
  static void rigidBodyToFluid(const RigidBodyPiece &body,
                               std::vector<FLIPParticle> &particles,
                               float influenceRadius);

  /**
   * @brief Apply buoyancy force to rigid body submerged in fluid.
   */
  static glm::vec3 computeBuoyancy(const RigidBodyPiece &body,
                                   const LevelSet &fluidSurface,
                                   float fluidDensity);
};

} // namespace kinetix
