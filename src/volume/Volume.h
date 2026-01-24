#pragma once

#include <glm/glm.hpp>
#include <memory>
#include <string>
#include <vector>

namespace kinetix {

/**
 * @brief Sparse 3D grid based on VDB concepts.
 *
 * This is a simplified implementation for volume data storage.
 * For production, would use OpenVDB library.
 */
class SparseGrid {
public:
  SparseGrid(float voxelSize = 0.1f);

  float voxelSize;
  glm::vec3 origin = {0, 0, 0};

  /// Set value at world position
  void set(const glm::vec3 &pos, float value);

  /// Get value at world position
  float get(const glm::vec3 &pos) const;

  /// Get gradient at position
  glm::vec3 gradient(const glm::vec3 &pos) const;

  /// Get number of active voxels
  size_t activeVoxelCount() const;

  /// Fill from signed distance field
  void fillSDF(const std::function<float(glm::vec3)> &sdfFunc,
               const glm::vec3 &min, const glm::vec3 &max);

  /// Apply CSG union with another grid
  void unionWith(const SparseGrid &other);

  /// Apply CSG intersection
  void intersectWith(const SparseGrid &other);

  /// Dilate the active region
  void dilate(int iterations = 1);

  /// Erode the active region
  void erode(int iterations = 1);

private:
  struct Voxel {
    int64_t key;
    float value;
  };
  std::vector<Voxel> m_voxels;

  int64_t worldToKey(const glm::vec3 &pos) const;
  glm::vec3 keyToWorld(int64_t key) const;
};

/**
 * @brief Pyro FX solver for fire and smoke.
 */
class PyroSolver {
public:
  PyroSolver();

  // Grid settings
  int resolution = 64;
  float cellSize = 0.1f;
  glm::vec3 origin = {-3.2f, 0, -3.2f};

  // Physics
  glm::vec3 gravity = {0, -9.81f, 0};
  float buoyancy = 2.0f;
  float vorticityConfinement = 0.5f;
  float cooling = 0.1f;

  // Diffusion
  float densityDiffusion = 0.0001f;
  float temperatureDiffusion = 0.0001f;
  float velocityDiffusion = 0.0f;

  // Dissipation
  float densityDissipation = 0.98f;
  float temperatureDissipation = 0.95f;

  // Fields
  std::vector<float> density;
  std::vector<float> temperature;
  std::vector<float> fuel;
  std::vector<float> velocityX;
  std::vector<float> velocityY;
  std::vector<float> velocityZ;

  /// Initialize grids
  void initialize();

  /// Step simulation
  void step(float dt);

  /// Add density/temperature at position
  void addSource(const glm::vec3 &pos, float densityAmount,
                 float temperatureAmount, float radius);

  /// Get density at position
  float sampleDensity(const glm::vec3 &pos) const;

  /// Get temperature at position
  float sampleTemperature(const glm::vec3 &pos) const;

private:
  int m_nx, m_ny, m_nz;

  int index(int i, int j, int k) const { return i + m_nx * (j + m_ny * k); }

  void advect(std::vector<float> &field, float dt);
  void diffuse(std::vector<float> &field, float diffusion, float dt);
  void project();
  void addBuoyancy(float dt);
  void addVorticity(float dt);
  void dissipate(std::vector<float> &field, float rate);
  void cool(float dt);

  float trilinearSample(const std::vector<float> &field, float x, float y,
                        float z) const;
};

/**
 * @brief Volume rendering for Pyro.
 */
class VolumeRenderer {
public:
  VolumeRenderer();

  /// Render volume to image
  std::vector<glm::vec4> render(const PyroSolver &pyro, const glm::mat4 &view,
                                const glm::mat4 &projection, int width,
                                int height);

  // Settings
  float stepSize = 0.05f;
  int maxSteps = 128;
  float densityMultiplier = 10.0f;
  glm::vec3 scatterColor = {1.0f, 0.8f, 0.6f};
  glm::vec3 absorptionColor = {0.3f, 0.2f, 0.1f};

private:
  glm::vec4 raymarch(const PyroSolver &pyro, const glm::vec3 &rayOrigin,
                     const glm::vec3 &rayDir);
};

} // namespace kinetix
