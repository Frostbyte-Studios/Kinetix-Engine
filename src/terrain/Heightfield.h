#pragma once

#include "../kernel/Geometry.h"
#include <functional>
#include <glm/glm.hpp>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace kinetix {

/**
 * @brief 2D heightfield for terrain generation.
 */
class Heightfield {
public:
  Heightfield(int resX = 512, int resZ = 512, float size = 100.0f);

  int resolutionX;
  int resolutionZ;
  float sizeX;
  float sizeZ;
  glm::vec3 origin = {0, 0, 0};

  std::vector<float> height;
  std::vector<float> mask;
  std::vector<glm::vec3> color;
  std::vector<float> sediment;
  std::vector<float> water;
  std::vector<float> hardness;

  void initialize(float baseHeight = 0.0f);
  int index(int x, int z) const { return x + resolutionX * z; }
  float cellSizeX() const { return sizeX / (resolutionX - 1); }
  float cellSizeZ() const { return sizeZ / (resolutionZ - 1); }

  float sample(float x, float z) const;
  glm::vec3 sampleNormal(float x, float z) const;

  void setHeight(int x, int z, float h);
  float getHeight(int x, int z) const;

  Geometry toMesh(int lodLevel = 1) const;
  void fromMesh(const Geometry &mesh);
};

/**
 * @brief Noise-based terrain generation.
 */
class HeightfieldNoise {
public:
  HeightfieldNoise();

  enum class NoiseType { Perlin, Simplex, Worley, Ridged, Billow };
  NoiseType type = NoiseType::Perlin;

  float frequency = 0.01f;
  int octaves = 6;
  float lacunarity = 2.0f;
  float persistence = 0.5f;
  float amplitude = 50.0f;
  glm::vec2 offset = {0, 0};
  int seed = 0;

  void apply(Heightfield &hf);
  float sample(float x, float z) const;

private:
  float perlin2D(float x, float z) const;
  float ridged2D(float x, float z) const;
  float worley2D(float x, float z) const;
};

/**
 * @brief Thermal erosion simulation.
 */
class ThermalErosion {
public:
  ThermalErosion();

  float talusAngle = 45.0f;
  float erosionRate = 0.5f;
  int iterations = 50;

  void apply(Heightfield &hf);
};

/**
 * @brief Hydraulic erosion simulation.
 */
class HydraulicErosion {
public:
  HydraulicErosion();

  float rainAmount = 0.01f;
  float evaporationRate = 0.02f;
  float sedimentCapacity = 0.1f;
  float erosionRate = 0.1f;
  float depositionRate = 0.05f;
  float minSlope = 0.01f;
  int iterations = 100;
  int dropletLifetime = 30;
  int dropletsPerIteration = 1000;

  bool useParticleMethod = true;

  void apply(Heightfield &hf);

private:
  std::mt19937 m_rng;

  void particleBasedErosion(Heightfield &hf);
  void gridBasedErosion(Heightfield &hf);
};

/**
 * @brief River/flow simulation.
 */
class FlowSimulation {
public:
  FlowSimulation();

  float waterAmount = 1.0f;
  float evaporation = 0.01f;
  int iterations = 100;

  std::vector<float> flowAccumulation;
  std::vector<glm::vec2> flowDirection;

  void simulate(Heightfield &hf);
  Geometry extractRivers(const Heightfield &hf, float threshold = 0.5f);
};

/**
 * @brief Terrain masking operations.
 */
class HeightfieldMask {
public:
  enum class Operation { Replace, Add, Subtract, Multiply, Max, Min };

  static void fromHeight(Heightfield &hf, float minH, float maxH,
                         float falloff = 0.0f);
  static void fromSlope(Heightfield &hf, float minAngle, float maxAngle,
                        float falloff = 0.0f);
  static void fromCurvature(Heightfield &hf, float threshold);
  static void fromNoise(Heightfield &hf, const HeightfieldNoise &noise,
                        float threshold);
  static void fromOcclusion(Heightfield &hf, int samples = 16);

  static void blur(Heightfield &hf, int radius);
  static void invert(Heightfield &hf);
  static void expand(Heightfield &hf, int radius);
  static void shrink(Heightfield &hf, int radius);

  static void combine(Heightfield &dest, const Heightfield &src, Operation op);
};

/**
 * @brief Multi-layer terrain system.
 */
struct TerrainLayer {
  std::string name;
  Heightfield heightfield;
  float blendWeight = 1.0f;
  std::string blendMode = "add";
};

class LayeredTerrain {
public:
  LayeredTerrain();

  std::vector<TerrainLayer> layers;
  int baseResolutionX = 512;
  int baseResolutionZ = 512;
  float baseSize = 100.0f;

  TerrainLayer *addLayer(const std::string &name);
  void removeLayer(const std::string &name);
  TerrainLayer *getLayer(const std::string &name);

  Heightfield flatten() const;
  Geometry toMesh(int lodLevel = 1) const;
};

/**
 * @brief Terrain scatter/distribution.
 */
class TerrainScatter {
public:
  TerrainScatter();

  float density = 1.0f;
  float minSlope = 0.0f;
  float maxSlope = 45.0f;
  float minHeight = -1e10f;
  float maxHeight = 1e10f;
  float randomScale = 0.2f;
  float randomRotation = 360.0f;
  bool alignToNormal = true;
  int seed = 0;

  std::vector<glm::mat4> scatter(const Heightfield &hf, int count);
};

/**
 * @brief Terrain texture splatmap generation.
 */
class TerrainSplatmap {
public:
  TerrainSplatmap();

  struct TextureRule {
    std::string name;
    float minHeight = -1e10f;
    float maxHeight = 1e10f;
    float minSlope = 0.0f;
    float maxSlope = 90.0f;
    float noiseFreq = 0.0f;
    float noiseAmp = 0.0f;
  };

  std::vector<TextureRule> rules;

  std::vector<std::vector<float>> generate(const Heightfield &hf);
};

} // namespace kinetix
