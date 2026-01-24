#pragma once

#include "../kernel/Geometry.h"
#include <complex>
#include <glm/glm.hpp>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace kinetix {

/**
 * @brief Ocean wave spectrum for realistic wave generation.
 */
class OceanSpectrum {
public:
  enum class SpectrumType { Phillips, JONSWAP, TMA, PiersonMoskowitz };
  SpectrumType type = SpectrumType::Phillips;

  glm::vec2 windDirection = {1, 0};
  float windSpeed = 10.0f;
  float fetch = 1000.0f;
  float depth = 100.0f;
  float gravity = 9.81f;
  float phillipsConstant = 0.0001f;
  float dampingFactor = 0.001f;
  float peakOmega = 0.8f;
  float gamma = 3.3f;
  int seed = 0;

  std::complex<float> sample(float kx, float kz) const;
  float dispersionRelation(float k) const;

private:
  float phillips(float kx, float kz) const;
  float jonswap(float omega) const;
};

/**
 * @brief FFT-based infinite ocean simulation.
 */
class OceanSimulator {
public:
  OceanSimulator(int resolution = 256, float size = 100.0f);

  int resolution;
  float size;
  float time = 0.0f;

  OceanSpectrum spectrum;

  std::vector<std::complex<float>> h0;
  std::vector<std::complex<float>> h0Conj;
  std::vector<std::complex<float>> hTilde;
  std::vector<glm::vec3> displacement;
  std::vector<glm::vec3> normal;
  std::vector<float> jacobian;

  void initialize();
  void update(float dt);

  glm::vec3 sampleDisplacement(float x, float z) const;
  glm::vec3 sampleNormal(float x, float z) const;
  float sampleFoam(float x, float z) const;

  Geometry toMesh() const;

private:
  std::mt19937 m_rng;

  void computeHTilde();
  void fft2D(std::vector<std::complex<float>> &data, bool inverse);
  std::complex<float> gaussianRandom();
};

/**
 * @brief Ocean layer for layered wave systems.
 */
struct OceanLayer {
  std::string name;
  OceanSimulator simulator;
  float weight = 1.0f;
  float timeScale = 1.0f;
  glm::vec2 uvOffset = {0, 0};
};

/**
 * @brief Multi-layer ocean with different wave scales.
 */
class LayeredOcean {
public:
  LayeredOcean();

  std::vector<OceanLayer> layers;

  OceanLayer *addLayer(const std::string &name, int resolution, float size);
  void update(float dt);

  glm::vec3 sampleDisplacement(float x, float z) const;
  glm::vec3 sampleNormal(float x, float z) const;

  Geometry toMesh(float tileSize, int tiles) const;

  void setupRealisticOcean();
  void setupCalmSea();
  void setupStormySea();
};

/**
 * @brief Whitewater/foam particle system.
 */
class WhitewaterSystem {
public:
  WhitewaterSystem();

  struct Particle {
    glm::vec3 position;
    glm::vec3 velocity;
    float life;
    float size;
    enum class Type { Spray, Foam, Bubble };
    Type type;
  };

  std::vector<Particle> particles;

  float sprayThreshold = 0.3f;
  float foamThreshold = 0.5f;
  float bubbleThreshold = 0.7f;
  float sprayLifetime = 2.0f;
  float foamLifetime = 5.0f;
  float bubbleLifetime = 3.0f;
  glm::vec3 gravity = {0, -9.81f, 0};
  float drag = 0.1f;
  int maxParticles = 100000;

  void generate(const OceanSimulator &ocean, int count);
  void update(float dt, const OceanSimulator &ocean);

  Geometry toGeometry() const;
};

/**
 * @brief Shoreline/beach interaction.
 */
class ShorelineSimulator {
public:
  ShorelineSimulator();

  float shorelineDepth = 2.0f;
  float waveBreakDepth = 1.0f;
  float foamIntensity = 1.0f;
  float waterLine = 0.0f;

  std::vector<float> depthMap;
  int resolutionX = 256;
  int resolutionZ = 256;
  float sizeX = 100.0f;
  float sizeZ = 100.0f;

  void setDepthFromTerrain(const class Heightfield &terrain);
  void update(float dt, const OceanSimulator &ocean);

  float getWaveHeight(float x, float z, const OceanSimulator &ocean) const;
  float getFoamAmount(float x, float z) const;

  Geometry generateWetSandMask() const;
};

/**
 * @brief Complete ocean setup node.
 */
class OceanNode {
public:
  OceanNode();

  LayeredOcean ocean;
  WhitewaterSystem whitewater;
  ShorelineSimulator shoreline;

  float time = 0.0f;
  float timeScale = 1.0f;

  void update(float dt);

  Geometry getOceanMesh(float tileSize, int tiles) const;
  Geometry getWhitewaterGeometry() const;
};

} // namespace kinetix
