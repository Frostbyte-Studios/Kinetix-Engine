#pragma once

#include <functional>
#include <glm/glm.hpp>
#include <memory>
#include <string>
#include <vector>

namespace kinetix {

/**
 * @brief Base class for all Gas microsolvers.
 *
 * Microsolvers are modular units that operate on volume fields.
 * They can be chained together to build custom simulation pipelines.
 */
class GasMicrosolver {
public:
  GasMicrosolver(const std::string &name);
  virtual ~GasMicrosolver() = default;

  std::string name;
  bool enabled = true;

  virtual void solve(float dt, std::vector<float> &density,
                     std::vector<float> &temperature, std::vector<float> &velX,
                     std::vector<float> &velY, std::vector<float> &velZ, int nx,
                     int ny, int nz, float cellSize) = 0;

protected:
  int index(int i, int j, int k, int nx, int ny) const {
    return i + nx * (j + ny * k);
  }

  float trilinear(const std::vector<float> &field, float x, float y, float z,
                  int nx, int ny, int nz) const;
};

/**
 * @brief Advection microsolver - moves fields with velocity.
 */
class GasAdvect : public GasMicrosolver {
public:
  GasAdvect();

  enum class Method { SemiLagrangian, BFECC, MacCormack };
  Method method = Method::SemiLagrangian;

  bool advectDensity = true;
  bool advectTemperature = true;
  bool advectVelocity = true;

  void solve(float dt, std::vector<float> &density,
             std::vector<float> &temperature, std::vector<float> &velX,
             std::vector<float> &velY, std::vector<float> &velZ, int nx, int ny,
             int nz, float cellSize) override;

private:
  void advectField(std::vector<float> &field, const std::vector<float> &velX,
                   const std::vector<float> &velY,
                   const std::vector<float> &velZ, float dt, int nx, int ny,
                   int nz, float cellSize);
};

/**
 * @brief Pressure projection microsolver - makes velocity divergence-free.
 */
class GasPressure : public GasMicrosolver {
public:
  GasPressure();

  int iterations = 50;
  float overRelaxation = 1.9f;

  void solve(float dt, std::vector<float> &density,
             std::vector<float> &temperature, std::vector<float> &velX,
             std::vector<float> &velY, std::vector<float> &velZ, int nx, int ny,
             int nz, float cellSize) override;

private:
  std::vector<float> m_pressure;
  std::vector<float> m_divergence;
};

/**
 * @brief Buoyancy microsolver - applies upward force based on temperature.
 */
class GasBuoyancy : public GasMicrosolver {
public:
  GasBuoyancy();

  float buoyancyStrength = 2.0f;
  float ambientTemperature = 0.0f;
  glm::vec3 gravity = {0, -9.81f, 0};
  glm::vec3 buoyancyDirection = {0, 1, 0};

  void solve(float dt, std::vector<float> &density,
             std::vector<float> &temperature, std::vector<float> &velX,
             std::vector<float> &velY, std::vector<float> &velZ, int nx, int ny,
             int nz, float cellSize) override;
};

/**
 * @brief Vorticity confinement microsolver - adds rotational energy back.
 */
class GasVorticity : public GasMicrosolver {
public:
  GasVorticity();

  float strength = 0.5f;

  void solve(float dt, std::vector<float> &density,
             std::vector<float> &temperature, std::vector<float> &velX,
             std::vector<float> &velY, std::vector<float> &velZ, int nx, int ny,
             int nz, float cellSize) override;

private:
  std::vector<glm::vec3> m_curl;
  std::vector<float> m_curlMag;
};

/**
 * @brief Dissipation microsolver - reduces field values over time.
 */
class GasDissipation : public GasMicrosolver {
public:
  GasDissipation();

  float densityDissipation = 0.98f;
  float temperatureDissipation = 0.95f;
  float velocityDissipation = 0.99f;

  void solve(float dt, std::vector<float> &density,
             std::vector<float> &temperature, std::vector<float> &velX,
             std::vector<float> &velY, std::vector<float> &velZ, int nx, int ny,
             int nz, float cellSize) override;
};

/**
 * @brief Diffusion microsolver - spreads field values.
 */
class GasDiffusion : public GasMicrosolver {
public:
  GasDiffusion();

  float densityDiffusion = 0.0001f;
  float temperatureDiffusion = 0.0001f;
  float velocityDiffusion = 0.0f;
  int iterations = 20;

  void solve(float dt, std::vector<float> &density,
             std::vector<float> &temperature, std::vector<float> &velX,
             std::vector<float> &velY, std::vector<float> &velZ, int nx, int ny,
             int nz, float cellSize) override;

private:
  void diffuseField(std::vector<float> &field, float diffusion, float dt,
                    int nx, int ny, int nz, float cellSize);
};

/**
 * @brief Custom force microsolver - applies user-defined forces.
 */
class GasForce : public GasMicrosolver {
public:
  GasForce();

  using ForceFunc =
      std::function<glm::vec3(glm::vec3 pos, float density, float temp)>;
  ForceFunc forceFunction;

  glm::vec3 constantForce = {0, 0, 0};

  void solve(float dt, std::vector<float> &density,
             std::vector<float> &temperature, std::vector<float> &velX,
             std::vector<float> &velY, std::vector<float> &velZ, int nx, int ny,
             int nz, float cellSize) override;
};

/**
 * @brief Turbulence microsolver - adds noise-based velocity perturbation.
 */
class GasTurbulence : public GasMicrosolver {
public:
  GasTurbulence();

  float strength = 0.5f;
  float frequency = 1.0f;
  int octaves = 3;
  float lacunarity = 2.0f;
  float persistence = 0.5f;
  float timeScale = 1.0f;
  float time = 0.0f;

  void solve(float dt, std::vector<float> &density,
             std::vector<float> &temperature, std::vector<float> &velX,
             std::vector<float> &velY, std::vector<float> &velZ, int nx, int ny,
             int nz, float cellSize) override;

private:
  float noise3D(float x, float y, float z) const;
  glm::vec3 curlNoise(glm::vec3 pos) const;
};

/**
 * @brief Combustion microsolver - converts fuel to heat and smoke.
 */
class GasCombustion : public GasMicrosolver {
public:
  GasCombustion();

  float ignitionTemperature = 1.0f;
  float burnRate = 0.5f;
  float heatOutput = 2.0f;
  float smokeOutput = 1.0f;

  std::vector<float> *fuel = nullptr;

  void solve(float dt, std::vector<float> &density,
             std::vector<float> &temperature, std::vector<float> &velX,
             std::vector<float> &velY, std::vector<float> &velZ, int nx, int ny,
             int nz, float cellSize) override;
};

/**
 * @brief Modular Pyro solver composed of microsolvers.
 */
class ModularPyroSolver {
public:
  ModularPyroSolver();

  int nx = 64, ny = 64, nz = 64;
  float cellSize = 0.1f;
  glm::vec3 origin = {0, 0, 0};

  std::vector<float> density;
  std::vector<float> temperature;
  std::vector<float> fuel;
  std::vector<float> velX, velY, velZ;

  std::vector<std::unique_ptr<GasMicrosolver>> microsolvers;

  void initialize();
  void step(float dt);

  void addSource(const glm::vec3 &pos, float radius, float densityAmount,
                 float tempAmount, float fuelAmount);

  template <typename T, typename... Args> T *addMicrosolver(Args &&...args) {
    auto ms = std::make_unique<T>(std::forward<Args>(args)...);
    T *ptr = ms.get();
    microsolvers.push_back(std::move(ms));
    return ptr;
  }

  void removeMicrosolver(const std::string &name);
  GasMicrosolver *getMicrosolver(const std::string &name);

  void setupDefaultPyro();
  void setupDefaultSmoke();
  void setupDefaultExplosion();
};

} // namespace kinetix
