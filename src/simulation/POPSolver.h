#pragma once

#include "../graph/Node.h"
#include <glm/glm.hpp>
#include <random>
#include <vector>

namespace kinetix {

/**
 * @brief Particle data structure.
 *
 * Stores per-particle state for simulation.
 */
struct Particle {
  glm::vec3 position = {0, 0, 0};
  glm::vec3 velocity = {0, 0, 0};
  glm::vec3 acceleration = {0, 0, 0};
  glm::vec4 color = {1, 1, 1, 1}; // RGBA
  float age = 0.0f;
  float life = 1.0f; // Max lifetime in seconds
  float mass = 1.0f;
  float size = 0.1f;
  bool alive = true;
  int id = 0;
};

/**
 * @brief Abstract base class for particle forces.
 */
class ParticleForce {
public:
  virtual ~ParticleForce() = default;
  virtual glm::vec3 calculate(const Particle &p, float dt) const = 0;
  virtual const char *name() const = 0;

  bool enabled = true;
};

/**
 * @brief Constant gravity force.
 */
class GravityForce : public ParticleForce {
public:
  glm::vec3 gravity = {0, -9.81f, 0};

  glm::vec3 calculate(const Particle &p, float dt) const override {
    return gravity * p.mass;
  }

  const char *name() const override { return "Gravity"; }
};

/**
 * @brief Velocity-based drag force.
 */
class DragForce : public ParticleForce {
public:
  float coefficient = 0.1f;

  glm::vec3 calculate(const Particle &p, float dt) const override {
    return -coefficient * p.velocity;
  }

  const char *name() const override { return "Drag"; }
};

/**
 * @brief Noise-based turbulence force.
 */
class NoiseForce : public ParticleForce {
public:
  float amplitude = 1.0f;
  float frequency = 1.0f;
  float offset = 0.0f;

  glm::vec3 calculate(const Particle &p, float dt) const override;

  const char *name() const override { return "Noise"; }
};

/**
 * @brief Wind force with direction and strength.
 */
class WindForce : public ParticleForce {
public:
  glm::vec3 direction = {1, 0, 0};
  float strength = 1.0f;

  glm::vec3 calculate(const Particle &p, float dt) const override {
    return glm::normalize(direction) * strength;
  }

  const char *name() const override { return "Wind"; }
};

/**
 * @brief Attractor/repulsor point force.
 */
class AttractorForce : public ParticleForce {
public:
  glm::vec3 center = {0, 0, 0};
  float strength = 10.0f; // Positive = attract, Negative = repel
  float falloff = 2.0f;   // Distance exponent

  glm::vec3 calculate(const Particle &p, float dt) const override {
    glm::vec3 dir = center - p.position;
    float dist = glm::length(dir);
    if (dist < 0.001f)
      return {0, 0, 0};
    return glm::normalize(dir) * strength / std::pow(dist, falloff);
  }

  const char *name() const override { return "Attractor"; }
};

/**
 * @brief Particle emitter settings.
 */
struct EmitterSettings {
  enum class Shape { Point, Sphere, Box, Disc };
  Shape shape = Shape::Point;

  glm::vec3 position = {0, 0, 0};
  glm::vec3 size = {1, 1, 1}; // For sphere/box/disc

  // Emission rate
  float rate = 100.0f; // Particles per second
  int burstCount = 0;  // One-time burst

  // Initial velocity
  glm::vec3 velocityMin = {-1, 1, -1};
  glm::vec3 velocityMax = {1, 3, 1};

  // Lifetime
  float lifeMin = 1.0f;
  float lifeMax = 3.0f;

  // Color
  glm::vec4 colorStart = {1, 1, 0, 1};
  glm::vec4 colorEnd = {1, 0, 0, 0};

  // Size
  float sizeMin = 0.05f;
  float sizeMax = 0.15f;

  // Mass
  float massMin = 1.0f;
  float massMax = 1.0f;
};

/**
 * @brief POP Solver Node - Simulates particles over time.
 *
 * Equivalent to Houdini's POP Solver.
 */
class POPSolverNode : public Node {
public:
  POPSolverNode();

  // Simulation settings
  float dt = 1.0f / 60.0f; // Timestep
  int substeps = 1;
  int maxParticles = 10000;

  // Emitter
  EmitterSettings emitter;

  // Forces
  std::vector<std::unique_ptr<ParticleForce>> forces;

  // Particles
  std::vector<Particle> particles;
  float accumulatedTime = 0.0f;
  int nextParticleId = 0;

  /// Reset simulation
  void reset();

  /// Step the simulation by dt
  void step(float deltaTime);

  /// Add a force to the solver
  template <typename T, typename... Args> T &addForce(Args &&...args) {
    auto f = std::make_unique<T>(std::forward<Args>(args)...);
    T &ref = *f;
    forces.push_back(std::move(f));
    return ref;
  }

protected:
  void doCook() override;

private:
  void emitParticles(float dt);
  void integrateParticles(float dt);
  void killDeadParticles();
  void updateGeometry();

  std::mt19937 m_rng;
};

/**
 * @brief Emitter Node - Creates particles from geometry points.
 */
class ParticleEmitterNode : public Node {
public:
  ParticleEmitterNode();

  EmitterSettings settings;

protected:
  void doCook() override;
};

/**
 * @brief Kills particles that leave a bounding region.
 */
class ParticleKillNode : public Node {
public:
  ParticleKillNode();

  enum class Mode { OutsideBox, BelowPlane, AbovePlane };
  Mode mode = Mode::BelowPlane;

  glm::vec3 boxMin = {-10, -10, -10};
  glm::vec3 boxMax = {10, 10, 10};
  float planeY = 0.0f;

protected:
  void doCook() override;
};

} // namespace kinetix
