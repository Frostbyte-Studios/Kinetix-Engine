#include "POPSolver.h"
#include <algorithm>
#include <cmath>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- NoiseForce Implementation ---

glm::vec3 NoiseForce::calculate(const Particle &p, float dt) const {
  // Simple 3D noise using sin/cos combinations
  float t = offset;
  float x = p.position.x * frequency + t;
  float y = p.position.y * frequency + t * 0.7f;
  float z = p.position.z * frequency + t * 0.3f;

  return amplitude *
         glm::vec3(std::sin(y * 1.7f + z * 2.3f) * std::cos(x * 0.9f),
                   std::sin(z * 1.3f + x * 2.1f) * std::cos(y * 1.1f),
                   std::sin(x * 1.9f + y * 2.7f) * std::cos(z * 0.7f));
}

// --- POPSolverNode Implementation ---

POPSolverNode::POPSolverNode() : Node("POPSolver") {
  m_rng.seed(12345);

  // Add default gravity force
  addForce<GravityForce>();
}

void POPSolverNode::reset() {
  particles.clear();
  accumulatedTime = 0.0f;
  nextParticleId = 0;
}

void POPSolverNode::step(float deltaTime) {
  float subDt = deltaTime / static_cast<float>(substeps);

  for (int i = 0; i < substeps; ++i) {
    emitParticles(subDt);
    integrateParticles(subDt);
    killDeadParticles();
  }
}

void POPSolverNode::emitParticles(float dt) {
  accumulatedTime += dt;

  // Calculate how many particles to emit this frame
  int toEmit = static_cast<int>(emitter.rate * accumulatedTime);
  toEmit += emitter.burstCount;
  emitter.burstCount = 0; // Clear burst

  // Reduce accumulated time
  if (toEmit > 0) {
    accumulatedTime -= toEmit / emitter.rate;
  }

  // Cap emission to prevent overflow
  toEmit = std::min(toEmit, maxParticles - static_cast<int>(particles.size()));

  // Random distributions
  std::uniform_real_distribution<float> unitDist(0.0f, 1.0f);

  for (int i = 0; i < toEmit; ++i) {
    Particle p;
    p.id = nextParticleId++;

    // Position based on emitter shape
    switch (emitter.shape) {
    case EmitterSettings::Shape::Point:
      p.position = emitter.position;
      break;
    case EmitterSettings::Shape::Sphere: {
      float theta = unitDist(m_rng) * 2.0f * 3.14159f;
      float phi = std::acos(2.0f * unitDist(m_rng) - 1.0f);
      float r = std::cbrt(unitDist(m_rng)) * emitter.size.x;
      p.position =
          emitter.position + glm::vec3(r * std::sin(phi) * std::cos(theta),
                                       r * std::cos(phi),
                                       r * std::sin(phi) * std::sin(theta));
      break;
    }
    case EmitterSettings::Shape::Box:
      p.position = emitter.position +
                   glm::vec3((unitDist(m_rng) - 0.5f) * emitter.size.x,
                             (unitDist(m_rng) - 0.5f) * emitter.size.y,
                             (unitDist(m_rng) - 0.5f) * emitter.size.z);
      break;
    case EmitterSettings::Shape::Disc: {
      float theta = unitDist(m_rng) * 2.0f * 3.14159f;
      float r = std::sqrt(unitDist(m_rng)) * emitter.size.x;
      p.position = emitter.position +
                   glm::vec3(r * std::cos(theta), 0, r * std::sin(theta));
      break;
    }
    }

    // Random initial velocity
    p.velocity = glm::vec3(
        emitter.velocityMin.x +
            unitDist(m_rng) * (emitter.velocityMax.x - emitter.velocityMin.x),
        emitter.velocityMin.y +
            unitDist(m_rng) * (emitter.velocityMax.y - emitter.velocityMin.y),
        emitter.velocityMin.z +
            unitDist(m_rng) * (emitter.velocityMax.z - emitter.velocityMin.z));

    // Random lifetime
    p.life =
        emitter.lifeMin + unitDist(m_rng) * (emitter.lifeMax - emitter.lifeMin);
    p.age = 0.0f;

    // Random size
    p.size =
        emitter.sizeMin + unitDist(m_rng) * (emitter.sizeMax - emitter.sizeMin);

    // Random mass
    p.mass =
        emitter.massMin + unitDist(m_rng) * (emitter.massMax - emitter.massMin);

    // Initial color
    p.color = emitter.colorStart;

    p.alive = true;
    particles.push_back(p);
  }
}

void POPSolverNode::integrateParticles(float dt) {
  for (auto &p : particles) {
    if (!p.alive)
      continue;

    // Accumulate forces
    p.acceleration = glm::vec3(0);
    for (const auto &force : forces) {
      if (force->enabled) {
        p.acceleration += force->calculate(p, dt) / p.mass;
      }
    }

    // Semi-implicit Euler integration
    p.velocity += p.acceleration * dt;
    p.position += p.velocity * dt;

    // Update age
    p.age += dt;

    // Interpolate color based on age
    float t = std::clamp(p.age / p.life, 0.0f, 1.0f);
    p.color = glm::mix(emitter.colorStart, emitter.colorEnd, t);

    // Kill if too old
    if (p.age >= p.life) {
      p.alive = false;
    }
  }
}

void POPSolverNode::killDeadParticles() {
  particles.erase(std::remove_if(particles.begin(), particles.end(),
                                 [](const Particle &p) { return !p.alive; }),
                  particles.end());
}

void POPSolverNode::updateGeometry() {
  m_output.clear();

  // Copy particle positions to geometry
  for (const auto &p : particles) {
    m_output.P.push_back(p.position);
    m_output.N.push_back(glm::vec3(0, 1, 0)); // Default up normal
  }

  // Store additional particle data as attributes
  auto &Cd = m_output.createPointAttrib<glm::vec3>("Cd");
  auto &Alpha = m_output.createPointAttrib<float>("Alpha");
  auto &pscale = m_output.createPointAttrib<float>("pscale");
  auto &age = m_output.createPointAttrib<float>("age");
  auto &life = m_output.createPointAttrib<float>("life");
  auto &vel = m_output.createPointAttrib<glm::vec3>("v");

  for (size_t i = 0; i < particles.size(); ++i) {
    const auto &p = particles[i];
    Cd[i] = glm::vec3(p.color.r, p.color.g, p.color.b);
    Alpha[i] = p.color.a;
    pscale[i] = p.size;
    age[i] = p.age;
    life[i] = p.life;
    vel[i] = p.velocity;
  }
}

void POPSolverNode::doCook() {
  step(dt);
  updateGeometry();
  spdlog::debug("POPSolver: {} particles", particles.size());
}

// --- ParticleEmitterNode Implementation ---

ParticleEmitterNode::ParticleEmitterNode() : Node("ParticleEmitter") {}

void ParticleEmitterNode::doCook() {
  // This node doesn't produce geometry directly
  // It's meant to be connected to a POPSolver
  m_output.clear();
  spdlog::debug("ParticleEmitter configured");
}

// --- ParticleKillNode Implementation ---

ParticleKillNode::ParticleKillNode() : Node("ParticleKill") {}

void ParticleKillNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  m_output = *m_inputs[0]->cook();

  // Filter points based on mode
  std::vector<size_t> toKeep;

  for (size_t i = 0; i < m_output.P.size(); ++i) {
    const auto &p = m_output.P[i];
    bool keep = true;

    switch (mode) {
    case Mode::OutsideBox:
      keep = (p.x >= boxMin.x && p.x <= boxMax.x && p.y >= boxMin.y &&
              p.y <= boxMax.y && p.z >= boxMin.z && p.z <= boxMax.z);
      break;
    case Mode::BelowPlane:
      keep = (p.y >= planeY);
      break;
    case Mode::AbovePlane:
      keep = (p.y <= planeY);
      break;
    }

    if (keep)
      toKeep.push_back(i);
  }

  // Rebuild geometry with only kept points
  Geometry filtered;
  for (size_t idx : toKeep) {
    filtered.P.push_back(m_output.P[idx]);
    if (idx < m_output.N.size())
      filtered.N.push_back(m_output.N[idx]);
  }

  m_output = filtered;
  spdlog::debug("ParticleKill: kept {} of {} particles", toKeep.size(),
                m_output.P.size());
}

} // namespace kinetix
