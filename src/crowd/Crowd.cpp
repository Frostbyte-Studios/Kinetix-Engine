#include "Crowd.h"
#include <algorithm>
#include <cmath>
#include <glm/gtc/quaternion.hpp>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- StateMachine ---

StateMachine::StateMachine() {}

void StateMachine::addState(const std::string &name, AgentState state) {
  state.name = name;
  m_states[name] = std::move(state);
}

void StateMachine::setInitialState(const std::string &name) {
  m_currentState = name;
}

void StateMachine::update(Agent &agent, float dt) {
  auto it = m_states.find(m_currentState);
  if (it == m_states.end())
    return;

  for (const auto &[nextState, condition] : it->second.transitions) {
    if (condition(agent)) {
      if (it->second.onExit)
        it->second.onExit(agent, dt);

      m_currentState = nextState;
      auto newIt = m_states.find(m_currentState);
      if (newIt != m_states.end() && newIt->second.onEnter) {
        newIt->second.onEnter(agent, dt);
      }
      return;
    }
  }

  if (it->second.onUpdate) {
    it->second.onUpdate(agent, dt);
  }
}

// --- Agent ---

Agent::Agent() {}

void Agent::update(float dt) {
  stateMachine.update(*this, dt);

  velocity += acceleration * dt;

  speed = glm::length(velocity);
  if (speed > maxSpeed) {
    velocity = glm::normalize(velocity) * maxSpeed;
    speed = maxSpeed;
  }

  position += velocity * dt;
  acceleration = glm::vec3(0);

  if (speed > 0.01f) {
    lookAt(position + velocity);
  }

  clipTime += dt * clipSpeed;
}

void Agent::applyForce(const glm::vec3 &force) { acceleration += force / mass; }

glm::vec3 Agent::forward() const { return orientation * glm::vec3(0, 0, 1); }

glm::vec3 Agent::right() const { return orientation * glm::vec3(1, 0, 0); }

void Agent::lookAt(const glm::vec3 &target) {
  glm::vec3 dir = glm::normalize(target - position);
  if (glm::length(dir) < 0.001f)
    return;

  float yaw = std::atan2(dir.x, dir.z);
  orientation = glm::angleAxis(yaw, glm::vec3(0, 1, 0));
}

void Agent::setTarget(const glm::vec3 &pos) { targetPosition = pos; }

// --- Steering Behaviors ---

SteeringBehavior::SteeringBehavior(const std::string &name) : name(name) {}

SeekBehavior::SeekBehavior() : SteeringBehavior("Seek") {}

glm::vec3 SeekBehavior::calculate(Agent &agent, const CrowdSystem &crowd) {
  glm::vec3 desired = agent.targetPosition - agent.position;
  float dist = glm::length(desired);

  if (dist < 0.001f)
    return glm::vec3(0);

  desired = glm::normalize(desired);

  if (dist < arrivalRadius) {
    desired *= agent.maxSpeed * (dist / arrivalRadius);
  } else {
    desired *= agent.maxSpeed;
  }

  return desired - agent.velocity;
}

FleeBehavior::FleeBehavior() : SteeringBehavior("Flee") {}

glm::vec3 FleeBehavior::calculate(Agent &agent, const CrowdSystem &crowd) {
  glm::vec3 toTarget = agent.position - agent.targetPosition;
  float dist = glm::length(toTarget);

  if (dist > panicRadius || dist < 0.001f)
    return glm::vec3(0);

  glm::vec3 desired = glm::normalize(toTarget) * agent.maxSpeed;
  return desired - agent.velocity;
}

WanderBehavior::WanderBehavior() : SteeringBehavior("Wander") {
  m_rng.seed(std::random_device{}());
}

glm::vec3 WanderBehavior::calculate(Agent &agent, const CrowdSystem &crowd) {
  std::uniform_real_distribution<float> dist(-1.0f, 1.0f);

  m_wanderTarget += glm::vec3(dist(m_rng), 0, dist(m_rng)) * wanderJitter;
  m_wanderTarget = glm::normalize(m_wanderTarget) * wanderRadius;

  glm::vec3 targetLocal = m_wanderTarget + glm::vec3(0, 0, wanderDistance);
  glm::vec3 targetWorld = agent.position + agent.orientation * targetLocal;

  return glm::normalize(targetWorld - agent.position) * agent.maxSpeed -
         agent.velocity;
}

SeparationBehavior::SeparationBehavior() : SteeringBehavior("Separation") {}

glm::vec3 SeparationBehavior::calculate(Agent &agent,
                                        const CrowdSystem &crowd) {
  glm::vec3 steering(0);
  int count = 0;

  for (const auto &other : crowd.agents) {
    if (other->id == agent.id)
      continue;

    glm::vec3 diff = agent.position - other->position;
    float dist = glm::length(diff);

    if (dist > 0 && dist < separationRadius) {
      steering += glm::normalize(diff) / dist;
      count++;
    }
  }

  if (count > 0) {
    steering /= static_cast<float>(count);
    if (glm::length(steering) > 0) {
      steering = glm::normalize(steering) * agent.maxSpeed - agent.velocity;
    }
  }

  return steering;
}

AlignmentBehavior::AlignmentBehavior() : SteeringBehavior("Alignment") {}

glm::vec3 AlignmentBehavior::calculate(Agent &agent, const CrowdSystem &crowd) {
  glm::vec3 avgVelocity(0);
  int count = 0;

  for (const auto &other : crowd.agents) {
    if (other->id == agent.id)
      continue;

    float dist = glm::distance(agent.position, other->position);
    if (dist < alignmentRadius) {
      avgVelocity += other->velocity;
      count++;
    }
  }

  if (count > 0) {
    avgVelocity /= static_cast<float>(count);
    return glm::normalize(avgVelocity) * agent.maxSpeed - agent.velocity;
  }

  return glm::vec3(0);
}

CohesionBehavior::CohesionBehavior() : SteeringBehavior("Cohesion") {}

glm::vec3 CohesionBehavior::calculate(Agent &agent, const CrowdSystem &crowd) {
  glm::vec3 centerOfMass(0);
  int count = 0;

  for (const auto &other : crowd.agents) {
    if (other->id == agent.id)
      continue;

    float dist = glm::distance(agent.position, other->position);
    if (dist < cohesionRadius) {
      centerOfMass += other->position;
      count++;
    }
  }

  if (count > 0) {
    centerOfMass /= static_cast<float>(count);
    glm::vec3 desired =
        glm::normalize(centerOfMass - agent.position) * agent.maxSpeed;
    return desired - agent.velocity;
  }

  return glm::vec3(0);
}

ObstacleAvoidanceBehavior::ObstacleAvoidanceBehavior()
    : SteeringBehavior("ObstacleAvoidance") {}

glm::vec3 ObstacleAvoidanceBehavior::calculate(Agent &agent,
                                               const CrowdSystem &crowd) {
  glm::vec3 ahead =
      agent.position + glm::normalize(agent.velocity) * detectionLength;

  CrowdObstacle *nearestObstacle = nullptr;
  float nearestDist = detectionLength;

  for (auto &obstacle :
       const_cast<std::vector<CrowdObstacle> &>(crowd.obstacles)) {
    float dist = glm::distance(ahead, obstacle.position);
    float totalRadius = obstacle.radius + agent.radius;

    if (dist < totalRadius && dist < nearestDist) {
      nearestObstacle = &obstacle;
      nearestDist = dist;
    }
  }

  if (nearestObstacle) {
    glm::vec3 avoidance = ahead - nearestObstacle->position;
    return glm::normalize(avoidance) * agent.maxForce;
  }

  return glm::vec3(0);
}

PathFollowBehavior::PathFollowBehavior() : SteeringBehavior("PathFollow") {}

glm::vec3 PathFollowBehavior::calculate(Agent &agent,
                                        const CrowdSystem &crowd) {
  if (path.empty())
    return glm::vec3(0);

  glm::vec3 target = path[m_currentWaypoint];
  float dist = glm::distance(agent.position, target);

  if (dist < pathRadius) {
    m_currentWaypoint++;
    if (m_currentWaypoint >= path.size()) {
      m_currentWaypoint = loop ? 0 : path.size() - 1;
    }
    target = path[m_currentWaypoint];
  }

  agent.targetPosition = target;

  glm::vec3 desired = glm::normalize(target - agent.position) * agent.maxSpeed;
  return desired - agent.velocity;
}

// --- CrowdTerrain ---

CrowdTerrain::CrowdTerrain() {}

float CrowdTerrain::getHeight(float x, float z) const {
  if (heightfield.empty())
    return 0;

  float localX = (x - origin.x) / cellSize;
  float localZ = (z - origin.z) / cellSize;

  int ix = static_cast<int>(std::floor(localX));
  int iz = static_cast<int>(std::floor(localZ));

  if (ix < 0 || ix >= resolutionX - 1 || iz < 0 || iz >= resolutionZ - 1)
    return 0;

  float fx = localX - ix;
  float fz = localZ - iz;

  float h00 = heightfield[iz * resolutionX + ix];
  float h10 = heightfield[iz * resolutionX + ix + 1];
  float h01 = heightfield[(iz + 1) * resolutionX + ix];
  float h11 = heightfield[(iz + 1) * resolutionX + ix + 1];

  float h0 = h00 + (h10 - h00) * fx;
  float h1 = h01 + (h11 - h01) * fx;

  return h0 + (h1 - h0) * fz;
}

glm::vec3 CrowdTerrain::getNormal(float x, float z) const {
  float eps = cellSize;
  float hL = getHeight(x - eps, z);
  float hR = getHeight(x + eps, z);
  float hD = getHeight(x, z - eps);
  float hU = getHeight(x, z + eps);

  return glm::normalize(glm::vec3(hL - hR, 2 * eps, hD - hU));
}

bool CrowdTerrain::isWalkable(float x, float z) const {
  glm::vec3 normal = getNormal(x, z);
  float angle = std::acos(normal.y) * 180.0f / 3.14159f;
  return angle <= maxSlope;
}

// --- CrowdSystem ---

CrowdSystem::CrowdSystem() {}

Agent *CrowdSystem::createAgent() {
  auto agent = std::make_unique<Agent>();
  agent->id = m_nextId++;
  Agent *ptr = agent.get();
  agents.push_back(std::move(agent));
  return ptr;
}

void CrowdSystem::removeAgent(int id) {
  agents.erase(std::remove_if(agents.begin(), agents.end(),
                              [id](const std::unique_ptr<Agent> &a) {
                                return a->id == id;
                              }),
               agents.end());
}

Agent *CrowdSystem::getAgent(int id) {
  for (auto &agent : agents) {
    if (agent->id == id)
      return agent.get();
  }
  return nullptr;
}

std::vector<Agent *> CrowdSystem::getNeighbors(const Agent &agent,
                                               float radius) const {
  std::vector<Agent *> neighbors;
  for (const auto &other : agents) {
    if (other->id == agent.id)
      continue;
    if (glm::distance(agent.position, other->position) < radius) {
      neighbors.push_back(other.get());
    }
  }
  return neighbors;
}

void CrowdSystem::update(float dt) {
  applySteering(dt);
  applyTerrainAdaptation(dt);
  resolveCollisions();

  for (auto &agent : agents) {
    agent->update(dt);
  }
}

void CrowdSystem::applySteering(float dt) {
  for (auto &agent : agents) {
    glm::vec3 totalForce(0);

    for (auto &behavior : behaviors) {
      if (behavior->enabled) {
        glm::vec3 force = behavior->calculate(*agent, *this) * behavior->weight;
        totalForce += force;
      }
    }

    if (glm::length(totalForce) > agent->maxForce) {
      totalForce = glm::normalize(totalForce) * agent->maxForce;
    }

    agent->applyForce(totalForce);
  }
}

void CrowdSystem::applyTerrainAdaptation(float dt) {
  if (!useTerrain)
    return;

  for (auto &agent : agents) {
    float targetY = terrain.getHeight(agent->position.x, agent->position.z);
    agent->position.y = glm::mix(agent->position.y, targetY, 10.0f * dt);

    glm::vec3 normal = terrain.getNormal(agent->position.x, agent->position.z);
    glm::vec3 forward = agent->forward();
    glm::vec3 right = glm::cross(normal, forward);
    forward = glm::cross(right, normal);

    if (glm::length(forward) > 0.001f) {
      float yaw = std::atan2(forward.x, forward.z);
      agent->orientation = glm::angleAxis(yaw, glm::vec3(0, 1, 0));
    }
  }
}

void CrowdSystem::resolveCollisions() {
  for (size_t i = 0; i < agents.size(); ++i) {
    for (size_t j = i + 1; j < agents.size(); ++j) {
      Agent *a = agents[i].get();
      Agent *b = agents[j].get();

      glm::vec3 diff = b->position - a->position;
      float dist = glm::length(diff);
      float minDist = a->radius + b->radius;

      if (dist < minDist && dist > 0.001f) {
        glm::vec3 normal = diff / dist;
        float overlap = minDist - dist;

        a->position -= normal * (overlap * 0.5f);
        b->position += normal * (overlap * 0.5f);
      }
    }
  }

  if (useObstacles) {
    for (auto &agent : agents) {
      for (const auto &obstacle : obstacles) {
        glm::vec3 diff = agent->position - obstacle.position;
        float dist = glm::length(diff);
        float minDist = agent->radius + obstacle.radius;

        if (dist < minDist && dist > 0.001f) {
          agent->position = obstacle.position + glm::normalize(diff) * minDist;
        }
      }
    }
  }
}

void CrowdSystem::reset() {
  agents.clear();
  m_nextId = 1;
}

Geometry CrowdSystem::toGeometry() const {
  Geometry geo;

  for (const auto &agent : agents) {
    int segments = 8;
    glm::vec3 pos = agent->position;

    for (int i = 0; i < segments; ++i) {
      float a1 = (float)i / segments * 2 * 3.14159f;
      float a2 = (float)(i + 1) / segments * 2 * 3.14159f;

      uint32_t base = geo.P.size();
      geo.P.push_back(pos);
      geo.P.push_back(pos +
                      glm::vec3(std::cos(a1), 0, std::sin(a1)) * agent->radius);
      geo.P.push_back(pos +
                      glm::vec3(std::cos(a2), 0, std::sin(a2)) * agent->radius);

      geo.indices.push_back(base);
      geo.indices.push_back(base + 1);
      geo.indices.push_back(base + 2);
    }

    uint32_t arrowBase = geo.P.size();
    geo.P.push_back(pos);
    geo.P.push_back(pos + agent->forward() * agent->radius * 2.0f);
    geo.indices.push_back(arrowBase);
    geo.indices.push_back(arrowBase + 1);
  }

  geo.N.resize(geo.P.size(), glm::vec3(0, 1, 0));
  return geo;
}

void CrowdSystem::setupFlocking() {
  behaviors.clear();

  auto *sep = addBehavior<SeparationBehavior>();
  sep->weight = 1.5f;

  auto *align = addBehavior<AlignmentBehavior>();
  align->weight = 1.0f;

  auto *cohesion = addBehavior<CohesionBehavior>();
  cohesion->weight = 1.0f;

  addBehavior<ObstacleAvoidanceBehavior>();

  spdlog::info("CrowdSystem: setup flocking with {} behaviors",
               behaviors.size());
}

void CrowdSystem::setupPanic() {
  behaviors.clear();

  auto *flee = addBehavior<FleeBehavior>();
  flee->weight = 2.0f;
  flee->panicRadius = 10.0f;

  auto *sep = addBehavior<SeparationBehavior>();
  sep->weight = 1.0f;

  addBehavior<ObstacleAvoidanceBehavior>();

  spdlog::info("CrowdSystem: setup panic with {} behaviors", behaviors.size());
}

void CrowdSystem::setupMarching() {
  behaviors.clear();

  auto *path = addBehavior<PathFollowBehavior>();
  path->weight = 2.0f;

  auto *sep = addBehavior<SeparationBehavior>();
  sep->weight = 0.5f;
  sep->separationRadius = 1.5f;

  auto *align = addBehavior<AlignmentBehavior>();
  align->weight = 1.0f;

  spdlog::info("CrowdSystem: setup marching with {} behaviors",
               behaviors.size());
}

} // namespace kinetix
