#pragma once

#include "../kernel/Geometry.h"
#include <functional>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <memory>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

namespace kinetix {

/**
 * @brief Agent state for crowd simulation.
 */
struct AgentState {
  std::string name;
  std::function<void(class Agent &agent, float dt)> onEnter;
  std::function<void(class Agent &agent, float dt)> onUpdate;
  std::function<void(class Agent &agent, float dt)> onExit;
  std::vector<std::pair<std::string, std::function<bool(const Agent &)>>>
      transitions;
};

/**
 * @brief State machine for agent behavior.
 */
class StateMachine {
public:
  StateMachine();

  void addState(const std::string &name, AgentState state);
  void setInitialState(const std::string &name);
  void update(class Agent &agent, float dt);

  std::string currentState() const { return m_currentState; }

private:
  std::unordered_map<std::string, AgentState> m_states;
  std::string m_currentState;
};

/**
 * @brief Individual agent in crowd simulation.
 */
class Agent {
public:
  Agent();

  int id = 0;
  std::string name;

  glm::vec3 position = {0, 0, 0};
  glm::vec3 velocity = {0, 0, 0};
  glm::vec3 acceleration = {0, 0, 0};
  glm::quat orientation = glm::quat(1, 0, 0, 0);

  float speed = 0.0f;
  float maxSpeed = 5.0f;
  float maxForce = 10.0f;
  float mass = 1.0f;
  float radius = 0.5f;

  glm::vec3 targetPosition = {0, 0, 0};
  Agent *targetAgent = nullptr;

  int currentClip = 0;
  float clipTime = 0.0f;
  float clipSpeed = 1.0f;

  StateMachine stateMachine;
  std::unordered_map<std::string, float> attributes;

  void update(float dt);
  void applyForce(const glm::vec3 &force);

  glm::vec3 forward() const;
  glm::vec3 right() const;

  void lookAt(const glm::vec3 &target);
  void setTarget(const glm::vec3 &pos);
};

/**
 * @brief Steering behavior for agent locomotion.
 */
class SteeringBehavior {
public:
  SteeringBehavior(const std::string &name);
  virtual ~SteeringBehavior() = default;

  std::string name;
  float weight = 1.0f;
  bool enabled = true;

  virtual glm::vec3 calculate(Agent &agent, const class CrowdSystem &crowd) = 0;
};

class SeekBehavior : public SteeringBehavior {
public:
  SeekBehavior();
  glm::vec3 calculate(Agent &agent, const class CrowdSystem &crowd) override;
  float arrivalRadius = 1.0f;
};

class FleeBehavior : public SteeringBehavior {
public:
  FleeBehavior();
  glm::vec3 calculate(Agent &agent, const class CrowdSystem &crowd) override;
  float panicRadius = 5.0f;
};

class WanderBehavior : public SteeringBehavior {
public:
  WanderBehavior();
  glm::vec3 calculate(Agent &agent, const class CrowdSystem &crowd) override;
  float wanderRadius = 1.0f;
  float wanderDistance = 2.0f;
  float wanderJitter = 0.5f;

private:
  glm::vec3 m_wanderTarget = {0, 0, 1};
  std::mt19937 m_rng;
};

class SeparationBehavior : public SteeringBehavior {
public:
  SeparationBehavior();
  glm::vec3 calculate(Agent &agent, const class CrowdSystem &crowd) override;
  float separationRadius = 2.0f;
};

class AlignmentBehavior : public SteeringBehavior {
public:
  AlignmentBehavior();
  glm::vec3 calculate(Agent &agent, const class CrowdSystem &crowd) override;
  float alignmentRadius = 5.0f;
};

class CohesionBehavior : public SteeringBehavior {
public:
  CohesionBehavior();
  glm::vec3 calculate(Agent &agent, const class CrowdSystem &crowd) override;
  float cohesionRadius = 10.0f;
};

class ObstacleAvoidanceBehavior : public SteeringBehavior {
public:
  ObstacleAvoidanceBehavior();
  glm::vec3 calculate(Agent &agent, const class CrowdSystem &crowd) override;
  float detectionLength = 3.0f;
};

class PathFollowBehavior : public SteeringBehavior {
public:
  PathFollowBehavior();
  glm::vec3 calculate(Agent &agent, const class CrowdSystem &crowd) override;

  std::vector<glm::vec3> path;
  float pathRadius = 1.0f;
  bool loop = false;

private:
  int m_currentWaypoint = 0;
};

/**
 * @brief Terrain for crowd navigation.
 */
class CrowdTerrain {
public:
  CrowdTerrain();

  float getHeight(float x, float z) const;
  glm::vec3 getNormal(float x, float z) const;
  bool isWalkable(float x, float z) const;

  std::vector<float> heightfield;
  int resolutionX = 64;
  int resolutionZ = 64;
  float cellSize = 1.0f;
  glm::vec3 origin = {0, 0, 0};
  float maxSlope = 45.0f;
};

/**
 * @brief Obstacle for crowd avoidance.
 */
struct CrowdObstacle {
  enum class Type { Sphere, Box, Capsule };
  Type type = Type::Sphere;
  glm::vec3 position = {0, 0, 0};
  glm::vec3 size = {1, 1, 1};
  float radius = 1.0f;
};

/**
 * @brief Main crowd simulation system.
 */
class CrowdSystem {
public:
  CrowdSystem();

  std::vector<std::unique_ptr<Agent>> agents;
  std::vector<std::unique_ptr<SteeringBehavior>> behaviors;
  std::vector<CrowdObstacle> obstacles;
  CrowdTerrain terrain;

  float globalMaxSpeed = 5.0f;
  bool useTerrain = true;
  bool useObstacles = true;

  Agent *createAgent();
  void removeAgent(int id);
  Agent *getAgent(int id);
  std::vector<Agent *> getNeighbors(const Agent &agent, float radius) const;

  template <typename T, typename... Args> T *addBehavior(Args &&...args) {
    auto b = std::make_unique<T>(std::forward<Args>(args)...);
    T *ptr = b.get();
    behaviors.push_back(std::move(b));
    return ptr;
  }

  void update(float dt);
  void reset();

  Geometry toGeometry() const;

  void setupFlocking();
  void setupPanic();
  void setupMarching();

private:
  int m_nextId = 1;

  void applySteering(float dt);
  void applyTerrainAdaptation(float dt);
  void resolveCollisions();
};

} // namespace kinetix
