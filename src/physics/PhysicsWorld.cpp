#include "PhysicsWorld.h"
#include <spdlog/spdlog.h>

namespace kinetix {

PhysicsWorld::PhysicsWorld() {
  // Collision configuration contains default setup for memory, collision setup
  m_collisionConfig = std::make_unique<btDefaultCollisionConfiguration>();

  // Use the default collision dispatcher
  m_dispatcher =
      std::make_unique<btCollisionDispatcher>(m_collisionConfig.get());

  // btDbvtBroadphase is a good general purpose broadphase
  m_broadphase = std::make_unique<btDbvtBroadphase>();

  // The default constraint solver
  m_solver = std::make_unique<btSequentialImpulseConstraintSolver>();

  // Create the dynamics world
  m_dynamicsWorld = std::make_unique<btDiscreteDynamicsWorld>(
      m_dispatcher.get(), m_broadphase.get(), m_solver.get(),
      m_collisionConfig.get());

  // Set default gravity (Earth: -9.8 m/s^2 in Y axis)
  m_dynamicsWorld->setGravity(btVector3(0, -9.8, 0));

  spdlog::info("PhysicsWorld initialized with gravity (0, -9.8, 0)");
}

PhysicsWorld::~PhysicsWorld() {
  // Cleanup: remove all rigid bodies
  for (auto *body : m_rigidBodies) {
    if (body) {
      m_dynamicsWorld->removeRigidBody(body);
      delete body->getMotionState();
      delete body->getCollisionShape();
      delete body;
    }
  }
  m_rigidBodies.clear();

  spdlog::debug("PhysicsWorld destroyed");
}

void PhysicsWorld::step(float deltaTime, int maxSubSteps) {
  // Fixed timestep: 1/60 second = ~0.0167s
  const float fixedTimeStep = 1.0f / 60.0f;
  m_dynamicsWorld->stepSimulation(deltaTime, maxSubSteps, fixedTimeStep);
}

void PhysicsWorld::addRigidBody(btRigidBody *body) {
  if (!body) {
    spdlog::warn("Attempted to add null rigid body");
    return;
  }

  m_dynamicsWorld->addRigidBody(body);
  m_rigidBodies.push_back(body);
  spdlog::debug("Added rigid body to physics world (total: {})",
                m_rigidBodies.size());
}

void PhysicsWorld::removeRigidBody(btRigidBody *body) {
  if (!body)
    return;

  m_dynamicsWorld->removeRigidBody(body);

  // Remove from tracking vector
  auto it = std::find(m_rigidBodies.begin(), m_rigidBodies.end(), body);
  if (it != m_rigidBodies.end()) {
    m_rigidBodies.erase(it);
  }

  spdlog::debug("Removed rigid body from physics world");
}

void PhysicsWorld::setGravity(const btVector3 &gravity) {
  m_dynamicsWorld->setGravity(gravity);
  spdlog::info("Gravity set to ({}, {}, {})", gravity.x(), gravity.y(),
               gravity.z());
}

void PhysicsWorld::reset() {
  // Remove all rigid bodies
  for (auto *body : m_rigidBodies) {
    if (body) {
      m_dynamicsWorld->removeRigidBody(body);
      delete body->getMotionState();
      delete body->getCollisionShape();
      delete body;
    }
  }
  m_rigidBodies.clear();

  spdlog::info("PhysicsWorld reset");
}

} // namespace kinetix
