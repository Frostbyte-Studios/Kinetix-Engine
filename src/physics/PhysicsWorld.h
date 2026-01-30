#pragma once

#include <btBulletDynamicsCommon.h>
#include <memory>
#include <vector>

namespace kinetix {

/**
 * @brief Wrapper around Bullet Physics dynamics world.
 *
 * Manages the Bullet physics simulation, including collision detection,
 * rigid body dynamics, and constraints. Provides a simplified interface
 * for integrating physics into the Kinetix node graph.
 */
class PhysicsWorld {
public:
  PhysicsWorld();
  ~PhysicsWorld();

  /// Steps the physics simulation forward by deltaTime seconds.
  void step(float deltaTime, int maxSubSteps = 10);

  /// Adds a rigid body to the simulation.
  void addRigidBody(btRigidBody *body);

  /// Removes a rigid body from the simulation.
  void removeRigidBody(btRigidBody *body);

  /// Sets gravity vector (default: 0, -9.8, 0).
  void setGravity(const btVector3 &gravity);

  /// Gets the underlying Bullet dynamics world (for advanced usage).
  btDiscreteDynamicsWorld *getWorld() { return m_dynamicsWorld.get(); }

  /// Resets the simulation (removes all bodies).
  void reset();

private:
  std::unique_ptr<btDefaultCollisionConfiguration> m_collisionConfig;
  std::unique_ptr<btCollisionDispatcher> m_dispatcher;
  std::unique_ptr<btBroadphaseInterface> m_broadphase;
  std::unique_ptr<btSequentialImpulseConstraintSolver> m_solver;
  std::unique_ptr<btDiscreteDynamicsWorld> m_dynamicsWorld;

  std::vector<btRigidBody *> m_rigidBodies; // Track for cleanup
};

} // namespace kinetix
