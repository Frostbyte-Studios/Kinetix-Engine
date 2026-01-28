#include "../physics/BulletConversion.h"
#include "../physics/PhysicsWorld.h"
#include "Node.h"
#include <spdlog/spdlog.h>

namespace kinetix {

RigidBodyNode::RigidBodyNode() : Node("RigidBody") {}

void RigidBodyNode::doCook() {
  if (m_inputs.empty()) {
    spdlog::warn("RigidBodyNode: No input geometry");
    return;
  }

  // Get input geometry
  m_inputs[0]->cook();
  m_output = m_inputs[0]->getOutput();

  if (m_output.P.empty()) {
    spdlog::warn("RigidBodyNode: Input geometry is empty");
    return;
  }

  // Create a temporary physics world for this simulation
  PhysicsWorld world;

  // Create collision shape based on shape type
  btCollisionShape *shape = nullptr;
  if (shapeType == ShapeType::ConvexHull) {
    shape = BulletConversion::createConvexHull(m_output);
  } else {
    shape = BulletConversion::createBoxShape(m_output);
  }

  if (!shape) {
    spdlog::error("RigidBodyNode: Failed to create collision shape");
    return;
  }

  // Compute center of mass (centroid)
  glm::vec3 centroid(0, 0, 0);
  for (const auto &p : m_output.P) {
    centroid += p;
  }
  centroid /= static_cast<float>(m_output.P.size());

  // Create rigid body
  btTransform startTransform;
  startTransform.setIdentity();
  startTransform.setOrigin(BulletConversion::toBullet(centroid));

  btScalar btMass = mass;
  btVector3 localInertia(0, 0, 0);

  // Calculate inertia for dynamic objects
  if (btMass > 0.0f && !isKinematic) {
    shape->calculateLocalInertia(btMass, localInertia);
  }

  auto *motionState = new btDefaultMotionState(startTransform);
  btRigidBody::btRigidBodyConstructionInfo rbInfo(btMass, motionState, shape,
                                                  localInertia);
  rbInfo.m_friction = friction;
  rbInfo.m_restitution = restitution;

  auto *body = new btRigidBody(rbInfo);

  // Set kinematic flag if needed
  if (isKinematic || btMass == 0.0f) {
    body->setCollisionFlags(body->getCollisionFlags() |
                            btCollisionObject::CF_KINEMATIC_OBJECT);
  }

  // Set initial velocities
  if (btMass > 0.0f) {
    body->setLinearVelocity(BulletConversion::toBullet(initialVelocity));
    body->setAngularVelocity(
        BulletConversion::toBullet(initialAngularVelocity));
  }

  // Add to world
  world.addRigidBody(body);

  // Simulate
  spdlog::info(
      "RigidBodyNode: Simulating {} frames (mass={}, shape={})", frameCount,
      mass, shapeType == ShapeType::ConvexHull ? "ConvexHull" : "BoundingBox");

  for (int frame = 0; frame < frameCount; ++frame) {
    world.step(timeStep);
  }

  // Extract final transform
  btTransform finalTransform;
  body->getMotionState()->getWorldTransform(finalTransform);

  // Update geometry with final position
  BulletConversion::updateGeometryFromTransform(m_output, finalTransform);

  // Cleanup
  delete body->getMotionState();
  delete shape;
  delete body;

  spdlog::debug("RigidBodyNode: Simulation complete");
}

} // namespace kinetix
