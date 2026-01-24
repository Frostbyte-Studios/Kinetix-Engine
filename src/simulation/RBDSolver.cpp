#include "RBDSolver.h"
#include <spdlog/spdlog.h>

// Bullet Physics headers
#include <BulletCollision/CollisionShapes/btConvexHullShape.h>
#include <BulletCollision/CollisionShapes/btShapeHull.h>
#include <btBulletDynamicsCommon.h>

namespace kinetix {

// --- RBDSolverNode Implementation ---

RBDSolverNode::RBDSolverNode() : Node("RBDSolver") {}

RBDSolverNode::~RBDSolverNode() { destroyBulletWorld(); }

void RBDSolverNode::createBulletWorld() {
  m_collisionConfig = std::make_unique<btDefaultCollisionConfiguration>();
  m_dispatcher =
      std::make_unique<btCollisionDispatcher>(m_collisionConfig.get());
  m_broadphase = std::make_unique<btDbvtBroadphase>();
  m_solver = std::make_unique<btSequentialImpulseConstraintSolver>();

  m_world = std::make_unique<btDiscreteDynamicsWorld>(
      m_dispatcher.get(), m_broadphase.get(), m_solver.get(),
      m_collisionConfig.get());

  m_world->setGravity(btVector3(gravity.x, gravity.y, gravity.z));
  m_world->getSolverInfo().m_numIterations = maxIterations;

  if (useGroundPlane) {
    createGroundPlane();
  }
}

void RBDSolverNode::destroyBulletWorld() {
  // Remove constraints first
  for (auto &constraint : constraints) {
    if (constraint.bulletConstraint && m_world) {
      m_world->removeConstraint(constraint.bulletConstraint);
      delete constraint.bulletConstraint;
      constraint.bulletConstraint = nullptr;
    }
  }

  // Remove bodies
  for (auto &piece : pieces) {
    if (piece.bulletBody && m_world) {
      m_world->removeRigidBody(piece.bulletBody);
      delete piece.bulletBody->getMotionState();
      delete piece.bulletBody;
      piece.bulletBody = nullptr;
    }
    if (piece.bulletShape) {
      delete piece.bulletShape;
      piece.bulletShape = nullptr;
    }
  }

  // Remove ground
  if (m_groundBody && m_world) {
    m_world->removeRigidBody(m_groundBody);
    delete m_groundBody->getMotionState();
    delete m_groundBody;
    m_groundBody = nullptr;
  }
  if (m_groundShape) {
    delete m_groundShape;
    m_groundShape = nullptr;
  }

  m_world.reset();
  m_solver.reset();
  m_broadphase.reset();
  m_dispatcher.reset();
  m_collisionConfig.reset();

  m_initialized = false;
}

void RBDSolverNode::createGroundPlane() {
  m_groundShape = new btStaticPlaneShape(btVector3(0, 1, 0), groundY);

  btTransform groundTransform;
  groundTransform.setIdentity();

  btDefaultMotionState *motionState = new btDefaultMotionState(groundTransform);
  btRigidBody::btRigidBodyConstructionInfo rbInfo(0.0f, motionState,
                                                  m_groundShape);
  rbInfo.m_friction = groundFriction;
  rbInfo.m_restitution = groundRestitution;

  m_groundBody = new btRigidBody(rbInfo);
  m_world->addRigidBody(m_groundBody);
}

btCollisionShape *
RBDSolverNode::createCollisionShape(const RigidBodyPiece &piece,
                                    const Geometry &geo) {
  switch (piece.shapeType) {
  case CollisionShapeType::Box: {
    btVector3 halfExtents(piece.scale.x / 2, piece.scale.y / 2,
                          piece.scale.z / 2);
    return new btBoxShape(halfExtents);
  }
  case CollisionShapeType::Sphere: {
    float radius = std::max({piece.scale.x, piece.scale.y, piece.scale.z}) / 2;
    return new btSphereShape(radius);
  }
  case CollisionShapeType::Capsule: {
    float radius = std::max(piece.scale.x, piece.scale.z) / 2;
    float height = piece.scale.y - 2 * radius;
    return new btCapsuleShape(radius, height);
  }
  case CollisionShapeType::ConvexHull: {
    // Build convex hull from geometry points
    btConvexHullShape *hull = new btConvexHullShape();

    // If piece has specific primitives, use only those
    if (!piece.primitiveIndices.empty()) {
      for (uint32_t primIdx : piece.primitiveIndices) {
        if (primIdx * 3 + 2 < geo.indices.size()) {
          for (int i = 0; i < 3; ++i) {
            uint32_t ptIdx = geo.indices[primIdx * 3 + i];
            if (ptIdx < geo.P.size()) {
              const auto &p = geo.P[ptIdx];
              hull->addPoint(btVector3(p.x, p.y, p.z));
            }
          }
        }
      }
    } else {
      // Use all points
      for (const auto &p : geo.P) {
        hull->addPoint(btVector3(p.x, p.y, p.z));
      }
    }

    // Optimize the hull
    hull->optimizeConvexHull();
    return hull;
  }
  case CollisionShapeType::TriangleMesh:
  default:
    // Fall back to box for now
    return new btBoxShape(btVector3(0.5f, 0.5f, 0.5f));
  }
}

void RBDSolverNode::initialize() {
  destroyBulletWorld();
  createBulletWorld();

  // Get input geometry for convex hull shapes
  Geometry *inputGeo = nullptr;
  if (!m_inputs.empty()) {
    inputGeo = m_inputs[0]->cook();
  }

  // Create rigid bodies
  for (auto &piece : pieces) {
    // Create collision shape
    if (inputGeo) {
      piece.bulletShape = createCollisionShape(piece, *inputGeo);
    } else {
      piece.bulletShape = new btBoxShape(btVector3(0.5f, 0.5f, 0.5f));
    }

    // Calculate local inertia
    btVector3 localInertia(0, 0, 0);
    if (piece.mass > 0) {
      piece.bulletShape->calculateLocalInertia(piece.mass, localInertia);
    }

    // Create transform
    btTransform startTransform;
    startTransform.setIdentity();
    startTransform.setOrigin(
        btVector3(piece.position.x, piece.position.y, piece.position.z));
    startTransform.setRotation(btQuaternion(piece.rotation.x, piece.rotation.y,
                                            piece.rotation.z,
                                            piece.rotation.w));

    // Create motion state
    btDefaultMotionState *motionState =
        new btDefaultMotionState(startTransform);

    // Create rigid body
    btRigidBody::btRigidBodyConstructionInfo rbInfo(
        piece.mass, motionState, piece.bulletShape, localInertia);
    rbInfo.m_friction = piece.friction;
    rbInfo.m_restitution = piece.restitution;
    rbInfo.m_linearDamping = piece.linearDamping;
    rbInfo.m_angularDamping = piece.angularDamping;

    piece.bulletBody = new btRigidBody(rbInfo);

    // Set initial velocity
    piece.bulletBody->setLinearVelocity(btVector3(piece.linearVelocity.x,
                                                  piece.linearVelocity.y,
                                                  piece.linearVelocity.z));
    piece.bulletBody->setAngularVelocity(btVector3(piece.angularVelocity.x,
                                                   piece.angularVelocity.y,
                                                   piece.angularVelocity.z));

    m_world->addRigidBody(piece.bulletBody);
  }

  // Create constraints
  for (auto &constraint : constraints) {
    if (constraint.broken)
      continue;

    btRigidBody *bodyA =
        (constraint.bodyA >= 0 && constraint.bodyA < pieces.size())
            ? pieces[constraint.bodyA].bulletBody
            : nullptr;
    btRigidBody *bodyB =
        (constraint.bodyB >= 0 && constraint.bodyB < pieces.size())
            ? pieces[constraint.bodyB].bulletBody
            : nullptr;

    if (!bodyA && !bodyB)
      continue;

    // Use fixed body for world attachments
    btRigidBody &refA = bodyA                                ? *bodyA
                        : m_world->getGravity().length() > 0 ? *m_groundBody
                                                             : *bodyB;
    btRigidBody &refB = bodyB ? *bodyB : *m_groundBody;

    btTransform frameA, frameB;
    frameA.setIdentity();
    frameA.setOrigin(btVector3(constraint.anchorA.x, constraint.anchorA.y,
                               constraint.anchorA.z));
    frameB.setIdentity();
    frameB.setOrigin(btVector3(constraint.anchorB.x, constraint.anchorB.y,
                               constraint.anchorB.z));

    switch (constraint.type) {
    case ConstraintType::Glue: {
      auto *c = new btFixedConstraint(refA, refB, frameA, frameB);
      if (constraint.breakingThreshold > 0) {
        c->setBreakingImpulseThreshold(constraint.breakingThreshold);
      }
      constraint.bulletConstraint = c;
      m_world->addConstraint(c, true);
      break;
    }
    case ConstraintType::Hinge: {
      btVector3 axisA(constraint.axisA.x, constraint.axisA.y,
                      constraint.axisA.z);
      btVector3 axisB(constraint.axisB.x, constraint.axisB.y,
                      constraint.axisB.z);
      auto *c = new btHingeConstraint(refA, refB, frameA.getOrigin(),
                                      frameB.getOrigin(), axisA, axisB);
      c->setLimit(constraint.lowerLimit, constraint.upperLimit);
      constraint.bulletConstraint = c;
      m_world->addConstraint(c, true);
      break;
    }
    case ConstraintType::Slider: {
      auto *c = new btSliderConstraint(refA, refB, frameA, frameB, true);
      c->setLowerLinLimit(constraint.lowerLimit);
      c->setUpperLinLimit(constraint.upperLimit);
      constraint.bulletConstraint = c;
      m_world->addConstraint(c, true);
      break;
    }
    case ConstraintType::ConeTwist: {
      auto *c = new btConeTwistConstraint(refA, refB, frameA, frameB);
      c->setLimit(constraint.upperLimit, constraint.upperLimit,
                  constraint.upperLimit);
      constraint.bulletConstraint = c;
      m_world->addConstraint(c, true);
      break;
    }
    case ConstraintType::Generic6DOF: {
      auto *c = new btGeneric6DofConstraint(refA, refB, frameA, frameB, true);
      constraint.bulletConstraint = c;
      m_world->addConstraint(c, true);
      break;
    }
    }
  }

  m_initialized = true;
  spdlog::info("RBDSolver initialized with {} pieces, {} constraints",
               pieces.size(), constraints.size());
}

void RBDSolverNode::step(float deltaTime) {
  if (!m_initialized) {
    initialize();
  }

  m_accumulatedTime += deltaTime;

  while (m_accumulatedTime >= timeStep) {
    m_world->stepSimulation(timeStep, substeps, timeStep / substeps);
    m_accumulatedTime -= timeStep;
    checkConstraintBreaking();
  }

  syncFromBullet();
}

void RBDSolverNode::reset() {
  destroyBulletWorld();
  m_accumulatedTime = 0.0f;
}

void RBDSolverNode::syncFromBullet() {
  for (auto &piece : pieces) {
    if (!piece.bulletBody)
      continue;

    btTransform transform;
    piece.bulletBody->getMotionState()->getWorldTransform(transform);

    auto origin = transform.getOrigin();
    piece.position = glm::vec3(origin.x(), origin.y(), origin.z());

    auto rot = transform.getRotation();
    piece.rotation = glm::quat(rot.w(), rot.x(), rot.y(), rot.z());

    auto linVel = piece.bulletBody->getLinearVelocity();
    piece.linearVelocity = glm::vec3(linVel.x(), linVel.y(), linVel.z());

    auto angVel = piece.bulletBody->getAngularVelocity();
    piece.angularVelocity = glm::vec3(angVel.x(), angVel.y(), angVel.z());

    piece.sleeping = !piece.bulletBody->isActive();
  }
}

void RBDSolverNode::checkConstraintBreaking() {
  for (auto &constraint : constraints) {
    if (constraint.broken || !constraint.bulletConstraint)
      continue;

    float impulse = constraint.bulletConstraint->getAppliedImpulse();
    constraint.accumulatedImpulse =
        std::max(constraint.accumulatedImpulse, std::abs(impulse));

    if (constraint.breakingThreshold > 0 &&
        constraint.accumulatedImpulse > constraint.breakingThreshold) {
      breakConstraint(constraint.id);
    }
  }
}

int RBDSolverNode::addPiece(const RigidBodyPiece &piece) {
  RigidBodyPiece newPiece = piece;
  newPiece.id = static_cast<int>(pieces.size());
  pieces.push_back(newPiece);
  return newPiece.id;
}

int RBDSolverNode::addConstraint(const RigidBodyConstraint &constraint) {
  RigidBodyConstraint newConstraint = constraint;
  newConstraint.id = static_cast<int>(constraints.size());
  constraints.push_back(newConstraint);
  return newConstraint.id;
}

void RBDSolverNode::removePiece(int id) {
  for (auto it = pieces.begin(); it != pieces.end(); ++it) {
    if (it->id == id) {
      if (it->bulletBody && m_world) {
        m_world->removeRigidBody(it->bulletBody);
        delete it->bulletBody->getMotionState();
        delete it->bulletBody;
      }
      if (it->bulletShape) {
        delete it->bulletShape;
      }
      pieces.erase(it);
      break;
    }
  }
}

void RBDSolverNode::breakConstraint(int id) {
  for (auto &constraint : constraints) {
    if (constraint.id == id && !constraint.broken) {
      if (constraint.bulletConstraint && m_world) {
        m_world->removeConstraint(constraint.bulletConstraint);
        delete constraint.bulletConstraint;
        constraint.bulletConstraint = nullptr;
      }
      constraint.broken = true;
      spdlog::debug("Constraint {} broken", id);
    }
  }
}

void RBDSolverNode::applyImpulse(int pieceId, const glm::vec3 &impulse,
                                 const glm::vec3 &position) {
  for (auto &piece : pieces) {
    if (piece.id == pieceId && piece.bulletBody) {
      piece.bulletBody->applyImpulse(
          btVector3(impulse.x, impulse.y, impulse.z),
          btVector3(position.x, position.y, position.z));
      break;
    }
  }
}

void RBDSolverNode::applyForce(int pieceId, const glm::vec3 &force) {
  for (auto &piece : pieces) {
    if (piece.id == pieceId && piece.bulletBody) {
      piece.bulletBody->applyCentralForce(btVector3(force.x, force.y, force.z));
      break;
    }
  }
}

void RBDSolverNode::updateGeometry() {
  m_output.clear();

  // For each piece, output its transformed geometry
  // This is a simplified version - real implementation would transform mesh
  // vertices
  for (const auto &piece : pieces) {
    if (!piece.active)
      continue;

    // Add piece center as a point
    m_output.P.push_back(piece.position);
    m_output.N.push_back(glm::vec3(0, 1, 0));
  }

  // Add piece attributes
  if (!pieces.empty()) {
    auto &pieceId = m_output.createPointAttrib<int>("piece");
    auto &sleeping = m_output.createPointAttrib<int>("sleeping");
    auto &vel = m_output.createPointAttrib<glm::vec3>("v");
    auto &angVel = m_output.createPointAttrib<glm::vec3>("w");

    for (size_t i = 0; i < pieces.size(); ++i) {
      pieceId[i] = pieces[i].id;
      sleeping[i] = pieces[i].sleeping ? 1 : 0;
      vel[i] = pieces[i].linearVelocity;
      angVel[i] = pieces[i].angularVelocity;
    }
  }
}

void RBDSolverNode::doCook() {
  step(timeStep);
  updateGeometry();
  spdlog::debug("RBDSolver: {} active pieces", pieces.size());
}

// --- FractureNode Implementation ---

FractureNode::FractureNode() : Node("Fracture") {}

void FractureNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  m_output = *m_inputs[0]->cook();

  // TODO: Implement actual Voronoi fracturing
  // This is a placeholder that creates random groupings
  spdlog::debug("Fracture: would create {} pieces from {} points", numPieces,
                m_output.numPoints());
}

// --- GlueConstraintNode Implementation ---

GlueConstraintNode::GlueConstraintNode() : Node("GlueConstraint") {}

void GlueConstraintNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  m_output = *m_inputs[0]->cook();

  // TODO: Implement actual constraint generation based on proximity
  spdlog::debug("GlueConstraint: searchRadius={}, breakThreshold={}",
                searchRadius, breakingThreshold);
}

} // namespace kinetix
