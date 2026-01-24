#pragma once

#include "../graph/Node.h"
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <memory>
#include <vector>

// Forward declarations for Bullet Physics types
class btDefaultCollisionConfiguration;
class btCollisionDispatcher;
class btBroadphaseInterface;
class btSequentialImpulseConstraintSolver;
class btDiscreteDynamicsWorld;
class btRigidBody;
class btCollisionShape;
class btTypedConstraint;

namespace kinetix {

/**
 * @brief Collision shape types for rigid bodies.
 */
enum class CollisionShapeType {
  Box,
  Sphere,
  Capsule,
  ConvexHull,
  TriangleMesh // Static only
};

/**
 * @brief Constraint types for connecting rigid bodies.
 */
enum class ConstraintType {
  Glue,       // Fixed connection (breaks under threshold)
  Hinge,      // Single axis rotation
  Slider,     // Single axis translation
  ConeTwist,  // Ball-socket joint with limits
  Generic6DOF // Full 6 degrees of freedom with limits
};

/**
 * @brief Represents a single rigid body piece.
 */
struct RigidBodyPiece {
  int id = 0;
  std::string name;

  // Transform
  glm::vec3 position = {0, 0, 0};
  glm::quat rotation = glm::quat(1, 0, 0, 0);
  glm::vec3 scale = {1, 1, 1};

  // Physics properties
  float mass = 1.0f; // 0 = static/kinematic
  float friction = 0.5f;
  float restitution = 0.3f; // Bounciness
  float linearDamping = 0.05f;
  float angularDamping = 0.1f;

  // Velocity
  glm::vec3 linearVelocity = {0, 0, 0};
  glm::vec3 angularVelocity = {0, 0, 0};

  // Shape
  CollisionShapeType shapeType = CollisionShapeType::ConvexHull;

  // Geometry reference (indices into source geometry)
  std::vector<uint32_t> primitiveIndices;

  // Bullet internals (managed by solver)
  btRigidBody *bulletBody = nullptr;
  btCollisionShape *bulletShape = nullptr;

  // State
  bool active = true;
  bool sleeping = false;
};

/**
 * @brief Represents a constraint between two rigid bodies.
 */
struct RigidBodyConstraint {
  int id = 0;
  ConstraintType type = ConstraintType::Glue;

  int bodyA = -1; // -1 = world
  int bodyB = -1;

  // Anchor points in local space
  glm::vec3 anchorA = {0, 0, 0};
  glm::vec3 anchorB = {0, 0, 0};

  // Axis for hinge/slider
  glm::vec3 axisA = {1, 0, 0};
  glm::vec3 axisB = {1, 0, 0};

  // Limits
  float breakingThreshold = 0.0f; // 0 = unbreakable
  float lowerLimit = 0.0f;
  float upperLimit = 0.0f;

  // State
  bool broken = false;
  float accumulatedImpulse = 0.0f;

  // Bullet internal
  btTypedConstraint *bulletConstraint = nullptr;
};

/**
 * @brief RBD Solver Node - Rigid Body Dynamics using Bullet Physics.
 *
 * Equivalent to Houdini's Bullet RBD Solver.
 */
class RBDSolverNode : public Node {
public:
  RBDSolverNode();
  ~RBDSolverNode();

  // Simulation settings
  float timeStep = 1.0f / 60.0f;
  int substeps = 2;
  int maxIterations = 10;

  // World settings
  glm::vec3 gravity = {0, -9.81f, 0};

  // Ground plane
  bool useGroundPlane = true;
  float groundY = 0.0f;
  float groundFriction = 0.8f;
  float groundRestitution = 0.3f;

  // Pieces and constraints
  std::vector<RigidBodyPiece> pieces;
  std::vector<RigidBodyConstraint> constraints;

  /// Initialize the simulation from input geometry
  void initialize();

  /// Step the simulation
  void step(float deltaTime);

  /// Reset to initial state
  void reset();

  /// Add a rigid body piece
  int addPiece(const RigidBodyPiece &piece);

  /// Add a constraint between pieces
  int addConstraint(const RigidBodyConstraint &constraint);

  /// Remove a piece
  void removePiece(int id);

  /// Break a constraint
  void breakConstraint(int id);

  /// Apply impulse to a piece
  void applyImpulse(int pieceId, const glm::vec3 &impulse,
                    const glm::vec3 &position);

  /// Apply force to a piece
  void applyForce(int pieceId, const glm::vec3 &force);

protected:
  void doCook() override;

private:
  // Bullet Physics world components
  std::unique_ptr<btDefaultCollisionConfiguration> m_collisionConfig;
  std::unique_ptr<btCollisionDispatcher> m_dispatcher;
  std::unique_ptr<btBroadphaseInterface> m_broadphase;
  std::unique_ptr<btSequentialImpulseConstraintSolver> m_solver;
  std::unique_ptr<btDiscreteDynamicsWorld> m_world;

  btRigidBody *m_groundBody = nullptr;
  btCollisionShape *m_groundShape = nullptr;

  bool m_initialized = false;
  float m_accumulatedTime = 0.0f;

  void createBulletWorld();
  void destroyBulletWorld();
  void createGroundPlane();
  btCollisionShape *createCollisionShape(const RigidBodyPiece &piece,
                                         const Geometry &geo);
  void syncFromBullet();
  void syncToBullet();
  void updateGeometry();
  void checkConstraintBreaking();
};

/**
 * @brief Fractures geometry into pieces for RBD simulation.
 */
class FractureNode : public Node {
public:
  FractureNode();

  enum class FractureMode {
    Voronoi, // Voronoi cell fracturing
    Boolean, // Boolean cuts
    Uniform  // Uniform grid
  };
  FractureMode mode = FractureMode::Voronoi;

  int numPieces = 10;
  int seed = 0;

  // Voronoi settings
  float noiseAmplitude = 0.0f;
  float noiseFrequency = 1.0f;

protected:
  void doCook() override;
};

/**
 * @brief Creates constraints between RBD pieces.
 */
class GlueConstraintNode : public Node {
public:
  GlueConstraintNode();

  float searchRadius = 0.1f;
  float breakingThreshold = 1000.0f; // Force in Newtons
  bool createInternalConstraints = true;

protected:
  void doCook() override;
};

} // namespace kinetix
