#pragma once

#include "../kernel/Geometry.h"
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace kinetix {

/**
 * @brief Base class for all procedural nodes.
 *
 * Implements the "dirty bit" pattern for efficient re-cooking.
 */
class Node {
public:
  Node(const std::string &name);
  virtual ~Node() = default;

  /// Cooks the node if dirty, then returns the output geometry.
  Geometry *cook();

  /// Marks this node and all downstream nodes as dirty.
  void markDirty();

  /// Returns true if this node needs to be re-cooked.
  bool isDirty() const { return m_dirty; }

  /// Returns the node's name.
  const std::string &getName() const { return m_name; }

  /// Adds an input connection.
  void addInput(std::shared_ptr<Node> input);

  /// Returns the output geometry.
  Geometry &getOutput() { return m_output; }
  const Geometry &getOutput() const { return m_output; }

  /// Returns the input nodes.
  std::vector<std::shared_ptr<Node>> &getInputs() { return m_inputs; }
  const std::vector<std::shared_ptr<Node>> &getInputs() const {
    return m_inputs;
  }

  void setGPUManager(class GPUComputeManager *manager) {
    m_gpuManager = manager;
  }

protected:
  /// Override this to implement the node's cooking logic.
  virtual void doCook() = 0;

  uint64_t m_id; // Unique identifier for serialization
  std::string m_name;
  bool m_dirty = true;
  Geometry m_output;
  std::vector<std::shared_ptr<Node>> m_inputs;
  std::vector<Node *> m_outputs; // Weak refs to downstream nodes
  class GPUComputeManager *m_gpuManager = nullptr;

  static uint64_t s_nextId;
};

// --- Specific Node Types ---

class BoxNode : public Node {
public:
  BoxNode(float size = 1.0f);
  float size = 1.0f;

protected:
  void doCook() override;
};

class TransformNode : public Node {
public:
  TransformNode();
  glm::vec3 translate = {0, 0, 0};
  glm::vec3 rotate = {0, 0, 0}; // Euler angles in degrees
  glm::vec3 scale = {1, 1, 1};

protected:
  void doCook() override;
};

class SphereNode : public Node {
public:
  SphereNode(float radius = 1.0f, int rows = 16, int cols = 32);
  float radius = 1.0f;
  int rows = 16;
  int cols = 32;

protected:
  void doCook() override;
};

class GridNode : public Node {
public:
  GridNode(int rows = 10, int cols = 10, float spacing = 1.0f);
  int rows = 10;
  int cols = 10;
  float spacing = 1.0f;

protected:
  void doCook() override;
};

// --- Phase 2A SOP Nodes ---

/**
 * @brief Combines multiple input geometries into one.
 * Equivalent to Houdini's Merge SOP.
 */
class MergeNode : public Node {
public:
  MergeNode();

protected:
  void doCook() override;
};

/**
 * @brief Removes points or primitives based on a condition.
 * Equivalent to Houdini's Delete SOP.
 */
class DeleteNode : public Node {
public:
  DeleteNode();

  enum class DeleteMode { ByGroup, ByExpression };
  DeleteMode mode = DeleteMode::ByGroup;
  std::string groupName;          // Name of group to delete
  bool deletePoints = true;       // true = delete points, false = delete prims
  bool deleteNonSelected = false; // Invert selection

protected:
  void doCook() override;
};

/**
 * @brief Creates named point or primitive groups.
 * Equivalent to Houdini's Group SOP.
 */
class GroupNode : public Node {
public:
  GroupNode();

  std::string groupName = "group1";
  bool createPointGroup = true; // true = point group, false = prim group
  std::string pattern;          // Pattern like "0-10" or expression

protected:
  void doCook() override;
};

/**
 * @brief Copies geometry onto each point of the input.
 * Equivalent to Houdini's Copy to Points SOP.
 */
class CopyToPointsNode : public Node {
public:
  CopyToPointsNode();

protected:
  void doCook() override;
};

/**
 * @brief Scatters points across a surface.
 * Equivalent to Houdini's Scatter SOP.
 */
class ScatterNode : public Node {
public:
  ScatterNode(int count = 1000);
  int count = 1000;
  int seed = 0;
  bool relaxIterations = true;
  int relaxCount = 10;

protected:
  void doCook() override;
};

/**
 * @brief Runs Lua scripts on geometry attributes.
 * Equivalent to Houdini's Attribute Wrangle / Point Wrangle.
 *
 * The script has access to:
 * - P, N, Cd, etc. as arrays
 * - @ptnum (current point index)
 * - @numpt (total number of points)
 * - Vector math functions
 */
class AttributeWrangleNode : public Node {
public:
  AttributeWrangleNode();

  /// The Lua script to execute on each point.
  std::string script = R"(
-- Example: Move points up by 1
P.y = P.y + 1
)";

  /// Run mode: PerPoint or Once
  enum class RunMode { PerPoint, Once };
  RunMode runMode = RunMode::PerPoint;

protected:
  void doCook() override;
};

// --- Terrain Nodes (Connects terrain module to graph) ---

/**
 * @brief Generates a heightfield terrain.
 * Connects the terrain module to the node graph.
 */
class HeightfieldNode : public Node {
public:
  HeightfieldNode(int resolution = 256, float size = 100.0f);

  int resolutionX = 256;
  int resolutionZ = 256;
  float sizeX = 100.0f;
  float sizeZ = 100.0f;

  // Noise parameters
  bool enableNoise = true;
  float noiseFrequency = 0.02f;
  int noiseOctaves = 6;
  float noiseAmplitude = 20.0f;
  int noiseSeed = 0;

  // Erosion parameters
  bool enableErosion = false;
  int erosionIterations = 100;
  int erosionDroplets = 1000;

  // Output LOD
  int lodLevel = 1;

protected:
  void doCook() override;
};

/**
 * @brief Applies erosion to an input heightfield.
 */
class HeightfieldErodeNode : public Node {
public:
  HeightfieldErodeNode();

  enum class ErosionType { Thermal, Hydraulic };
  ErosionType type = ErosionType::Hydraulic;

  // Thermal erosion params
  float talusAngle = 45.0f;
  float thermalRate = 0.5f;

  // Hydraulic erosion params
  int iterations = 100;
  int dropletsPerIteration = 1000;
  float sedimentCapacity = 0.1f;
  float erosionRate = 0.1f;

  bool useGPU = true;

protected:
  void doCook() override;
};

/**
 * @brief Scatters objects on terrain based on slope/height.
 */
class TerrainScatterNode : public Node {
public:
  TerrainScatterNode();

  int instanceCount = 1000;
  float minSlope = 0.0f;
  float maxSlope = 45.0f;
  float minHeight = -1e10f;
  float maxHeight = 1e10f;
  bool alignToNormal = true;
  float randomScale = 0.2f;
  int seed = 0;

protected:
  void doCook() override;
};

// --- Ocean Nodes (Connects ocean module to graph) ---

/**
 * @brief Generates an FFT-based ocean surface.
 */
class OceanSpectrumNode : public Node {
public:
  OceanSpectrumNode(int resolution = 256, float size = 100.0f);

  int resolution = 256;
  float size = 100.0f;
  float windSpeed = 10.0f;
  glm::vec2 windDirection = {1, 0};
  float time = 0.0f;

protected:
  void doCook() override;
};

// --- Physics Nodes (Connects physics module to graph) ---

/**
 * @brief Rigid body dynamics simulation node.
 * Uses Bullet Physics for realistic physics simulation.
 */
class RigidBodyNode : public Node {
public:
  RigidBodyNode();

  // Physics parameters
  float mass = 1.0f;        // Mass in kg (0 = static/kinematic)
  float friction = 0.5f;    // Friction coefficient [0,1]
  float restitution = 0.0f; // Bounciness [0,1]
  bool isKinematic = false; // true = not affected by forces
  glm::vec3 initialVelocity = {0, 0, 0};
  glm::vec3 initialAngularVelocity = {0, 0, 0};

  // Collision shape type
  enum class ShapeType { ConvexHull, BoundingBox };
  ShapeType shapeType = ShapeType::BoundingBox;

  // Simulation control
  int frameCount = 60;           // Number of frames to simulate
  float timeStep = 1.0f / 60.0f; // Time step per frame

protected:
  void doCook() override;
};

// --- Hair Nodes (Connects hair module to graph) ---

/**
 * @brief Generates hair/fur from a scalp mesh.
 */
class HairGenerateNode : public Node {
public:
  HairGenerateNode();

  int hairCount = 10000;
  int segmentsPerHair = 10;
  float length = 0.5f;
  float lengthVariation = 0.2f;
  int seed = 0;

protected:
  void doCook() override;
};

} // namespace kinetix
