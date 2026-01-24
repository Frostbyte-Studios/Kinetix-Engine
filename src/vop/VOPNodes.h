#pragma once

#include <functional>
#include <glm/glm.hpp>
#include <memory>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

namespace kinetix {

/**
 * @brief VOP data types.
 */
enum class VOPDataType {
  Float,
  Int,
  Vec2,
  Vec3,
  Vec4,
  Color, // RGB or RGBA
  Matrix3,
  Matrix4,
  String,
  Texture,
  Void
};

/**
 * @brief Value that can flow through VOP network.
 */
using VOPValue = std::variant<float, int, glm::vec2, glm::vec3, glm::vec4,
                              glm::mat3, glm::mat4, std::string>;

/**
 * @brief VOP connector (input or output port).
 */
struct VOPConnector {
  std::string name;
  VOPDataType type;
  VOPValue defaultValue;
  bool connected = false;

  // For inputs: source node and output index
  class VOPNode *sourceNode = nullptr;
  int sourceOutputIndex = -1;
};

/**
 * @brief Base class for all VOP nodes.
 */
class VOPNode {
public:
  VOPNode(const std::string &name);
  virtual ~VOPNode() = default;

  std::string name;
  int id = 0;
  glm::vec2 position = {0, 0}; // UI position

  std::vector<VOPConnector> inputs;
  std::vector<VOPConnector> outputs;

  /// Evaluate the node, returning output values
  virtual void evaluate(const std::vector<VOPValue> &inputValues,
                        std::vector<VOPValue> &outputValues) = 0;

  /// Generate GLSL/VEX code for this node
  virtual std::string generateCode(const std::vector<std::string> &inputVars,
                                   std::vector<std::string> &outputVars) = 0;

  /// Get node category
  virtual std::string category() const { return "General"; }

protected:
  void addInput(const std::string &name, VOPDataType type,
                VOPValue defaultVal = 0.0f);
  void addOutput(const std::string &name, VOPDataType type);
};

// --- Math VOPs ---

class AddVOP : public VOPNode {
public:
  AddVOP();
  void evaluate(const std::vector<VOPValue> &in,
                std::vector<VOPValue> &out) override;
  std::string generateCode(const std::vector<std::string> &in,
                           std::vector<std::string> &out) override;
  std::string category() const override { return "Math"; }
};

class MultiplyVOP : public VOPNode {
public:
  MultiplyVOP();
  void evaluate(const std::vector<VOPValue> &in,
                std::vector<VOPValue> &out) override;
  std::string generateCode(const std::vector<std::string> &in,
                           std::vector<std::string> &out) override;
  std::string category() const override { return "Math"; }
};

class DotVOP : public VOPNode {
public:
  DotVOP();
  void evaluate(const std::vector<VOPValue> &in,
                std::vector<VOPValue> &out) override;
  std::string generateCode(const std::vector<std::string> &in,
                           std::vector<std::string> &out) override;
  std::string category() const override { return "Math"; }
};

class NormalizeVOP : public VOPNode {
public:
  NormalizeVOP();
  void evaluate(const std::vector<VOPValue> &in,
                std::vector<VOPValue> &out) override;
  std::string generateCode(const std::vector<std::string> &in,
                           std::vector<std::string> &out) override;
  std::string category() const override { return "Math"; }
};

class LerpVOP : public VOPNode {
public:
  LerpVOP();
  void evaluate(const std::vector<VOPValue> &in,
                std::vector<VOPValue> &out) override;
  std::string generateCode(const std::vector<std::string> &in,
                           std::vector<std::string> &out) override;
  std::string category() const override { return "Math"; }
};

class ClampVOP : public VOPNode {
public:
  ClampVOP();
  void evaluate(const std::vector<VOPValue> &in,
                std::vector<VOPValue> &out) override;
  std::string generateCode(const std::vector<std::string> &in,
                           std::vector<std::string> &out) override;
  std::string category() const override { return "Math"; }
};

// --- Noise VOPs ---

class PerlinNoiseVOP : public VOPNode {
public:
  PerlinNoiseVOP();
  void evaluate(const std::vector<VOPValue> &in,
                std::vector<VOPValue> &out) override;
  std::string generateCode(const std::vector<std::string> &in,
                           std::vector<std::string> &out) override;
  std::string category() const override { return "Noise"; }
};

class SimplexNoiseVOP : public VOPNode {
public:
  SimplexNoiseVOP();
  void evaluate(const std::vector<VOPValue> &in,
                std::vector<VOPValue> &out) override;
  std::string generateCode(const std::vector<std::string> &in,
                           std::vector<std::string> &out) override;
  std::string category() const override { return "Noise"; }
};

class WorleyNoiseVOP : public VOPNode {
public:
  WorleyNoiseVOP();
  void evaluate(const std::vector<VOPValue> &in,
                std::vector<VOPValue> &out) override;
  std::string generateCode(const std::vector<std::string> &in,
                           std::vector<std::string> &out) override;
  std::string category() const override { return "Noise"; }
};

// --- Attribute VOPs ---

class BindVOP : public VOPNode {
public:
  BindVOP();
  std::string attributeName = "P";
  void evaluate(const std::vector<VOPValue> &in,
                std::vector<VOPValue> &out) override;
  std::string generateCode(const std::vector<std::string> &in,
                           std::vector<std::string> &out) override;
  std::string category() const override { return "Attribute"; }
};

class ExportVOP : public VOPNode {
public:
  ExportVOP();
  std::string attributeName = "Cd";
  void evaluate(const std::vector<VOPValue> &in,
                std::vector<VOPValue> &out) override;
  std::string generateCode(const std::vector<std::string> &in,
                           std::vector<std::string> &out) override;
  std::string category() const override { return "Attribute"; }
};

// --- Shader Output VOPs ---

class SurfaceOutputVOP : public VOPNode {
public:
  SurfaceOutputVOP();
  void evaluate(const std::vector<VOPValue> &in,
                std::vector<VOPValue> &out) override;
  std::string generateCode(const std::vector<std::string> &in,
                           std::vector<std::string> &out) override;
  std::string category() const override { return "Output"; }
};

// --- VOP Network ---

/**
 * @brief Connection between VOP nodes.
 */
struct VOPConnection {
  int sourceNodeId;
  int sourceOutputIndex;
  int destNodeId;
  int destInputIndex;
};

/**
 * @brief VOP network containing interconnected VOP nodes.
 */
class VOPNetwork {
public:
  VOPNetwork(const std::string &name = "VOP Network");

  std::string name;

  /// Add a node to the network
  int addNode(std::unique_ptr<VOPNode> node);

  /// Remove a node
  void removeNode(int nodeId);

  /// Get a node by ID
  VOPNode *getNode(int nodeId);

  /// Connect two nodes
  bool connect(int sourceNode, int sourceOutput, int destNode, int destInput);

  /// Disconnect
  void disconnect(int destNode, int destInput);

  /// Evaluate the entire network
  void evaluate();

  /// Generate shader code from the network
  std::string generateShaderCode();

  /// List all nodes
  std::vector<VOPNode *> allNodes();

  /// Get output node
  VOPNode *getOutputNode();

private:
  std::unordered_map<int, std::unique_ptr<VOPNode>> m_nodes;
  std::vector<VOPConnection> m_connections;
  int m_nextId = 1;

  std::vector<int> topologicalSort();
  std::vector<VOPValue> gatherInputs(VOPNode *node);
};

/**
 * @brief Factory for creating VOP nodes.
 */
class VOPFactory {
public:
  static VOPFactory &instance();

  /// Register a node type
  template <typename T> void registerNode(const std::string &typeName) {
    m_creators[typeName] = []() { return std::make_unique<T>(); };
  }

  /// Create a node by type name
  std::unique_ptr<VOPNode> createNode(const std::string &typeName);

  /// List all registered types
  std::vector<std::string> listTypes() const;

  /// List types by category
  std::vector<std::string>
  listTypesByCategory(const std::string &category) const;

  /// Initialize with built-in types
  void registerBuiltins();

private:
  std::unordered_map<std::string, std::function<std::unique_ptr<VOPNode>()>>
      m_creators;
};

} // namespace kinetix
