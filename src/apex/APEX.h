#pragma once

#include "../kinefx/KineFX.h"
#include <functional>
#include <glm/glm.hpp>
#include <memory>
#include <string>
#include <variant>
#include <vector>

namespace kinetix {

/**
 * @brief APEX graph node types.
 */
enum class APEXNodeType {
  Input,
  Output,
  Transform,
  Blend,
  IK,
  FK,
  Constraint,
  Expression,
  Cache,
  Switch,
  Select,
  Remap
};

/**
 * @brief APEX graph connection.
 */
struct APEXConnection {
  int fromNode = -1;
  int fromPort = 0;
  int toNode = -1;
  int toPort = 0;
};

/**
 * @brief APEX graph node.
 */
class APEXNode {
public:
  APEXNode(const std::string &name, APEXNodeType type);
  virtual ~APEXNode() = default;

  std::string name;
  APEXNodeType type;
  int id = -1;

  std::vector<std::string> inputNames;
  std::vector<std::string> outputNames;

  using Value = std::variant<float, glm::vec3, glm::quat, glm::mat4, int>;
  std::unordered_map<std::string, Value> parameters;
  std::vector<Value> inputValues;
  std::vector<Value> outputValues;

  virtual void evaluate() = 0;
};

/**
 * @brief Input node for skeleton data.
 */
class APEXInputNode : public APEXNode {
public:
  APEXInputNode();
  Skeleton *skeleton = nullptr;
  int jointIndex = -1;
  void evaluate() override;
};

/**
 * @brief Output node for skeleton data.
 */
class APEXOutputNode : public APEXNode {
public:
  APEXOutputNode();
  Skeleton *skeleton = nullptr;
  int jointIndex = -1;
  void evaluate() override;
};

/**
 * @brief Transform modification node.
 */
class APEXTransformNode : public APEXNode {
public:
  APEXTransformNode();
  glm::vec3 translate = {0, 0, 0};
  glm::vec3 rotate = {0, 0, 0};
  glm::vec3 scale = {1, 1, 1};
  bool local = true;
  void evaluate() override;
};

/**
 * @brief Blend two transforms.
 */
class APEXBlendNode : public APEXNode {
public:
  APEXBlendNode();
  float weight = 0.5f;
  void evaluate() override;
};

/**
 * @brief IK solver node.
 */
class APEXIKNode : public APEXNode {
public:
  APEXIKNode();
  glm::vec3 target = {0, 0, 0};
  glm::vec3 poleVector = {0, 0, 1};
  int chainLength = 2;
  int iterations = 10;
  void evaluate() override;
};

/**
 * @brief Constraint node (aim, parent, point, orient).
 */
class APEXConstraintNode : public APEXNode {
public:
  APEXConstraintNode();
  enum class Type { Aim, Parent, Point, Orient, Scale };
  Type constraintType = Type::Aim;
  glm::vec3 aimAxis = {0, 0, 1};
  glm::vec3 upAxis = {0, 1, 0};
  float weight = 1.0f;
  void evaluate() override;
};

/**
 * @brief Expression-driven node.
 */
class APEXExpressionNode : public APEXNode {
public:
  APEXExpressionNode();
  std::string expression;
  std::function<Value(const std::vector<Value> &)> evaluator;
  void evaluate() override;
};

/**
 * @brief APEX procedural rig graph.
 */
class APEXGraph {
public:
  APEXGraph();

  std::string name = "APEXRig";
  std::vector<std::unique_ptr<APEXNode>> nodes;
  std::vector<APEXConnection> connections;

  Skeleton *skeleton = nullptr;

  template <typename T, typename... Args> T *addNode(Args &&...args) {
    auto node = std::make_unique<T>(std::forward<Args>(args)...);
    node->id = nodes.size();
    T *ptr = node.get();
    nodes.push_back(std::move(node));
    return ptr;
  }

  void connect(int fromNode, int fromPort, int toNode, int toPort);
  void disconnect(int toNode, int toPort);

  void evaluate();
  void clear();

  void buildFromSkeleton(Skeleton &skel);
  void setupIKLimb(const std::string &root, const std::string &mid,
                   const std::string &tip);
  void setupSpineIK(const std::vector<std::string> &spineJoints);
};

/**
 * @brief Motion retargeting between skeletons.
 */
class MotionRetargeter {
public:
  MotionRetargeter();

  Skeleton *sourceSkeleton = nullptr;
  Skeleton *targetSkeleton = nullptr;

  struct JointMapping {
    int sourceJoint = -1;
    int targetJoint = -1;
    glm::quat offsetRotation = glm::quat(1, 0, 0, 0);
    glm::vec3 offsetPosition = {0, 0, 0};
    float influence = 1.0f;
  };

  std::vector<JointMapping> mappings;

  bool preserveHeight = true;
  float heightScale = 1.0f;
  bool preserveFootContact = true;

  void autoMap();
  void addMapping(const std::string &sourceJoint,
                  const std::string &targetJoint);
  void removeMapping(const std::string &targetJoint);

  void retarget();
};

/**
 * @brief Procedural rig presets.
 */
class APEXRigPresets {
public:
  static APEXGraph createBipedRig(Skeleton &skeleton);
  static APEXGraph createQuadrupedRig(Skeleton &skeleton);
  static APEXGraph createSpineRig(Skeleton &skeleton, int numJoints);
  static APEXGraph createFingerRig(Skeleton &skeleton,
                                   const std::string &handJoint);
};

} // namespace kinetix
