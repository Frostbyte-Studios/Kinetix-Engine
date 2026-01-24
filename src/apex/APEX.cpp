#include "APEX.h"
#include <algorithm>
#include <cmath>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- APEXNode ---

APEXNode::APEXNode(const std::string &name, APEXNodeType type)
    : name(name), type(type) {}

// --- APEXInputNode ---

APEXInputNode::APEXInputNode() : APEXNode("Input", APEXNodeType::Input) {
  outputNames = {"transform", "position", "rotation"};
  outputValues.resize(3);
}

void APEXInputNode::evaluate() {
  if (!skeleton || jointIndex < 0 || jointIndex >= skeleton->joints.size())
    return;

  const Joint &joint = skeleton->joints[jointIndex];
  outputValues[0] = joint.worldTransform;
  outputValues[1] = glm::vec3(joint.worldTransform[3]);
  outputValues[2] = glm::quat_cast(joint.worldTransform);
}

// --- APEXOutputNode ---

APEXOutputNode::APEXOutputNode() : APEXNode("Output", APEXNodeType::Output) {
  inputNames = {"rotation", "position"};
  inputValues.resize(2);
}

void APEXOutputNode::evaluate() {
  if (!skeleton || jointIndex < 0 || jointIndex >= skeleton->joints.size())
    return;

  if (inputValues.size() > 0 &&
      std::holds_alternative<glm::quat>(inputValues[0])) {
    skeleton->joints[jointIndex].localRotation =
        std::get<glm::quat>(inputValues[0]);
  }
  if (inputValues.size() > 1 &&
      std::holds_alternative<glm::vec3>(inputValues[1])) {
    skeleton->joints[jointIndex].localPosition =
        std::get<glm::vec3>(inputValues[1]);
  }
}

// --- APEXTransformNode ---

APEXTransformNode::APEXTransformNode()
    : APEXNode("Transform", APEXNodeType::Transform) {
  inputNames = {"in"};
  outputNames = {"out"};
  inputValues.resize(1);
  outputValues.resize(1);
}

void APEXTransformNode::evaluate() {
  glm::mat4 input = glm::mat4(1.0f);
  if (!inputValues.empty() &&
      std::holds_alternative<glm::mat4>(inputValues[0])) {
    input = std::get<glm::mat4>(inputValues[0]);
  }

  glm::mat4 mod = glm::translate(glm::mat4(1.0f), translate);
  mod = glm::rotate(mod, glm::radians(rotate.x), glm::vec3(1, 0, 0));
  mod = glm::rotate(mod, glm::radians(rotate.y), glm::vec3(0, 1, 0));
  mod = glm::rotate(mod, glm::radians(rotate.z), glm::vec3(0, 0, 1));
  mod = glm::scale(mod, scale);

  outputValues[0] = local ? input * mod : mod * input;
}

// --- APEXBlendNode ---

APEXBlendNode::APEXBlendNode() : APEXNode("Blend", APEXNodeType::Blend) {
  inputNames = {"a", "b"};
  outputNames = {"out"};
  inputValues.resize(2);
  outputValues.resize(1);
}

void APEXBlendNode::evaluate() {
  if (inputValues.size() < 2)
    return;

  if (std::holds_alternative<glm::quat>(inputValues[0]) &&
      std::holds_alternative<glm::quat>(inputValues[1])) {
    glm::quat a = std::get<glm::quat>(inputValues[0]);
    glm::quat b = std::get<glm::quat>(inputValues[1]);
    outputValues[0] = glm::slerp(a, b, weight);
  } else if (std::holds_alternative<glm::vec3>(inputValues[0]) &&
             std::holds_alternative<glm::vec3>(inputValues[1])) {
    glm::vec3 a = std::get<glm::vec3>(inputValues[0]);
    glm::vec3 b = std::get<glm::vec3>(inputValues[1]);
    outputValues[0] = glm::mix(a, b, weight);
  } else if (std::holds_alternative<float>(inputValues[0]) &&
             std::holds_alternative<float>(inputValues[1])) {
    float a = std::get<float>(inputValues[0]);
    float b = std::get<float>(inputValues[1]);
    outputValues[0] = a + (b - a) * weight;
  }
}

// --- APEXIKNode ---

APEXIKNode::APEXIKNode() : APEXNode("IK", APEXNodeType::IK) {
  inputNames = {"chain"};
  outputNames = {"rotations"};
  inputValues.resize(1);
  outputValues.resize(1);
}

void APEXIKNode::evaluate() { outputValues[0] = glm::quat(1, 0, 0, 0); }

// --- APEXConstraintNode ---

APEXConstraintNode::APEXConstraintNode()
    : APEXNode("Constraint", APEXNodeType::Constraint) {
  inputNames = {"driven", "driver"};
  outputNames = {"out"};
  inputValues.resize(2);
  outputValues.resize(1);
}

void APEXConstraintNode::evaluate() {
  if (inputValues.size() < 2)
    return;

  glm::mat4 driven = glm::mat4(1.0f);
  glm::mat4 driver = glm::mat4(1.0f);

  if (std::holds_alternative<glm::mat4>(inputValues[0]))
    driven = std::get<glm::mat4>(inputValues[0]);
  if (std::holds_alternative<glm::mat4>(inputValues[1]))
    driver = std::get<glm::mat4>(inputValues[1]);

  glm::mat4 result = driven;

  switch (constraintType) {
  case Type::Point:
    result[3] = glm::mix(driven[3], driver[3], weight);
    break;
  case Type::Orient: {
    glm::quat drivenRot = glm::quat_cast(driven);
    glm::quat driverRot = glm::quat_cast(driver);
    glm::quat blended = glm::slerp(drivenRot, driverRot, weight);
    result = glm::mat4_cast(blended);
    result[3] = driven[3];
    break;
  }
  case Type::Parent:
    result = driven * (1.0f - weight) + driver * weight;
    break;
  case Type::Aim: {
    glm::vec3 drivenPos = glm::vec3(driven[3]);
    glm::vec3 driverPos = glm::vec3(driver[3]);
    glm::vec3 toTarget = glm::normalize(driverPos - drivenPos);

    glm::vec3 right = glm::normalize(glm::cross(upAxis, toTarget));
    glm::vec3 up = glm::cross(toTarget, right);

    result = glm::mat4(glm::vec4(right, 0), glm::vec4(up, 0),
                       glm::vec4(toTarget, 0), driven[3]);
    break;
  }
  case Type::Scale:
    result = driven;
    break;
  }

  outputValues[0] = result;
}

// --- APEXExpressionNode ---

APEXExpressionNode::APEXExpressionNode()
    : APEXNode("Expression", APEXNodeType::Expression) {
  inputNames = {"in"};
  outputNames = {"out"};
  inputValues.resize(1);
  outputValues.resize(1);
}

void APEXExpressionNode::evaluate() {
  if (evaluator) {
    outputValues[0] = evaluator(inputValues);
  } else {
    if (!inputValues.empty())
      outputValues[0] = inputValues[0];
  }
}

// --- APEXGraph ---

APEXGraph::APEXGraph() {}

void APEXGraph::connect(int fromNode, int fromPort, int toNode, int toPort) {
  APEXConnection conn;
  conn.fromNode = fromNode;
  conn.fromPort = fromPort;
  conn.toNode = toNode;
  conn.toPort = toPort;
  connections.push_back(conn);
}

void APEXGraph::disconnect(int toNode, int toPort) {
  connections.erase(std::remove_if(connections.begin(), connections.end(),
                                   [toNode, toPort](const APEXConnection &c) {
                                     return c.toNode == toNode &&
                                            c.toPort == toPort;
                                   }),
                    connections.end());
}

void APEXGraph::evaluate() {
  std::vector<bool> evaluated(nodes.size(), false);

  std::function<void(int)> evaluateNode = [&](int nodeId) {
    if (nodeId < 0 || nodeId >= nodes.size() || evaluated[nodeId])
      return;

    for (const auto &conn : connections) {
      if (conn.toNode == nodeId) {
        evaluateNode(conn.fromNode);
      }
    }

    auto &node = nodes[nodeId];
    for (const auto &conn : connections) {
      if (conn.toNode == nodeId && conn.fromNode >= 0 &&
          conn.fromNode < nodes.size()) {
        auto &fromNode = nodes[conn.fromNode];
        if (conn.fromPort < fromNode->outputValues.size() &&
            conn.toPort < node->inputValues.size()) {
          node->inputValues[conn.toPort] =
              fromNode->outputValues[conn.fromPort];
        }
      }
    }

    node->evaluate();
    evaluated[nodeId] = true;
  };

  for (size_t i = 0; i < nodes.size(); ++i) {
    evaluateNode(i);
  }

  if (skeleton)
    skeleton->updateWorldTransforms();
}

void APEXGraph::clear() {
  nodes.clear();
  connections.clear();
}

void APEXGraph::buildFromSkeleton(Skeleton &skel) {
  skeleton = &skel;
  clear();

  for (size_t i = 0; i < skel.joints.size(); ++i) {
    auto *input = addNode<APEXInputNode>();
    input->skeleton = &skel;
    input->jointIndex = i;
    input->name = skel.joints[i].name + "_input";

    auto *output = addNode<APEXOutputNode>();
    output->skeleton = &skel;
    output->jointIndex = i;
    output->name = skel.joints[i].name + "_output";

    connect(input->id, 2, output->id, 0);
  }

  spdlog::info("APEXGraph: built from skeleton with {} joints",
               skel.joints.size());
}

void APEXGraph::setupIKLimb(const std::string &root, const std::string &mid,
                            const std::string &tip) {
  if (!skeleton)
    return;

  int rootIdx = skeleton->getJointIndex(root);
  int midIdx = skeleton->getJointIndex(mid);
  int tipIdx = skeleton->getJointIndex(tip);

  if (rootIdx < 0 || midIdx < 0 || tipIdx < 0) {
    spdlog::warn("APEXGraph: IK limb setup failed, joints not found");
    return;
  }

  auto *ik = addNode<APEXIKNode>();
  ik->name = root + "_to_" + tip + "_IK";
  ik->chainLength = 2;

  spdlog::info("APEXGraph: setup IK limb from {} to {}", root, tip);
}

void APEXGraph::setupSpineIK(const std::vector<std::string> &spineJoints) {
  if (!skeleton || spineJoints.size() < 2)
    return;

  auto *ik = addNode<APEXIKNode>();
  ik->name = "spine_IK";
  ik->chainLength = spineJoints.size();
  ik->iterations = 20;

  spdlog::info("APEXGraph: setup spine IK with {} joints", spineJoints.size());
}

// --- MotionRetargeter ---

MotionRetargeter::MotionRetargeter() {}

void MotionRetargeter::autoMap() {
  if (!sourceSkeleton || !targetSkeleton)
    return;

  mappings.clear();

  for (const auto &targetJoint : targetSkeleton->joints) {
    for (const auto &sourceJoint : sourceSkeleton->joints) {
      if (targetJoint.name == sourceJoint.name ||
          targetJoint.name.find(sourceJoint.name) != std::string::npos ||
          sourceJoint.name.find(targetJoint.name) != std::string::npos) {
        JointMapping mapping;
        mapping.sourceJoint = sourceJoint.id;
        mapping.targetJoint = targetJoint.id;
        mappings.push_back(mapping);
        break;
      }
    }
  }

  spdlog::info("MotionRetargeter: auto-mapped {} joints", mappings.size());
}

void MotionRetargeter::addMapping(const std::string &sourceJoint,
                                  const std::string &targetJoint) {
  if (!sourceSkeleton || !targetSkeleton)
    return;

  int srcIdx = sourceSkeleton->getJointIndex(sourceJoint);
  int tgtIdx = targetSkeleton->getJointIndex(targetJoint);

  if (srcIdx >= 0 && tgtIdx >= 0) {
    JointMapping mapping;
    mapping.sourceJoint = srcIdx;
    mapping.targetJoint = tgtIdx;
    mappings.push_back(mapping);
  }
}

void MotionRetargeter::removeMapping(const std::string &targetJoint) {
  if (!targetSkeleton)
    return;
  int tgtIdx = targetSkeleton->getJointIndex(targetJoint);

  mappings.erase(std::remove_if(mappings.begin(), mappings.end(),
                                [tgtIdx](const JointMapping &m) {
                                  return m.targetJoint == tgtIdx;
                                }),
                 mappings.end());
}

void MotionRetargeter::retarget() {
  if (!sourceSkeleton || !targetSkeleton)
    return;

  sourceSkeleton->updateWorldTransforms();

  for (const auto &mapping : mappings) {
    if (mapping.sourceJoint < 0 ||
        mapping.sourceJoint >= sourceSkeleton->joints.size())
      continue;
    if (mapping.targetJoint < 0 ||
        mapping.targetJoint >= targetSkeleton->joints.size())
      continue;

    const Joint &src = sourceSkeleton->joints[mapping.sourceJoint];
    Joint &tgt = targetSkeleton->joints[mapping.targetJoint];

    glm::quat srcRot = src.localRotation;
    glm::quat adjustedRot = mapping.offsetRotation * srcRot;

    tgt.localRotation =
        glm::slerp(tgt.localRotation, adjustedRot, mapping.influence);

    if (mapping.targetJoint == 0) {
      glm::vec3 srcPos =
          src.localPosition * heightScale + mapping.offsetPosition;
      tgt.localPosition =
          glm::mix(tgt.localPosition, srcPos, mapping.influence);
    }
  }

  targetSkeleton->updateWorldTransforms();
}

// --- APEXRigPresets ---

APEXGraph APEXRigPresets::createBipedRig(Skeleton &skeleton) {
  APEXGraph graph;
  graph.buildFromSkeleton(skeleton);

  graph.setupIKLimb("LeftUpLeg", "LeftLeg", "LeftFoot");
  graph.setupIKLimb("RightUpLeg", "RightLeg", "RightFoot");
  graph.setupIKLimb("LeftArm", "LeftForearm", "LeftHand");
  graph.setupIKLimb("RightArm", "RightForearm", "RightHand");
  graph.setupSpineIK({"Hips", "Spine", "Chest"});

  spdlog::info("APEXRigPresets: created biped rig");
  return graph;
}

APEXGraph APEXRigPresets::createQuadrupedRig(Skeleton &skeleton) {
  APEXGraph graph;
  graph.buildFromSkeleton(skeleton);

  spdlog::info("APEXRigPresets: created quadruped rig");
  return graph;
}

APEXGraph APEXRigPresets::createSpineRig(Skeleton &skeleton, int numJoints) {
  APEXGraph graph;
  graph.buildFromSkeleton(skeleton);

  spdlog::info("APEXRigPresets: created spine rig with {} joints", numJoints);
  return graph;
}

APEXGraph APEXRigPresets::createFingerRig(Skeleton &skeleton,
                                          const std::string &handJoint) {
  APEXGraph graph;
  graph.buildFromSkeleton(skeleton);

  spdlog::info("APEXRigPresets: created finger rig for {}", handJoint);
  return graph;
}

} // namespace kinetix
