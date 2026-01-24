#define GLM_ENABLE_EXPERIMENTAL
#include "KineFX.h"
#include <algorithm>
#include <cmath>
#include <glm/gtx/quaternion.hpp>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- Skeleton ---

Skeleton::Skeleton() {}

int Skeleton::addJoint(const std::string &name, int parentId) {
  Joint joint;
  joint.name = name;
  joint.id = joints.size();
  joint.parentId = parentId;

  if (parentId >= 0 && parentId < joints.size()) {
    glm::vec3 parentPos = getWorldPosition(parentId);
    joint.localPosition = glm::vec3(0, 0.1f, 0);
  }

  joints.push_back(joint);
  return joint.id;
}

Joint *Skeleton::getJoint(const std::string &name) {
  for (auto &j : joints) {
    if (j.name == name)
      return &j;
  }
  return nullptr;
}

Joint *Skeleton::getJointById(int id) {
  if (id >= 0 && id < joints.size())
    return &joints[id];
  return nullptr;
}

int Skeleton::getJointIndex(const std::string &name) const {
  for (size_t i = 0; i < joints.size(); ++i) {
    if (joints[i].name == name)
      return i;
  }
  return -1;
}

std::vector<int> Skeleton::getChildren(int jointId) const {
  std::vector<int> children;
  for (const auto &j : joints) {
    if (j.parentId == jointId)
      children.push_back(j.id);
  }
  return children;
}

std::vector<int> Skeleton::getChain(int startId, int endId) const {
  std::vector<int> chain;
  int current = endId;
  while (current != -1 && current != startId) {
    chain.push_back(current);
    if (current >= 0 && current < joints.size()) {
      current = joints[current].parentId;
    } else
      break;
  }
  if (current == startId)
    chain.push_back(startId);
  std::reverse(chain.begin(), chain.end());
  return chain;
}

void Skeleton::updateWorldTransforms() {
  for (auto &joint : joints) {
    glm::mat4 local = glm::translate(glm::mat4(1.0f), joint.localPosition);
    local *= glm::mat4_cast(joint.localRotation);
    local = glm::scale(local, joint.localScale);

    if (joint.parentId >= 0 && joint.parentId < joints.size()) {
      joint.worldTransform = joints[joint.parentId].worldTransform * local;
    } else {
      joint.worldTransform = local;
    }
  }
}

void Skeleton::setBindPose() {
  updateWorldTransforms();
  for (auto &joint : joints) {
    joint.bindPose = joint.worldTransform;
    joint.inverseBindPose = glm::inverse(joint.bindPose);
  }
}

void Skeleton::resetToPose() {
  for (auto &joint : joints) {
    joint.worldTransform = joint.bindPose;
  }
}

glm::mat4 Skeleton::getWorldTransform(int jointId) const {
  if (jointId >= 0 && jointId < joints.size()) {
    return joints[jointId].worldTransform;
  }
  return glm::mat4(1.0f);
}

glm::vec3 Skeleton::getWorldPosition(int jointId) const {
  return glm::vec3(getWorldTransform(jointId)[3]);
}

glm::quat Skeleton::getWorldRotation(int jointId) const {
  return glm::quat_cast(getWorldTransform(jointId));
}

void Skeleton::setLocalRotation(int jointId, const glm::quat &rotation) {
  if (jointId >= 0 && jointId < joints.size()) {
    joints[jointId].localRotation = rotation;
  }
}

void Skeleton::setLocalPosition(int jointId, const glm::vec3 &position) {
  if (jointId >= 0 && jointId < joints.size()) {
    joints[jointId].localPosition = position;
  }
}

Geometry Skeleton::toGeometry() const {
  Geometry geo;

  for (const auto &joint : joints) {
    glm::vec3 pos = glm::vec3(joint.worldTransform[3]);

    if (joint.parentId >= 0 && joint.parentId < joints.size()) {
      glm::vec3 parentPos = glm::vec3(joints[joint.parentId].worldTransform[3]);

      uint32_t base = geo.P.size();
      geo.P.push_back(parentPos);
      geo.P.push_back(pos);
      geo.indices.push_back(base);
      geo.indices.push_back(base + 1);
    }

    int segments = 8;
    float radius = 0.02f;
    uint32_t centerIdx = geo.P.size();
    geo.P.push_back(pos);

    for (int i = 0; i < segments; ++i) {
      float a = 2.0f * 3.14159f * i / segments;
      geo.P.push_back(pos + glm::vec3(std::cos(a), 0, std::sin(a)) * radius);
    }

    for (int i = 0; i < segments; ++i) {
      geo.indices.push_back(centerIdx);
      geo.indices.push_back(centerIdx + 1 + i);
      geo.indices.push_back(centerIdx + 1 + ((i + 1) % segments));
    }
  }

  geo.N.resize(geo.P.size(), glm::vec3(0, 1, 0));
  return geo;
}

Skeleton Skeleton::createHumanoid() {
  Skeleton skel;
  skel.name = "Humanoid";

  int hips = skel.addJoint("Hips", -1);
  skel.joints[hips].localPosition = {0, 1.0f, 0};

  int spine = skel.addJoint("Spine", hips);
  skel.joints[spine].localPosition = {0, 0.2f, 0};

  int chest = skel.addJoint("Chest", spine);
  skel.joints[chest].localPosition = {0, 0.2f, 0};

  int neck = skel.addJoint("Neck", chest);
  skel.joints[neck].localPosition = {0, 0.15f, 0};

  int head = skel.addJoint("Head", neck);
  skel.joints[head].localPosition = {0, 0.1f, 0};

  int lShoulder = skel.addJoint("LeftShoulder", chest);
  skel.joints[lShoulder].localPosition = {0.1f, 0.1f, 0};

  int lArm = skel.addJoint("LeftArm", lShoulder);
  skel.joints[lArm].localPosition = {0.15f, 0, 0};

  int lForearm = skel.addJoint("LeftForearm", lArm);
  skel.joints[lForearm].localPosition = {0.25f, 0, 0};

  int lHand = skel.addJoint("LeftHand", lForearm);
  skel.joints[lHand].localPosition = {0.2f, 0, 0};

  int rShoulder = skel.addJoint("RightShoulder", chest);
  skel.joints[rShoulder].localPosition = {-0.1f, 0.1f, 0};

  int rArm = skel.addJoint("RightArm", rShoulder);
  skel.joints[rArm].localPosition = {-0.15f, 0, 0};

  int rForearm = skel.addJoint("RightForearm", rArm);
  skel.joints[rForearm].localPosition = {-0.25f, 0, 0};

  int rHand = skel.addJoint("RightHand", rForearm);
  skel.joints[rHand].localPosition = {-0.2f, 0, 0};

  int lUpLeg = skel.addJoint("LeftUpLeg", hips);
  skel.joints[lUpLeg].localPosition = {0.1f, -0.1f, 0};

  int lLeg = skel.addJoint("LeftLeg", lUpLeg);
  skel.joints[lLeg].localPosition = {0, -0.4f, 0};

  int lFoot = skel.addJoint("LeftFoot", lLeg);
  skel.joints[lFoot].localPosition = {0, -0.4f, 0};

  int lToe = skel.addJoint("LeftToe", lFoot);
  skel.joints[lToe].localPosition = {0, 0, 0.1f};

  int rUpLeg = skel.addJoint("RightUpLeg", hips);
  skel.joints[rUpLeg].localPosition = {-0.1f, -0.1f, 0};

  int rLeg = skel.addJoint("RightLeg", rUpLeg);
  skel.joints[rLeg].localPosition = {0, -0.4f, 0};

  int rFoot = skel.addJoint("RightFoot", rLeg);
  skel.joints[rFoot].localPosition = {0, -0.4f, 0};

  int rToe = skel.addJoint("RightToe", rFoot);
  skel.joints[rToe].localPosition = {0, 0, 0.1f};

  skel.updateWorldTransforms();
  skel.setBindPose();

  spdlog::info("Skeleton: created humanoid with {} joints", skel.joints.size());
  return skel;
}

Skeleton Skeleton::createFromCurve(const std::vector<glm::vec3> &curve,
                                   int numJoints) {
  Skeleton skel;
  if (curve.size() < 2 || numJoints < 2)
    return skel;

  float totalLength = 0;
  for (size_t i = 1; i < curve.size(); ++i) {
    totalLength += glm::distance(curve[i - 1], curve[i]);
  }

  for (int j = 0; j < numJoints; ++j) {
    float t = static_cast<float>(j) / (numJoints - 1);
    float targetDist = t * totalLength;

    float dist = 0;
    glm::vec3 pos = curve[0];
    for (size_t i = 1; i < curve.size(); ++i) {
      float segLen = glm::distance(curve[i - 1], curve[i]);
      if (dist + segLen >= targetDist) {
        float segT = (targetDist - dist) / segLen;
        pos = glm::mix(curve[i - 1], curve[i], segT);
        break;
      }
      dist += segLen;
    }

    int parent = j > 0 ? j - 1 : -1;
    int id = skel.addJoint("Joint_" + std::to_string(j), parent);
    skel.joints[id].localPosition = pos;

    if (parent >= 0) {
      skel.joints[id].localPosition =
          pos - glm::vec3(skel.joints[parent].worldTransform[3]);
    }

    skel.updateWorldTransforms();
  }

  skel.setBindPose();
  return skel;
}

// --- IK Solvers ---

IKSolver::IKSolver(const std::string &name) : name(name) {}

TwoBoneIK::TwoBoneIK() : IKSolver("TwoBoneIK") {}

void TwoBoneIK::solve(Skeleton &skeleton, const IKTarget &target) {
  if (rootJointId < 0 || midJointId < 0 || endJointId < 0)
    return;

  skeleton.updateWorldTransforms();

  glm::vec3 root = skeleton.getWorldPosition(rootJointId);
  glm::vec3 mid = skeleton.getWorldPosition(midJointId);
  glm::vec3 end = skeleton.getWorldPosition(endJointId);
  glm::vec3 goal = target.position;

  float upperLen = glm::distance(root, mid);
  float lowerLen = glm::distance(mid, end);
  float totalLen = upperLen + lowerLen;

  glm::vec3 toGoal = goal - root;
  float goalDist = glm::length(toGoal);

  if (goalDist < 0.001f)
    return;

  goalDist = std::min(goalDist, totalLen * (1.0f - softness));
  goal = root + glm::normalize(toGoal) * goalDist;

  float cosAngle =
      (upperLen * upperLen + goalDist * goalDist - lowerLen * lowerLen) /
      (2.0f * upperLen * goalDist);
  cosAngle = std::clamp(cosAngle, -1.0f, 1.0f);
  float angle = std::acos(cosAngle);

  glm::vec3 goalDir = glm::normalize(goal - root);
  glm::vec3 poleDir = glm::normalize(target.poleVector);

  glm::vec3 axis = glm::cross(goalDir, poleDir);
  if (glm::length(axis) < 0.001f)
    axis = glm::vec3(0, 1, 0);
  axis = glm::normalize(axis);

  glm::vec3 newMidDir = glm::rotate(glm::angleAxis(angle, axis), goalDir);
  glm::vec3 newMid = root + newMidDir * upperLen;

  glm::vec3 origDir = glm::normalize(mid - root);
  glm::vec3 newDir = glm::normalize(newMid - root);

  if (glm::length(glm::cross(origDir, newDir)) > 0.001f) {
    glm::quat upperRot = glm::rotation(origDir, newDir);
    Joint *rootJoint = skeleton.getJointById(rootJointId);
    if (rootJoint) {
      rootJoint->localRotation = upperRot * rootJoint->localRotation;
    }
  }

  skeleton.updateWorldTransforms();
  mid = skeleton.getWorldPosition(midJointId);

  origDir = glm::normalize(end - mid);
  newDir = glm::normalize(goal - mid);

  if (glm::length(glm::cross(origDir, newDir)) > 0.001f) {
    glm::quat lowerRot = glm::rotation(origDir, newDir);
    Joint *midJoint = skeleton.getJointById(midJointId);
    if (midJoint) {
      midJoint->localRotation = lowerRot * midJoint->localRotation;
    }
  }

  skeleton.updateWorldTransforms();
}

FABRIK::FABRIK() : IKSolver("FABRIK") {}

void FABRIK::solve(Skeleton &skeleton, const IKTarget &target) {
  if (chainJointIds.size() < 2)
    return;

  skeleton.updateWorldTransforms();

  std::vector<glm::vec3> positions;
  std::vector<float> lengths;

  for (int id : chainJointIds) {
    positions.push_back(skeleton.getWorldPosition(id));
  }

  for (size_t i = 1; i < positions.size(); ++i) {
    lengths.push_back(glm::distance(positions[i - 1], positions[i]));
  }

  glm::vec3 rootPos = positions.front();

  for (int iter = 0; iter < iterations; ++iter) {
    positions.back() = target.position;
    for (int i = positions.size() - 2; i >= 0; --i) {
      glm::vec3 dir = glm::normalize(positions[i] - positions[i + 1]);
      positions[i] = positions[i + 1] + dir * lengths[i];
    }

    positions.front() = rootPos;
    for (size_t i = 1; i < positions.size(); ++i) {
      glm::vec3 dir = glm::normalize(positions[i] - positions[i - 1]);
      positions[i] = positions[i - 1] + dir * lengths[i - 1];
    }

    if (glm::distance(positions.back(), target.position) < tolerance)
      break;
  }

  for (size_t i = 0; i < chainJointIds.size() - 1; ++i) {
    Joint *joint = skeleton.getJointById(chainJointIds[i]);
    if (!joint)
      continue;

    glm::vec3 currentDir =
        glm::normalize(skeleton.getWorldPosition(chainJointIds[i + 1]) -
                       skeleton.getWorldPosition(chainJointIds[i]));
    glm::vec3 targetDir = glm::normalize(positions[i + 1] - positions[i]);

    if (glm::length(glm::cross(currentDir, targetDir)) > 0.001f) {
      glm::quat rot = glm::rotation(currentDir, targetDir);
      joint->localRotation = rot * joint->localRotation;
      skeleton.updateWorldTransforms();
    }
  }
}

CCDIK::CCDIK() : IKSolver("CCDIK") {}

void CCDIK::solve(Skeleton &skeleton, const IKTarget &target) {
  if (chainJointIds.size() < 2)
    return;

  int endJointId = chainJointIds.back();

  for (int iter = 0; iter < iterations; ++iter) {
    for (int i = chainJointIds.size() - 2; i >= 0; --i) {
      Joint *joint = skeleton.getJointById(chainJointIds[i]);
      if (!joint)
        continue;

      skeleton.updateWorldTransforms();

      glm::vec3 jointPos = skeleton.getWorldPosition(chainJointIds[i]);
      glm::vec3 endPos = skeleton.getWorldPosition(endJointId);

      glm::vec3 toEnd = glm::normalize(endPos - jointPos);
      glm::vec3 toTarget = glm::normalize(target.position - jointPos);

      if (glm::length(glm::cross(toEnd, toTarget)) > 0.001f) {
        glm::quat rot = glm::rotation(toEnd, toTarget);
        rot = glm::slerp(glm::quat(1, 0, 0, 0), rot, damping);
        joint->localRotation = rot * joint->localRotation;
      }
    }
  }

  skeleton.updateWorldTransforms();
}

FullBodyIK::FullBodyIK() : IKSolver("FullBodyIK") {}

void FullBodyIK::solve(Skeleton &skeleton, const IKTarget &target) {
  targets.push_back(target);
  solveAll(skeleton);
  targets.pop_back();
}

void FullBodyIK::solveAll(Skeleton &skeleton) {
  for (int iter = 0; iter < iterations; ++iter) {
    for (const auto &target : targets) {
      int endId = target.jointId;
      int rootId = hipsJointId >= 0 ? hipsJointId : 0;

      auto chain = skeleton.getChain(rootId, endId);
      if (chain.size() >= 3) {
        TwoBoneIK solver;
        solver.rootJointId = chain[chain.size() - 3];
        solver.midJointId = chain[chain.size() - 2];
        solver.endJointId = chain[chain.size() - 1];
        solver.solve(skeleton, target);
      }
    }
  }
}

// --- MotionClip ---

AnimKeyframe AnimChannel::evaluate(float time) const {
  if (keyframes.empty())
    return AnimKeyframe();
  if (keyframes.size() == 1)
    return keyframes[0];

  size_t idx = 0;
  for (size_t i = 0; i < keyframes.size() - 1; ++i) {
    if (time >= keyframes[i].time && time < keyframes[i + 1].time) {
      idx = i;
      break;
    }
    if (i == keyframes.size() - 2)
      idx = i;
  }

  const auto &k0 = keyframes[idx];
  const auto &k1 = keyframes[std::min(idx + 1, keyframes.size() - 1)];

  float t = 0;
  if (k1.time > k0.time) {
    t = (time - k0.time) / (k1.time - k0.time);
  }

  AnimKeyframe result;
  result.time = time;

  if (interpolation == Interpolation::Step) {
    result = k0;
  } else {
    result.position = glm::mix(k0.position, k1.position, t);
    result.rotation = glm::slerp(k0.rotation, k1.rotation, t);
    result.scale = glm::mix(k0.scale, k1.scale, t);
  }

  return result;
}

MotionClip::MotionClip() {}

void MotionClip::addChannel(const std::string &jointName) {
  AnimChannel channel;
  channel.jointName = jointName;
  channels.push_back(channel);
}

AnimChannel *MotionClip::getChannel(const std::string &jointName) {
  for (auto &ch : channels) {
    if (ch.jointName == jointName)
      return &ch;
  }
  return nullptr;
}

void MotionClip::addKeyframe(const std::string &jointName, float time,
                             const glm::vec3 &pos, const glm::quat &rot,
                             const glm::vec3 &scale) {
  AnimChannel *ch = getChannel(jointName);
  if (!ch) {
    addChannel(jointName);
    ch = &channels.back();
  }

  AnimKeyframe kf;
  kf.time = time;
  kf.position = pos;
  kf.rotation = rot;
  kf.scale = scale;
  ch->keyframes.push_back(kf);
}

void MotionClip::apply(Skeleton &skeleton, float time) const {
  float t = loop ? std::fmod(time, duration) : std::min(time, duration);

  for (const auto &channel : channels) {
    Joint *joint = skeleton.getJoint(channel.jointName);
    if (!joint)
      continue;

    AnimKeyframe kf = channel.evaluate(t);
    joint->localPosition = kf.position;
    joint->localRotation = kf.rotation;
    joint->localScale = kf.scale;
  }

  skeleton.updateWorldTransforms();
}

void MotionClip::blend(Skeleton &skeleton, float time, float weight) const {
  float t = loop ? std::fmod(time, duration) : std::min(time, duration);

  for (const auto &channel : channels) {
    Joint *joint = skeleton.getJoint(channel.jointName);
    if (!joint)
      continue;

    AnimKeyframe kf = channel.evaluate(t);
    joint->localPosition = glm::mix(joint->localPosition, kf.position, weight);
    joint->localRotation =
        glm::slerp(joint->localRotation, kf.rotation, weight);
    joint->localScale = glm::mix(joint->localScale, kf.scale, weight);
  }

  skeleton.updateWorldTransforms();
}

void MotionClip::computeFromSkeleton(Skeleton &skeleton, float time) {
  for (const auto &joint : skeleton.joints) {
    addKeyframe(joint.name, time, joint.localPosition, joint.localRotation,
                joint.localScale);
  }
}

MotionClip MotionClip::createIdle(const Skeleton &skeleton) {
  MotionClip clip;
  clip.name = "Idle";
  clip.duration = 2.0f;

  for (const auto &joint : skeleton.joints) {
    glm::vec3 pos = joint.localPosition;
    glm::quat rot = joint.localRotation;

    clip.addKeyframe(joint.name, 0.0f, pos, rot, glm::vec3(1));

    if (joint.name == "Chest" || joint.name == "Spine") {
      glm::quat breathe = glm::angleAxis(0.02f, glm::vec3(1, 0, 0));
      clip.addKeyframe(joint.name, 1.0f, pos, rot * breathe, glm::vec3(1));
    } else {
      clip.addKeyframe(joint.name, 1.0f, pos, rot, glm::vec3(1));
    }

    clip.addKeyframe(joint.name, 2.0f, pos, rot, glm::vec3(1));
  }

  return clip;
}

MotionClip MotionClip::createWalk(const Skeleton &skeleton, float stepLength) {
  MotionClip clip;
  clip.name = "Walk";
  clip.duration = 1.0f;

  for (const auto &joint : skeleton.joints) {
    if (joint.name == "LeftUpLeg") {
      clip.addKeyframe(joint.name, 0.0f, joint.localPosition,
                       glm::angleAxis(0.4f, glm::vec3(1, 0, 0)), glm::vec3(1));
      clip.addKeyframe(joint.name, 0.5f, joint.localPosition,
                       glm::angleAxis(-0.4f, glm::vec3(1, 0, 0)), glm::vec3(1));
      clip.addKeyframe(joint.name, 1.0f, joint.localPosition,
                       glm::angleAxis(0.4f, glm::vec3(1, 0, 0)), glm::vec3(1));
    } else if (joint.name == "RightUpLeg") {
      clip.addKeyframe(joint.name, 0.0f, joint.localPosition,
                       glm::angleAxis(-0.4f, glm::vec3(1, 0, 0)), glm::vec3(1));
      clip.addKeyframe(joint.name, 0.5f, joint.localPosition,
                       glm::angleAxis(0.4f, glm::vec3(1, 0, 0)), glm::vec3(1));
      clip.addKeyframe(joint.name, 1.0f, joint.localPosition,
                       glm::angleAxis(-0.4f, glm::vec3(1, 0, 0)), glm::vec3(1));
    } else {
      clip.addKeyframe(joint.name, 0.0f, joint.localPosition,
                       joint.localRotation, glm::vec3(1));
    }
  }

  return clip;
}

MotionClip MotionClip::createRun(const Skeleton &skeleton, float stepLength) {
  MotionClip clip = createWalk(skeleton, stepLength);
  clip.name = "Run";
  clip.duration = 0.5f;
  return clip;
}

// --- AnimationController ---

AnimationController::AnimationController() {}

void AnimationController::addState(const std::string &name, MotionClip *clip,
                                   float speed) {
  AnimState state;
  state.name = name;
  state.clip = clip;
  state.speed = speed;
  states[name] = state;
}

void AnimationController::setTransition(const std::string &from,
                                        const std::string &to,
                                        std::function<bool()> condition,
                                        float blendTime) {
  if (states.count(from)) {
    states[from].canTransitionTo = condition;
    states[from].blendTime = blendTime;
  }
}

void AnimationController::setState(const std::string &name) {
  if (states.count(name) && currentState != name) {
    blendingTo = name;
    blendProgress = 0.0f;
  }
}

void AnimationController::update(float dt) {
  if (!skeleton || currentState.empty())
    return;

  auto &current = states[currentState];
  currentTime += dt * current.speed;

  if (current.clip) {
    if (!blendingTo.empty() && states.count(blendingTo)) {
      auto &target = states[blendingTo];
      blendProgress += dt / current.blendTime;

      if (blendProgress >= 1.0f) {
        currentState = blendingTo;
        blendingTo.clear();
        blendProgress = 0.0f;
        currentTime = 0.0f;
      } else {
        current.clip->apply(*skeleton, currentTime);
        if (target.clip) {
          target.clip->blend(*skeleton, 0.0f, blendProgress);
        }
      }
    } else {
      current.clip->apply(*skeleton, currentTime);
    }
  }

  if (current.canTransitionTo && current.canTransitionTo()) {
    for (auto &[name, state] : states) {
      if (name != currentState) {
        setState(name);
        break;
      }
    }
  }
}

// --- SkinDeformer ---

SkinDeformer::SkinDeformer() {}

void SkinDeformer::bind(Geometry &mesh, Skeleton &skel) {
  skeleton = &skel;
  computeWeightsFromClosest(mesh);
  normalizeWeights();
}

void SkinDeformer::computeWeightsFromClosest(const Geometry &mesh) {
  weights.clear();
  weights.resize(mesh.P.size());

  for (size_t v = 0; v < mesh.P.size(); ++v) {
    glm::vec3 pos = mesh.P[v];

    std::vector<std::pair<float, int>> distances;
    for (const auto &joint : skeleton->joints) {
      float dist = glm::distance(pos, skeleton->getWorldPosition(joint.id));
      distances.push_back({dist, joint.id});
    }

    std::sort(distances.begin(), distances.end());

    float totalWeight = 0;
    for (int i = 0; i < std::min(maxInfluences, (int)distances.size()); ++i) {
      float w = 1.0f / (distances[i].first + 0.001f);
      weights[v].push_back({distances[i].second, w});
      totalWeight += w;
    }

    for (auto &vw : weights[v]) {
      vw.weight /= totalWeight;
    }
  }
}

void SkinDeformer::computeWeightsFromEnvelopes(const Geometry &mesh,
                                               float envelopeRadius) {
  weights.clear();
  weights.resize(mesh.P.size());

  for (size_t v = 0; v < mesh.P.size(); ++v) {
    glm::vec3 pos = mesh.P[v];
    float totalWeight = 0;

    for (const auto &joint : skeleton->joints) {
      float dist = glm::distance(pos, skeleton->getWorldPosition(joint.id));
      if (dist < envelopeRadius) {
        float w = 1.0f - (dist / envelopeRadius);
        w = w * w;
        weights[v].push_back({joint.id, w});
        totalWeight += w;
      }
    }

    if (weights[v].empty()) {
      float minDist = 1e10f;
      int nearestJoint = 0;
      for (const auto &joint : skeleton->joints) {
        float dist = glm::distance(pos, skeleton->getWorldPosition(joint.id));
        if (dist < minDist) {
          minDist = dist;
          nearestJoint = joint.id;
        }
      }
      weights[v].push_back({nearestJoint, 1.0f});
    } else {
      for (auto &vw : weights[v])
        vw.weight /= totalWeight;
    }
  }
}

void SkinDeformer::normalizeWeights() {
  for (auto &vw : weights) {
    if (vw.size() > maxInfluences) {
      std::sort(vw.begin(), vw.end(),
                [](const VertexWeight &a, const VertexWeight &b) {
                  return a.weight > b.weight;
                });
      vw.resize(maxInfluences);
    }

    float total = 0;
    for (const auto &w : vw)
      total += w.weight;
    if (total > 0) {
      for (auto &w : vw)
        w.weight /= total;
    }
  }
}

void SkinDeformer::deform(const Geometry &restPose, Geometry &output) const {
  if (!skeleton || weights.size() != restPose.P.size()) {
    output = restPose;
    return;
  }

  output = restPose;

  for (size_t v = 0; v < restPose.P.size(); ++v) {
    glm::vec4 pos(restPose.P[v], 1.0f);
    glm::vec4 skinnedPos(0);

    for (const auto &vw : weights[v]) {
      const Joint &joint = skeleton->joints[vw.jointId];
      glm::mat4 skinMatrix = joint.worldTransform * joint.inverseBindPose;
      skinnedPos += (skinMatrix * pos) * vw.weight;
    }

    output.P[v] = glm::vec3(skinnedPos);
  }

  if (!restPose.N.empty()) {
    for (size_t v = 0; v < restPose.N.size(); ++v) {
      glm::vec3 normal = restPose.N[v];
      glm::vec3 skinnedNormal(0);

      for (const auto &vw : weights[v]) {
        const Joint &joint = skeleton->joints[vw.jointId];
        glm::mat3 normalMatrix = glm::mat3(glm::transpose(
            glm::inverse(joint.worldTransform * joint.inverseBindPose)));
        skinnedNormal += normalMatrix * normal * vw.weight;
      }

      output.N[v] = glm::normalize(skinnedNormal);
    }
  }
}

} // namespace kinetix
