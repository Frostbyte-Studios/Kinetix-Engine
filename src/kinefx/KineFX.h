#pragma once

#include "../kernel/Geometry.h"
#include <functional>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace kinetix {

/**
 * @brief Single joint/bone in a skeleton.
 */
struct Joint {
  std::string name;
  int id = -1;
  int parentId = -1;

  glm::vec3 localPosition = {0, 0, 0};
  glm::quat localRotation = glm::quat(1, 0, 0, 0);
  glm::vec3 localScale = {1, 1, 1};

  glm::mat4 worldTransform = glm::mat4(1.0f);
  glm::mat4 bindPose = glm::mat4(1.0f);
  glm::mat4 inverseBindPose = glm::mat4(1.0f);

  float length = 0.1f;
  glm::vec3 axis = {1, 0, 0};

  bool ikEnabled = true;
  float stiffness = 1.0f;

  glm::vec3 rotationMin = {-180, -180, -180};
  glm::vec3 rotationMax = {180, 180, 180};
};

/**
 * @brief Skeleton hierarchy for rigging.
 */
class Skeleton {
public:
  Skeleton();

  std::string name = "Skeleton";
  std::vector<Joint> joints;

  int addJoint(const std::string &name, int parentId = -1);
  Joint *getJoint(const std::string &name);
  Joint *getJointById(int id);
  int getJointIndex(const std::string &name) const;

  std::vector<int> getChildren(int jointId) const;
  std::vector<int> getChain(int startId, int endId) const;

  void updateWorldTransforms();
  void setBindPose();
  void resetToPose();

  glm::mat4 getWorldTransform(int jointId) const;
  glm::vec3 getWorldPosition(int jointId) const;
  glm::quat getWorldRotation(int jointId) const;

  void setLocalRotation(int jointId, const glm::quat &rotation);
  void setLocalPosition(int jointId, const glm::vec3 &position);

  Geometry toGeometry() const;

  static Skeleton createHumanoid();
  static Skeleton createFromCurve(const std::vector<glm::vec3> &curve,
                                  int numJoints);
};

/**
 * @brief IK target for end effector.
 */
struct IKTarget {
  int jointId = -1;
  glm::vec3 position = {0, 0, 0};
  glm::quat rotation = glm::quat(1, 0, 0, 0);
  float positionWeight = 1.0f;
  float rotationWeight = 0.0f;
  int poleVectorJointId = -1;
  glm::vec3 poleVector = {0, 0, 1};
};

/**
 * @brief IK Solver base class.
 */
class IKSolver {
public:
  IKSolver(const std::string &name);
  virtual ~IKSolver() = default;

  std::string name;
  bool enabled = true;

  virtual void solve(Skeleton &skeleton, const IKTarget &target) = 0;
};

/**
 * @brief Two-bone IK solver (arms, legs).
 */
class TwoBoneIK : public IKSolver {
public:
  TwoBoneIK();

  int rootJointId = -1;
  int midJointId = -1;
  int endJointId = -1;

  float softness = 0.0f;
  float twist = 0.0f;

  void solve(Skeleton &skeleton, const IKTarget &target) override;
};

/**
 * @brief FABRIK IK solver for chains.
 */
class FABRIK : public IKSolver {
public:
  FABRIK();

  std::vector<int> chainJointIds;
  int iterations = 10;
  float tolerance = 0.001f;

  void solve(Skeleton &skeleton, const IKTarget &target) override;
};

/**
 * @brief CCD (Cyclic Coordinate Descent) IK solver.
 */
class CCDIK : public IKSolver {
public:
  CCDIK();

  std::vector<int> chainJointIds;
  int iterations = 10;
  float damping = 0.5f;

  void solve(Skeleton &skeleton, const IKTarget &target) override;
};

/**
 * @brief Full Body IK solver.
 */
class FullBodyIK : public IKSolver {
public:
  FullBodyIK();

  std::vector<IKTarget> targets;
  int iterations = 5;

  int hipsJointId = -1;
  int spineJointId = -1;

  void solve(Skeleton &skeleton, const IKTarget &target) override;
  void solveAll(Skeleton &skeleton);
};

/**
 * @brief Single keyframe in animation.
 */
struct AnimKeyframe {
  float time = 0.0f;
  glm::vec3 position = {0, 0, 0};
  glm::quat rotation = glm::quat(1, 0, 0, 0);
  glm::vec3 scale = {1, 1, 1};
};

/**
 * @brief Animation channel for one joint.
 */
struct AnimChannel {
  std::string jointName;
  int jointId = -1;
  std::vector<AnimKeyframe> keyframes;

  enum class Interpolation { Step, Linear, Cubic };
  Interpolation interpolation = Interpolation::Linear;

  AnimKeyframe evaluate(float time) const;
};

/**
 * @brief Motion clip containing joint animations.
 */
class MotionClip {
public:
  MotionClip();

  std::string name = "Clip";
  float duration = 1.0f;
  float fps = 30.0f;
  bool loop = true;

  std::vector<AnimChannel> channels;

  void addChannel(const std::string &jointName);
  AnimChannel *getChannel(const std::string &jointName);

  void addKeyframe(const std::string &jointName, float time,
                   const glm::vec3 &pos, const glm::quat &rot,
                   const glm::vec3 &scale);

  void apply(Skeleton &skeleton, float time) const;
  void blend(Skeleton &skeleton, float time, float weight) const;

  void computeFromSkeleton(Skeleton &skeleton, float time);

  static MotionClip createIdle(const Skeleton &skeleton);
  static MotionClip createWalk(const Skeleton &skeleton,
                               float stepLength = 0.5f);
  static MotionClip createRun(const Skeleton &skeleton,
                              float stepLength = 1.0f);
};

/**
 * @brief Animation state in a blend tree.
 */
struct AnimState {
  std::string name;
  MotionClip *clip = nullptr;
  float speed = 1.0f;
  float weight = 1.0f;

  std::function<bool()> canTransitionTo;
  float blendTime = 0.2f;
};

/**
 * @brief Animation blend tree and state machine.
 */
class AnimationController {
public:
  AnimationController();

  Skeleton *skeleton = nullptr;
  std::unordered_map<std::string, AnimState> states;
  std::string currentState;
  float currentTime = 0.0f;

  std::string blendingTo;
  float blendProgress = 0.0f;

  void addState(const std::string &name, MotionClip *clip, float speed = 1.0f);
  void setTransition(const std::string &from, const std::string &to,
                     std::function<bool()> condition, float blendTime = 0.2f);

  void setState(const std::string &name);
  void update(float dt);

  float getCurrentTime() const { return currentTime; }
  const std::string &getCurrentState() const { return currentState; }
};

/**
 * @brief Skin deformer for mesh rigging.
 */
class SkinDeformer {
public:
  SkinDeformer();

  Skeleton *skeleton = nullptr;

  struct VertexWeight {
    int jointId = -1;
    float weight = 0.0f;
  };

  std::vector<std::vector<VertexWeight>> weights;
  int maxInfluences = 4;

  void bind(Geometry &mesh, Skeleton &skel);
  void computeWeightsFromClosest(const Geometry &mesh);
  void computeWeightsFromEnvelopes(const Geometry &mesh,
                                   float envelopeRadius = 0.5f);
  void normalizeWeights();

  void deform(const Geometry &restPose, Geometry &output) const;
};

} // namespace kinetix
