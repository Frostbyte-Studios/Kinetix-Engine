#pragma once

#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace kinetix {

/**
 * @brief Single channel of animation data.
 */
class Channel {
public:
  Channel(const std::string &name = "");

  std::string name;
  float sampleRate = 60.0f;
  std::vector<float> samples;

  float start = 0.0f;
  float end = 1.0f;

  float sample(float time) const;
  void setSample(float time, float value);
  void resize(float duration);

  float min() const;
  float max() const;
  float average() const;

  void normalize(float newMin = 0.0f, float newMax = 1.0f);
  void offset(float amount);
  void scale(float factor);
  void clamp(float minVal, float maxVal);
  void quantize(float step);
  void reverse();
};

/**
 * @brief Collection of channels.
 */
class ChannelGroup {
public:
  ChannelGroup(const std::string &name = "");

  std::string name;
  std::vector<Channel> channels;

  Channel *addChannel(const std::string &name);
  Channel *getChannel(const std::string &name);
  void removeChannel(const std::string &name);

  float duration() const;
  void setDuration(float d);
};

/**
 * @brief Base class for channel operators.
 */
class CHOPNode {
public:
  CHOPNode(const std::string &name);
  virtual ~CHOPNode() = default;

  std::string name;
  std::vector<CHOPNode *> inputs;
  ChannelGroup output;

  virtual void cook() = 0;
  void addInput(CHOPNode *node) { inputs.push_back(node); }
};

/**
 * @brief Constant value channel generator.
 */
class ConstantCHOP : public CHOPNode {
public:
  ConstantCHOP();

  std::vector<std::pair<std::string, float>> values;
  float duration = 1.0f;
  float sampleRate = 60.0f;

  void cook() override;
};

/**
 * @brief Wave generator (sin, cos, triangle, etc).
 */
class WaveCHOP : public CHOPNode {
public:
  WaveCHOP();

  enum class WaveType { Sine, Cosine, Triangle, Square, Sawtooth };
  WaveType type = WaveType::Sine;

  float frequency = 1.0f;
  float amplitude = 1.0f;
  float phase = 0.0f;
  float offset = 0.0f;
  float duration = 1.0f;
  float sampleRate = 60.0f;
  std::string channelName = "wave";

  void cook() override;
};

/**
 * @brief Noise generator.
 */
class NoiseCHOP : public CHOPNode {
public:
  NoiseCHOP();

  enum class NoiseType { White, Perlin, Brownian };
  NoiseType type = NoiseType::Perlin;

  float amplitude = 1.0f;
  float frequency = 1.0f;
  int seed = 0;
  float duration = 1.0f;
  float sampleRate = 60.0f;
  std::string channelName = "noise";

  void cook() override;
};

/**
 * @brief Audio file import.
 */
class AudioFileCHOP : public CHOPNode {
public:
  AudioFileCHOP();

  std::string filePath;
  bool mono = false;

  void cook() override;

private:
  bool loadWAV(const std::string &path);
};

/**
 * @brief Lag/smooth filter.
 */
class LagCHOP : public CHOPNode {
public:
  LagCHOP();

  float lagUp = 0.2f;
  float lagDown = 0.2f;
  bool overshoot = false;
  float overshootFactor = 0.1f;

  void cook() override;
};

/**
 * @brief Math operations on channels.
 */
class MathCHOP : public CHOPNode {
public:
  MathCHOP();

  enum class Operation {
    Add,
    Subtract,
    Multiply,
    Divide,
    Power,
    Sqrt,
    Abs,
    Negate,
    Sin,
    Cos,
    Tan,
    Asin,
    Acos,
    Atan,
    Exp,
    Log,
    Log10
  };
  Operation operation = Operation::Add;
  float constant = 0.0f;

  void cook() override;
};

/**
 * @brief Blend/crossfade channels.
 */
class BlendCHOP : public CHOPNode {
public:
  BlendCHOP();

  float blend = 0.5f;

  void cook() override;
};

/**
 * @brief Limit channel values.
 */
class LimitCHOP : public CHOPNode {
public:
  LimitCHOP();

  enum class LimitType { Clamp, Loop, Zigzag };
  LimitType type = LimitType::Clamp;
  float min = 0.0f;
  float max = 1.0f;

  void cook() override;
};

/**
 * @brief Stretch/compress time.
 */
class StretchCHOP : public CHOPNode {
public:
  StretchCHOP();

  float timeScale = 1.0f;
  float timeOffset = 0.0f;

  void cook() override;
};

/**
 * @brief Extract beats/rhythm from audio.
 */
class BeatCHOP : public CHOPNode {
public:
  BeatCHOP();

  float threshold = 0.5f;
  float minInterval = 0.2f;

  void cook() override;
};

/**
 * @brief CHOP network container.
 */
class CHOPNetwork {
public:
  CHOPNetwork();

  std::vector<std::unique_ptr<CHOPNode>> nodes;

  template <typename T, typename... Args> T *createNode(Args &&...args) {
    auto node = std::make_unique<T>(std::forward<Args>(args)...);
    T *ptr = node.get();
    nodes.push_back(std::move(node));
    return ptr;
  }

  void cook();
  ChannelGroup *getOutput(const std::string &nodeName);
};

} // namespace kinetix
