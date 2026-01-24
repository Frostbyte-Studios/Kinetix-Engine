#include "CHOP.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <random>
#include <spdlog/spdlog.h>

namespace kinetix {

const float PI = 3.14159265358979f;

// --- Channel ---

Channel::Channel(const std::string &n) : name(n) {}

float Channel::sample(float time) const {
  if (samples.empty())
    return 0.0f;

  float normalizedTime = (time - start) / (end - start);
  float sampleIndex = normalizedTime * (samples.size() - 1);

  int i0 = static_cast<int>(std::floor(sampleIndex));
  int i1 = i0 + 1;
  float t = sampleIndex - i0;

  i0 = std::clamp(i0, 0, static_cast<int>(samples.size()) - 1);
  i1 = std::clamp(i1, 0, static_cast<int>(samples.size()) - 1);

  return samples[i0] + (samples[i1] - samples[i0]) * t;
}

void Channel::setSample(float time, float value) {
  if (samples.empty())
    return;

  float normalizedTime = (time - start) / (end - start);
  int index = static_cast<int>(normalizedTime * (samples.size() - 1));
  index = std::clamp(index, 0, static_cast<int>(samples.size()) - 1);
  samples[index] = value;
}

void Channel::resize(float duration) {
  int numSamples = static_cast<int>(duration * sampleRate) + 1;
  samples.resize(numSamples, 0.0f);
  end = start + duration;
}

float Channel::min() const {
  if (samples.empty())
    return 0.0f;
  return *std::min_element(samples.begin(), samples.end());
}

float Channel::max() const {
  if (samples.empty())
    return 0.0f;
  return *std::max_element(samples.begin(), samples.end());
}

float Channel::average() const {
  if (samples.empty())
    return 0.0f;
  float sum = 0;
  for (float s : samples)
    sum += s;
  return sum / samples.size();
}

void Channel::normalize(float newMin, float newMax) {
  float oldMin = min();
  float oldMax = max();
  float range = oldMax - oldMin;
  if (range < 0.0001f)
    return;

  for (auto &s : samples) {
    s = (s - oldMin) / range * (newMax - newMin) + newMin;
  }
}

void Channel::offset(float amount) {
  for (auto &s : samples)
    s += amount;
}

void Channel::scale(float factor) {
  for (auto &s : samples)
    s *= factor;
}

void Channel::clamp(float minVal, float maxVal) {
  for (auto &s : samples)
    s = std::clamp(s, minVal, maxVal);
}

void Channel::quantize(float step) {
  for (auto &s : samples)
    s = std::round(s / step) * step;
}

void Channel::reverse() { std::reverse(samples.begin(), samples.end()); }

// --- ChannelGroup ---

ChannelGroup::ChannelGroup(const std::string &n) : name(n) {}

Channel *ChannelGroup::addChannel(const std::string &name) {
  channels.push_back(Channel(name));
  return &channels.back();
}

Channel *ChannelGroup::getChannel(const std::string &name) {
  for (auto &ch : channels) {
    if (ch.name == name)
      return &ch;
  }
  return nullptr;
}

void ChannelGroup::removeChannel(const std::string &name) {
  channels.erase(
      std::remove_if(channels.begin(), channels.end(),
                     [&name](const Channel &ch) { return ch.name == name; }),
      channels.end());
}

float ChannelGroup::duration() const {
  float maxDur = 0;
  for (const auto &ch : channels) {
    maxDur = std::max(maxDur, ch.end - ch.start);
  }
  return maxDur;
}

void ChannelGroup::setDuration(float d) {
  for (auto &ch : channels)
    ch.resize(d);
}

// --- CHOPNode ---

CHOPNode::CHOPNode(const std::string &name) : name(name) {}

// --- ConstantCHOP ---

ConstantCHOP::ConstantCHOP() : CHOPNode("Constant") {}

void ConstantCHOP::cook() {
  output.channels.clear();

  for (const auto &[name, value] : values) {
    Channel *ch = output.addChannel(name);
    ch->sampleRate = sampleRate;
    ch->resize(duration);
    std::fill(ch->samples.begin(), ch->samples.end(), value);
  }
}

// --- WaveCHOP ---

WaveCHOP::WaveCHOP() : CHOPNode("Wave") {}

void WaveCHOP::cook() {
  output.channels.clear();
  Channel *ch = output.addChannel(channelName);
  ch->sampleRate = sampleRate;
  ch->resize(duration);

  for (size_t i = 0; i < ch->samples.size(); ++i) {
    float t = static_cast<float>(i) / sampleRate;
    float angle = 2.0f * PI * frequency * t + phase;

    float value = 0;
    switch (type) {
    case WaveType::Sine:
      value = std::sin(angle);
      break;
    case WaveType::Cosine:
      value = std::cos(angle);
      break;
    case WaveType::Triangle:
      value = 2.0f * std::abs(2.0f * (t * frequency -
                                      std::floor(t * frequency + 0.5f))) -
              1.0f;
      break;
    case WaveType::Square:
      value = std::sin(angle) >= 0 ? 1.0f : -1.0f;
      break;
    case WaveType::Sawtooth:
      value = 2.0f * (t * frequency - std::floor(t * frequency + 0.5f));
      break;
    }

    ch->samples[i] = value * amplitude + offset;
  }
}

// --- NoiseCHOP ---

NoiseCHOP::NoiseCHOP() : CHOPNode("Noise") {}

void NoiseCHOP::cook() {
  output.channels.clear();
  Channel *ch = output.addChannel(channelName);
  ch->sampleRate = sampleRate;
  ch->resize(duration);

  std::mt19937 rng(seed);
  std::uniform_real_distribution<float> dist(-1.0f, 1.0f);

  float lastValue = 0;

  for (size_t i = 0; i < ch->samples.size(); ++i) {
    float t = static_cast<float>(i) / sampleRate;
    float value = 0;

    switch (type) {
    case NoiseType::White:
      value = dist(rng);
      break;
    case NoiseType::Perlin: {
      float scaledT = t * frequency;
      int it = static_cast<int>(std::floor(scaledT));
      float ft = scaledT - it;
      ft = ft * ft * (3.0f - 2.0f * ft);

      auto hash = [](int n) -> float {
        n = (n << 13) ^ n;
        return (1.0f -
                ((n * (n * n * 15731 + 789221) + 1376312589) & 0x7fffffff) /
                    1073741824.0f);
      };

      float a = hash(it + seed);
      float b = hash(it + 1 + seed);
      value = a + (b - a) * ft;
      break;
    }
    case NoiseType::Brownian:
      lastValue += dist(rng) * 0.1f;
      lastValue *= 0.99f;
      value = lastValue;
      break;
    }

    ch->samples[i] = value * amplitude;
  }
}

// --- AudioFileCHOP ---

AudioFileCHOP::AudioFileCHOP() : CHOPNode("AudioFile") {}

void AudioFileCHOP::cook() {
  output.channels.clear();

  if (!loadWAV(filePath)) {
    spdlog::warn("AudioFileCHOP: failed to load {}", filePath);
  }
}

bool AudioFileCHOP::loadWAV(const std::string &path) {
  std::ifstream file(path, std::ios::binary);
  if (!file.is_open())
    return false;

  char riff[4];
  file.read(riff, 4);
  if (std::memcmp(riff, "RIFF", 4) != 0)
    return false;

  file.seekg(4, std::ios::cur);

  char wave[4];
  file.read(wave, 4);
  if (std::memcmp(wave, "WAVE", 4) != 0)
    return false;

  char fmt[4];
  file.read(fmt, 4);
  if (std::memcmp(fmt, "fmt ", 4) != 0)
    return false;

  uint32_t fmtSize;
  file.read(reinterpret_cast<char *>(&fmtSize), 4);

  uint16_t audioFormat, numChannels;
  uint32_t sampleRate, byteRate;
  uint16_t blockAlign, bitsPerSample;

  file.read(reinterpret_cast<char *>(&audioFormat), 2);
  file.read(reinterpret_cast<char *>(&numChannels), 2);
  file.read(reinterpret_cast<char *>(&sampleRate), 4);
  file.read(reinterpret_cast<char *>(&byteRate), 4);
  file.read(reinterpret_cast<char *>(&blockAlign), 2);
  file.read(reinterpret_cast<char *>(&bitsPerSample), 2);

  if (fmtSize > 16) {
    file.seekg(fmtSize - 16, std::ios::cur);
  }

  char data[4];
  file.read(data, 4);
  while (std::memcmp(data, "data", 4) != 0 && !file.eof()) {
    uint32_t chunkSize;
    file.read(reinterpret_cast<char *>(&chunkSize), 4);
    file.seekg(chunkSize, std::ios::cur);
    file.read(data, 4);
  }

  if (file.eof())
    return false;

  uint32_t dataSize;
  file.read(reinterpret_cast<char *>(&dataSize), 4);

  int numSamples = dataSize / (numChannels * (bitsPerSample / 8));

  int outChannels = mono ? 1 : numChannels;
  for (int c = 0; c < outChannels; ++c) {
    Channel *ch = output.addChannel("audio" + std::to_string(c));
    ch->sampleRate = static_cast<float>(sampleRate);
    ch->samples.resize(numSamples);
  }

  for (int s = 0; s < numSamples; ++s) {
    for (int c = 0; c < numChannels; ++c) {
      float value = 0;
      if (bitsPerSample == 16) {
        int16_t sample;
        file.read(reinterpret_cast<char *>(&sample), 2);
        value = sample / 32768.0f;
      } else if (bitsPerSample == 8) {
        uint8_t sample;
        file.read(reinterpret_cast<char *>(&sample), 1);
        value = (sample - 128) / 128.0f;
      }

      if (mono) {
        output.channels[0].samples[s] += value / numChannels;
      } else if (c < outChannels) {
        output.channels[c].samples[s] = value;
      }
    }
  }

  for (auto &ch : output.channels) {
    ch.end = static_cast<float>(numSamples) / sampleRate;
  }

  spdlog::info("AudioFileCHOP: loaded {} samples, {} channels from {}",
               numSamples, outChannels, path);
  return true;
}

// --- LagCHOP ---

LagCHOP::LagCHOP() : CHOPNode("Lag") {}

void LagCHOP::cook() {
  output.channels.clear();
  if (inputs.empty())
    return;

  for (const auto &inCh : inputs[0]->output.channels) {
    Channel *ch = output.addChannel(inCh.name);
    ch->sampleRate = inCh.sampleRate;
    ch->samples.resize(inCh.samples.size());
    ch->start = inCh.start;
    ch->end = inCh.end;

    float current = inCh.samples.empty() ? 0 : inCh.samples[0];
    float velocity = 0;

    float dt = 1.0f / ch->sampleRate;

    for (size_t i = 0; i < inCh.samples.size(); ++i) {
      float target = inCh.samples[i];
      float diff = target - current;
      float lag = diff > 0 ? lagUp : lagDown;

      if (overshoot) {
        float spring = diff / lag;
        velocity += spring * dt;
        velocity *= 1.0f - overshootFactor;
        current += velocity * dt;
      } else {
        current += diff * (1.0f - std::exp(-dt / lag));
      }

      ch->samples[i] = current;
    }
  }
}

// --- MathCHOP ---

MathCHOP::MathCHOP() : CHOPNode("Math") {}

void MathCHOP::cook() {
  output.channels.clear();
  if (inputs.empty())
    return;

  for (const auto &inCh : inputs[0]->output.channels) {
    Channel *ch = output.addChannel(inCh.name);
    *ch = inCh;

    for (auto &s : ch->samples) {
      switch (operation) {
      case Operation::Add:
        s += constant;
        break;
      case Operation::Subtract:
        s -= constant;
        break;
      case Operation::Multiply:
        s *= constant;
        break;
      case Operation::Divide:
        s = constant != 0 ? s / constant : 0;
        break;
      case Operation::Power:
        s = std::pow(s, constant);
        break;
      case Operation::Sqrt:
        s = std::sqrt(std::abs(s));
        break;
      case Operation::Abs:
        s = std::abs(s);
        break;
      case Operation::Negate:
        s = -s;
        break;
      case Operation::Sin:
        s = std::sin(s);
        break;
      case Operation::Cos:
        s = std::cos(s);
        break;
      case Operation::Tan:
        s = std::tan(s);
        break;
      case Operation::Asin:
        s = std::asin(std::clamp(s, -1.0f, 1.0f));
        break;
      case Operation::Acos:
        s = std::acos(std::clamp(s, -1.0f, 1.0f));
        break;
      case Operation::Atan:
        s = std::atan(s);
        break;
      case Operation::Exp:
        s = std::exp(s);
        break;
      case Operation::Log:
        s = std::log(std::abs(s) + 0.0001f);
        break;
      case Operation::Log10:
        s = std::log10(std::abs(s) + 0.0001f);
        break;
      }
    }
  }
}

// --- BlendCHOP ---

BlendCHOP::BlendCHOP() : CHOPNode("Blend") {}

void BlendCHOP::cook() {
  output.channels.clear();
  if (inputs.size() < 2) {
    if (!inputs.empty())
      output = inputs[0]->output;
    return;
  }

  const auto &a = inputs[0]->output;
  const auto &b = inputs[1]->output;

  for (size_t i = 0; i < a.channels.size() && i < b.channels.size(); ++i) {
    Channel *ch = output.addChannel(a.channels[i].name);
    ch->sampleRate = a.channels[i].sampleRate;
    ch->samples.resize(
        std::max(a.channels[i].samples.size(), b.channels[i].samples.size()));

    for (size_t s = 0; s < ch->samples.size(); ++s) {
      float va =
          s < a.channels[i].samples.size() ? a.channels[i].samples[s] : 0;
      float vb =
          s < b.channels[i].samples.size() ? b.channels[i].samples[s] : 0;
      ch->samples[s] = va + (vb - va) * blend;
    }
  }
}

// --- LimitCHOP ---

LimitCHOP::LimitCHOP() : CHOPNode("Limit") {}

void LimitCHOP::cook() {
  output.channels.clear();
  if (inputs.empty())
    return;

  for (const auto &inCh : inputs[0]->output.channels) {
    Channel *ch = output.addChannel(inCh.name);
    *ch = inCh;

    float range = max - min;

    for (auto &s : ch->samples) {
      switch (type) {
      case LimitType::Clamp:
        s = std::clamp(s, min, max);
        break;
      case LimitType::Loop:
        s = min + std::fmod(s - min, range);
        if (s < min)
          s += range;
        break;
      case LimitType::Zigzag: {
        float norm = (s - min) / range;
        norm = std::fmod(norm, 2.0f);
        if (norm < 0)
          norm += 2.0f;
        if (norm > 1.0f)
          norm = 2.0f - norm;
        s = min + norm * range;
        break;
      }
      }
    }
  }
}

// --- StretchCHOP ---

StretchCHOP::StretchCHOP() : CHOPNode("Stretch") {}

void StretchCHOP::cook() {
  output.channels.clear();
  if (inputs.empty())
    return;

  for (const auto &inCh : inputs[0]->output.channels) {
    Channel *ch = output.addChannel(inCh.name);
    ch->sampleRate = inCh.sampleRate;

    float newDuration = (inCh.end - inCh.start) * timeScale;
    ch->resize(newDuration);
    ch->start = inCh.start + timeOffset;
    ch->end = ch->start + newDuration;

    for (size_t i = 0; i < ch->samples.size(); ++i) {
      float t = ch->start + static_cast<float>(i) / ch->sampleRate;
      float srcT = inCh.start + (t - ch->start) / timeScale;
      ch->samples[i] = inCh.sample(srcT);
    }
  }
}

// --- BeatCHOP ---

BeatCHOP::BeatCHOP() : CHOPNode("Beat") {}

void BeatCHOP::cook() {
  output.channels.clear();
  if (inputs.empty())
    return;

  Channel *beatCh = output.addChannel("beat");
  Channel *energyCh = output.addChannel("energy");

  const auto &inputGroup = inputs[0]->output;
  if (inputGroup.channels.empty())
    return;

  const auto &inCh = inputGroup.channels[0];
  beatCh->sampleRate = inCh.sampleRate;
  energyCh->sampleRate = inCh.sampleRate;
  beatCh->samples.resize(inCh.samples.size(), 0);
  energyCh->samples.resize(inCh.samples.size(), 0);

  float lastEnergy = 0;
  float lastBeatTime = -1e10f;

  for (size_t i = 0; i < inCh.samples.size(); ++i) {
    float t = static_cast<float>(i) / inCh.sampleRate;
    float energy = std::abs(inCh.samples[i]);

    energyCh->samples[i] = energy;

    if (energy > threshold && energy > lastEnergy &&
        (t - lastBeatTime) > minInterval) {
      beatCh->samples[i] = 1.0f;
      lastBeatTime = t;
    }

    lastEnergy = energy;
  }

  beatCh->end = energyCh->end = inCh.end;
}

// --- CHOPNetwork ---

CHOPNetwork::CHOPNetwork() {}

void CHOPNetwork::cook() {
  for (auto &node : nodes) {
    node->cook();
  }
}

ChannelGroup *CHOPNetwork::getOutput(const std::string &nodeName) {
  for (auto &node : nodes) {
    if (node->name == nodeName)
      return &node->output;
  }
  return nullptr;
}

} // namespace kinetix
