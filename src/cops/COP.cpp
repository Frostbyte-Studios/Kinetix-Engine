#include "COP.h"
#include <algorithm>
#include <cmath>
#include <spdlog/spdlog.h>

namespace kinetix {

const float PI = 3.14159265358979f;

// --- Image ---

Image::Image(int w, int h, int c) : width(w), height(h), channels(c) {
  pixels.resize(width * height * channels, 0.0f);
}

float Image::sample(int x, int y, int c) const {
  if (x < 0 || x >= width || y < 0 || y >= height || c < 0 || c >= channels)
    return 0;
  return pixels[(y * width + x) * channels + c];
}

void Image::set(int x, int y, int c, float value) {
  if (x < 0 || x >= width || y < 0 || y >= height || c < 0 || c >= channels)
    return;
  pixels[(y * width + x) * channels + c] = value;
}

glm::vec4 Image::sampleBilinear(float u, float v) const {
  float fx = u * (width - 1);
  float fy = v * (height - 1);
  int x0 = static_cast<int>(std::floor(fx));
  int y0 = static_cast<int>(std::floor(fy));
  float tx = fx - x0;
  float ty = fy - y0;

  glm::vec4 result(0);
  for (int c = 0; c < std::min(4, channels); ++c) {
    float v00 = sample(x0, y0, c);
    float v10 = sample(x0 + 1, y0, c);
    float v01 = sample(x0, y0 + 1, c);
    float v11 = sample(x0 + 1, y0 + 1, c);
    float v0 = v00 + (v10 - v00) * tx;
    float v1 = v01 + (v11 - v01) * tx;
    result[c] = v0 + (v1 - v0) * ty;
  }
  return result;
}

void Image::fill(const glm::vec4 &color) {
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      for (int c = 0; c < std::min(4, channels); ++c) {
        set(x, y, c, color[c]);
      }
    }
  }
}

void Image::clear() { std::fill(pixels.begin(), pixels.end(), 0.0f); }

void Image::resize(int newWidth, int newHeight) {
  Image temp = *this;
  width = newWidth;
  height = newHeight;
  pixels.resize(width * height * channels);

  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      glm::vec4 c = temp.sampleBilinear(static_cast<float>(x) / width,
                                        static_cast<float>(y) / height);
      for (int ch = 0; ch < std::min(4, channels); ++ch) {
        set(x, y, ch, c[ch]);
      }
    }
  }
}

Image Image::copy() const {
  Image result(width, height, channels);
  result.pixels = pixels;
  return result;
}

// --- COPNode ---

COPNode::COPNode(const std::string &name) : name(name) {}

// --- ColorCOP ---

ColorCOP::ColorCOP() : COPNode("Color") {}

void ColorCOP::cook() {
  output = Image(width, height, 4);
  output.fill(color);
}

// --- NoiseCOP ---

NoiseCOP::NoiseCOP() : COPNode("Noise") {}

float NoiseCOP::noise2D(float x, float y) const {
  int ix = static_cast<int>(std::floor(x));
  int iy = static_cast<int>(std::floor(y));
  float fx = x - ix;
  float fy = y - iy;
  fx = fx * fx * (3 - 2 * fx);
  fy = fy * fy * (3 - 2 * fy);

  auto hash = [this](int n) -> float {
    n = (n + seed) * 1234567;
    n = (n << 13) ^ n;
    return (1.0f - ((n * (n * n * 15731 + 789221) + 1376312589) & 0x7fffffff) /
                       1073741824.0f);
  };

  int n = ix + iy * 57;
  float a = hash(n);
  float b = hash(n + 1);
  float c = hash(n + 57);
  float d = hash(n + 58);
  return a + (b - a) * fx + (c - a) * fy + (a - b - c + d) * fx * fy;
}

void NoiseCOP::cook() {
  output = Image(width, height, 4);

  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      float value = 0;
      float amp = 1.0f;
      float freq = frequency;
      float maxAmp = 0;

      for (int o = 0; o < octaves; ++o) {
        value += noise2D(x * freq / width, y * freq / height) * amp;
        maxAmp += amp;
        amp *= persistence;
        freq *= 2;
      }

      value = (value / maxAmp + 1.0f) * 0.5f;
      for (int c = 0; c < 3; ++c)
        output.set(x, y, c, value);
      output.set(x, y, 3, 1.0f);
    }
  }
}

// --- RampCOP ---

RampCOP::RampCOP() : COPNode("Ramp") {
  stops = {{0.0f, {0, 0, 0, 1}}, {1.0f, {1, 1, 1, 1}}};
}

void RampCOP::cook() {
  output = Image(width, height, 4);

  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      float u = static_cast<float>(x) / (width - 1);
      float v = static_cast<float>(y) / (height - 1);
      float t = 0;

      switch (direction) {
      case Direction::Horizontal:
        t = u;
        break;
      case Direction::Vertical:
        t = v;
        break;
      case Direction::Radial:
        t = std::sqrt((u - 0.5f) * (u - 0.5f) + (v - 0.5f) * (v - 0.5f)) * 2;
        break;
      case Direction::Angular:
        t = (std::atan2(v - 0.5f, u - 0.5f) / PI + 1) * 0.5f;
        break;
      }

      glm::vec4 color = stops.empty() ? glm::vec4(0) : stops[0].second;
      for (size_t i = 1; i < stops.size(); ++i) {
        if (t <= stops[i].first) {
          float blend =
              (t - stops[i - 1].first) / (stops[i].first - stops[i - 1].first);
          color = glm::mix(stops[i - 1].second, stops[i].second, blend);
          break;
        }
      }

      for (int c = 0; c < 4; ++c)
        output.set(x, y, c, color[c]);
    }
  }
}

// --- CompositeCOP ---

CompositeCOP::CompositeCOP() : COPNode("Composite") {}

void CompositeCOP::cook() {
  if (inputs.size() < 2) {
    if (!inputs.empty())
      output = inputs[0]->output.copy();
    return;
  }

  const auto &a = inputs[0]->output;
  const auto &b = inputs[1]->output;
  output = Image(std::max(a.width, b.width), std::max(a.height, b.height), 4);

  for (int y = 0; y < output.height; ++y) {
    for (int x = 0; x < output.width; ++x) {
      glm::vec4 ca = a.sampleBilinear(static_cast<float>(x) / output.width,
                                      static_cast<float>(y) / output.height);
      glm::vec4 cb = b.sampleBilinear(static_cast<float>(x) / output.width,
                                      static_cast<float>(y) / output.height);
      cb.a *= opacity;

      glm::vec4 result;
      switch (mode) {
      case BlendMode::Over:
        result = cb + ca * (1.0f - cb.a);
        break;
      case BlendMode::Under:
        result = ca + cb * (1.0f - ca.a);
        break;
      case BlendMode::Add:
        result = ca + cb;
        break;
      case BlendMode::Multiply:
        result = ca * cb;
        break;
      case BlendMode::Screen:
        result = glm::vec4(1) - (glm::vec4(1) - ca) * (glm::vec4(1) - cb);
        break;
      case BlendMode::Overlay:
        for (int i = 0; i < 3; ++i) {
          result[i] = ca[i] < 0.5f ? 2 * ca[i] * cb[i]
                                   : 1 - 2 * (1 - ca[i]) * (1 - cb[i]);
        }
        result.a = ca.a;
        break;
      case BlendMode::Difference:
        result = glm::abs(ca - cb);
        break;
      case BlendMode::Subtract:
        result = ca - cb;
        break;
      case BlendMode::Divide:
        for (int i = 0; i < 4; ++i)
          result[i] = cb[i] != 0 ? ca[i] / cb[i] : 0;
        break;
      }

      for (int c = 0; c < 4; ++c)
        output.set(x, y, c, std::clamp(result[c], 0.0f, 1.0f));
    }
  }
}

// --- ColorCorrectCOP ---

ColorCorrectCOP::ColorCorrectCOP() : COPNode("ColorCorrect") {}

void ColorCorrectCOP::cook() {
  if (inputs.empty())
    return;
  output = inputs[0]->output.copy();

  for (int y = 0; y < output.height; ++y) {
    for (int x = 0; x < output.width; ++x) {
      glm::vec3 rgb(output.sample(x, y, 0), output.sample(x, y, 1),
                    output.sample(x, y, 2));

      rgb = (rgb - 0.5f) * contrast + 0.5f + brightness;
      rgb = glm::pow(rgb, gamma);
      rgb = rgb * gain + offset;

      float gray = (rgb.r + rgb.g + rgb.b) / 3.0f;
      rgb = glm::mix(glm::vec3(gray), rgb, saturation);

      for (int c = 0; c < 3; ++c)
        output.set(x, y, c, std::clamp(rgb[c], 0.0f, 1.0f));
    }
  }
}

// --- BlurCOP ---

BlurCOP::BlurCOP() : COPNode("Blur") {}

void BlurCOP::cook() {
  if (inputs.empty())
    return;
  output = inputs[0]->output.copy();

  int r = static_cast<int>(std::ceil(radius));
  std::vector<float> kernel(2 * r + 1);

  if (type == Type::Gaussian) {
    float sigma = radius / 3.0f;
    float sum = 0;
    for (int i = -r; i <= r; ++i) {
      kernel[i + r] = std::exp(-i * i / (2 * sigma * sigma));
      sum += kernel[i + r];
    }
    for (auto &k : kernel)
      k /= sum;
  } else {
    float val = 1.0f / (2 * r + 1);
    for (auto &k : kernel)
      k = val;
  }

  Image temp = output.copy();

  for (int y = 0; y < output.height; ++y) {
    for (int x = 0; x < output.width; ++x) {
      for (int c = 0; c < output.channels; ++c) {
        float sum = 0;
        for (int i = -r; i <= r; ++i) {
          sum += temp.sample(x + i, y, c) * kernel[i + r];
        }
        output.set(x, y, c, sum);
      }
    }
  }

  temp = output.copy();
  for (int y = 0; y < output.height; ++y) {
    for (int x = 0; x < output.width; ++x) {
      for (int c = 0; c < output.channels; ++c) {
        float sum = 0;
        for (int i = -r; i <= r; ++i) {
          sum += temp.sample(x, y + i, c) * kernel[i + r];
        }
        output.set(x, y, c, sum);
      }
    }
  }
}

// --- EdgeCOP ---

EdgeCOP::EdgeCOP() : COPNode("Edge") {}

void EdgeCOP::cook() {
  if (inputs.empty())
    return;
  const auto &input = inputs[0]->output;
  output = Image(input.width, input.height, 4);

  for (int y = 1; y < input.height - 1; ++y) {
    for (int x = 1; x < input.width - 1; ++x) {
      float gx = 0, gy = 0;

      for (int c = 0; c < 3; ++c) {
        float tl = input.sample(x - 1, y - 1, c);
        float t = input.sample(x, y - 1, c);
        float tr = input.sample(x + 1, y - 1, c);
        float l = input.sample(x - 1, y, c);
        float r = input.sample(x + 1, y, c);
        float bl = input.sample(x - 1, y + 1, c);
        float b = input.sample(x, y + 1, c);
        float br = input.sample(x + 1, y + 1, c);

        gx += (-tl + tr - 2 * l + 2 * r - bl + br) / 3.0f;
        gy += (-tl - 2 * t - tr + bl + 2 * b + br) / 3.0f;
      }

      float edge = std::sqrt(gx * gx + gy * gy);
      edge = edge > threshold ? 1.0f : 0.0f;

      for (int c = 0; c < 3; ++c)
        output.set(x, y, c, edge);
      output.set(x, y, 3, 1.0f);
    }
  }
}

// --- TransformCOP ---

TransformCOP::TransformCOP() : COPNode("Transform") {}

void TransformCOP::cook() {
  if (inputs.empty())
    return;
  const auto &input = inputs[0]->output;
  output = Image(input.width, input.height, input.channels);

  float cosR = std::cos(rotate);
  float sinR = std::sin(rotate);

  for (int y = 0; y < output.height; ++y) {
    for (int x = 0; x < output.width; ++x) {
      float u = static_cast<float>(x) / output.width;
      float v = static_cast<float>(y) / output.height;

      u -= pivot.x;
      v -= pivot.y;

      float ru = u * cosR + v * sinR;
      float rv = -u * sinR + v * cosR;

      ru /= scale.x;
      rv /= scale.y;

      ru += pivot.x - translate.x;
      rv += pivot.y - translate.y;

      glm::vec4 color = input.sampleBilinear(ru, rv);
      for (int c = 0; c < std::min(4, output.channels); ++c) {
        output.set(x, y, c, color[c]);
      }
    }
  }
}

// --- ChromaticAberrationCOP ---

ChromaticAberrationCOP::ChromaticAberrationCOP()
    : COPNode("ChromaticAberration") {}

void ChromaticAberrationCOP::cook() {
  if (inputs.empty())
    return;
  const auto &input = inputs[0]->output;
  output = Image(input.width, input.height, 4);

  for (int y = 0; y < output.height; ++y) {
    for (int x = 0; x < output.width; ++x) {
      float u = static_cast<float>(x) / output.width;
      float v = static_cast<float>(y) / output.height;

      float du = (u - 0.5f) * amount;
      float dv = (v - 0.5f) * amount;

      glm::vec4 r = input.sampleBilinear(u + du, v + dv);
      glm::vec4 g = input.sampleBilinear(u, v);
      glm::vec4 b = input.sampleBilinear(u - du, v - dv);

      output.set(x, y, 0, r.r);
      output.set(x, y, 1, g.g);
      output.set(x, y, 2, b.b);
      output.set(x, y, 3, g.a);
    }
  }
}

// --- VignetteCOP ---

VignetteCOP::VignetteCOP() : COPNode("Vignette") {}

void VignetteCOP::cook() {
  if (inputs.empty())
    return;
  output = inputs[0]->output.copy();

  for (int y = 0; y < output.height; ++y) {
    for (int x = 0; x < output.width; ++x) {
      float u = static_cast<float>(x) / output.width - 0.5f;
      float v = static_cast<float>(y) / output.height - 0.5f;
      float dist = std::sqrt(u * u + v * v) * 2.0f;

      float vignette = 1.0f - std::pow(dist, 2.0f / softness) * amount;
      vignette = std::clamp(vignette, 0.0f, 1.0f);

      for (int c = 0; c < 3; ++c) {
        output.set(x, y, c, output.sample(x, y, c) * vignette);
      }
    }
  }
}

// --- COPNetwork ---

COPNetwork::COPNetwork() {}

void COPNetwork::cook() {
  for (auto &node : nodes) {
    node->cook();
  }
}

Image *COPNetwork::getOutput(const std::string &nodeName) {
  for (auto &node : nodes) {
    if (node->name == nodeName)
      return &node->output;
  }
  return nullptr;
}

} // namespace kinetix
