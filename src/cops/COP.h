#pragma once

#include <functional>
#include <glm/glm.hpp>
#include <memory>
#include <string>
#include <vector>

namespace kinetix {

/**
 * @brief 2D image for compositing.
 */
class Image {
public:
  Image(int width = 512, int height = 512, int channels = 4);

  int width;
  int height;
  int channels;
  std::vector<float> pixels;

  float sample(int x, int y, int c) const;
  void set(int x, int y, int c, float value);
  glm::vec4 sampleBilinear(float u, float v) const;

  void fill(const glm::vec4 &color);
  void clear();

  void resize(int newWidth, int newHeight);
  Image copy() const;
};

/**
 * @brief Base class for compositing operators.
 */
class COPNode {
public:
  COPNode(const std::string &name);
  virtual ~COPNode() = default;

  std::string name;
  std::vector<COPNode *> inputs;
  Image output;

  virtual void cook() = 0;
  void addInput(COPNode *node) { inputs.push_back(node); }
};

/**
 * @brief Generate solid color.
 */
class ColorCOP : public COPNode {
public:
  ColorCOP();
  glm::vec4 color = {1, 1, 1, 1};
  int width = 512;
  int height = 512;
  void cook() override;
};

/**
 * @brief Generate noise pattern.
 */
class NoiseCOP : public COPNode {
public:
  NoiseCOP();
  float frequency = 1.0f;
  int octaves = 4;
  float persistence = 0.5f;
  int width = 512;
  int height = 512;
  int seed = 0;
  void cook() override;

private:
  float noise2D(float x, float y) const;
};

/**
 * @brief Generate ramp/gradient.
 */
class RampCOP : public COPNode {
public:
  RampCOP();
  enum class Direction { Horizontal, Vertical, Radial, Angular };
  Direction direction = Direction::Horizontal;
  std::vector<std::pair<float, glm::vec4>> stops;
  int width = 512;
  int height = 512;
  void cook() override;
};

/**
 * @brief Layer blending.
 */
class CompositeCOP : public COPNode {
public:
  CompositeCOP();
  enum class BlendMode {
    Over,
    Under,
    Add,
    Multiply,
    Screen,
    Overlay,
    Difference,
    Subtract,
    Divide
  };
  BlendMode mode = BlendMode::Over;
  float opacity = 1.0f;
  void cook() override;
};

/**
 * @brief Color correction.
 */
class ColorCorrectCOP : public COPNode {
public:
  ColorCorrectCOP();
  float brightness = 0.0f;
  float contrast = 1.0f;
  float saturation = 1.0f;
  float hue = 0.0f;
  glm::vec3 gamma = {1, 1, 1};
  glm::vec3 gain = {1, 1, 1};
  glm::vec3 offset = {0, 0, 0};
  void cook() override;
};

/**
 * @brief Blur filter.
 */
class BlurCOP : public COPNode {
public:
  BlurCOP();
  enum class Type { Box, Gaussian, Radial, Directional };
  Type type = Type::Gaussian;
  float radius = 5.0f;
  glm::vec2 direction = {1, 0};
  void cook() override;
};

/**
 * @brief Edge detection.
 */
class EdgeCOP : public COPNode {
public:
  EdgeCOP();
  enum class Method { Sobel, Prewitt, Laplacian };
  Method method = Method::Sobel;
  float threshold = 0.1f;
  void cook() override;
};

/**
 * @brief Transform (translate, rotate, scale).
 */
class TransformCOP : public COPNode {
public:
  TransformCOP();
  glm::vec2 translate = {0, 0};
  float rotate = 0.0f;
  glm::vec2 scale = {1, 1};
  glm::vec2 pivot = {0.5f, 0.5f};
  void cook() override;
};

/**
 * @brief Chromatic aberration.
 */
class ChromaticAberrationCOP : public COPNode {
public:
  ChromaticAberrationCOP();
  float amount = 0.01f;
  void cook() override;
};

/**
 * @brief Vignette effect.
 */
class VignetteCOP : public COPNode {
public:
  VignetteCOP();
  float amount = 0.5f;
  float softness = 0.5f;
  void cook() override;
};

/**
 * @brief COP network container.
 */
class COPNetwork {
public:
  COPNetwork();

  std::vector<std::unique_ptr<COPNode>> nodes;

  template <typename T, typename... Args> T *createNode(Args &&...args) {
    auto node = std::make_unique<T>(std::forward<Args>(args)...);
    T *ptr = node.get();
    nodes.push_back(std::move(node));
    return ptr;
  }

  void cook();
  Image *getOutput(const std::string &nodeName);
};

} // namespace kinetix
