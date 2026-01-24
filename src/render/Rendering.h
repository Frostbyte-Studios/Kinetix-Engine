#pragma once

#include <glm/glm.hpp>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace kinetix {

/**
 * @brief Shader parameter types.
 */
enum class ShaderParamType {
  Float,
  Int,
  Bool,
  Vec2,
  Vec3,
  Vec4,
  Color,
  Texture2D,
  TextureCube
};

/**
 * @brief A single shader parameter.
 */
struct ShaderParam {
  std::string name;
  ShaderParamType type;

  float floatValue = 0.0f;
  int intValue = 0;
  bool boolValue = false;
  glm::vec2 vec2Value = {0, 0};
  glm::vec3 vec3Value = {0, 0, 0};
  glm::vec4 vec4Value = {0, 0, 0, 1};
  std::string texturePath;
};

/**
 * @brief Material definition for rendering.
 */
class Material {
public:
  Material(const std::string &name = "Default");

  std::string name;

  // PBR parameters
  glm::vec3 albedo = {0.8f, 0.8f, 0.8f};
  float metallic = 0.0f;
  float roughness = 0.5f;
  float ao = 1.0f;

  // Emission
  glm::vec3 emission = {0, 0, 0};
  float emissionStrength = 0.0f;

  // Transparency
  float opacity = 1.0f;
  float ior = 1.45f; // Index of refraction

  // Textures
  std::string albedoMap;
  std::string normalMap;
  std::string metallicMap;
  std::string roughnessMap;
  std::string aoMap;
  std::string emissionMap;

  // Custom parameters
  std::vector<ShaderParam> customParams;

  /// Set a parameter by name
  void setParam(const std::string &name, float value);
  void setParam(const std::string &name, const glm::vec3 &value);
  void setParam(const std::string &name, const std::string &texturePath);

  /// Get a parameter by name
  ShaderParam *getParam(const std::string &name);
};

/**
 * @brief Shader program (vertex + fragment).
 */
class Shader {
public:
  Shader(const std::string &name = "Default");

  std::string name;

  enum class Type { Surface, Volume, Displacement };
  Type type = Type::Surface;

  // GLSL source (for reference)
  std::string vertexSource;
  std::string fragmentSource;

  // Parameter definitions
  std::vector<ShaderParam> parameters;

  /// Compile shader (placeholder for now)
  bool compile();

  /// Bind shader for use
  void bind();
  void unbind();

  uint32_t programId = 0; // OpenGL program ID
};

/**
 * @brief Material library.
 */
class MaterialLibrary {
public:
  static MaterialLibrary &instance();

  /// Create a new material
  Material *createMaterial(const std::string &name);

  /// Get an existing material
  Material *getMaterial(const std::string &name);

  /// Get or create
  Material *getOrCreate(const std::string &name);

  /// List all materials
  std::vector<std::string> listMaterials() const;

  /// Create default PBR materials
  void createDefaults();

private:
  std::unordered_map<std::string, std::unique_ptr<Material>> m_materials;
};

/**
 * @brief Light types.
 */
enum class LightType { Point, Directional, Spot, Area, Environment };

/**
 * @brief Light source for scene rendering.
 */
class Light {
public:
  Light(LightType type = LightType::Point);

  std::string name = "Light";
  LightType type;

  glm::vec3 position = {0, 5, 0};
  glm::vec3 direction = {0, -1, 0};
  glm::vec3 color = {1, 1, 1};
  float intensity = 1.0f;

  // Attenuation
  float range = 10.0f;
  float constant = 1.0f;
  float linear = 0.09f;
  float quadratic = 0.032f;

  // Spot light
  float innerCone = 30.0f; // degrees
  float outerCone = 45.0f;

  // Area light
  glm::vec2 areaSize = {1, 1};

  // Environment
  std::string hdriPath;
  float rotation = 0.0f;

  // Shadows
  bool castShadows = true;
  float shadowBias = 0.005f;
  int shadowResolution = 1024;

  /// Compute light contribution at a point
  glm::vec3 computeRadiance(const glm::vec3 &point,
                            const glm::vec3 &normal) const;
};

/**
 * @brief Camera for rendering.
 */
class Camera {
public:
  Camera();

  glm::vec3 position = {0, 2, 5};
  glm::vec3 target = {0, 0, 0};
  glm::vec3 up = {0, 1, 0};

  float fov = 45.0f;
  float nearPlane = 0.1f;
  float farPlane = 1000.0f;
  float aspectRatio = 16.0f / 9.0f;

  // Depth of field
  float aperture = 0.0f;
  float focusDistance = 5.0f;

  // Motion blur
  float shutterSpeed = 1.0f / 60.0f;

  /// Get view matrix
  glm::mat4 viewMatrix() const;

  /// Get projection matrix
  glm::mat4 projectionMatrix() const;

  /// Get view-projection matrix
  glm::mat4 viewProjectionMatrix() const;

  /// Orbit around target
  void orbit(float deltaYaw, float deltaPitch);

  /// Dolly (move toward/away from target)
  void dolly(float distance);

  /// Pan (move perpendicular to view direction)
  void pan(float deltaX, float deltaY);
};

/**
 * @brief Simple PBR renderer.
 */
class PBRRenderer {
public:
  PBRRenderer();

  /// Initialize renderer
  bool initialize(int width, int height);

  /// Resize framebuffer
  void resize(int width, int height);

  /// Begin frame
  void beginFrame(const Camera &camera);

  /// Render geometry with material
  void render(const class Geometry &geometry, const Material &material,
              const glm::mat4 &transform = glm::mat4(1.0f));

  /// Add light to scene
  void addLight(const Light &light);

  /// Clear lights
  void clearLights();

  /// End frame
  void endFrame();

  /// Get rendered image
  std::vector<uint8_t> getFramebuffer() const;

  // Settings
  bool enableShadows = true;
  bool enableAO = true;
  int aoSamples = 16;
  float aoRadius = 0.5f;
  glm::vec3 ambientColor = {0.1f, 0.1f, 0.12f};

private:
  int m_width = 1280;
  int m_height = 720;
  std::vector<Light> m_lights;
  Camera m_camera;

  // Framebuffer
  std::vector<glm::vec4> m_colorBuffer;
  std::vector<float> m_depthBuffer;

  glm::vec3 shade(const glm::vec3 &pos, const glm::vec3 &normal,
                  const glm::vec3 &viewDir, const Material &mat);
};

} // namespace kinetix
