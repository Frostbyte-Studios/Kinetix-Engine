#include "Rendering.h"
#include "../kernel/Geometry.h"
#include <algorithm>
#include <cmath>
#include <glm/gtc/matrix_transform.hpp>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- Material ---

Material::Material(const std::string &name) : name(name) {}

void Material::setParam(const std::string &name, float value) {
  for (auto &p : customParams) {
    if (p.name == name) {
      p.floatValue = value;
      return;
    }
  }
  ShaderParam param;
  param.name = name;
  param.type = ShaderParamType::Float;
  param.floatValue = value;
  customParams.push_back(param);
}

void Material::setParam(const std::string &name, const glm::vec3 &value) {
  for (auto &p : customParams) {
    if (p.name == name) {
      p.vec3Value = value;
      return;
    }
  }
  ShaderParam param;
  param.name = name;
  param.type = ShaderParamType::Vec3;
  param.vec3Value = value;
  customParams.push_back(param);
}

void Material::setParam(const std::string &name,
                        const std::string &texturePath) {
  for (auto &p : customParams) {
    if (p.name == name) {
      p.texturePath = texturePath;
      return;
    }
  }
  ShaderParam param;
  param.name = name;
  param.type = ShaderParamType::Texture2D;
  param.texturePath = texturePath;
  customParams.push_back(param);
}

ShaderParam *Material::getParam(const std::string &name) {
  for (auto &p : customParams) {
    if (p.name == name)
      return &p;
  }
  return nullptr;
}

// --- Shader ---

Shader::Shader(const std::string &name) : name(name) {}

bool Shader::compile() {
  // Placeholder - would compile GLSL here
  spdlog::debug("Shader::compile: {}", name);
  return true;
}

void Shader::bind() {
  // Placeholder - would bind GL program
}

void Shader::unbind() {
  // Placeholder
}

// --- MaterialLibrary ---

MaterialLibrary &MaterialLibrary::instance() {
  static MaterialLibrary lib;
  return lib;
}

Material *MaterialLibrary::createMaterial(const std::string &name) {
  auto mat = std::make_unique<Material>(name);
  Material *ptr = mat.get();
  m_materials[name] = std::move(mat);
  return ptr;
}

Material *MaterialLibrary::getMaterial(const std::string &name) {
  auto it = m_materials.find(name);
  return it != m_materials.end() ? it->second.get() : nullptr;
}

Material *MaterialLibrary::getOrCreate(const std::string &name) {
  Material *mat = getMaterial(name);
  return mat ? mat : createMaterial(name);
}

std::vector<std::string> MaterialLibrary::listMaterials() const {
  std::vector<std::string> names;
  for (const auto &[name, _] : m_materials) {
    names.push_back(name);
  }
  return names;
}

void MaterialLibrary::createDefaults() {
  auto *defaultMat = createMaterial("Default");
  defaultMat->albedo = {0.8f, 0.8f, 0.8f};
  defaultMat->roughness = 0.5f;

  auto *metalMat = createMaterial("Metal");
  metalMat->albedo = {0.9f, 0.9f, 0.95f};
  metalMat->metallic = 1.0f;
  metalMat->roughness = 0.2f;

  auto *glassMat = createMaterial("Glass");
  glassMat->albedo = {1.0f, 1.0f, 1.0f};
  glassMat->opacity = 0.1f;
  glassMat->ior = 1.5f;
  glassMat->roughness = 0.0f;

  auto *emissiveMat = createMaterial("Emissive");
  emissiveMat->emission = {1.0f, 0.8f, 0.6f};
  emissiveMat->emissionStrength = 10.0f;

  spdlog::info("MaterialLibrary: created {} default materials",
               m_materials.size());
}

// --- Light ---

Light::Light(LightType type) : type(type) {}

glm::vec3 Light::computeRadiance(const glm::vec3 &point,
                                 const glm::vec3 &normal) const {
  switch (type) {
  case LightType::Point: {
    glm::vec3 toLight = position - point;
    float dist = glm::length(toLight);
    if (dist > range)
      return glm::vec3(0);

    glm::vec3 L = toLight / dist;
    float NdotL = std::max(0.0f, glm::dot(normal, L));

    float attenuation =
        1.0f / (constant + linear * dist + quadratic * dist * dist);
    return color * intensity * attenuation * NdotL;
  }

  case LightType::Directional: {
    glm::vec3 L = -glm::normalize(direction);
    float NdotL = std::max(0.0f, glm::dot(normal, L));
    return color * intensity * NdotL;
  }

  case LightType::Spot: {
    glm::vec3 toLight = position - point;
    float dist = glm::length(toLight);
    if (dist > range)
      return glm::vec3(0);

    glm::vec3 L = toLight / dist;
    float NdotL = std::max(0.0f, glm::dot(normal, L));

    // Spot cone falloff
    float theta = std::acos(glm::dot(-L, glm::normalize(direction)));
    float innerRad = glm::radians(innerCone);
    float outerRad = glm::radians(outerCone);
    float epsilon = innerRad - outerRad;
    float spotIntensity = std::clamp((theta - outerRad) / epsilon, 0.0f, 1.0f);

    float attenuation =
        1.0f / (constant + linear * dist + quadratic * dist * dist);
    return color * intensity * attenuation * spotIntensity * NdotL;
  }

  case LightType::Area: {
    // Simplified area light - treat as point at center
    glm::vec3 toLight = position - point;
    float dist = glm::length(toLight);
    glm::vec3 L = toLight / dist;
    float NdotL = std::max(0.0f, glm::dot(normal, L));

    // Scale by area size
    float area = areaSize.x * areaSize.y;
    float attenuation = 1.0f / (dist * dist);
    return color * intensity * area * attenuation * NdotL;
  }

  case LightType::Environment:
    // Return ambient contribution
    return color * intensity * 0.1f;
  }

  return glm::vec3(0);
}

// --- Camera ---

Camera::Camera() {}

glm::mat4 Camera::viewMatrix() const {
  return glm::lookAt(position, target, up);
}

glm::mat4 Camera::projectionMatrix() const {
  return glm::perspective(glm::radians(fov), aspectRatio, nearPlane, farPlane);
}

glm::mat4 Camera::viewProjectionMatrix() const {
  return projectionMatrix() * viewMatrix();
}

void Camera::orbit(float deltaYaw, float deltaPitch) {
  glm::vec3 offset = position - target;
  float dist = glm::length(offset);

  // Convert to spherical
  float theta = std::atan2(offset.z, offset.x);
  float phi = std::acos(offset.y / dist);

  theta += deltaYaw;
  phi = std::clamp(phi + deltaPitch, 0.1f, 3.04f); // Avoid poles

  // Convert back
  position = target + glm::vec3(dist * std::sin(phi) * std::cos(theta),
                                dist * std::cos(phi),
                                dist * std::sin(phi) * std::sin(theta));
}

void Camera::dolly(float distance) {
  glm::vec3 forward = glm::normalize(target - position);
  position += forward * distance;
}

void Camera::pan(float deltaX, float deltaY) {
  glm::vec3 forward = glm::normalize(target - position);
  glm::vec3 right = glm::normalize(glm::cross(forward, up));
  glm::vec3 camUp = glm::cross(right, forward);

  glm::vec3 offset = right * deltaX + camUp * deltaY;
  position += offset;
  target += offset;
}

// --- PBRRenderer ---

PBRRenderer::PBRRenderer() {}

bool PBRRenderer::initialize(int width, int height) {
  m_width = width;
  m_height = height;
  m_colorBuffer.resize(width * height, glm::vec4(0, 0, 0, 1));
  m_depthBuffer.resize(width * height, 1e10f);

  spdlog::info("PBRRenderer initialized: {}x{}", width, height);
  return true;
}

void PBRRenderer::resize(int width, int height) {
  m_width = width;
  m_height = height;
  m_colorBuffer.resize(width * height, glm::vec4(0, 0, 0, 1));
  m_depthBuffer.resize(width * height, 1e10f);
}

void PBRRenderer::beginFrame(const Camera &camera) {
  m_camera = camera;
  std::fill(m_colorBuffer.begin(), m_colorBuffer.end(),
            glm::vec4(ambientColor, 1.0f));
  std::fill(m_depthBuffer.begin(), m_depthBuffer.end(), 1e10f);
}

void PBRRenderer::addLight(const Light &light) { m_lights.push_back(light); }

void PBRRenderer::clearLights() { m_lights.clear(); }

glm::vec3 PBRRenderer::shade(const glm::vec3 &pos, const glm::vec3 &normal,
                             const glm::vec3 &viewDir, const Material &mat) {
  glm::vec3 color = ambientColor * mat.albedo * mat.ao;

  for (const auto &light : m_lights) {
    glm::vec3 radiance = light.computeRadiance(pos, normal);

    // Simplified PBR: Cook-Torrance BRDF approximation
    glm::vec3 L = glm::normalize(light.position - pos);
    glm::vec3 H = glm::normalize(viewDir + L);

    float NdotH = std::max(0.0f, glm::dot(normal, H));
    float NdotV = std::max(0.0f, glm::dot(normal, viewDir));
    float NdotL = std::max(0.0f, glm::dot(normal, L));

    // Fresnel-Schlick
    glm::vec3 F0 = glm::mix(glm::vec3(0.04f), mat.albedo, mat.metallic);
    glm::vec3 F = F0 + (glm::vec3(1.0f) - F0) * std::pow(1.0f - NdotH, 5.0f);

    // GGX Distribution
    float a = mat.roughness * mat.roughness;
    float a2 = a * a;
    float denom = NdotH * NdotH * (a2 - 1.0f) + 1.0f;
    float D = a2 / (3.14159f * denom * denom);

    // Geometry term (simplified)
    float k = (mat.roughness + 1.0f) * (mat.roughness + 1.0f) / 8.0f;
    float G =
        NdotV / (NdotV * (1.0f - k) + k) * NdotL / (NdotL * (1.0f - k) + k);

    // Specular
    glm::vec3 specular = D * F * G / std::max(0.001f, 4.0f * NdotV * NdotL);

    // Diffuse (Lambert)
    glm::vec3 kD = (glm::vec3(1.0f) - F) * (1.0f - mat.metallic);
    glm::vec3 diffuse = kD * mat.albedo / 3.14159f;

    color += (diffuse + specular) * radiance;
  }

  // Emission
  color += mat.emission * mat.emissionStrength;

  return color;
}

void PBRRenderer::render(const Geometry &geometry, const Material &material,
                         const glm::mat4 &transform) {
  if (geometry.indices.empty())
    return;

  glm::mat4 mvp = m_camera.viewProjectionMatrix() * transform;
  glm::mat3 normalMatrix = glm::transpose(glm::inverse(glm::mat3(transform)));
  glm::vec3 camPos = m_camera.position;

  // Rasterize each triangle
  for (size_t f = 0; f < geometry.indices.size(); f += 3) {
    // Get world-space vertices
    glm::vec3 v0 =
        glm::vec3(transform * glm::vec4(geometry.P[geometry.indices[f]], 1.0f));
    glm::vec3 v1 = glm::vec3(
        transform * glm::vec4(geometry.P[geometry.indices[f + 1]], 1.0f));
    glm::vec3 v2 = glm::vec3(
        transform * glm::vec4(geometry.P[geometry.indices[f + 2]], 1.0f));

    glm::vec3 n0 =
        normalMatrix * (geometry.N.empty() ? glm::vec3(0, 1, 0)
                                           : geometry.N[geometry.indices[f]]);
    glm::vec3 n1 = normalMatrix * (geometry.N.empty()
                                       ? glm::vec3(0, 1, 0)
                                       : geometry.N[geometry.indices[f + 1]]);
    glm::vec3 n2 = normalMatrix * (geometry.N.empty()
                                       ? glm::vec3(0, 1, 0)
                                       : geometry.N[geometry.indices[f + 2]]);

    // Project to screen
    glm::vec4 p0 = mvp * glm::vec4(geometry.P[geometry.indices[f]], 1.0f);
    glm::vec4 p1 = mvp * glm::vec4(geometry.P[geometry.indices[f + 1]], 1.0f);
    glm::vec4 p2 = mvp * glm::vec4(geometry.P[geometry.indices[f + 2]], 1.0f);

    // Perspective divide and viewport transform
    auto toScreen = [this](glm::vec4 p) -> glm::vec3 {
      p /= p.w;
      return glm::vec3((p.x * 0.5f + 0.5f) * m_width,
                       (p.y * 0.5f + 0.5f) * m_height, p.z * 0.5f + 0.5f);
    };

    glm::vec3 s0 = toScreen(p0);
    glm::vec3 s1 = toScreen(p1);
    glm::vec3 s2 = toScreen(p2);

    // Bounding box
    int minX = std::max(0, (int)std::floor(std::min({s0.x, s1.x, s2.x})));
    int maxX =
        std::min(m_width - 1, (int)std::ceil(std::max({s0.x, s1.x, s2.x})));
    int minY = std::max(0, (int)std::floor(std::min({s0.y, s1.y, s2.y})));
    int maxY =
        std::min(m_height - 1, (int)std::ceil(std::max({s0.y, s1.y, s2.y})));

    // Rasterize
    float area = (s1.x - s0.x) * (s2.y - s0.y) - (s2.x - s0.x) * (s1.y - s0.y);
    if (std::abs(area) < 1e-6f)
      continue;

    for (int y = minY; y <= maxY; ++y) {
      for (int x = minX; x <= maxX; ++x) {
        float px = x + 0.5f;
        float py = y + 0.5f;

        // Barycentric coordinates
        float w0 =
            ((s1.x - px) * (s2.y - py) - (s2.x - px) * (s1.y - py)) / area;
        float w1 =
            ((s2.x - px) * (s0.y - py) - (s0.x - px) * (s2.y - py)) / area;
        float w2 = 1.0f - w0 - w1;

        if (w0 < 0 || w1 < 0 || w2 < 0)
          continue;

        // Depth
        float z = w0 * s0.z + w1 * s1.z + w2 * s2.z;
        int idx = y * m_width + x;

        if (z >= 0 && z < m_depthBuffer[idx]) {
          m_depthBuffer[idx] = z;

          // Interpolate world position and normal
          glm::vec3 worldPos = w0 * v0 + w1 * v1 + w2 * v2;
          glm::vec3 worldNormal = glm::normalize(w0 * n0 + w1 * n1 + w2 * n2);
          glm::vec3 viewDir = glm::normalize(camPos - worldPos);

          // Shade
          glm::vec3 color = shade(worldPos, worldNormal, viewDir, material);

          // Tone mapping (simple Reinhard)
          color = color / (color + glm::vec3(1.0f));

          m_colorBuffer[idx] = glm::vec4(color, 1.0f);
        }
      }
    }
  }
}

void PBRRenderer::endFrame() {
  // Post-processing could go here
}

std::vector<uint8_t> PBRRenderer::getFramebuffer() const {
  std::vector<uint8_t> pixels(m_width * m_height * 4);

  for (int i = 0; i < m_width * m_height; ++i) {
    pixels[i * 4 + 0] = static_cast<uint8_t>(
        std::clamp(m_colorBuffer[i].r * 255.0f, 0.0f, 255.0f));
    pixels[i * 4 + 1] = static_cast<uint8_t>(
        std::clamp(m_colorBuffer[i].g * 255.0f, 0.0f, 255.0f));
    pixels[i * 4 + 2] = static_cast<uint8_t>(
        std::clamp(m_colorBuffer[i].b * 255.0f, 0.0f, 255.0f));
    pixels[i * 4 + 3] = static_cast<uint8_t>(
        std::clamp(m_colorBuffer[i].a * 255.0f, 0.0f, 255.0f));
  }

  return pixels;
}

} // namespace kinetix
