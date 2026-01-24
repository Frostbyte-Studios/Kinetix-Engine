#pragma once

#include "../kernel/Geometry.h"
#include "../render/Rendering.h"
#include <atomic>
#include <glm/glm.hpp>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace kinetix {

/**
 * @brief Ray for path tracing.
 */
struct KarmaRay {
  glm::vec3 origin;
  glm::vec3 direction;
  float tMin = 0.001f;
  float tMax = 1e10f;
};

/**
 * @brief Hit information.
 */
struct KarmaHit {
  bool hit = false;
  float t = 1e10f;
  glm::vec3 position;
  glm::vec3 normal;
  glm::vec2 uv;
  int materialId = -1;
  int primitiveId = -1;
};

/**
 * @brief Path tracing material.
 */
struct KarmaMaterial {
  std::string name;
  glm::vec3 baseColor = {0.8f, 0.8f, 0.8f};
  glm::vec3 emission = {0, 0, 0};
  float metallic = 0.0f;
  float roughness = 0.5f;
  float ior = 1.5f;
  float transmission = 0.0f;
  float alpha = 1.0f;

  int albedoTexture = -1;
  int normalTexture = -1;
  int roughnessTexture = -1;
};

/**
 * @brief Scene for rendering.
 */
class KarmaScene {
public:
  KarmaScene();

  std::vector<Geometry> meshes;
  std::vector<KarmaMaterial> materials;
  std::vector<int> meshMaterials;

  struct PointLight {
    glm::vec3 position, color;
    float intensity;
  };
  struct DirectionalLight {
    glm::vec3 direction, color;
    float intensity;
  };
  struct AreaLight {
    glm::vec3 position, color;
    float intensity;
    glm::vec3 size;
  };

  std::vector<PointLight> pointLights;
  std::vector<DirectionalLight> directionalLights;
  std::vector<AreaLight> areaLights;

  glm::vec3 backgroundColor = {0.1f, 0.1f, 0.15f};
  bool useEnvironmentMap = false;

  int addMesh(const Geometry &mesh, int materialId = 0);
  int addMaterial(const KarmaMaterial &mat);

  bool intersect(const KarmaRay &ray, KarmaHit &hit) const;
  bool intersectMesh(const Geometry &mesh, const KarmaRay &ray,
                     KarmaHit &hit) const;
  bool intersectTriangle(const glm::vec3 &v0, const glm::vec3 &v1,
                         const glm::vec3 &v2, const KarmaRay &ray, float &t,
                         glm::vec2 &uv) const;
};

/**
 * @brief Render buffer for output.
 */
class KarmaBuffer {
public:
  KarmaBuffer(int width = 1920, int height = 1080);

  int width;
  int height;
  std::vector<glm::vec3> color;
  std::vector<glm::vec3> albedo;
  std::vector<glm::vec3> normal;
  std::vector<float> depth;
  std::vector<int> sampleCount;

  void resize(int w, int h);
  void clear();
  void addSample(int x, int y, const glm::vec3 &c);
  glm::vec3 getPixel(int x, int y) const;

  void toneMap(float exposure = 1.0f);
  void denoise(int radius = 3, float colorWeight = 0.5f,
               float normalWeight = 0.5f, float depthWeight = 0.5f);

  void saveEXR(const std::string &path) const;
  void savePNG(const std::string &path) const;
};

/**
 * @brief Karma path tracer.
 */
class KarmaRenderer {
public:
  KarmaRenderer();
  ~KarmaRenderer();

  KarmaScene *scene = nullptr;
  KarmaBuffer buffer;

  int samplesPerPixel = 64;
  int maxBounces = 8;
  int tileSize = 64;
  int numThreads = 0;
  bool useNextEventEstimation = true;
  bool useImportanceSampling = true;
  bool progressiveMode = true;

  glm::vec3 cameraPosition = {0, 1, 5};
  glm::vec3 cameraTarget = {0, 0, 0};
  glm::vec3 cameraUp = {0, 1, 0};
  float fov = 60.0f;
  float aperture = 0.0f;
  float focusDistance = 5.0f;

  std::atomic<float> progress{0};
  std::atomic<bool> cancelled{false};
  std::function<void(float)> onProgress;

  void render();
  void renderProgressive(int samplesPerUpdate = 4);
  void cancel() { cancelled = true; }

  glm::vec3 pathTrace(const KarmaRay &ray, int depth, std::mt19937 &rng);

private:
  std::vector<std::thread> m_workers;

  KarmaRay generateCameraRay(float x, float y, std::mt19937 &rng) const;
  glm::vec3 sampleHemisphere(const glm::vec3 &normal, float roughness,
                             std::mt19937 &rng);
  glm::vec3 sampleLight(const KarmaHit &hit, const KarmaScene &scene,
                        std::mt19937 &rng);
  float fresnelSchlick(float cosTheta, float ior);
  glm::vec3 evaluateBRDF(const KarmaMaterial &mat, const glm::vec3 &wi,
                         const glm::vec3 &wo, const glm::vec3 &n);
};

} // namespace kinetix
