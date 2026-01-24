#include "Karma.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <spdlog/spdlog.h>

namespace kinetix {

const float PI = 3.14159265358979f;

// --- KarmaScene ---

KarmaScene::KarmaScene() {}

int KarmaScene::addMesh(const Geometry &mesh, int materialId) {
  meshes.push_back(mesh);
  meshMaterials.push_back(materialId);
  return meshes.size() - 1;
}

int KarmaScene::addMaterial(const KarmaMaterial &mat) {
  materials.push_back(mat);
  return materials.size() - 1;
}

bool KarmaScene::intersectTriangle(const glm::vec3 &v0, const glm::vec3 &v1,
                                   const glm::vec3 &v2, const KarmaRay &ray,
                                   float &t, glm::vec2 &uv) const {
  glm::vec3 e1 = v1 - v0;
  glm::vec3 e2 = v2 - v0;
  glm::vec3 h = glm::cross(ray.direction, e2);
  float a = glm::dot(e1, h);

  if (std::abs(a) < 1e-8f)
    return false;

  float f = 1.0f / a;
  glm::vec3 s = ray.origin - v0;
  float u = f * glm::dot(s, h);
  if (u < 0 || u > 1)
    return false;

  glm::vec3 q = glm::cross(s, e1);
  float v = f * glm::dot(ray.direction, q);
  if (v < 0 || u + v > 1)
    return false;

  t = f * glm::dot(e2, q);
  if (t < ray.tMin || t > ray.tMax)
    return false;

  uv = glm::vec2(u, v);
  return true;
}

bool KarmaScene::intersectMesh(const Geometry &mesh, const KarmaRay &ray,
                               KarmaHit &hit) const {
  bool hitAny = false;

  for (size_t f = 0; f < mesh.indices.size(); f += 3) {
    glm::vec3 v0 = mesh.P[mesh.indices[f]];
    glm::vec3 v1 = mesh.P[mesh.indices[f + 1]];
    glm::vec3 v2 = mesh.P[mesh.indices[f + 2]];

    float t;
    glm::vec2 uv;
    if (intersectTriangle(v0, v1, v2, ray, t, uv) && t < hit.t) {
      hit.hit = true;
      hit.t = t;
      hit.position = ray.origin + ray.direction * t;
      hit.primitiveId = f / 3;

      glm::vec3 e1 = v1 - v0;
      glm::vec3 e2 = v2 - v0;
      hit.normal = glm::normalize(glm::cross(e1, e2));

      if (!mesh.N.empty()) {
        glm::vec3 n0 = mesh.N[mesh.indices[f]];
        glm::vec3 n1 = mesh.N[mesh.indices[f + 1]];
        glm::vec3 n2 = mesh.N[mesh.indices[f + 2]];
        hit.normal =
            glm::normalize(n0 * (1 - uv.x - uv.y) + n1 * uv.x + n2 * uv.y);
      }

      if (!mesh.uv.empty()) {
        glm::vec2 uv0 = mesh.uv[mesh.indices[f]];
        glm::vec2 uv1 = mesh.uv[mesh.indices[f + 1]];
        glm::vec2 uv2 = mesh.uv[mesh.indices[f + 2]];
        hit.uv = uv0 * (1 - uv.x - uv.y) + uv1 * uv.x + uv2 * uv.y;
      }

      hitAny = true;
    }
  }

  return hitAny;
}

bool KarmaScene::intersect(const KarmaRay &ray, KarmaHit &hit) const {
  hit.hit = false;
  hit.t = ray.tMax;

  for (size_t m = 0; m < meshes.size(); ++m) {
    KarmaHit meshHit;
    meshHit.t = hit.t;
    if (intersectMesh(meshes[m], ray, meshHit)) {
      hit = meshHit;
      hit.materialId = m < meshMaterials.size() ? meshMaterials[m] : 0;
    }
  }

  return hit.hit;
}

// --- KarmaBuffer ---

KarmaBuffer::KarmaBuffer(int w, int h) { resize(w, h); }

void KarmaBuffer::resize(int w, int h) {
  width = w;
  height = h;
  color.resize(w * h, glm::vec3(0));
  albedo.resize(w * h, glm::vec3(0));
  normal.resize(w * h, glm::vec3(0));
  depth.resize(w * h, 0);
  sampleCount.resize(w * h, 0);
}

void KarmaBuffer::clear() {
  std::fill(color.begin(), color.end(), glm::vec3(0));
  std::fill(albedo.begin(), albedo.end(), glm::vec3(0));
  std::fill(normal.begin(), normal.end(), glm::vec3(0));
  std::fill(depth.begin(), depth.end(), 0.0f);
  std::fill(sampleCount.begin(), sampleCount.end(), 0);
}

void KarmaBuffer::addSample(int x, int y, const glm::vec3 &c) {
  if (x < 0 || x >= width || y < 0 || y >= height)
    return;
  int idx = y * width + x;
  color[idx] += c;
  sampleCount[idx]++;
}

glm::vec3 KarmaBuffer::getPixel(int x, int y) const {
  if (x < 0 || x >= width || y < 0 || y >= height)
    return glm::vec3(0);
  int idx = y * width + x;
  int samples = std::max(1, sampleCount[idx]);
  return color[idx] / static_cast<float>(samples);
}

void KarmaBuffer::toneMap(float exposure) {
  for (int i = 0; i < width * height; ++i) {
    if (sampleCount[i] > 0) {
      glm::vec3 c = color[i] / static_cast<float>(sampleCount[i]) * exposure;
      c = c / (c + glm::vec3(1.0f));
      c = glm::pow(c, glm::vec3(1.0f / 2.2f));
      color[i] = c;
      sampleCount[i] = 1;
    }
  }
}

void KarmaBuffer::denoise(int radius, float colorWeight, float normalWeight,
                          float depthWeight) {
  std::vector<glm::vec3> denoised(width * height);

  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      int idx = y * width + x;
      glm::vec3 centerColor = getPixel(x, y);
      glm::vec3 centerNormal = normal[idx];
      float centerDepth = depth[idx];

      glm::vec3 sum(0);
      float totalWeight = 0;

      for (int dy = -radius; dy <= radius; ++dy) {
        for (int dx = -radius; dx <= radius; ++dx) {
          int nx = x + dx;
          int ny = y + dy;
          if (nx < 0 || nx >= width || ny < 0 || ny >= height)
            continue;

          int nidx = ny * width + nx;
          glm::vec3 sampleColor = getPixel(nx, ny);
          glm::vec3 sampleNormal = normal[nidx];
          float sampleDepth = depth[nidx];

          float colorDist = glm::length(sampleColor - centerColor);
          float normalDist =
              1.0f - std::max(0.0f, glm::dot(sampleNormal, centerNormal));
          float depthDist = std::abs(sampleDepth - centerDepth);

          float w =
              std::exp(-colorDist * colorWeight - normalDist * normalWeight -
                       depthDist * depthWeight);
          sum += sampleColor * w;
          totalWeight += w;
        }
      }

      denoised[idx] = totalWeight > 0 ? sum / totalWeight : centerColor;
    }
  }

  for (int i = 0; i < width * height; ++i) {
    color[i] = denoised[i];
    sampleCount[i] = 1;
  }
}

void KarmaBuffer::saveEXR(const std::string &path) const {
  spdlog::warn("Karma: EXR export requires tinyexr library");
}

void KarmaBuffer::savePNG(const std::string &path) const {
  spdlog::warn("Karma: PNG export requires stb_image_write library");
}

// --- KarmaRenderer ---

KarmaRenderer::KarmaRenderer() {
  if (numThreads == 0) {
    numThreads = std::thread::hardware_concurrency();
  }
}

KarmaRenderer::~KarmaRenderer() {
  cancel();
  for (auto &w : m_workers) {
    if (w.joinable())
      w.join();
  }
}

KarmaRay KarmaRenderer::generateCameraRay(float x, float y,
                                          std::mt19937 &rng) const {
  float aspect = static_cast<float>(buffer.width) / buffer.height;
  float fovRad = fov * PI / 180.0f;
  float halfH = std::tan(fovRad / 2.0f);
  float halfW = halfH * aspect;

  glm::vec3 forward = glm::normalize(cameraTarget - cameraPosition);
  glm::vec3 right = glm::normalize(glm::cross(forward, cameraUp));
  glm::vec3 up = glm::cross(right, forward);

  float u = (x / buffer.width * 2.0f - 1.0f) * halfW;
  float v = (1.0f - y / buffer.height * 2.0f) * halfH;

  glm::vec3 dir = glm::normalize(forward + right * u + up * v);

  KarmaRay ray;
  ray.origin = cameraPosition;
  ray.direction = dir;

  if (aperture > 0) {
    std::uniform_real_distribution<float> dist(0, 1);
    float angle = 2 * PI * dist(rng);
    float r = std::sqrt(dist(rng)) * aperture;
    glm::vec3 offset = (right * std::cos(angle) + up * std::sin(angle)) * r;

    glm::vec3 focusPoint = ray.origin + ray.direction * focusDistance;
    ray.origin += offset;
    ray.direction = glm::normalize(focusPoint - ray.origin);
  }

  return ray;
}

glm::vec3 KarmaRenderer::sampleHemisphere(const glm::vec3 &normal,
                                          float roughness, std::mt19937 &rng) {
  std::uniform_real_distribution<float> dist(0, 1);
  float r1 = dist(rng);
  float r2 = dist(rng);

  float a = roughness * roughness;
  float phi = 2 * PI * r1;
  float cosTheta = std::sqrt((1 - r2) / (1 + (a * a - 1) * r2));
  float sinTheta = std::sqrt(1 - cosTheta * cosTheta);

  glm::vec3 h(sinTheta * std::cos(phi), sinTheta * std::sin(phi), cosTheta);

  glm::vec3 up =
      std::abs(normal.y) < 0.999f ? glm::vec3(0, 1, 0) : glm::vec3(1, 0, 0);
  glm::vec3 tangent = glm::normalize(glm::cross(up, normal));
  glm::vec3 bitangent = glm::cross(normal, tangent);

  return tangent * h.x + bitangent * h.y + normal * h.z;
}

float KarmaRenderer::fresnelSchlick(float cosTheta, float ior) {
  float r0 = (1.0f - ior) / (1.0f + ior);
  r0 = r0 * r0;
  return r0 + (1.0f - r0) * std::pow(1.0f - cosTheta, 5.0f);
}

glm::vec3 KarmaRenderer::evaluateBRDF(const KarmaMaterial &mat,
                                      const glm::vec3 &wi, const glm::vec3 &wo,
                                      const glm::vec3 &n) {
  glm::vec3 h = glm::normalize(wi + wo);
  float NdotL = std::max(0.0f, glm::dot(n, wi));
  float NdotV = std::max(0.0f, glm::dot(n, wo));
  float NdotH = std::max(0.0f, glm::dot(n, h));
  float VdotH = std::max(0.0f, glm::dot(wo, h));

  float a = mat.roughness * mat.roughness;
  float a2 = a * a;
  float denom = NdotH * NdotH * (a2 - 1.0f) + 1.0f;
  float D = a2 / (PI * denom * denom);

  float F = fresnelSchlick(VdotH, mat.ior);

  float k = (mat.roughness + 1.0f) * (mat.roughness + 1.0f) / 8.0f;
  float Gl = NdotL / (NdotL * (1.0f - k) + k);
  float Gv = NdotV / (NdotV * (1.0f - k) + k);
  float G = Gl * Gv;

  glm::vec3 specular = glm::vec3(D * F * G / (4.0f * NdotL * NdotV + 0.0001f));
  glm::vec3 diffuse = mat.baseColor / PI * (1.0f - mat.metallic);

  return diffuse + specular;
}

glm::vec3 KarmaRenderer::sampleLight(const KarmaHit &hit,
                                     const KarmaScene &scene,
                                     std::mt19937 &rng) {
  glm::vec3 radiance(0);

  for (const auto &light : scene.pointLights) {
    glm::vec3 toLight = light.position - hit.position;
    float dist = glm::length(toLight);
    toLight /= dist;

    KarmaRay shadowRay;
    shadowRay.origin = hit.position + hit.normal * 0.001f;
    shadowRay.direction = toLight;
    shadowRay.tMax = dist - 0.001f;

    KarmaHit shadowHit;
    if (!scene.intersect(shadowRay, shadowHit)) {
      float NdotL = std::max(0.0f, glm::dot(hit.normal, toLight));
      radiance += light.color * light.intensity * NdotL / (dist * dist);
    }
  }

  for (const auto &light : scene.directionalLights) {
    glm::vec3 toLight = -light.direction;

    KarmaRay shadowRay;
    shadowRay.origin = hit.position + hit.normal * 0.001f;
    shadowRay.direction = toLight;

    KarmaHit shadowHit;
    if (!scene.intersect(shadowRay, shadowHit)) {
      float NdotL = std::max(0.0f, glm::dot(hit.normal, toLight));
      radiance += light.color * light.intensity * NdotL;
    }
  }

  return radiance;
}

glm::vec3 KarmaRenderer::pathTrace(const KarmaRay &ray, int depth,
                                   std::mt19937 &rng) {
  if (depth >= maxBounces)
    return glm::vec3(0);

  KarmaHit hit;
  if (!scene->intersect(ray, hit)) {
    return scene->backgroundColor;
  }

  const KarmaMaterial &mat =
      hit.materialId >= 0 && hit.materialId < scene->materials.size()
          ? scene->materials[hit.materialId]
          : KarmaMaterial();

  glm::vec3 emission = mat.emission;

  if (glm::dot(hit.normal, -ray.direction) < 0) {
    hit.normal = -hit.normal;
  }

  glm::vec3 direct(0);
  if (useNextEventEstimation) {
    direct = sampleLight(hit, *scene, rng) * mat.baseColor;
  }

  glm::vec3 newDir = sampleHemisphere(hit.normal, mat.roughness, rng);

  std::uniform_real_distribution<float> dist(0, 1);
  if (mat.metallic > dist(rng)) {
    glm::vec3 reflected = glm::reflect(ray.direction, hit.normal);
    newDir = glm::normalize(glm::mix(newDir, reflected, 1.0f - mat.roughness));
  }

  if (mat.transmission > 0 && dist(rng) < mat.transmission) {
    float eta = 1.0f / mat.ior;
    newDir = glm::refract(ray.direction, hit.normal, eta);
    if (glm::length(newDir) < 0.001f) {
      newDir = glm::reflect(ray.direction, hit.normal);
    }
  }

  KarmaRay bounceRay;
  bounceRay.origin = hit.position + hit.normal * 0.001f;
  bounceRay.direction = newDir;

  float NdotL = std::max(0.0f, glm::dot(hit.normal, newDir));
  glm::vec3 indirect =
      pathTrace(bounceRay, depth + 1, rng) * mat.baseColor * NdotL * 2.0f;

  return emission + direct + indirect;
}

void KarmaRenderer::render() {
  if (!scene)
    return;

  buffer.clear();
  cancelled = false;
  progress = 0;

  int totalPixels = buffer.width * buffer.height;
  std::atomic<int> completedPixels{0};

  auto renderTile = [&](int tileX, int tileY, int tileW, int tileH) {
    std::mt19937 rng(tileY * 1000 + tileX);
    std::uniform_real_distribution<float> dist(0, 1);

    for (int y = tileY;
         y < std::min(tileY + tileH, buffer.height) && !cancelled; ++y) {
      for (int x = tileX;
           x < std::min(tileX + tileW, buffer.width) && !cancelled; ++x) {
        for (int s = 0; s < samplesPerPixel; ++s) {
          float px = x + dist(rng);
          float py = y + dist(rng);

          KarmaRay ray = generateCameraRay(px, py, rng);
          glm::vec3 color = pathTrace(ray, 0, rng);

          color = glm::clamp(color, glm::vec3(0), glm::vec3(100));
          buffer.addSample(x, y, color);
        }

        completedPixels++;
        if (completedPixels % 1000 == 0) {
          progress = static_cast<float>(completedPixels) / totalPixels;
          if (onProgress)
            onProgress(progress);
        }
      }
    }
  };

  std::vector<std::pair<int, int>> tiles;
  for (int y = 0; y < buffer.height; y += tileSize) {
    for (int x = 0; x < buffer.width; x += tileSize) {
      tiles.push_back({x, y});
    }
  }

  std::shuffle(tiles.begin(), tiles.end(), std::mt19937(42));

  std::atomic<size_t> tileIndex{0};

  for (int t = 0; t < numThreads; ++t) {
    m_workers.emplace_back([&]() {
      while (!cancelled) {
        size_t idx = tileIndex++;
        if (idx >= tiles.size())
          break;
        renderTile(tiles[idx].first, tiles[idx].second, tileSize, tileSize);
      }
    });
  }

  for (auto &w : m_workers) {
    if (w.joinable())
      w.join();
  }
  m_workers.clear();

  progress = 1.0f;
  spdlog::info("Karma: render complete, {} samples per pixel", samplesPerPixel);
}

void KarmaRenderer::renderProgressive(int samplesPerUpdate) {
  if (!scene)
    return;

  buffer.clear();
  cancelled = false;

  int originalSamples = samplesPerPixel;
  samplesPerPixel = samplesPerUpdate;

  for (int batch = 0; batch < originalSamples / samplesPerUpdate && !cancelled;
       ++batch) {
    render();
    progress =
        static_cast<float>(batch + 1) * samplesPerUpdate / originalSamples;
    if (onProgress)
      onProgress(progress);
  }

  samplesPerPixel = originalSamples;
}

} // namespace kinetix
