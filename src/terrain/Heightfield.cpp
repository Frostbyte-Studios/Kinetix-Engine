#include "Heightfield.h"
#include <algorithm>
#include <cmath>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- Heightfield ---

Heightfield::Heightfield(int resX, int resZ, float size)
    : resolutionX(resX), resolutionZ(resZ), sizeX(size), sizeZ(size) {
  initialize(0.0f);
}

void Heightfield::initialize(float baseHeight) {
  int size = resolutionX * resolutionZ;
  height.assign(size, baseHeight);
  mask.assign(size, 1.0f);
  color.assign(size, glm::vec3(0.5f));
  sediment.assign(size, 0.0f);
  water.assign(size, 0.0f);
  hardness.assign(size, 1.0f);
}

float Heightfield::sample(float x, float z) const {
  float localX = (x - origin.x) / sizeX * (resolutionX - 1);
  float localZ = (z - origin.z) / sizeZ * (resolutionZ - 1);

  int ix = static_cast<int>(std::floor(localX));
  int iz = static_cast<int>(std::floor(localZ));
  float fx = localX - ix;
  float fz = localZ - iz;

  ix = std::clamp(ix, 0, resolutionX - 2);
  iz = std::clamp(iz, 0, resolutionZ - 2);

  float h00 = height[index(ix, iz)];
  float h10 = height[index(ix + 1, iz)];
  float h01 = height[index(ix, iz + 1)];
  float h11 = height[index(ix + 1, iz + 1)];

  float h0 = h00 + (h10 - h00) * fx;
  float h1 = h01 + (h11 - h01) * fx;
  return h0 + (h1 - h0) * fz;
}

glm::vec3 Heightfield::sampleNormal(float x, float z) const {
  float eps = cellSizeX();
  float hL = sample(x - eps, z);
  float hR = sample(x + eps, z);
  float hD = sample(x, z - eps);
  float hU = sample(x, z + eps);
  return glm::normalize(glm::vec3(hL - hR, 2 * eps, hD - hU));
}

void Heightfield::setHeight(int x, int z, float h) {
  if (x >= 0 && x < resolutionX && z >= 0 && z < resolutionZ) {
    height[index(x, z)] = h;
  }
}

float Heightfield::getHeight(int x, int z) const {
  x = std::clamp(x, 0, resolutionX - 1);
  z = std::clamp(z, 0, resolutionZ - 1);
  return height[index(x, z)];
}

Geometry Heightfield::toMesh(int lodLevel) const {
  Geometry geo;
  int step = std::max(1, lodLevel);

  for (int z = 0; z < resolutionZ; z += step) {
    for (int x = 0; x < resolutionX; x += step) {
      float wx = origin.x + (float)x / (resolutionX - 1) * sizeX;
      float wz = origin.z + (float)z / (resolutionZ - 1) * sizeZ;
      float h = getHeight(x, z);

      geo.P.push_back(glm::vec3(wx, h, wz));
      geo.uv.push_back(
          glm::vec2((float)x / resolutionX, (float)z / resolutionZ));

      if (x < resolutionX - 1 && z < resolutionZ - 1) {
        geo.Cd.push_back(color[index(x, z)]);
      } else {
        geo.Cd.push_back(glm::vec3(0.5f));
      }
    }
  }

  int cols = (resolutionX + step - 1) / step;
  int rows = (resolutionZ + step - 1) / step;

  for (int z = 0; z < rows - 1; ++z) {
    for (int x = 0; x < cols - 1; ++x) {
      uint32_t i0 = z * cols + x;
      uint32_t i1 = i0 + 1;
      uint32_t i2 = i0 + cols;
      uint32_t i3 = i2 + 1;

      geo.indices.push_back(i0);
      geo.indices.push_back(i2);
      geo.indices.push_back(i1);
      geo.indices.push_back(i1);
      geo.indices.push_back(i2);
      geo.indices.push_back(i3);
    }
  }

  geo.N.resize(geo.P.size());
  for (size_t i = 0; i < geo.P.size(); ++i) {
    geo.N[i] = sampleNormal(geo.P[i].x, geo.P[i].z);
  }

  return geo;
}

void Heightfield::fromMesh(const Geometry &mesh) {
  for (const auto &p : mesh.P) {
    float localX = (p.x - origin.x) / sizeX * (resolutionX - 1);
    float localZ = (p.z - origin.z) / sizeZ * (resolutionZ - 1);
    int ix = static_cast<int>(std::round(localX));
    int iz = static_cast<int>(std::round(localZ));
    setHeight(ix, iz, p.y);
  }
}

// --- HeightfieldNoise ---

HeightfieldNoise::HeightfieldNoise() {}

float HeightfieldNoise::perlin2D(float x, float z) const {
  auto hash = [](int n) -> float {
    n = (n << 13) ^ n;
    return (1.0f - ((n * (n * n * 15731 + 789221) + 1376312589) & 0x7fffffff) /
                       1073741824.0f);
  };

  int ix = static_cast<int>(std::floor(x));
  int iz = static_cast<int>(std::floor(z));
  float fx = x - ix;
  float fz = z - iz;

  fx = fx * fx * (3.0f - 2.0f * fx);
  fz = fz * fz * (3.0f - 2.0f * fz);

  int n = ix + iz * 57 + seed;
  float a = hash(n);
  float b = hash(n + 1);
  float c = hash(n + 57);
  float d = hash(n + 58);

  return a + (b - a) * fx + (c - a) * fz + (a - b - c + d) * fx * fz;
}

float HeightfieldNoise::ridged2D(float x, float z) const {
  float value = std::abs(perlin2D(x, z));
  return 1.0f - value;
}

float HeightfieldNoise::worley2D(float x, float z) const {
  int ix = static_cast<int>(std::floor(x));
  int iz = static_cast<int>(std::floor(z));

  float minDist = 1e10f;
  for (int dz = -1; dz <= 1; ++dz) {
    for (int dx = -1; dx <= 1; ++dx) {
      int nx = ix + dx;
      int nz = iz + dz;
      float px = nx + std::fmod(std::sin(nx * 12.9898f + nz * 78.233f + seed) *
                                    43758.5453f,
                                1.0f);
      float pz = nz + std::fmod(std::sin(nx * 39.346f + nz * 11.135f + seed) *
                                    43758.5453f,
                                1.0f);
      float dist = std::sqrt((x - px) * (x - px) + (z - pz) * (z - pz));
      minDist = std::min(minDist, dist);
    }
  }
  return minDist;
}

float HeightfieldNoise::sample(float x, float z) const {
  float value = 0.0f;
  float amp = 1.0f;
  float freq = frequency;
  float maxAmp = 0.0f;

  for (int o = 0; o < octaves; ++o) {
    float px = (x + offset.x) * freq;
    float pz = (z + offset.y) * freq;

    float n = 0.0f;
    switch (type) {
    case NoiseType::Perlin:
    case NoiseType::Simplex:
      n = perlin2D(px, pz);
      break;
    case NoiseType::Worley:
      n = worley2D(px, pz);
      break;
    case NoiseType::Ridged:
      n = ridged2D(px, pz);
      break;
    case NoiseType::Billow:
      n = std::abs(perlin2D(px, pz)) * 2.0f - 1.0f;
      break;
    }

    value += n * amp;
    maxAmp += amp;
    amp *= persistence;
    freq *= lacunarity;
  }

  return (value / maxAmp) * amplitude;
}

void HeightfieldNoise::apply(Heightfield &hf) {
  for (int z = 0; z < hf.resolutionZ; ++z) {
    for (int x = 0; x < hf.resolutionX; ++x) {
      float wx = hf.origin.x + (float)x / (hf.resolutionX - 1) * hf.sizeX;
      float wz = hf.origin.z + (float)z / (hf.resolutionZ - 1) * hf.sizeZ;
      hf.height[hf.index(x, z)] += sample(wx, wz) * hf.mask[hf.index(x, z)];
    }
  }
  spdlog::debug("HeightfieldNoise: applied to {}x{} heightfield",
                hf.resolutionX, hf.resolutionZ);
}

// --- ThermalErosion ---

ThermalErosion::ThermalErosion() {}

void ThermalErosion::apply(Heightfield &hf) {
  float tanTalus = std::tan(talusAngle * 3.14159f / 180.0f);
  float maxDelta = tanTalus * hf.cellSizeX();

  for (int iter = 0; iter < iterations; ++iter) {
    for (int z = 1; z < hf.resolutionZ - 1; ++z) {
      for (int x = 1; x < hf.resolutionX - 1; ++x) {
        float h = hf.getHeight(x, z);
        float totalDelta = 0.0f;
        int count = 0;

        int dx[] = {-1, 0, 1, 0};
        int dz[] = {0, -1, 0, 1};
        float deltas[4];

        for (int d = 0; d < 4; ++d) {
          float hn = hf.getHeight(x + dx[d], z + dz[d]);
          deltas[d] = h - hn;
          if (deltas[d] > maxDelta) {
            totalDelta += deltas[d] - maxDelta;
            count++;
          }
        }

        if (count > 0) {
          float remove =
              totalDelta * erosionRate / count * hf.mask[hf.index(x, z)];
          hf.height[hf.index(x, z)] -= remove;

          for (int d = 0; d < 4; ++d) {
            if (deltas[d] > maxDelta) {
              hf.height[hf.index(x + dx[d], z + dz[d])] += remove / count;
            }
          }
        }
      }
    }
  }
  spdlog::info("ThermalErosion: {} iterations complete", iterations);
}

// --- HydraulicErosion ---

HydraulicErosion::HydraulicErosion() { m_rng.seed(std::random_device{}()); }

void HydraulicErosion::apply(Heightfield &hf) {
  if (useParticleMethod) {
    particleBasedErosion(hf);
  } else {
    gridBasedErosion(hf);
  }
}

void HydraulicErosion::particleBasedErosion(Heightfield &hf) {
  std::uniform_real_distribution<float> distX(0, hf.resolutionX - 1);
  std::uniform_real_distribution<float> distZ(0, hf.resolutionZ - 1);

  for (int iter = 0; iter < iterations; ++iter) {
    for (int d = 0; d < dropletsPerIteration; ++d) {
      float px = distX(m_rng);
      float pz = distZ(m_rng);
      float vx = 0, vz = 0;
      float water = 1.0f;
      float sediment = 0.0f;
      float speed = 0.0f;

      for (int life = 0; life < dropletLifetime; ++life) {
        int ix = static_cast<int>(px);
        int iz = static_cast<int>(pz);

        if (ix < 1 || ix >= hf.resolutionX - 1 || iz < 1 ||
            iz >= hf.resolutionZ - 1)
          break;

        float fx = px - ix;
        float fz = pz - iz;

        float h00 = hf.getHeight(ix, iz);
        float h10 = hf.getHeight(ix + 1, iz);
        float h01 = hf.getHeight(ix, iz + 1);
        float h11 = hf.getHeight(ix + 1, iz + 1);

        float gx = (h10 - h00) * (1 - fz) + (h11 - h01) * fz;
        float gz = (h01 - h00) * (1 - fx) + (h11 - h10) * fx;

        vx = vx * 0.9f - gx;
        vz = vz * 0.9f - gz;

        float len = std::sqrt(vx * vx + vz * vz);
        if (len < 0.0001f)
          break;

        vx /= len;
        vz /= len;

        float newPx = px + vx;
        float newPz = pz + vz;

        float oldH = h00 * (1 - fx) * (1 - fz) + h10 * fx * (1 - fz) +
                     h01 * (1 - fx) * fz + h11 * fx * fz;

        int nix = static_cast<int>(newPx);
        int niz = static_cast<int>(newPz);
        if (nix < 0 || nix >= hf.resolutionX - 1 || niz < 0 ||
            niz >= hf.resolutionZ - 1)
          break;

        float nfx = newPx - nix;
        float nfz = newPz - niz;
        float newH = hf.getHeight(nix, niz) * (1 - nfx) * (1 - nfz) +
                     hf.getHeight(nix + 1, niz) * nfx * (1 - nfz) +
                     hf.getHeight(nix, niz + 1) * (1 - nfx) * nfz +
                     hf.getHeight(nix + 1, niz + 1) * nfx * nfz;

        float deltaH = newH - oldH;
        float capacity =
            std::max(-deltaH, minSlope) * speed * water * sedimentCapacity;

        if (sediment > capacity || deltaH > 0) {
          float deposit = (deltaH > 0) ? std::min(deltaH, sediment)
                                       : (sediment - capacity) * depositionRate;
          sediment -= deposit;

          hf.height[hf.index(ix, iz)] += deposit * (1 - fx) * (1 - fz);
          hf.height[hf.index(ix + 1, iz)] += deposit * fx * (1 - fz);
          hf.height[hf.index(ix, iz + 1)] += deposit * (1 - fx) * fz;
          hf.height[hf.index(ix + 1, iz + 1)] += deposit * fx * fz;
        } else {
          float erode = std::min((capacity - sediment) * erosionRate, -deltaH);
          erode *= hf.mask[hf.index(ix, iz)];
          sediment += erode;

          hf.height[hf.index(ix, iz)] -= erode * (1 - fx) * (1 - fz);
          hf.height[hf.index(ix + 1, iz)] -= erode * fx * (1 - fz);
          hf.height[hf.index(ix, iz + 1)] -= erode * (1 - fx) * fz;
          hf.height[hf.index(ix + 1, iz + 1)] -= erode * fx * fz;
        }

        speed = std::sqrt(speed * speed + std::abs(deltaH));
        water *= (1 - evaporationRate);

        px = newPx;
        pz = newPz;
      }
    }
  }
  spdlog::info("HydraulicErosion: {} iterations, {} droplets each", iterations,
               dropletsPerIteration);
}

void HydraulicErosion::gridBasedErosion(Heightfield &hf) {
  int size = hf.resolutionX * hf.resolutionZ;
  std::vector<float> waterMap(size, 0.0f);
  std::vector<float> sedimentMap(size, 0.0f);

  for (int iter = 0; iter < iterations; ++iter) {
    for (auto &w : waterMap)
      w += rainAmount;

    for (int z = 1; z < hf.resolutionZ - 1; ++z) {
      for (int x = 1; x < hf.resolutionX - 1; ++x) {
        int idx = hf.index(x, z);
        float h = hf.height[idx] + waterMap[idx];

        float totalFlow = 0;
        float flows[4];
        int dx[] = {-1, 0, 1, 0};
        int dz[] = {0, -1, 0, 1};

        for (int d = 0; d < 4; ++d) {
          int ni = hf.index(x + dx[d], z + dz[d]);
          float nh = hf.height[ni] + waterMap[ni];
          flows[d] = std::max(0.0f, h - nh);
          totalFlow += flows[d];
        }

        if (totalFlow > 0) {
          float distribute = std::min(waterMap[idx], totalFlow * 0.5f);
          for (int d = 0; d < 4; ++d) {
            if (flows[d] > 0) {
              float fraction = flows[d] / totalFlow * distribute;
              int ni = hf.index(x + dx[d], z + dz[d]);
              waterMap[ni] += fraction;
              sedimentMap[ni] += sedimentMap[idx] * fraction / distribute;
            }
          }
          waterMap[idx] -= distribute;
        }
      }
    }

    for (auto &w : waterMap)
      w *= (1 - evaporationRate);
  }
  spdlog::info("HydraulicErosion (grid): {} iterations complete", iterations);
}

// --- FlowSimulation ---

FlowSimulation::FlowSimulation() {}

void FlowSimulation::simulate(Heightfield &hf) {
  int size = hf.resolutionX * hf.resolutionZ;
  flowAccumulation.assign(size, 0.0f);
  flowDirection.assign(size, glm::vec2(0));

  std::vector<float> waterLocal(size, waterAmount);

  for (int iter = 0; iter < iterations; ++iter) {
    for (int z = 1; z < hf.resolutionZ - 1; ++z) {
      for (int x = 1; x < hf.resolutionX - 1; ++x) {
        int idx = hf.index(x, z);
        float h = hf.height[idx];

        float maxSlope = 0;
        int bestDx = 0, bestDz = 0;

        for (int dz = -1; dz <= 1; ++dz) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dz == 0)
              continue;
            float nh = hf.getHeight(x + dx, z + dz);
            float dist = std::sqrt(dx * dx + dz * dz);
            float slope = (h - nh) / dist;
            if (slope > maxSlope) {
              maxSlope = slope;
              bestDx = dx;
              bestDz = dz;
            }
          }
        }

        if (maxSlope > 0) {
          int ni = hf.index(x + bestDx, z + bestDz);
          float flow = waterLocal[idx] * 0.5f;
          waterLocal[ni] += flow;
          waterLocal[idx] -= flow;
          flowAccumulation[ni] += flow;
          flowDirection[idx] = glm::normalize(glm::vec2(bestDx, bestDz));
        }
      }
    }

    for (auto &w : waterLocal)
      w *= (1 - evaporation);
  }
  spdlog::info("FlowSimulation: {} iterations complete", iterations);
}

Geometry FlowSimulation::extractRivers(const Heightfield &hf, float threshold) {
  Geometry geo;

  for (int z = 0; z < hf.resolutionZ; ++z) {
    for (int x = 0; x < hf.resolutionX; ++x) {
      int idx = hf.index(x, z);
      if (flowAccumulation[idx] > threshold) {
        glm::vec2 dir = flowDirection[idx];
        if (glm::length(dir) > 0.01f) {
          float wx = hf.origin.x + (float)x / (hf.resolutionX - 1) * hf.sizeX;
          float wz = hf.origin.z + (float)z / (hf.resolutionZ - 1) * hf.sizeZ;
          float h = hf.getHeight(x, z);

          uint32_t base = geo.P.size();
          geo.P.push_back(glm::vec3(wx, h + 0.1f, wz));
          geo.P.push_back(glm::vec3(wx + dir.x * hf.cellSizeX(), h + 0.1f,
                                    wz + dir.y * hf.cellSizeZ()));
          geo.indices.push_back(base);
          geo.indices.push_back(base + 1);
        }
      }
    }
  }

  geo.N.resize(geo.P.size(), glm::vec3(0, 1, 0));
  return geo;
}

// --- HeightfieldMask ---

void HeightfieldMask::fromHeight(Heightfield &hf, float minH, float maxH,
                                 float falloff) {
  for (int z = 0; z < hf.resolutionZ; ++z) {
    for (int x = 0; x < hf.resolutionX; ++x) {
      int idx = hf.index(x, z);
      float h = hf.height[idx];

      if (h < minH - falloff || h > maxH + falloff) {
        hf.mask[idx] = 0.0f;
      } else if (h < minH) {
        hf.mask[idx] = (h - minH + falloff) / falloff;
      } else if (h > maxH) {
        hf.mask[idx] = (maxH + falloff - h) / falloff;
      } else {
        hf.mask[idx] = 1.0f;
      }
    }
  }
}

void HeightfieldMask::fromSlope(Heightfield &hf, float minAngle, float maxAngle,
                                float falloff) {
  for (int z = 1; z < hf.resolutionZ - 1; ++z) {
    for (int x = 1; x < hf.resolutionX - 1; ++x) {
      int idx = hf.index(x, z);
      glm::vec3 normal = hf.sampleNormal(
          hf.origin.x + (float)x / (hf.resolutionX - 1) * hf.sizeX,
          hf.origin.z + (float)z / (hf.resolutionZ - 1) * hf.sizeZ);

      float angle = std::acos(normal.y) * 180.0f / 3.14159f;

      if (angle < minAngle || angle > maxAngle) {
        hf.mask[idx] = 0.0f;
      } else {
        hf.mask[idx] = 1.0f;
      }
    }
  }
}

void HeightfieldMask::fromCurvature(Heightfield &hf, float threshold) {
  for (int z = 1; z < hf.resolutionZ - 1; ++z) {
    for (int x = 1; x < hf.resolutionX - 1; ++x) {
      int idx = hf.index(x, z);
      float h = hf.height[idx];
      float avg = (hf.getHeight(x - 1, z) + hf.getHeight(x + 1, z) +
                   hf.getHeight(x, z - 1) + hf.getHeight(x, z + 1)) *
                  0.25f;
      float curvature = h - avg;
      hf.mask[idx] = std::abs(curvature) > threshold ? 1.0f : 0.0f;
    }
  }
}

void HeightfieldMask::fromNoise(Heightfield &hf, const HeightfieldNoise &noise,
                                float threshold) {
  for (int z = 0; z < hf.resolutionZ; ++z) {
    for (int x = 0; x < hf.resolutionX; ++x) {
      float wx = hf.origin.x + (float)x / (hf.resolutionX - 1) * hf.sizeX;
      float wz = hf.origin.z + (float)z / (hf.resolutionZ - 1) * hf.sizeZ;
      hf.mask[hf.index(x, z)] = noise.sample(wx, wz) > threshold ? 1.0f : 0.0f;
    }
  }
}

void HeightfieldMask::fromOcclusion(Heightfield &hf, int samples) {
  for (int z = 0; z < hf.resolutionZ; ++z) {
    for (int x = 0; x < hf.resolutionX; ++x) {
      float h = hf.getHeight(x, z);
      int occluded = 0;

      for (int s = 0; s < samples; ++s) {
        float angle = 2.0f * 3.14159f * s / samples;
        int dx = static_cast<int>(std::cos(angle) * 5);
        int dz = static_cast<int>(std::sin(angle) * 5);
        float nh = hf.getHeight(x + dx, z + dz);
        if (nh > h + 0.5f)
          occluded++;
      }

      hf.mask[hf.index(x, z)] = 1.0f - (float)occluded / samples;
    }
  }
}

void HeightfieldMask::blur(Heightfield &hf, int radius) {
  std::vector<float> temp = hf.mask;

  for (int z = radius; z < hf.resolutionZ - radius; ++z) {
    for (int x = radius; x < hf.resolutionX - radius; ++x) {
      float sum = 0;
      int count = 0;
      for (int dz = -radius; dz <= radius; ++dz) {
        for (int dx = -radius; dx <= radius; ++dx) {
          sum += hf.mask[hf.index(x + dx, z + dz)];
          count++;
        }
      }
      temp[hf.index(x, z)] = sum / count;
    }
  }

  hf.mask = temp;
}

void HeightfieldMask::invert(Heightfield &hf) {
  for (auto &m : hf.mask)
    m = 1.0f - m;
}

void HeightfieldMask::expand(Heightfield &hf, int radius) {
  std::vector<float> temp = hf.mask;
  for (int z = radius; z < hf.resolutionZ - radius; ++z) {
    for (int x = radius; x < hf.resolutionX - radius; ++x) {
      float maxVal = 0;
      for (int dz = -radius; dz <= radius; ++dz) {
        for (int dx = -radius; dx <= radius; ++dx) {
          maxVal = std::max(maxVal, hf.mask[hf.index(x + dx, z + dz)]);
        }
      }
      temp[hf.index(x, z)] = maxVal;
    }
  }
  hf.mask = temp;
}

void HeightfieldMask::shrink(Heightfield &hf, int radius) {
  std::vector<float> temp = hf.mask;
  for (int z = radius; z < hf.resolutionZ - radius; ++z) {
    for (int x = radius; x < hf.resolutionX - radius; ++x) {
      float minVal = 1;
      for (int dz = -radius; dz <= radius; ++dz) {
        for (int dx = -radius; dx <= radius; ++dx) {
          minVal = std::min(minVal, hf.mask[hf.index(x + dx, z + dz)]);
        }
      }
      temp[hf.index(x, z)] = minVal;
    }
  }
  hf.mask = temp;
}

void HeightfieldMask::combine(Heightfield &dest, const Heightfield &src,
                              Operation op) {
  int size = std::min(dest.mask.size(), src.mask.size());
  for (int i = 0; i < size; ++i) {
    switch (op) {
    case Operation::Replace:
      dest.mask[i] = src.mask[i];
      break;
    case Operation::Add:
      dest.mask[i] = std::min(1.0f, dest.mask[i] + src.mask[i]);
      break;
    case Operation::Subtract:
      dest.mask[i] = std::max(0.0f, dest.mask[i] - src.mask[i]);
      break;
    case Operation::Multiply:
      dest.mask[i] *= src.mask[i];
      break;
    case Operation::Max:
      dest.mask[i] = std::max(dest.mask[i], src.mask[i]);
      break;
    case Operation::Min:
      dest.mask[i] = std::min(dest.mask[i], src.mask[i]);
      break;
    }
  }
}

// --- LayeredTerrain ---

LayeredTerrain::LayeredTerrain() {}

TerrainLayer *LayeredTerrain::addLayer(const std::string &name) {
  TerrainLayer layer;
  layer.name = name;
  layer.heightfield = Heightfield(baseResolutionX, baseResolutionZ, baseSize);
  layers.push_back(layer);
  return &layers.back();
}

void LayeredTerrain::removeLayer(const std::string &name) {
  layers.erase(
      std::remove_if(layers.begin(), layers.end(),
                     [&name](const TerrainLayer &l) { return l.name == name; }),
      layers.end());
}

TerrainLayer *LayeredTerrain::getLayer(const std::string &name) {
  for (auto &l : layers) {
    if (l.name == name)
      return &l;
  }
  return nullptr;
}

Heightfield LayeredTerrain::flatten() const {
  Heightfield result(baseResolutionX, baseResolutionZ, baseSize);

  for (const auto &layer : layers) {
    for (int i = 0;
         i < result.height.size() && i < layer.heightfield.height.size(); ++i) {
      if (layer.blendMode == "add") {
        result.height[i] += layer.heightfield.height[i] * layer.blendWeight;
      } else if (layer.blendMode == "max") {
        result.height[i] = std::max(
            result.height[i], layer.heightfield.height[i] * layer.blendWeight);
      } else if (layer.blendMode == "min") {
        result.height[i] = std::min(
            result.height[i], layer.heightfield.height[i] * layer.blendWeight);
      } else if (layer.blendMode == "multiply") {
        result.height[i] *= layer.heightfield.height[i] * layer.blendWeight;
      }
    }
  }

  return result;
}

Geometry LayeredTerrain::toMesh(int lodLevel) const {
  return flatten().toMesh(lodLevel);
}

// --- TerrainScatter ---

TerrainScatter::TerrainScatter() {}

std::vector<glm::mat4> TerrainScatter::scatter(const Heightfield &hf,
                                               int count) {
  std::vector<glm::mat4> instances;
  std::mt19937 rng(seed);
  std::uniform_real_distribution<float> distX(0, hf.sizeX);
  std::uniform_real_distribution<float> distZ(0, hf.sizeZ);
  std::uniform_real_distribution<float> distScale(1.0f - randomScale,
                                                  1.0f + randomScale);
  std::uniform_real_distribution<float> distRot(0, randomRotation);

  int attempts = 0;
  while (instances.size() < count && attempts < count * 10) {
    attempts++;

    float x = hf.origin.x + distX(rng);
    float z = hf.origin.z + distZ(rng);
    float y = hf.sample(x, z);
    glm::vec3 normal = hf.sampleNormal(x, z);
    float slope = std::acos(normal.y) * 180.0f / 3.14159f;

    if (slope < minSlope || slope > maxSlope)
      continue;
    if (y < minHeight || y > maxHeight)
      continue;

    glm::mat4 transform = glm::translate(glm::mat4(1.0f), glm::vec3(x, y, z));

    if (alignToNormal) {
      glm::vec3 up = glm::vec3(0, 1, 0);
      glm::vec3 axis = glm::cross(up, normal);
      if (glm::length(axis) > 0.001f) {
        float angle = std::acos(glm::dot(up, normal));
        transform *=
            glm::mat4_cast(glm::angleAxis(angle, glm::normalize(axis)));
      }
    }

    transform =
        glm::rotate(transform, glm::radians(distRot(rng)), glm::vec3(0, 1, 0));
    transform = glm::scale(transform, glm::vec3(distScale(rng)));

    instances.push_back(transform);
  }

  spdlog::info("TerrainScatter: created {} instances from {} attempts",
               instances.size(), attempts);
  return instances;
}

// --- TerrainSplatmap ---

TerrainSplatmap::TerrainSplatmap() {}

std::vector<std::vector<float>>
TerrainSplatmap::generate(const Heightfield &hf) {
  int size = hf.resolutionX * hf.resolutionZ;
  std::vector<std::vector<float>> splatmaps(rules.size(),
                                            std::vector<float>(size, 0.0f));

  for (int z = 0; z < hf.resolutionZ; ++z) {
    for (int x = 0; x < hf.resolutionX; ++x) {
      int idx = hf.index(x, z);
      float h = hf.height[idx];

      float wx = hf.origin.x + (float)x / (hf.resolutionX - 1) * hf.sizeX;
      float wz = hf.origin.z + (float)z / (hf.resolutionZ - 1) * hf.sizeZ;
      glm::vec3 normal = hf.sampleNormal(wx, wz);
      float slope = std::acos(normal.y) * 180.0f / 3.14159f;

      float totalWeight = 0;
      for (size_t r = 0; r < rules.size(); ++r) {
        const auto &rule = rules[r];

        if (h >= rule.minHeight && h <= rule.maxHeight &&
            slope >= rule.minSlope && slope <= rule.maxSlope) {

          float weight = 1.0f;
          if (rule.noiseFreq > 0) {
            float n =
                std::sin(wx * rule.noiseFreq) * std::cos(wz * rule.noiseFreq);
            weight *= 1.0f + n * rule.noiseAmp;
          }

          splatmaps[r][idx] = weight;
          totalWeight += weight;
        }
      }

      if (totalWeight > 0) {
        for (size_t r = 0; r < rules.size(); ++r) {
          splatmaps[r][idx] /= totalWeight;
        }
      }
    }
  }

  return splatmaps;
}

} // namespace kinetix
