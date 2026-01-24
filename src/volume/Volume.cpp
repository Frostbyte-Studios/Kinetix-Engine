#include "Volume.h"
#include <algorithm>
#include <cmath>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- SparseGrid ---

SparseGrid::SparseGrid(float voxelSize) : voxelSize(voxelSize) {}

int64_t SparseGrid::worldToKey(const glm::vec3 &pos) const {
  int x = static_cast<int>(std::floor((pos.x - origin.x) / voxelSize));
  int y = static_cast<int>(std::floor((pos.y - origin.y) / voxelSize));
  int z = static_cast<int>(std::floor((pos.z - origin.z) / voxelSize));

  // Pack into 64-bit key (21 bits per axis, signed)
  return (static_cast<int64_t>(x + 1048576) << 42) |
         (static_cast<int64_t>(y + 1048576) << 21) |
         static_cast<int64_t>(z + 1048576);
}

glm::vec3 SparseGrid::keyToWorld(int64_t key) const {
  int x = static_cast<int>((key >> 42) & 0x1FFFFF) - 1048576;
  int y = static_cast<int>((key >> 21) & 0x1FFFFF) - 1048576;
  int z = static_cast<int>(key & 0x1FFFFF) - 1048576;

  return origin + glm::vec3(x + 0.5f, y + 0.5f, z + 0.5f) * voxelSize;
}

void SparseGrid::set(const glm::vec3 &pos, float value) {
  int64_t key = worldToKey(pos);

  for (auto &v : m_voxels) {
    if (v.key == key) {
      v.value = value;
      return;
    }
  }

  m_voxels.push_back({key, value});
}

float SparseGrid::get(const glm::vec3 &pos) const {
  int64_t key = worldToKey(pos);

  for (const auto &v : m_voxels) {
    if (v.key == key)
      return v.value;
  }

  return 0.0f; // Background value
}

glm::vec3 SparseGrid::gradient(const glm::vec3 &pos) const {
  float h = voxelSize;
  return glm::vec3(
             get(pos + glm::vec3(h, 0, 0)) - get(pos - glm::vec3(h, 0, 0)),
             get(pos + glm::vec3(0, h, 0)) - get(pos - glm::vec3(0, h, 0)),
             get(pos + glm::vec3(0, 0, h)) - get(pos - glm::vec3(0, 0, h))) /
         (2.0f * h);
}

size_t SparseGrid::activeVoxelCount() const { return m_voxels.size(); }

void SparseGrid::fillSDF(const std::function<float(glm::vec3)> &sdfFunc,
                         const glm::vec3 &min, const glm::vec3 &max) {
  m_voxels.clear();

  for (float z = min.z; z < max.z; z += voxelSize) {
    for (float y = min.y; y < max.y; y += voxelSize) {
      for (float x = min.x; x < max.x; x += voxelSize) {
        glm::vec3 pos(x, y, z);
        float sd = sdfFunc(pos);
        if (std::abs(sd) < voxelSize * 3) {
          set(pos, sd);
        }
      }
    }
  }
}

void SparseGrid::unionWith(const SparseGrid &other) {
  for (const auto &v : other.m_voxels) {
    glm::vec3 pos = other.keyToWorld(v.key);
    float current = get(pos);
    set(pos, std::min(current, v.value));
  }
}

void SparseGrid::intersectWith(const SparseGrid &other) {
  for (auto &v : m_voxels) {
    glm::vec3 pos = keyToWorld(v.key);
    float otherVal = other.get(pos);
    v.value = std::max(v.value, otherVal);
  }
}

void SparseGrid::dilate(int iterations) {
  for (int iter = 0; iter < iterations; ++iter) {
    std::vector<Voxel> newVoxels;

    for (const auto &v : m_voxels) {
      if (v.value < 0) { // Inside
        glm::vec3 pos = keyToWorld(v.key);
        for (int dz = -1; dz <= 1; ++dz) {
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              glm::vec3 neighbor = pos + glm::vec3(dx, dy, dz) * voxelSize;
              newVoxels.push_back({worldToKey(neighbor), -voxelSize});
            }
          }
        }
      }
    }

    for (const auto &nv : newVoxels) {
      set(keyToWorld(nv.key), nv.value);
    }
  }
}

void SparseGrid::erode(int iterations) {
  for (int iter = 0; iter < iterations; ++iter) {
    std::vector<int64_t> toRemove;

    for (const auto &v : m_voxels) {
      if (v.value < 0) {
        glm::vec3 pos = keyToWorld(v.key);
        bool hasOutside = false;

        for (int d = 0; d < 6; ++d) {
          glm::vec3 offset(0);
          offset[d / 2] = (d % 2) ? voxelSize : -voxelSize;
          if (get(pos + offset) >= 0) {
            hasOutside = true;
            break;
          }
        }

        if (hasOutside) {
          toRemove.push_back(v.key);
        }
      }
    }

    m_voxels.erase(std::remove_if(m_voxels.begin(), m_voxels.end(),
                                  [&](const Voxel &v) {
                                    return std::find(toRemove.begin(),
                                                     toRemove.end(),
                                                     v.key) != toRemove.end();
                                  }),
                   m_voxels.end());
  }
}

// --- PyroSolver ---

PyroSolver::PyroSolver() {}

void PyroSolver::initialize() {
  m_nx = m_ny = m_nz = resolution;
  int size = m_nx * m_ny * m_nz;

  density.resize(size, 0.0f);
  temperature.resize(size, 0.0f);
  fuel.resize(size, 0.0f);
  velocityX.resize((m_nx + 1) * m_ny * m_nz, 0.0f);
  velocityY.resize(m_nx * (m_ny + 1) * m_nz, 0.0f);
  velocityZ.resize(m_nx * m_ny * (m_nz + 1), 0.0f);

  spdlog::info("PyroSolver initialized: {}^3 grid", resolution);
}

float PyroSolver::trilinearSample(const std::vector<float> &field, float x,
                                  float y, float z) const {
  int i = static_cast<int>(std::floor(x));
  int j = static_cast<int>(std::floor(y));
  int k = static_cast<int>(std::floor(z));

  float fx = x - i;
  float fy = y - j;
  float fz = z - k;

  i = std::clamp(i, 0, m_nx - 1);
  j = std::clamp(j, 0, m_ny - 1);
  k = std::clamp(k, 0, m_nz - 1);

  int i1 = std::min(i + 1, m_nx - 1);
  int j1 = std::min(j + 1, m_ny - 1);
  int k1 = std::min(k + 1, m_nz - 1);

  return (1 - fx) * (1 - fy) * (1 - fz) * field[index(i, j, k)] +
         fx * (1 - fy) * (1 - fz) * field[index(i1, j, k)] +
         (1 - fx) * fy * (1 - fz) * field[index(i, j1, k)] +
         fx * fy * (1 - fz) * field[index(i1, j1, k)] +
         (1 - fx) * (1 - fy) * fz * field[index(i, j, k1)] +
         fx * (1 - fy) * fz * field[index(i1, j, k1)] +
         (1 - fx) * fy * fz * field[index(i, j1, k1)] +
         fx * fy * fz * field[index(i1, j1, k1)];
}

void PyroSolver::advect(std::vector<float> &field, float dt) {
  std::vector<float> newField(field.size());

  for (int k = 0; k < m_nz; ++k) {
    for (int j = 0; j < m_ny; ++j) {
      for (int i = 0; i < m_nx; ++i) {
        float x = i + 0.5f;
        float y = j + 0.5f;
        float z = k + 0.5f;

        // Get velocity at cell center
        float vx =
            0.5f * (velocityX[i + j * (m_nx + 1) + k * (m_nx + 1) * m_ny] +
                    velocityX[i + 1 + j * (m_nx + 1) + k * (m_nx + 1) * m_ny]);
        float vy =
            0.5f * (velocityY[i + j * m_nx + k * m_nx * (m_ny + 1)] +
                    velocityY[i + (j + 1) * m_nx + k * m_nx * (m_ny + 1)]);
        float vz = 0.5f * (velocityZ[i + j * m_nx + k * m_nx * m_ny] +
                           velocityZ[i + j * m_nx + (k + 1) * m_nx * m_ny]);

        // Backtrace
        x -= vx * dt / cellSize;
        y -= vy * dt / cellSize;
        z -= vz * dt / cellSize;

        newField[index(i, j, k)] =
            trilinearSample(field, x - 0.5f, y - 0.5f, z - 0.5f);
      }
    }
  }

  field = newField;
}

void PyroSolver::diffuse(std::vector<float> &field, float diffusion, float dt) {
  float a = diffusion * dt / (cellSize * cellSize);

  std::vector<float> newField = field;

  for (int iter = 0; iter < 20; ++iter) {
    for (int k = 1; k < m_nz - 1; ++k) {
      for (int j = 1; j < m_ny - 1; ++j) {
        for (int i = 1; i < m_nx - 1; ++i) {
          float neighbors =
              newField[index(i - 1, j, k)] + newField[index(i + 1, j, k)] +
              newField[index(i, j - 1, k)] + newField[index(i, j + 1, k)] +
              newField[index(i, j, k - 1)] + newField[index(i, j, k + 1)];
          newField[index(i, j, k)] =
              (field[index(i, j, k)] + a * neighbors) / (1 + 6 * a);
        }
      }
    }
  }

  field = newField;
}

void PyroSolver::addBuoyancy(float dt) {
  for (int k = 0; k < m_nz; ++k) {
    for (int j = 0; j < m_ny; ++j) {
      for (int i = 0; i < m_nx; ++i) {
        float temp = temperature[index(i, j, k)];
        if (temp > 0) {
          // Add upward velocity based on temperature
          if (j > 0 && j < m_ny) {
            velocityY[i + j * m_nx + k * m_nx * (m_ny + 1)] +=
                buoyancy * temp * dt;
          }
        }
      }
    }
  }
}

void PyroSolver::addVorticity(float dt) {
  // Compute curl and apply vorticity confinement
  // Simplified implementation
}

void PyroSolver::project() {
  // Pressure projection to make velocity divergence-free
  // Similar to FLIP solver implementation
  std::vector<float> divergence(m_nx * m_ny * m_nz, 0.0f);
  std::vector<float> pressure(m_nx * m_ny * m_nz, 0.0f);

  // Compute divergence
  for (int k = 0; k < m_nz; ++k) {
    for (int j = 0; j < m_ny; ++j) {
      for (int i = 0; i < m_nx; ++i) {
        float dx = velocityX[i + 1 + j * (m_nx + 1) + k * (m_nx + 1) * m_ny] -
                   velocityX[i + j * (m_nx + 1) + k * (m_nx + 1) * m_ny];
        float dy = velocityY[i + (j + 1) * m_nx + k * m_nx * (m_ny + 1)] -
                   velocityY[i + j * m_nx + k * m_nx * (m_ny + 1)];
        float dz = velocityZ[i + j * m_nx + (k + 1) * m_nx * m_ny] -
                   velocityZ[i + j * m_nx + k * m_nx * m_ny];
        divergence[index(i, j, k)] = (dx + dy + dz) / cellSize;
      }
    }
  }

  // Jacobi iteration for pressure
  for (int iter = 0; iter < 50; ++iter) {
    for (int k = 1; k < m_nz - 1; ++k) {
      for (int j = 1; j < m_ny - 1; ++j) {
        for (int i = 1; i < m_nx - 1; ++i) {
          float neighbors =
              pressure[index(i - 1, j, k)] + pressure[index(i + 1, j, k)] +
              pressure[index(i, j - 1, k)] + pressure[index(i, j + 1, k)] +
              pressure[index(i, j, k - 1)] + pressure[index(i, j, k + 1)];
          pressure[index(i, j, k)] =
              (neighbors - divergence[index(i, j, k)] * cellSize * cellSize) /
              6.0f;
        }
      }
    }
  }

  // Subtract pressure gradient
  for (int k = 0; k < m_nz; ++k) {
    for (int j = 0; j < m_ny; ++j) {
      for (int i = 1; i < m_nx; ++i) {
        velocityX[i + j * (m_nx + 1) + k * (m_nx + 1) * m_ny] -=
            (pressure[index(i, j, k)] - pressure[index(i - 1, j, k)]) /
            cellSize;
      }
    }
  }

  for (int k = 0; k < m_nz; ++k) {
    for (int j = 1; j < m_ny; ++j) {
      for (int i = 0; i < m_nx; ++i) {
        velocityY[i + j * m_nx + k * m_nx * (m_ny + 1)] -=
            (pressure[index(i, j, k)] - pressure[index(i, j - 1, k)]) /
            cellSize;
      }
    }
  }

  for (int k = 1; k < m_nz; ++k) {
    for (int j = 0; j < m_ny; ++j) {
      for (int i = 0; i < m_nx; ++i) {
        velocityZ[i + j * m_nx + k * m_nx * m_ny] -=
            (pressure[index(i, j, k)] - pressure[index(i, j, k - 1)]) /
            cellSize;
      }
    }
  }
}

void PyroSolver::dissipate(std::vector<float> &field, float rate) {
  for (auto &v : field) {
    v *= rate;
  }
}

void PyroSolver::cool(float dt) {
  for (auto &t : temperature) {
    t = std::max(0.0f, t - cooling * dt);
  }
}

void PyroSolver::step(float dt) {
  addBuoyancy(dt);
  addVorticity(dt);
  project();

  advect(density, dt);
  advect(temperature, dt);

  if (densityDiffusion > 0)
    diffuse(density, densityDiffusion, dt);
  if (temperatureDiffusion > 0)
    diffuse(temperature, temperatureDiffusion, dt);

  dissipate(density, densityDissipation);
  dissipate(temperature, temperatureDissipation);
  cool(dt);
}

void PyroSolver::addSource(const glm::vec3 &pos, float densityAmount,
                           float temperatureAmount, float radius) {
  glm::vec3 local = (pos - origin) / cellSize;
  int ci = static_cast<int>(local.x);
  int cj = static_cast<int>(local.y);
  int ck = static_cast<int>(local.z);

  int range = static_cast<int>(std::ceil(radius / cellSize));

  for (int k = ck - range; k <= ck + range; ++k) {
    for (int j = cj - range; j <= cj + range; ++j) {
      for (int i = ci - range; i <= ci + range; ++i) {
        if (i < 0 || i >= m_nx || j < 0 || j >= m_ny || k < 0 || k >= m_nz)
          continue;

        glm::vec3 cellPos =
            origin + glm::vec3(i + 0.5f, j + 0.5f, k + 0.5f) * cellSize;
        float dist = glm::distance(cellPos, pos);

        if (dist < radius) {
          float falloff = 1.0f - dist / radius;
          density[index(i, j, k)] += densityAmount * falloff;
          temperature[index(i, j, k)] += temperatureAmount * falloff;
        }
      }
    }
  }
}

float PyroSolver::sampleDensity(const glm::vec3 &pos) const {
  glm::vec3 local = (pos - origin) / cellSize - glm::vec3(0.5f);
  return trilinearSample(density, local.x, local.y, local.z);
}

float PyroSolver::sampleTemperature(const glm::vec3 &pos) const {
  glm::vec3 local = (pos - origin) / cellSize - glm::vec3(0.5f);
  return trilinearSample(temperature, local.x, local.y, local.z);
}

// --- VolumeRenderer ---

VolumeRenderer::VolumeRenderer() {}

glm::vec4 VolumeRenderer::raymarch(const PyroSolver &pyro,
                                   const glm::vec3 &rayOrigin,
                                   const glm::vec3 &rayDir) {
  glm::vec3 color(0);
  float transmittance = 1.0f;

  // Find entry/exit points for volume bounding box
  glm::vec3 boxMin = pyro.origin;
  glm::vec3 boxMax = pyro.origin + glm::vec3(pyro.resolution * pyro.cellSize);

  float tMin = 0.0f, tMax = 100.0f;

  for (int i = 0; i < 3; ++i) {
    float invD = 1.0f / rayDir[i];
    float t0 = (boxMin[i] - rayOrigin[i]) * invD;
    float t1 = (boxMax[i] - rayOrigin[i]) * invD;
    if (invD < 0)
      std::swap(t0, t1);
    tMin = std::max(tMin, t0);
    tMax = std::min(tMax, t1);
  }

  if (tMin >= tMax)
    return glm::vec4(0, 0, 0, 0);

  // Raymarch
  float t = tMin;
  for (int step = 0; step < maxSteps && t < tMax && transmittance > 0.01f;
       ++step) {
    glm::vec3 pos = rayOrigin + rayDir * t;

    float d = pyro.sampleDensity(pos) * densityMultiplier;
    float temp = pyro.sampleTemperature(pos);

    if (d > 0.001f) {
      // Beer-Lambert absorption
      float absorption = d * stepSize;

      // Add emission from temperature
      glm::vec3 emissionColor =
          glm::mix(absorptionColor, scatterColor, std::min(1.0f, temp / 10.0f));

      color += transmittance * absorption * emissionColor;
      transmittance *= std::exp(-absorption);
    }

    t += stepSize;
  }

  return glm::vec4(color, 1.0f - transmittance);
}

std::vector<glm::vec4> VolumeRenderer::render(const PyroSolver &pyro,
                                              const glm::mat4 &view,
                                              const glm::mat4 &projection,
                                              int width, int height) {
  std::vector<glm::vec4> image(width * height, glm::vec4(0));

  glm::mat4 invView = glm::inverse(view);
  glm::mat4 invProj = glm::inverse(projection);
  glm::vec3 camPos = glm::vec3(invView[3]);

  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      // NDC coordinates
      float u = (2.0f * x / width - 1.0f);
      float v = (2.0f * y / height - 1.0f);

      // Ray direction
      glm::vec4 clipDir = glm::vec4(u, v, 1.0f, 1.0f);
      glm::vec4 viewDir = invProj * clipDir;
      viewDir.z = -1.0f;
      viewDir.w = 0.0f;
      glm::vec3 worldDir = glm::normalize(glm::vec3(invView * viewDir));

      image[y * width + x] = raymarch(pyro, camPos, worldDir);
    }
  }

  return image;
}

} // namespace kinetix
