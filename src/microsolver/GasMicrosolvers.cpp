#include "GasMicrosolvers.h"
#include <algorithm>
#include <cmath>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- GasMicrosolver Base ---

GasMicrosolver::GasMicrosolver(const std::string &name) : name(name) {}

float GasMicrosolver::trilinear(const std::vector<float> &field, float x,
                                float y, float z, int nx, int ny,
                                int nz) const {
  int i = static_cast<int>(std::floor(x));
  int j = static_cast<int>(std::floor(y));
  int k = static_cast<int>(std::floor(z));

  float fx = x - i;
  float fy = y - j;
  float fz = z - k;

  i = std::clamp(i, 0, nx - 1);
  j = std::clamp(j, 0, ny - 1);
  k = std::clamp(k, 0, nz - 1);

  int i1 = std::min(i + 1, nx - 1);
  int j1 = std::min(j + 1, ny - 1);
  int k1 = std::min(k + 1, nz - 1);

  float c000 = field[index(i, j, k, nx, ny)];
  float c100 = field[index(i1, j, k, nx, ny)];
  float c010 = field[index(i, j1, k, nx, ny)];
  float c110 = field[index(i1, j1, k, nx, ny)];
  float c001 = field[index(i, j, k1, nx, ny)];
  float c101 = field[index(i1, j, k1, nx, ny)];
  float c011 = field[index(i, j1, k1, nx, ny)];
  float c111 = field[index(i1, j1, k1, nx, ny)];

  float c00 = c000 + (c100 - c000) * fx;
  float c10 = c010 + (c110 - c010) * fx;
  float c01 = c001 + (c101 - c001) * fx;
  float c11 = c011 + (c111 - c011) * fx;

  float c0 = c00 + (c10 - c00) * fy;
  float c1 = c01 + (c11 - c01) * fy;

  return c0 + (c1 - c0) * fz;
}

// --- GasAdvect ---

GasAdvect::GasAdvect() : GasMicrosolver("Advect") {}

void GasAdvect::advectField(std::vector<float> &field,
                            const std::vector<float> &velX,
                            const std::vector<float> &velY,
                            const std::vector<float> &velZ, float dt, int nx,
                            int ny, int nz, float cellSize) {
  std::vector<float> newField(field.size());
  float scale = dt / cellSize;

  for (int k = 0; k < nz; ++k) {
    for (int j = 0; j < ny; ++j) {
      for (int i = 0; i < nx; ++i) {
        float x = i + 0.5f;
        float y = j + 0.5f;
        float z = k + 0.5f;

        float vx = 0.5f * (velX[index(i, j, k, nx + 1, ny)] +
                           velX[index(i + 1, j, k, nx + 1, ny)]);
        float vy = 0.5f * (velY[index(i, j, k, nx, ny + 1)] +
                           velY[index(i, j + 1, k, nx, ny + 1)]);
        float vz = 0.5f * (velZ[index(i, j, k, nx, ny)] +
                           velZ[index(i, j, k + 1, nx, ny)]);

        float srcX = x - vx * scale;
        float srcY = y - vy * scale;
        float srcZ = z - vz * scale;

        if (method == Method::MacCormack) {
          float phi_n = trilinear(field, srcX - 0.5f, srcY - 0.5f, srcZ - 0.5f,
                                  nx, ny, nz);
          float fwdX = x + vx * scale;
          float fwdY = y + vy * scale;
          float fwdZ = z + vz * scale;
          float phi_hat = trilinear(field, fwdX - 0.5f, fwdY - 0.5f,
                                    fwdZ - 0.5f, nx, ny, nz);
          float phi_orig = field[index(i, j, k, nx, ny)];
          newField[index(i, j, k, nx, ny)] =
              phi_n + 0.5f * (phi_orig - phi_hat);
        } else {
          newField[index(i, j, k, nx, ny)] = trilinear(
              field, srcX - 0.5f, srcY - 0.5f, srcZ - 0.5f, nx, ny, nz);
        }
      }
    }
  }

  field = newField;
}

void GasAdvect::solve(float dt, std::vector<float> &density,
                      std::vector<float> &temperature, std::vector<float> &velX,
                      std::vector<float> &velY, std::vector<float> &velZ,
                      int nx, int ny, int nz, float cellSize) {
  if (!enabled)
    return;

  if (advectDensity)
    advectField(density, velX, velY, velZ, dt, nx, ny, nz, cellSize);
  if (advectTemperature)
    advectField(temperature, velX, velY, velZ, dt, nx, ny, nz, cellSize);
}

// --- GasPressure ---

GasPressure::GasPressure() : GasMicrosolver("Pressure") {}

void GasPressure::solve(float dt, std::vector<float> &density,
                        std::vector<float> &temperature,
                        std::vector<float> &velX, std::vector<float> &velY,
                        std::vector<float> &velZ, int nx, int ny, int nz,
                        float cellSize) {
  if (!enabled)
    return;

  int size = nx * ny * nz;
  m_pressure.resize(size, 0.0f);
  m_divergence.resize(size);

  for (int k = 0; k < nz; ++k) {
    for (int j = 0; j < ny; ++j) {
      for (int i = 0; i < nx; ++i) {
        int idx = index(i, j, k, nx, ny);
        float dx = velX[index(i + 1, j, k, nx + 1, ny)] -
                   velX[index(i, j, k, nx + 1, ny)];
        float dy = velY[index(i, j + 1, k, nx, ny + 1)] -
                   velY[index(i, j, k, nx, ny + 1)];
        float dz =
            velZ[index(i, j, k + 1, nx, ny)] - velZ[index(i, j, k, nx, ny)];
        m_divergence[idx] = (dx + dy + dz) / cellSize;
      }
    }
  }

  std::fill(m_pressure.begin(), m_pressure.end(), 0.0f);

  for (int iter = 0; iter < iterations; ++iter) {
    for (int k = 1; k < nz - 1; ++k) {
      for (int j = 1; j < ny - 1; ++j) {
        for (int i = 1; i < nx - 1; ++i) {
          int idx = index(i, j, k, nx, ny);
          float neighbors = m_pressure[index(i - 1, j, k, nx, ny)] +
                            m_pressure[index(i + 1, j, k, nx, ny)] +
                            m_pressure[index(i, j - 1, k, nx, ny)] +
                            m_pressure[index(i, j + 1, k, nx, ny)] +
                            m_pressure[index(i, j, k - 1, nx, ny)] +
                            m_pressure[index(i, j, k + 1, nx, ny)];
          float newP =
              (neighbors - m_divergence[idx] * cellSize * cellSize) / 6.0f;
          m_pressure[idx] =
              m_pressure[idx] + overRelaxation * (newP - m_pressure[idx]);
        }
      }
    }
  }

  for (int k = 0; k < nz; ++k) {
    for (int j = 0; j < ny; ++j) {
      for (int i = 1; i < nx; ++i) {
        velX[index(i, j, k, nx + 1, ny)] -=
            (m_pressure[index(i, j, k, nx, ny)] -
             m_pressure[index(i - 1, j, k, nx, ny)]) /
            cellSize;
      }
    }
  }

  for (int k = 0; k < nz; ++k) {
    for (int j = 1; j < ny; ++j) {
      for (int i = 0; i < nx; ++i) {
        velY[index(i, j, k, nx, ny + 1)] -=
            (m_pressure[index(i, j, k, nx, ny)] -
             m_pressure[index(i, j - 1, k, nx, ny)]) /
            cellSize;
      }
    }
  }

  for (int k = 1; k < nz; ++k) {
    for (int j = 0; j < ny; ++j) {
      for (int i = 0; i < nx; ++i) {
        velZ[index(i, j, k, nx, ny)] -=
            (m_pressure[index(i, j, k, nx, ny)] -
             m_pressure[index(i, j, k - 1, nx, ny)]) /
            cellSize;
      }
    }
  }
}

// --- GasBuoyancy ---

GasBuoyancy::GasBuoyancy() : GasMicrosolver("Buoyancy") {}

void GasBuoyancy::solve(float dt, std::vector<float> &density,
                        std::vector<float> &temperature,
                        std::vector<float> &velX, std::vector<float> &velY,
                        std::vector<float> &velZ, int nx, int ny, int nz,
                        float cellSize) {
  if (!enabled)
    return;

  for (int k = 0; k < nz; ++k) {
    for (int j = 0; j < ny; ++j) {
      for (int i = 0; i < nx; ++i) {
        int idx = index(i, j, k, nx, ny);
        float tempDiff = temperature[idx] - ambientTemperature;

        if (tempDiff > 0) {
          glm::vec3 force =
              buoyancyDirection * buoyancyStrength * tempDiff * dt;

          if (i > 0)
            velX[index(i, j, k, nx + 1, ny)] += force.x;
          if (j > 0)
            velY[index(i, j, k, nx, ny + 1)] += force.y;
          if (k > 0)
            velZ[index(i, j, k, nx, ny)] += force.z;
        }
      }
    }
  }
}

// --- GasVorticity ---

GasVorticity::GasVorticity() : GasMicrosolver("Vorticity") {}

void GasVorticity::solve(float dt, std::vector<float> &density,
                         std::vector<float> &temperature,
                         std::vector<float> &velX, std::vector<float> &velY,
                         std::vector<float> &velZ, int nx, int ny, int nz,
                         float cellSize) {
  if (!enabled)
    return;

  int size = nx * ny * nz;
  m_curl.resize(size);
  m_curlMag.resize(size);

  for (int k = 1; k < nz - 1; ++k) {
    for (int j = 1; j < ny - 1; ++j) {
      for (int i = 1; i < nx - 1; ++i) {
        int idx = index(i, j, k, nx, ny);

        float dwdy = (velZ[index(i, j + 1, k, nx, ny)] -
                      velZ[index(i, j - 1, k, nx, ny)]) /
                     (2 * cellSize);
        float dvdz = (velY[index(i, j, k + 1, nx, ny + 1)] -
                      velY[index(i, j, k - 1, nx, ny + 1)]) /
                     (2 * cellSize);
        float dudz = (velX[index(i, j, k + 1, nx + 1, ny)] -
                      velX[index(i, j, k - 1, nx + 1, ny)]) /
                     (2 * cellSize);
        float dwdx = (velZ[index(i + 1, j, k, nx, ny)] -
                      velZ[index(i - 1, j, k, nx, ny)]) /
                     (2 * cellSize);
        float dvdx = (velY[index(i + 1, j, k, nx, ny + 1)] -
                      velY[index(i - 1, j, k, nx, ny + 1)]) /
                     (2 * cellSize);
        float dudy = (velX[index(i, j + 1, k, nx + 1, ny)] -
                      velX[index(i, j - 1, k, nx + 1, ny)]) /
                     (2 * cellSize);

        m_curl[idx] = glm::vec3(dwdy - dvdz, dudz - dwdx, dvdx - dudy);
        m_curlMag[idx] = glm::length(m_curl[idx]);
      }
    }
  }

  for (int k = 1; k < nz - 1; ++k) {
    for (int j = 1; j < ny - 1; ++j) {
      for (int i = 1; i < nx - 1; ++i) {
        int idx = index(i, j, k, nx, ny);

        glm::vec3 gradMag((m_curlMag[index(i + 1, j, k, nx, ny)] -
                           m_curlMag[index(i - 1, j, k, nx, ny)]) /
                              (2 * cellSize),
                          (m_curlMag[index(i, j + 1, k, nx, ny)] -
                           m_curlMag[index(i, j - 1, k, nx, ny)]) /
                              (2 * cellSize),
                          (m_curlMag[index(i, j, k + 1, nx, ny)] -
                           m_curlMag[index(i, j, k - 1, nx, ny)]) /
                              (2 * cellSize));

        float len = glm::length(gradMag);
        if (len > 1e-6f) {
          glm::vec3 N = gradMag / len;
          glm::vec3 force = glm::cross(N, m_curl[idx]) * strength * cellSize;

          velX[index(i, j, k, nx + 1, ny)] += force.x * dt;
          velY[index(i, j, k, nx, ny + 1)] += force.y * dt;
          velZ[index(i, j, k, nx, ny)] += force.z * dt;
        }
      }
    }
  }
}

// --- GasDissipation ---

GasDissipation::GasDissipation() : GasMicrosolver("Dissipation") {}

void GasDissipation::solve(float dt, std::vector<float> &density,
                           std::vector<float> &temperature,
                           std::vector<float> &velX, std::vector<float> &velY,
                           std::vector<float> &velZ, int nx, int ny, int nz,
                           float cellSize) {
  if (!enabled)
    return;

  for (auto &d : density)
    d *= densityDissipation;
  for (auto &t : temperature)
    t *= temperatureDissipation;
  for (auto &v : velX)
    v *= velocityDissipation;
  for (auto &v : velY)
    v *= velocityDissipation;
  for (auto &v : velZ)
    v *= velocityDissipation;
}

// --- GasDiffusion ---

GasDiffusion::GasDiffusion() : GasMicrosolver("Diffusion") {}

void GasDiffusion::diffuseField(std::vector<float> &field, float diffusion,
                                float dt, int nx, int ny, int nz,
                                float cellSize) {
  if (diffusion <= 0)
    return;

  float a = diffusion * dt / (cellSize * cellSize);
  std::vector<float> newField = field;

  for (int iter = 0; iter < iterations; ++iter) {
    for (int k = 1; k < nz - 1; ++k) {
      for (int j = 1; j < ny - 1; ++j) {
        for (int i = 1; i < nx - 1; ++i) {
          int idx = index(i, j, k, nx, ny);
          float neighbors = newField[index(i - 1, j, k, nx, ny)] +
                            newField[index(i + 1, j, k, nx, ny)] +
                            newField[index(i, j - 1, k, nx, ny)] +
                            newField[index(i, j + 1, k, nx, ny)] +
                            newField[index(i, j, k - 1, nx, ny)] +
                            newField[index(i, j, k + 1, nx, ny)];
          newField[idx] = (field[idx] + a * neighbors) / (1 + 6 * a);
        }
      }
    }
  }

  field = newField;
}

void GasDiffusion::solve(float dt, std::vector<float> &density,
                         std::vector<float> &temperature,
                         std::vector<float> &velX, std::vector<float> &velY,
                         std::vector<float> &velZ, int nx, int ny, int nz,
                         float cellSize) {
  if (!enabled)
    return;

  diffuseField(density, densityDiffusion, dt, nx, ny, nz, cellSize);
  diffuseField(temperature, temperatureDiffusion, dt, nx, ny, nz, cellSize);
}

// --- GasForce ---

GasForce::GasForce() : GasMicrosolver("Force") {}

void GasForce::solve(float dt, std::vector<float> &density,
                     std::vector<float> &temperature, std::vector<float> &velX,
                     std::vector<float> &velY, std::vector<float> &velZ, int nx,
                     int ny, int nz, float cellSize) {
  if (!enabled)
    return;

  for (int k = 0; k < nz; ++k) {
    for (int j = 0; j < ny; ++j) {
      for (int i = 0; i < nx; ++i) {
        int idx = index(i, j, k, nx, ny);
        glm::vec3 pos((i + 0.5f) * cellSize, (j + 0.5f) * cellSize,
                      (k + 0.5f) * cellSize);

        glm::vec3 force = constantForce;
        if (forceFunction) {
          force += forceFunction(pos, density[idx], temperature[idx]);
        }

        velX[index(i, j, k, nx + 1, ny)] += force.x * dt;
        velY[index(i, j, k, nx, ny + 1)] += force.y * dt;
        velZ[index(i, j, k, nx, ny)] += force.z * dt;
      }
    }
  }
}

// --- GasTurbulence ---

GasTurbulence::GasTurbulence() : GasMicrosolver("Turbulence") {}

float GasTurbulence::noise3D(float x, float y, float z) const {
  auto hash = [](int n) -> float {
    return std::fmod(std::sin(static_cast<float>(n) * 12.9898f) * 43758.5453f,
                     1.0f);
  };

  int ix = static_cast<int>(std::floor(x));
  int iy = static_cast<int>(std::floor(y));
  int iz = static_cast<int>(std::floor(z));

  float fx = x - ix;
  float fy = y - iy;
  float fz = z - iz;

  fx = fx * fx * (3.0f - 2.0f * fx);
  fy = fy * fy * (3.0f - 2.0f * fy);
  fz = fz * fz * (3.0f - 2.0f * fz);

  int n = ix + iy * 57 + iz * 113;
  float a = hash(n);
  float b = hash(n + 1);
  float c = hash(n + 57);
  float d = hash(n + 58);
  float e = hash(n + 113);
  float f = hash(n + 114);
  float g = hash(n + 170);
  float h = hash(n + 171);

  float ab = a + (b - a) * fx;
  float cd = c + (d - c) * fx;
  float ef = e + (f - e) * fx;
  float gh = g + (h - g) * fx;

  float abcd = ab + (cd - ab) * fy;
  float efgh = ef + (gh - ef) * fy;

  return abcd + (efgh - abcd) * fz;
}

glm::vec3 GasTurbulence::curlNoise(glm::vec3 pos) const {
  float eps = 0.01f;

  float dndx = (noise3D(pos.x + eps, pos.y, pos.z) -
                noise3D(pos.x - eps, pos.y, pos.z)) /
               (2 * eps);
  float dndy = (noise3D(pos.x, pos.y + eps, pos.z) -
                noise3D(pos.x, pos.y - eps, pos.z)) /
               (2 * eps);
  float dndz = (noise3D(pos.x, pos.y, pos.z + eps) -
                noise3D(pos.x, pos.y, pos.z - eps)) /
               (2 * eps);

  float dndx2 = (noise3D(pos.x + eps + 100, pos.y, pos.z) -
                 noise3D(pos.x - eps + 100, pos.y, pos.z)) /
                (2 * eps);
  float dndy2 = (noise3D(pos.x + 100, pos.y + eps, pos.z) -
                 noise3D(pos.x + 100, pos.y - eps, pos.z)) /
                (2 * eps);
  float dndz2 = (noise3D(pos.x + 100, pos.y, pos.z + eps) -
                 noise3D(pos.x + 100, pos.y, pos.z - eps)) /
                (2 * eps);

  return glm::vec3(dndy2 - dndz, dndz2 - dndx, dndx2 - dndy);
}

void GasTurbulence::solve(float dt, std::vector<float> &density,
                          std::vector<float> &temperature,
                          std::vector<float> &velX, std::vector<float> &velY,
                          std::vector<float> &velZ, int nx, int ny, int nz,
                          float cellSize) {
  if (!enabled)
    return;

  time += dt * timeScale;

  for (int k = 0; k < nz; ++k) {
    for (int j = 0; j < ny; ++j) {
      for (int i = 0; i < nx; ++i) {
        int idx = index(i, j, k, nx, ny);

        if (density[idx] < 0.01f)
          continue;

        glm::vec3 pos((i + 0.5f) * frequency, (j + 0.5f) * frequency,
                      (k + 0.5f) * frequency + time);

        glm::vec3 turbForce(0);
        float amp = strength;
        float freq = 1.0f;

        for (int o = 0; o < octaves; ++o) {
          turbForce += curlNoise(pos * freq) * amp;
          amp *= persistence;
          freq *= lacunarity;
        }

        velX[index(i, j, k, nx + 1, ny)] += turbForce.x * density[idx] * dt;
        velY[index(i, j, k, nx, ny + 1)] += turbForce.y * density[idx] * dt;
        velZ[index(i, j, k, nx, ny)] += turbForce.z * density[idx] * dt;
      }
    }
  }
}

// --- GasCombustion ---

GasCombustion::GasCombustion() : GasMicrosolver("Combustion") {}

void GasCombustion::solve(float dt, std::vector<float> &density,
                          std::vector<float> &temperature,
                          std::vector<float> &velX, std::vector<float> &velY,
                          std::vector<float> &velZ, int nx, int ny, int nz,
                          float cellSize) {
  if (!enabled || !fuel)
    return;

  for (int k = 0; k < nz; ++k) {
    for (int j = 0; j < ny; ++j) {
      for (int i = 0; i < nx; ++i) {
        int idx = index(i, j, k, nx, ny);

        if (temperature[idx] >= ignitionTemperature && (*fuel)[idx] > 0) {
          float burned = std::min((*fuel)[idx], burnRate * dt);

          (*fuel)[idx] -= burned;
          temperature[idx] += burned * heatOutput;
          density[idx] += burned * smokeOutput;
        }
      }
    }
  }
}

// --- ModularPyroSolver ---

ModularPyroSolver::ModularPyroSolver() {}

void ModularPyroSolver::initialize() {
  int size = nx * ny * nz;
  density.resize(size, 0.0f);
  temperature.resize(size, 0.0f);
  fuel.resize(size, 0.0f);
  velX.resize((nx + 1) * ny * nz, 0.0f);
  velY.resize(nx * (ny + 1) * nz, 0.0f);
  velZ.resize(nx * ny * (nz + 1), 0.0f);

  spdlog::info("ModularPyroSolver initialized: {}x{}x{} grid, {} microsolvers",
               nx, ny, nz, microsolvers.size());
}

void ModularPyroSolver::step(float dt) {
  for (auto &ms : microsolvers) {
    if (ms->enabled) {
      ms->solve(dt, density, temperature, velX, velY, velZ, nx, ny, nz,
                cellSize);
    }
  }
}

void ModularPyroSolver::addSource(const glm::vec3 &pos, float radius,
                                  float densityAmount, float tempAmount,
                                  float fuelAmount) {
  glm::vec3 local = (pos - origin) / cellSize;
  int ci = static_cast<int>(local.x);
  int cj = static_cast<int>(local.y);
  int ck = static_cast<int>(local.z);
  int range = static_cast<int>(std::ceil(radius / cellSize));

  for (int k = ck - range; k <= ck + range; ++k) {
    for (int j = cj - range; j <= cj + range; ++j) {
      for (int i = ci - range; i <= ci + range; ++i) {
        if (i < 0 || i >= nx || j < 0 || j >= ny || k < 0 || k >= nz)
          continue;

        glm::vec3 cellPos =
            origin + glm::vec3(i + 0.5f, j + 0.5f, k + 0.5f) * cellSize;
        float dist = glm::distance(cellPos, pos);

        if (dist < radius) {
          float falloff = 1.0f - dist / radius;
          int idx = i + nx * (j + ny * k);
          density[idx] += densityAmount * falloff;
          temperature[idx] += tempAmount * falloff;
          fuel[idx] += fuelAmount * falloff;
        }
      }
    }
  }
}

void ModularPyroSolver::removeMicrosolver(const std::string &name) {
  microsolvers.erase(
      std::remove_if(microsolvers.begin(), microsolvers.end(),
                     [&name](const std::unique_ptr<GasMicrosolver> &ms) {
                       return ms->name == name;
                     }),
      microsolvers.end());
}

GasMicrosolver *ModularPyroSolver::getMicrosolver(const std::string &name) {
  for (auto &ms : microsolvers) {
    if (ms->name == name)
      return ms.get();
  }
  return nullptr;
}

void ModularPyroSolver::setupDefaultPyro() {
  microsolvers.clear();

  auto *combustion = addMicrosolver<GasCombustion>();
  combustion->fuel = &fuel;

  addMicrosolver<GasBuoyancy>();
  addMicrosolver<GasVorticity>();
  addMicrosolver<GasTurbulence>();
  addMicrosolver<GasPressure>();
  addMicrosolver<GasAdvect>();
  addMicrosolver<GasDissipation>();
  addMicrosolver<GasDiffusion>();

  spdlog::info("Setup default Pyro: {} microsolvers", microsolvers.size());
}

void ModularPyroSolver::setupDefaultSmoke() {
  microsolvers.clear();

  auto *buoyancy = addMicrosolver<GasBuoyancy>();
  buoyancy->buoyancyStrength = 1.0f;

  addMicrosolver<GasVorticity>();
  addMicrosolver<GasPressure>();
  addMicrosolver<GasAdvect>();

  auto *dissipation = addMicrosolver<GasDissipation>();
  dissipation->densityDissipation = 0.995f;

  spdlog::info("Setup default Smoke: {} microsolvers", microsolvers.size());
}

void ModularPyroSolver::setupDefaultExplosion() {
  microsolvers.clear();

  auto *combustion = addMicrosolver<GasCombustion>();
  combustion->fuel = &fuel;
  combustion->burnRate = 2.0f;
  combustion->heatOutput = 5.0f;

  auto *buoyancy = addMicrosolver<GasBuoyancy>();
  buoyancy->buoyancyStrength = 5.0f;

  auto *vorticity = addMicrosolver<GasVorticity>();
  vorticity->strength = 1.0f;

  auto *turbulence = addMicrosolver<GasTurbulence>();
  turbulence->strength = 2.0f;

  auto *force = addMicrosolver<GasForce>();
  force->forceFunction = [](glm::vec3 pos, float d, float t) -> glm::vec3 {
    return glm::normalize(pos) * t * 10.0f;
  };

  addMicrosolver<GasPressure>();
  addMicrosolver<GasAdvect>();
  addMicrosolver<GasDissipation>();

  spdlog::info("Setup default Explosion: {} microsolvers", microsolvers.size());
}

} // namespace kinetix
