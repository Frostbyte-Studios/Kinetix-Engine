#include "Ocean.h"
#include "../terrain/Heightfield.h"
#include <algorithm>
#include <cmath>
#include <spdlog/spdlog.h>

namespace kinetix {

const float PI = 3.14159265358979f;

// --- OceanSpectrum ---

std::complex<float> OceanSpectrum::sample(float kx, float kz) const {
  float k = std::sqrt(kx * kx + kz * kz);
  if (k < 0.0001f)
    return {0, 0};

  float spectrum = 0;
  switch (type) {
  case SpectrumType::Phillips:
    spectrum = phillips(kx, kz);
    break;
  case SpectrumType::JONSWAP:
  case SpectrumType::TMA:
  case SpectrumType::PiersonMoskowitz: {
    float omega = dispersionRelation(k);
    spectrum = jonswap(omega) / (2.0f * omega / gravity);
    break;
  }
  }

  return std::complex<float>(std::sqrt(spectrum * 0.5f), 0);
}

float OceanSpectrum::dispersionRelation(float k) const {
  return std::sqrt(gravity * k * std::tanh(k * depth));
}

float OceanSpectrum::phillips(float kx, float kz) const {
  float k = std::sqrt(kx * kx + kz * kz);
  if (k < 0.0001f)
    return 0;

  float k2 = k * k;
  float k4 = k2 * k2;
  float L = windSpeed * windSpeed / gravity;
  float L2 = L * L;

  glm::vec2 kDir = glm::normalize(glm::vec2(kx, kz));
  float kDotW = glm::dot(kDir, glm::normalize(windDirection));
  float kDotW2 = kDotW * kDotW;

  float damping = std::exp(-k2 * dampingFactor * dampingFactor);

  return phillipsConstant * std::exp(-1.0f / (k2 * L2)) / k4 * kDotW2 * damping;
}

float OceanSpectrum::jonswap(float omega) const {
  float omegaP = peakOmega;
  float alpha =
      0.076f * std::pow(windSpeed * windSpeed / (gravity * fetch), 0.22f);

  float sigma = omega <= omegaP ? 0.07f : 0.09f;
  float r = std::exp(-std::pow((omega - omegaP) / (sigma * omegaP), 2) / 2.0f);
  float gammaFactor = std::pow(gamma, r);

  float pm = alpha * gravity * gravity / std::pow(omega, 5) *
             std::exp(-1.25f * std::pow(omegaP / omega, 4));

  return pm * gammaFactor;
}

// --- OceanSimulator ---

OceanSimulator::OceanSimulator(int res, float sz) : resolution(res), size(sz) {
  m_rng.seed(std::random_device{}());
}

std::complex<float> OceanSimulator::gaussianRandom() {
  std::normal_distribution<float> dist(0.0f, 1.0f);
  return {dist(m_rng), dist(m_rng)};
}

void OceanSimulator::initialize() {
  int n = resolution * resolution;
  h0.resize(n);
  h0Conj.resize(n);
  hTilde.resize(n);
  displacement.resize(n);
  normal.resize(n);
  jacobian.resize(n);

  m_rng.seed(spectrum.seed);

  for (int z = 0; z < resolution; ++z) {
    for (int x = 0; x < resolution; ++x) {
      int idx = z * resolution + x;

      float kx = (2.0f * PI * (x - resolution / 2)) / size;
      float kz = (2.0f * PI * (z - resolution / 2)) / size;

      std::complex<float> xi = gaussianRandom();
      h0[idx] = xi * spectrum.sample(kx, kz);

      int mirrorIdx = ((resolution - z) % resolution) * resolution +
                      ((resolution - x) % resolution);
      h0Conj[mirrorIdx] = std::conj(h0[idx]);
    }
  }

  spdlog::info("OceanSimulator: initialized {}x{} grid", resolution,
               resolution);
}

void OceanSimulator::computeHTilde() {
  for (int z = 0; z < resolution; ++z) {
    for (int x = 0; x < resolution; ++x) {
      int idx = z * resolution + x;

      float kx = (2.0f * PI * (x - resolution / 2)) / size;
      float kz = (2.0f * PI * (z - resolution / 2)) / size;
      float k = std::sqrt(kx * kx + kz * kz);

      float omega = spectrum.dispersionRelation(k);
      float phase = omega * time;

      std::complex<float> expPhase(std::cos(phase), std::sin(phase));
      std::complex<float> expNegPhase(std::cos(phase), -std::sin(phase));

      int mirrorIdx = ((resolution - z) % resolution) * resolution +
                      ((resolution - x) % resolution);
      hTilde[idx] = h0[idx] * expPhase + h0Conj[mirrorIdx] * expNegPhase;
    }
  }
}

void OceanSimulator::fft2D(std::vector<std::complex<float>> &data,
                           bool inverse) {
  int n = resolution;

  auto fft1D = [](std::complex<float> *x, int n, bool inverse) {
    for (int i = 0, j = 0; i < n; ++i) {
      if (i < j)
        std::swap(x[i], x[j]);
      for (int k = n / 2; (j ^= k) < k; k /= 2)
        ;
    }

    for (int step = 2; step <= n; step *= 2) {
      float angle = (inverse ? 2.0f : -2.0f) * PI / step;
      std::complex<float> w(std::cos(angle), std::sin(angle));

      for (int i = 0; i < n; i += step) {
        std::complex<float> wn(1, 0);
        for (int j = 0; j < step / 2; ++j) {
          std::complex<float> t = wn * x[i + j + step / 2];
          std::complex<float> u = x[i + j];
          x[i + j] = u + t;
          x[i + j + step / 2] = u - t;
          wn *= w;
        }
      }
    }

    if (inverse) {
      for (int i = 0; i < n; ++i)
        x[i] /= static_cast<float>(n);
    }
  };

  std::vector<std::complex<float>> row(n);
  for (int z = 0; z < n; ++z) {
    for (int x = 0; x < n; ++x)
      row[x] = data[z * n + x];
    fft1D(row.data(), n, inverse);
    for (int x = 0; x < n; ++x)
      data[z * n + x] = row[x];
  }

  std::vector<std::complex<float>> col(n);
  for (int x = 0; x < n; ++x) {
    for (int z = 0; z < n; ++z)
      col[z] = data[z * n + x];
    fft1D(col.data(), n, inverse);
    for (int z = 0; z < n; ++z)
      data[z * n + x] = col[z];
  }
}

void OceanSimulator::update(float dt) {
  time += dt;

  computeHTilde();

  std::vector<std::complex<float>> dx(resolution * resolution);
  std::vector<std::complex<float>> dz(resolution * resolution);

  for (int z = 0; z < resolution; ++z) {
    for (int x = 0; x < resolution; ++x) {
      int idx = z * resolution + x;

      float kx = (2.0f * PI * (x - resolution / 2)) / size;
      float kz = (2.0f * PI * (z - resolution / 2)) / size;
      float k = std::sqrt(kx * kx + kz * kz);

      if (k > 0.0001f) {
        dx[idx] = std::complex<float>(0, -kx / k) * hTilde[idx];
        dz[idx] = std::complex<float>(0, -kz / k) * hTilde[idx];
      } else {
        dx[idx] = dz[idx] = {0, 0};
      }
    }
  }

  fft2D(hTilde, true);
  fft2D(dx, true);
  fft2D(dz, true);

  float lambda = 1.0f;
  for (int z = 0; z < resolution; ++z) {
    for (int x = 0; x < resolution; ++x) {
      int idx = z * resolution + x;
      int sign = ((x + z) % 2 == 0) ? 1 : -1;

      float h = hTilde[idx].real() * sign;
      float dispX = dx[idx].real() * sign * lambda;
      float dispZ = dz[idx].real() * sign * lambda;

      displacement[idx] = glm::vec3(dispX, h, dispZ);
    }
  }

  for (int z = 1; z < resolution - 1; ++z) {
    for (int x = 1; x < resolution - 1; ++x) {
      int idx = z * resolution + x;

      float hL = displacement[(z)*resolution + (x - 1)].y;
      float hR = displacement[(z)*resolution + (x + 1)].y;
      float hD = displacement[(z - 1) * resolution + x].y;
      float hU = displacement[(z + 1) * resolution + x].y;

      float cellSize = size / resolution;
      normal[idx] =
          glm::normalize(glm::vec3(hL - hR, 2.0f * cellSize, hD - hU));

      float dxdx = (displacement[(z)*resolution + (x + 1)].x -
                    displacement[(z)*resolution + (x - 1)].x) /
                   (2.0f * cellSize);
      float dzdz = (displacement[(z + 1) * resolution + x].z -
                    displacement[(z - 1) * resolution + x].z) /
                   (2.0f * cellSize);
      jacobian[idx] = (1.0f + dxdx) * (1.0f + dzdz);
    }
  }
}

glm::vec3 OceanSimulator::sampleDisplacement(float x, float z) const {
  float fx = std::fmod(x / size * resolution + resolution,
                       static_cast<float>(resolution));
  float fz = std::fmod(z / size * resolution + resolution,
                       static_cast<float>(resolution));

  int ix = static_cast<int>(fx) % resolution;
  int iz = static_cast<int>(fz) % resolution;
  float tx = fx - ix;
  float tz = fz - iz;

  int ix1 = (ix + 1) % resolution;
  int iz1 = (iz + 1) % resolution;

  glm::vec3 d00 = displacement[iz * resolution + ix];
  glm::vec3 d10 = displacement[iz * resolution + ix1];
  glm::vec3 d01 = displacement[iz1 * resolution + ix];
  glm::vec3 d11 = displacement[iz1 * resolution + ix1];

  glm::vec3 d0 = glm::mix(d00, d10, tx);
  glm::vec3 d1 = glm::mix(d01, d11, tx);
  return glm::mix(d0, d1, tz);
}

glm::vec3 OceanSimulator::sampleNormal(float x, float z) const {
  float fx = std::fmod(x / size * resolution + resolution,
                       static_cast<float>(resolution));
  float fz = std::fmod(z / size * resolution + resolution,
                       static_cast<float>(resolution));

  int ix = static_cast<int>(fx) % resolution;
  int iz = static_cast<int>(fz) % resolution;

  return normal[iz * resolution + ix];
}

float OceanSimulator::sampleFoam(float x, float z) const {
  float fx = std::fmod(x / size * resolution + resolution,
                       static_cast<float>(resolution));
  float fz = std::fmod(z / size * resolution + resolution,
                       static_cast<float>(resolution));

  int ix = static_cast<int>(fx) % resolution;
  int iz = static_cast<int>(fz) % resolution;

  float j = jacobian[iz * resolution + ix];
  return std::max(0.0f, -j);
}

Geometry OceanSimulator::toMesh() const {
  Geometry geo;

  for (int z = 0; z < resolution; ++z) {
    for (int x = 0; x < resolution; ++x) {
      int idx = z * resolution + x;
      float wx = (float)x / resolution * size;
      float wz = (float)z / resolution * size;

      glm::vec3 pos = glm::vec3(wx, 0, wz) + displacement[idx];
      geo.P.push_back(pos);
      geo.N.push_back(normal[idx]);
      geo.uv.push_back(glm::vec2((float)x / resolution, (float)z / resolution));
    }
  }

  for (int z = 0; z < resolution - 1; ++z) {
    for (int x = 0; x < resolution - 1; ++x) {
      uint32_t i0 = z * resolution + x;
      uint32_t i1 = i0 + 1;
      uint32_t i2 = i0 + resolution;
      uint32_t i3 = i2 + 1;

      geo.indices.push_back(i0);
      geo.indices.push_back(i2);
      geo.indices.push_back(i1);
      geo.indices.push_back(i1);
      geo.indices.push_back(i2);
      geo.indices.push_back(i3);
    }
  }

  return geo;
}

// --- LayeredOcean ---

LayeredOcean::LayeredOcean() {}

OceanLayer *LayeredOcean::addLayer(const std::string &name, int resolution,
                                   float size) {
  OceanLayer layer;
  layer.name = name;
  layer.simulator = OceanSimulator(resolution, size);
  layer.simulator.initialize();
  layers.push_back(std::move(layer));
  return &layers.back();
}

void LayeredOcean::update(float dt) {
  for (auto &layer : layers) {
    layer.simulator.update(dt * layer.timeScale);
  }
}

glm::vec3 LayeredOcean::sampleDisplacement(float x, float z) const {
  glm::vec3 total(0);
  for (const auto &layer : layers) {
    total += layer.simulator.sampleDisplacement(x + layer.uvOffset.x,
                                                z + layer.uvOffset.y) *
             layer.weight;
  }
  return total;
}

glm::vec3 LayeredOcean::sampleNormal(float x, float z) const {
  glm::vec3 total(0, 0, 0);
  for (const auto &layer : layers) {
    total += layer.simulator.sampleNormal(x + layer.uvOffset.x,
                                          z + layer.uvOffset.y) *
             layer.weight;
  }
  return glm::normalize(total);
}

Geometry LayeredOcean::toMesh(float tileSize, int tiles) const {
  Geometry geo;
  float totalSize = tileSize * tiles;
  int vertPerTile = 32;

  for (int tz = 0; tz < tiles; ++tz) {
    for (int tx = 0; tx < tiles; ++tx) {
      float baseX = tx * tileSize - totalSize * 0.5f;
      float baseZ = tz * tileSize - totalSize * 0.5f;

      for (int vz = 0; vz <= vertPerTile; ++vz) {
        for (int vx = 0; vx <= vertPerTile; ++vx) {
          float x = baseX + (float)vx / vertPerTile * tileSize;
          float z = baseZ + (float)vz / vertPerTile * tileSize;

          glm::vec3 disp = sampleDisplacement(x, z);
          geo.P.push_back(glm::vec3(x, 0, z) + disp);
          geo.N.push_back(sampleNormal(x, z));
        }
      }

      uint32_t baseIdx =
          (tz * tiles + tx) * (vertPerTile + 1) * (vertPerTile + 1);
      for (int vz = 0; vz < vertPerTile; ++vz) {
        for (int vx = 0; vx < vertPerTile; ++vx) {
          uint32_t i0 = baseIdx + vz * (vertPerTile + 1) + vx;
          uint32_t i1 = i0 + 1;
          uint32_t i2 = i0 + vertPerTile + 1;
          uint32_t i3 = i2 + 1;

          geo.indices.push_back(i0);
          geo.indices.push_back(i2);
          geo.indices.push_back(i1);
          geo.indices.push_back(i1);
          geo.indices.push_back(i2);
          geo.indices.push_back(i3);
        }
      }
    }
  }

  return geo;
}

void LayeredOcean::setupRealisticOcean() {
  layers.clear();

  auto *large = addLayer("LargeWaves", 256, 500.0f);
  large->simulator.spectrum.windSpeed = 15.0f;
  large->weight = 1.0f;

  auto *medium = addLayer("MediumWaves", 256, 100.0f);
  medium->simulator.spectrum.windSpeed = 10.0f;
  medium->weight = 0.5f;
  medium->timeScale = 1.2f;

  auto *small = addLayer("SmallWaves", 128, 20.0f);
  small->simulator.spectrum.windSpeed = 5.0f;
  small->weight = 0.2f;
  small->timeScale = 1.5f;

  for (auto &layer : layers) {
    layer.simulator.initialize();
  }

  spdlog::info("LayeredOcean: setup realistic ocean with {} layers",
               layers.size());
}

void LayeredOcean::setupCalmSea() {
  layers.clear();

  auto *layer = addLayer("CalmWaves", 128, 200.0f);
  layer->simulator.spectrum.windSpeed = 3.0f;
  layer->simulator.spectrum.phillipsConstant = 0.00005f;

  spdlog::info("LayeredOcean: setup calm sea");
}

void LayeredOcean::setupStormySea() {
  layers.clear();

  auto *large = addLayer("StormWaves", 512, 1000.0f);
  large->simulator.spectrum.windSpeed = 30.0f;
  large->simulator.spectrum.phillipsConstant = 0.0005f;
  large->weight = 1.0f;

  auto *chop = addLayer("ChoppyWaves", 256, 100.0f);
  chop->simulator.spectrum.windSpeed = 20.0f;
  chop->weight = 0.8f;

  for (auto &layer : layers) {
    layer.simulator.initialize();
  }

  spdlog::info("LayeredOcean: setup stormy sea with {} layers", layers.size());
}

// --- WhitewaterSystem ---

WhitewaterSystem::WhitewaterSystem() {}

void WhitewaterSystem::generate(const OceanSimulator &ocean, int count) {
  std::mt19937 rng(std::random_device{}());
  std::uniform_real_distribution<float> dist(0, ocean.size);
  std::uniform_real_distribution<float> randLife(0.0f, 1.0f);

  for (int i = 0; i < count && particles.size() < maxParticles; ++i) {
    float x = dist(rng);
    float z = dist(rng);
    float foam = ocean.sampleFoam(x, z);

    if (foam > sprayThreshold) {
      Particle p;
      p.position = glm::vec3(x, 0, z) + ocean.sampleDisplacement(x, z);
      p.velocity = glm::vec3(0, foam * 5.0f, 0);
      p.size = 0.1f;

      if (foam > bubbleThreshold) {
        p.type = Particle::Type::Bubble;
        p.life = bubbleLifetime * randLife(rng);
        p.velocity.y = -1.0f;
      } else if (foam > foamThreshold) {
        p.type = Particle::Type::Foam;
        p.life = foamLifetime * randLife(rng);
        p.velocity.y = 0;
      } else {
        p.type = Particle::Type::Spray;
        p.life = sprayLifetime * randLife(rng);
        p.velocity.y = foam * 10.0f;
      }

      particles.push_back(p);
    }
  }
}

void WhitewaterSystem::update(float dt, const OceanSimulator &ocean) {
  for (auto &p : particles) {
    switch (p.type) {
    case Particle::Type::Spray:
      p.velocity += gravity * dt;
      p.velocity *= (1.0f - drag * dt);
      break;
    case Particle::Type::Foam: {
      glm::vec3 oceanPos = ocean.sampleDisplacement(p.position.x, p.position.z);
      p.position.y = glm::mix(p.position.y, oceanPos.y, 5.0f * dt);
      break;
    }
    case Particle::Type::Bubble:
      p.velocity.y += 2.0f * dt;
      break;
    }

    p.position += p.velocity * dt;
    p.life -= dt;
  }

  particles.erase(std::remove_if(particles.begin(), particles.end(),
                                 [](const Particle &p) { return p.life <= 0; }),
                  particles.end());
}

Geometry WhitewaterSystem::toGeometry() const {
  Geometry geo;
  for (const auto &p : particles) {
    geo.P.push_back(p.position);

    switch (p.type) {
    case Particle::Type::Spray:
      geo.Cd.push_back(glm::vec3(1, 1, 1));
      break;
    case Particle::Type::Foam:
      geo.Cd.push_back(glm::vec3(0.9f, 0.95f, 1));
      break;
    case Particle::Type::Bubble:
      geo.Cd.push_back(glm::vec3(0.8f, 0.9f, 1));
      break;
    }
  }
  geo.N.resize(geo.P.size(), glm::vec3(0, 1, 0));
  return geo;
}

// --- ShorelineSimulator ---

ShorelineSimulator::ShorelineSimulator() {}

void ShorelineSimulator::setDepthFromTerrain(const class Heightfield &terrain) {
  resolutionX = terrain.resolutionX;
  resolutionZ = terrain.resolutionZ;
  sizeX = terrain.sizeX;
  sizeZ = terrain.sizeZ;

  depthMap.resize(resolutionX * resolutionZ);
  for (int z = 0; z < resolutionZ; ++z) {
    for (int x = 0; x < resolutionX; ++x) {
      float h = terrain.getHeight(x, z);
      depthMap[z * resolutionX + x] = waterLine - h;
    }
  }
}

void ShorelineSimulator::update(float dt, const OceanSimulator &ocean) {}

float ShorelineSimulator::getWaveHeight(float x, float z,
                                        const OceanSimulator &ocean) const {
  int ix = static_cast<int>(x / sizeX * resolutionX);
  int iz = static_cast<int>(z / sizeZ * resolutionZ);

  if (ix < 0 || ix >= resolutionX || iz < 0 || iz >= resolutionZ) {
    return ocean.sampleDisplacement(x, z).y;
  }

  float depth = depthMap[iz * resolutionX + ix];

  if (depth < 0)
    return 0;

  glm::vec3 disp = ocean.sampleDisplacement(x, z);

  float depthFactor = std::min(1.0f, depth / shorelineDepth);
  float shoaling = depth < waveBreakDepth
                       ? std::sqrt(waveBreakDepth / (depth + 0.1f))
                       : 1.0f;

  return disp.y * depthFactor * shoaling;
}

float ShorelineSimulator::getFoamAmount(float x, float z) const {
  int ix = static_cast<int>(x / sizeX * resolutionX);
  int iz = static_cast<int>(z / sizeZ * resolutionZ);

  if (ix < 0 || ix >= resolutionX || iz < 0 || iz >= resolutionZ)
    return 0;

  float depth = depthMap[iz * resolutionX + ix];

  if (depth < 0 || depth > waveBreakDepth)
    return 0;

  return foamIntensity * (1.0f - depth / waveBreakDepth);
}

Geometry ShorelineSimulator::generateWetSandMask() const {
  Geometry geo;
  return geo;
}

// --- OceanNode ---

OceanNode::OceanNode() { ocean.setupRealisticOcean(); }

void OceanNode::update(float dt) {
  float scaledDt = dt * timeScale;
  time += scaledDt;

  ocean.update(scaledDt);

  if (!ocean.layers.empty()) {
    whitewater.generate(ocean.layers[0].simulator, 100);
    whitewater.update(scaledDt, ocean.layers[0].simulator);
  }
}

Geometry OceanNode::getOceanMesh(float tileSize, int tiles) const {
  return ocean.toMesh(tileSize, tiles);
}

Geometry OceanNode::getWhitewaterGeometry() const {
  return whitewater.toGeometry();
}

} // namespace kinetix
