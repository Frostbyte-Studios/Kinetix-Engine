#include "Hair.h"
#include <algorithm>
#include <cmath>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- HairSystem ---

HairSystem::HairSystem() { m_rng.seed(std::random_device{}()); }

glm::vec3 HairSystem::randomPointOnTriangle(const glm::vec3 &a,
                                            const glm::vec3 &b,
                                            const glm::vec3 &c) {
  std::uniform_real_distribution<float> dist(0.0f, 1.0f);
  float u = dist(m_rng);
  float v = dist(m_rng);
  if (u + v > 1.0f) {
    u = 1.0f - u;
    v = 1.0f - v;
  }
  return a + u * (b - a) + v * (c - a);
}

float HairSystem::noise1D(float x) const {
  int ix = static_cast<int>(std::floor(x));
  float fx = x - ix;
  fx = fx * fx * (3.0f - 2.0f * fx);
  float a = std::sin(ix * 12.9898f) * 43758.5453f;
  float b = std::sin((ix + 1) * 12.9898f) * 43758.5453f;
  a = a - std::floor(a);
  b = b - std::floor(b);
  return a + (b - a) * fx;
}

void HairSystem::generateFromScalp(const Geometry &scalpMesh, int numStrands) {
  strands.clear();

  if (scalpMesh.indices.size() < 3)
    return;

  std::vector<float> areas;
  float totalArea = 0.0f;

  for (size_t i = 0; i < scalpMesh.indices.size(); i += 3) {
    glm::vec3 a = scalpMesh.P[scalpMesh.indices[i]];
    glm::vec3 b = scalpMesh.P[scalpMesh.indices[i + 1]];
    glm::vec3 c = scalpMesh.P[scalpMesh.indices[i + 2]];
    float area = 0.5f * glm::length(glm::cross(b - a, c - a));
    areas.push_back(area);
    totalArea += area;
  }

  std::uniform_real_distribution<float> dist(0.0f, 1.0f);
  std::uniform_real_distribution<float> varDist(-1.0f, 1.0f);

  for (int s = 0; s < numStrands; ++s) {
    float r = dist(m_rng) * totalArea;
    float cumulative = 0.0f;
    size_t faceIdx = 0;

    for (size_t i = 0; i < areas.size(); ++i) {
      cumulative += areas[i];
      if (cumulative >= r) {
        faceIdx = i * 3;
        break;
      }
    }

    glm::vec3 a = scalpMesh.P[scalpMesh.indices[faceIdx]];
    glm::vec3 b = scalpMesh.P[scalpMesh.indices[faceIdx + 1]];
    glm::vec3 c = scalpMesh.P[scalpMesh.indices[faceIdx + 2]];

    glm::vec3 rootPos = randomPointOnTriangle(a, b, c);
    glm::vec3 normal = glm::normalize(glm::cross(b - a, c - a));

    float len = params.length * (1.0f + varDist(m_rng) * params.lengthVariance);
    float stiff =
        params.stiffness * (1.0f + varDist(m_rng) * params.stiffnessVariance);

    HairStrand strand;
    strand.rootPosition = rootPos;
    strand.rootNormal = normal;
    strand.rootPrimID = faceIdx / 3;
    strand.length = len;
    strand.stiffness = stiff;
    strand.damping = params.stiffness * 0.1f;

    for (int i = 0; i <= params.segments; ++i) {
      float t = static_cast<float>(i) / params.segments;
      glm::vec3 offset = normal * (len * t);
      offset += params.gravity * (t * t * 0.1f);

      strand.points.push_back(rootPos + offset);
      strand.velocities.push_back(glm::vec3(0));
      strand.thickness.push_back(
          glm::mix(params.thickness, params.thicknessTip, t));
    }

    strands.push_back(strand);
  }

  spdlog::info("HairSystem: generated {} strands from {} triangles",
               strands.size(), areas.size());
}

void HairSystem::generateFromGuides(const std::vector<GuideCurve> &guideList,
                                    int strandsPerGuide) {
  guides = guideList;
  strands.clear();

  std::uniform_real_distribution<float> dist(-1.0f, 1.0f);

  for (const auto &guide : guides) {
    for (int s = 0; s < strandsPerGuide; ++s) {
      HairStrand strand;
      strand.rootPosition = guide.rootPosition;
      strand.rootNormal = guide.rootNormal;
      strand.stiffness = params.stiffness;
      strand.damping = params.stiffness * 0.1f;

      glm::vec3 offset(dist(m_rng), 0, dist(m_rng));
      offset = offset * 0.05f * guide.influence;

      for (size_t i = 0; i < guide.points.size(); ++i) {
        float t = static_cast<float>(i) / (guide.points.size() - 1);
        glm::vec3 pos = guide.points[i] + offset * t;
        strand.points.push_back(pos);
        strand.velocities.push_back(glm::vec3(0));
        strand.thickness.push_back(
            glm::mix(params.thickness, params.thicknessTip, t));
      }

      strand.length = 0.0f;
      for (size_t i = 1; i < strand.points.size(); ++i) {
        strand.length += glm::distance(strand.points[i - 1], strand.points[i]);
      }

      strands.push_back(strand);
    }
  }

  spdlog::info("HairSystem: generated {} strands from {} guides",
               strands.size(), guides.size());
}

void HairSystem::applyClumping() {
  if (strands.size() < 2)
    return;

  std::vector<int> clumpCenters;
  std::uniform_int_distribution<int> dist(0, strands.size() - 1);

  for (int c = 0; c < params.clumpCount && c < static_cast<int>(strands.size());
       ++c) {
    clumpCenters.push_back(dist(m_rng));
  }

  for (size_t i = 0; i < strands.size(); ++i) {
    int nearestClump = clumpCenters[0];
    float nearestDist = glm::distance(strands[i].rootPosition,
                                      strands[nearestClump].rootPosition);

    for (int c : clumpCenters) {
      float d = glm::distance(strands[i].rootPosition, strands[c].rootPosition);
      if (d < nearestDist) {
        nearestDist = d;
        nearestClump = c;
      }
    }

    if (nearestDist > params.clumpRadius)
      continue;

    float clumpFactor = 1.0f - (nearestDist / params.clumpRadius);
    clumpFactor *= params.clumpStrength;

    HairStrand &clumpCenter = strands[nearestClump];
    for (size_t p = 1;
         p < strands[i].points.size() && p < clumpCenter.points.size(); ++p) {
      float t = static_cast<float>(p) / (strands[i].points.size() - 1);
      strands[i].points[p] = glm::mix(strands[i].points[p],
                                      clumpCenter.points[p], clumpFactor * t);
    }
  }
}

void HairSystem::applyFrizz(float seed) {
  for (auto &strand : strands) {
    for (size_t p = 1; p < strand.points.size(); ++p) {
      float t = static_cast<float>(p) / (strand.points.size() - 1);
      float n = noise1D(p * params.frizzFrequency + seed);

      glm::vec3 offset = strand.rootNormal;
      glm::vec3 tangent =
          p > 0 ? glm::normalize(strand.points[p] - strand.points[p - 1])
                : strand.rootNormal;
      glm::vec3 bitangent = glm::cross(tangent, strand.rootNormal);

      offset = bitangent * (n * 2.0f - 1.0f) * params.frizz * t;
      strand.points[p] += offset;
    }
  }
}

void HairSystem::applyCurl() {
  for (auto &strand : strands) {
    for (size_t p = 1; p < strand.points.size(); ++p) {
      float t = static_cast<float>(p) / (strand.points.size() - 1);
      float angle = t * params.curlFrequency * 2.0f * 3.14159f;

      glm::vec3 tangent =
          p > 0 ? glm::normalize(strand.points[p] - strand.points[p - 1])
                : strand.rootNormal;
      glm::vec3 right = glm::cross(tangent, glm::vec3(0, 1, 0));
      if (glm::length(right) < 0.001f)
        right = glm::vec3(1, 0, 0);
      right = glm::normalize(right);
      glm::vec3 up = glm::cross(right, tangent);

      glm::vec3 offset = (right * std::cos(angle) + up * std::sin(angle)) *
                         params.curlStrength * t;
      strand.points[p] += offset;
    }
  }
}

void HairSystem::applyBrush(const glm::vec3 &position,
                            const glm::vec3 &direction, float radius,
                            float strength) {
  for (auto &strand : strands) {
    for (size_t p = 1; p < strand.points.size(); ++p) {
      float dist = glm::distance(strand.points[p], position);
      if (dist < radius) {
        float falloff = 1.0f - (dist / radius);
        float t = static_cast<float>(p) / (strand.points.size() - 1);
        strand.points[p] += direction * strength * falloff * t;
      }
    }
  }
}

void HairSystem::applyLengthScale(float scale) {
  for (auto &strand : strands) {
    for (size_t p = 1; p < strand.points.size(); ++p) {
      glm::vec3 dir = strand.points[p] - strand.points[p - 1];
      strand.points[p] = strand.points[p - 1] + dir * scale;
    }
    strand.length *= scale;
  }
}

void HairSystem::applyThicknessScale(float scale) {
  for (auto &strand : strands) {
    for (auto &t : strand.thickness)
      t *= scale;
  }
}

void HairSystem::interpolateFromGuides() {
  if (guides.empty())
    return;

  for (auto &strand : strands) {
    float totalWeight = 0.0f;
    std::vector<std::pair<float, GuideCurve *>> guideWeights;

    for (auto &guide : guides) {
      float dist = glm::distance(strand.rootPosition, guide.rootPosition);
      if (dist < 1.0f) {
        float w = (1.0f - dist) * guide.influence;
        guideWeights.push_back({w, &guide});
        totalWeight += w;
      }
    }

    if (guideWeights.empty() || totalWeight < 0.001f)
      continue;

    for (size_t p = 1; p < strand.points.size(); ++p) {
      glm::vec3 newPos(0);
      for (auto &[w, guide] : guideWeights) {
        size_t gp = std::min(p, guide->points.size() - 1);
        glm::vec3 offset = guide->points[gp] - guide->rootPosition;
        newPos += (strand.rootPosition + offset) * (w / totalWeight);
      }
      strand.points[p] = newPos;
    }
  }
}

Geometry HairSystem::toGeometry() const {
  Geometry geo;

  for (const auto &strand : strands) {
    for (size_t i = 0; i + 1 < strand.points.size(); ++i) {
      uint32_t base = geo.P.size();
      geo.P.push_back(strand.points[i]);
      geo.P.push_back(strand.points[i + 1]);
      geo.indices.push_back(base);
      geo.indices.push_back(base + 1);
    }
  }

  geo.N.resize(geo.P.size(), glm::vec3(0, 1, 0));
  return geo;
}

Geometry HairSystem::toRenderCurves() const { return toGeometry(); }

// --- HairSolver ---

HairSolver::HairSolver() { m_rng.seed(std::random_device{}()); }

void HairSolver::initialize() {
  if (!hairSystem)
    return;

  m_restLengths.clear();
  for (auto &strand : hairSystem->strands) {
    std::vector<float> lengths;
    for (size_t i = 1; i < strand.points.size(); ++i) {
      lengths.push_back(glm::distance(strand.points[i - 1], strand.points[i]));
    }
    m_restLengths.push_back(lengths);

    strand.velocities.assign(strand.points.size(), glm::vec3(0));
  }

  m_time = 0.0f;
  spdlog::info("HairSolver: initialized with {} strands",
               hairSystem->strands.size());
}

void HairSolver::step(float dt) {
  if (!hairSystem)
    return;

  float subDt = dt / substeps;
  for (int s = 0; s < substeps; ++s) {
    applyExternalForces(subDt);
    integrate(subDt);
    solveConstraints();
    handleCollisions();
  }

  m_time += dt;
}

void HairSolver::applyExternalForces(float dt) {
  std::uniform_real_distribution<float> turbDist(-1.0f, 1.0f);

  for (auto &strand : hairSystem->strands) {
    for (size_t i = 1; i < strand.points.size(); ++i) {
      glm::vec3 force = gravity;

      glm::vec3 windForce = wind;
      if (windTurbulence > 0) {
        windForce +=
            glm::vec3(turbDist(m_rng), turbDist(m_rng), turbDist(m_rng)) *
            windTurbulence * glm::length(wind);
      }
      force += windForce;

      strand.velocities[i] += force * dt;
    }
  }
}

void HairSolver::integrate(float dt) {
  for (auto &strand : hairSystem->strands) {
    strand.points[0] = strand.rootPosition;
    strand.velocities[0] = glm::vec3(0);

    for (size_t i = 1; i < strand.points.size(); ++i) {
      strand.velocities[i] *= 1.0f - globalDamping;
      strand.points[i] += strand.velocities[i] * dt;
    }
  }
}

void HairSolver::solveConstraints() {
  for (int iter = 0; iter < constraintIterations; ++iter) {
    for (size_t s = 0; s < hairSystem->strands.size(); ++s) {
      auto &strand = hairSystem->strands[s];
      auto &lengths = m_restLengths[s];

      for (size_t i = 0; i < lengths.size(); ++i) {
        glm::vec3 &p1 = strand.points[i];
        glm::vec3 &p2 = strand.points[i + 1];

        glm::vec3 diff = p2 - p1;
        float dist = glm::length(diff);

        if (dist < 0.0001f)
          continue;

        float error = dist - lengths[i];
        glm::vec3 correction = (diff / dist) * (error * globalStiffness);

        if (i == 0) {
          p2 -= correction;
        } else {
          p1 += correction * 0.5f;
          p2 -= correction * 0.5f;
        }
      }
    }
  }

  for (auto &strand : hairSystem->strands) {
    strand.points[0] = strand.rootPosition;
  }
}

void HairSolver::handleCollisions() {
  if (!collisionMesh || collisionMesh->indices.empty())
    return;

  for (auto &strand : hairSystem->strands) {
    for (size_t i = 1; i < strand.points.size(); ++i) {
      glm::vec3 &p = strand.points[i];

      if (pointInMesh(p, *collisionMesh)) {
        glm::vec3 closest = closestPointOnMesh(p, *collisionMesh);
        glm::vec3 normal = glm::normalize(p - closest);
        p = closest + normal * collisionPadding;

        glm::vec3 velN = glm::dot(strand.velocities[i], normal) * normal;
        strand.velocities[i] -= velN * (1.0f + friction);
      }
    }
  }
}

bool HairSolver::pointInMesh(const glm::vec3 &point, const Geometry &mesh) {
  int intersections = 0;
  glm::vec3 rayDir(1.0001f, 0.0001f, 0.0001f);

  for (size_t f = 0; f < mesh.indices.size(); f += 3) {
    glm::vec3 v0 = mesh.P[mesh.indices[f]];
    glm::vec3 v1 = mesh.P[mesh.indices[f + 1]];
    glm::vec3 v2 = mesh.P[mesh.indices[f + 2]];

    glm::vec3 e1 = v1 - v0;
    glm::vec3 e2 = v2 - v0;
    glm::vec3 h = glm::cross(rayDir, e2);
    float a = glm::dot(e1, h);
    if (std::abs(a) < 1e-8f)
      continue;

    float f_ = 1.0f / a;
    glm::vec3 s = point - v0;
    float u = f_ * glm::dot(s, h);
    if (u < 0 || u > 1)
      continue;

    glm::vec3 q = glm::cross(s, e1);
    float v = f_ * glm::dot(rayDir, q);
    if (v < 0 || u + v > 1)
      continue;

    float t = f_ * glm::dot(e2, q);
    if (t > 0)
      intersections++;
  }

  return (intersections % 2) == 1;
}

glm::vec3 HairSolver::closestPointOnMesh(const glm::vec3 &point,
                                         const Geometry &mesh) {
  glm::vec3 closest = point;
  float minDist = 1e10f;

  for (size_t f = 0; f < mesh.indices.size(); f += 3) {
    glm::vec3 v0 = mesh.P[mesh.indices[f]];
    glm::vec3 v1 = mesh.P[mesh.indices[f + 1]];
    glm::vec3 v2 = mesh.P[mesh.indices[f + 2]];

    glm::vec3 center = (v0 + v1 + v2) / 3.0f;
    float dist = glm::distance(point, center);

    if (dist < minDist) {
      minDist = dist;
      closest = center;
    }
  }

  return closest;
}

void HairSolver::reset() {
  if (!hairSystem)
    return;

  for (auto &strand : hairSystem->strands) {
    strand.velocities.assign(strand.points.size(), glm::vec3(0));
  }
  m_time = 0.0f;
}

// --- HairRenderer ---

HairRenderer::HairRenderer() {}

Geometry HairRenderer::generateRibbons(const HairSystem &hair,
                                       const glm::vec3 &cameraPos) const {
  Geometry geo;

  for (const auto &strand : hair.strands) {
    if (strand.points.size() < 2)
      continue;

    for (size_t i = 0; i + 1 < strand.points.size(); ++i) {
      glm::vec3 p0 = strand.points[i];
      glm::vec3 p1 = strand.points[i + 1];

      glm::vec3 tangent = glm::normalize(p1 - p0);
      glm::vec3 toCamera = glm::normalize(cameraPos - (p0 + p1) * 0.5f);
      glm::vec3 right = glm::normalize(glm::cross(tangent, toCamera));

      float w0 = strand.thickness[i];
      float w1 = strand.thickness[i + 1];

      uint32_t base = geo.P.size();
      geo.P.push_back(p0 - right * w0);
      geo.P.push_back(p0 + right * w0);
      geo.P.push_back(p1 + right * w1);
      geo.P.push_back(p1 - right * w1);

      geo.indices.push_back(base);
      geo.indices.push_back(base + 1);
      geo.indices.push_back(base + 2);
      geo.indices.push_back(base);
      geo.indices.push_back(base + 2);
      geo.indices.push_back(base + 3);

      if (generateUVs) {
        float t0 = static_cast<float>(i) / (strand.points.size() - 1);
        float t1 = static_cast<float>(i + 1) / (strand.points.size() - 1);
        geo.uv.push_back({0, t0});
        geo.uv.push_back({1, t0});
        geo.uv.push_back({1, t1});
        geo.uv.push_back({0, t1});
      }
    }
  }

  if (generateNormals) {
    geo.N.resize(geo.P.size());
    for (size_t f = 0; f < geo.indices.size(); f += 3) {
      glm::vec3 v0 = geo.P[geo.indices[f]];
      glm::vec3 v1 = geo.P[geo.indices[f + 1]];
      glm::vec3 v2 = geo.P[geo.indices[f + 2]];
      glm::vec3 n = glm::normalize(glm::cross(v1 - v0, v2 - v0));
      geo.N[geo.indices[f]] = n;
      geo.N[geo.indices[f + 1]] = n;
      geo.N[geo.indices[f + 2]] = n;
    }
  }

  return geo;
}

Geometry HairRenderer::generateTubes(const HairSystem &hair,
                                     int radialSegments) const {
  Geometry geo;

  for (const auto &strand : hair.strands) {
    if (strand.points.size() < 2)
      continue;

    for (size_t i = 0; i + 1 < strand.points.size(); ++i) {
      glm::vec3 p0 = strand.points[i];
      glm::vec3 p1 = strand.points[i + 1];
      float r0 = strand.thickness[i];
      float r1 = strand.thickness[i + 1];

      glm::vec3 dir = glm::normalize(p1 - p0);
      glm::vec3 right = glm::cross(dir, glm::vec3(0, 1, 0));
      if (glm::length(right) < 0.001f)
        right = glm::vec3(1, 0, 0);
      right = glm::normalize(right);
      glm::vec3 up = glm::cross(right, dir);

      uint32_t baseIdx = geo.P.size();

      for (int r = 0; r <= radialSegments; ++r) {
        float angle = 2.0f * 3.14159f * r / radialSegments;
        glm::vec3 offset = right * std::cos(angle) + up * std::sin(angle);

        geo.P.push_back(p0 + offset * r0);
        geo.P.push_back(p1 + offset * r1);
      }

      for (int r = 0; r < radialSegments; ++r) {
        uint32_t i0 = baseIdx + r * 2;
        uint32_t i1 = baseIdx + r * 2 + 1;
        uint32_t i2 = baseIdx + (r + 1) * 2 + 1;
        uint32_t i3 = baseIdx + (r + 1) * 2;

        geo.indices.push_back(i0);
        geo.indices.push_back(i1);
        geo.indices.push_back(i2);
        geo.indices.push_back(i0);
        geo.indices.push_back(i2);
        geo.indices.push_back(i3);
      }
    }
  }

  geo.N.resize(geo.P.size(), glm::vec3(0, 1, 0));
  return geo;
}

Geometry HairRenderer::generateCards(const HairSystem &hair,
                                     float cardWidth) const {
  Geometry geo;

  for (const auto &strand : hair.strands) {
    if (strand.points.size() < 2)
      continue;

    glm::vec3 forward =
        glm::normalize(strand.points.back() - strand.points.front());
    glm::vec3 right = glm::cross(forward, glm::vec3(0, 1, 0));
    if (glm::length(right) < 0.001f)
      right = glm::vec3(1, 0, 0);
    right = glm::normalize(right) * (cardWidth * 0.5f);

    uint32_t base = geo.P.size();

    geo.P.push_back(strand.points.front() - right);
    geo.P.push_back(strand.points.front() + right);
    geo.P.push_back(strand.points.back() + right);
    geo.P.push_back(strand.points.back() - right);

    geo.indices.push_back(base);
    geo.indices.push_back(base + 1);
    geo.indices.push_back(base + 2);
    geo.indices.push_back(base);
    geo.indices.push_back(base + 2);
    geo.indices.push_back(base + 3);

    if (generateUVs) {
      geo.uv.push_back({0, 0});
      geo.uv.push_back({1, 0});
      geo.uv.push_back({1, 1});
      geo.uv.push_back({0, 1});
    }
  }

  geo.N.resize(geo.P.size(), glm::vec3(0, 0, 1));
  return geo;
}

} // namespace kinetix
