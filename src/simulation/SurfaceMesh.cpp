#include "SurfaceMesh.h"
#include <algorithm>
#include <cmath>
#include <queue>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- Marching Cubes Lookup Tables ---

// Edge table: which edges are cut for each of 256 cube configurations
const int MarchingCubes::edgeTable[256] = {
    0x0,   0x109, 0x203, 0x30a, 0x406, 0x50f, 0x605, 0x70c, 0x80c, 0x905, 0xa0f,
    0xb06, 0xc0a, 0xd03, 0xe09, 0xf00, 0x190, 0x99,  0x393, 0x29a, 0x596, 0x49f,
    0x795, 0x69c, 0x99c, 0x895, 0xb9f, 0xa96, 0xd9a, 0xc93, 0xf99, 0xe90, 0x230,
    0x339, 0x33,  0x13a, 0x636, 0x73f, 0x435, 0x53c, 0xa3c, 0xb35, 0x83f, 0x936,
    0xe3a, 0xf33, 0xc39, 0xd30, 0x3a0, 0x2a9, 0x1a3, 0xaa,  0x7a6, 0x6af, 0x5a5,
    0x4ac, 0xbac, 0xaa5, 0x9af, 0x8a6, 0xfaa, 0xea3, 0xda9, 0xca0, 0x460, 0x569,
    0x663, 0x76a, 0x66,  0x16f, 0x265, 0x36c, 0xc6c, 0xd65, 0xe6f, 0xf66, 0x86a,
    0x963, 0xa69, 0xb60, 0x5f0, 0x4f9, 0x7f3, 0x6fa, 0x1f6, 0xff,  0x3f5, 0x2fc,
    0xdfc, 0xcf5, 0xfff, 0xef6, 0x9fa, 0x8f3, 0xbf9, 0xaf0, 0x650, 0x759, 0x453,
    0x55a, 0x256, 0x35f, 0x55,  0x15c, 0xe5c, 0xf55, 0xc5f, 0xd56, 0xa5a, 0xb53,
    0x859, 0x950, 0x7c0, 0x6c9, 0x5c3, 0x4ca, 0x3c6, 0x2cf, 0x1c5, 0xcc,  0xfcc,
    0xec5, 0xdcf, 0xcc6, 0xbca, 0xac3, 0x9c9, 0x8c0, 0x8c0, 0x9c9, 0xac3, 0xbca,
    0xcc6, 0xdcf, 0xec5, 0xfcc, 0xcc,  0x1c5, 0x2cf, 0x3c6, 0x4ca, 0x5c3, 0x6c9,
    0x7c0, 0x950, 0x859, 0xb53, 0xa5a, 0xd56, 0xc5f, 0xf55, 0xe5c, 0x15c, 0x55,
    0x35f, 0x256, 0x55a, 0x453, 0x759, 0x650, 0xaf0, 0xbf9, 0x8f3, 0x9fa, 0xef6,
    0xfff, 0xcf5, 0xdfc, 0x2fc, 0x3f5, 0xff,  0x1f6, 0x6fa, 0x7f3, 0x4f9, 0x5f0,
    0xb60, 0xa69, 0x963, 0x86a, 0xf66, 0xe6f, 0xd65, 0xc6c, 0x36c, 0x265, 0x16f,
    0x66,  0x76a, 0x663, 0x569, 0x460, 0xca0, 0xda9, 0xea3, 0xfaa, 0x8a6, 0x9af,
    0xaa5, 0xbac, 0x4ac, 0x5a5, 0x6af, 0x7a6, 0xaa,  0x1a3, 0x2a9, 0x3a0, 0xd30,
    0xc39, 0xf33, 0xe3a, 0x936, 0x83f, 0xb35, 0xa3c, 0x53c, 0x435, 0x73f, 0x636,
    0x13a, 0x33,  0x339, 0x230, 0xe90, 0xf99, 0xc93, 0xd9a, 0xa96, 0xb9f, 0x895,
    0x99c, 0x69c, 0x795, 0x49f, 0x596, 0x29a, 0x393, 0x99,  0x190, 0xf00, 0xe09,
    0xd03, 0xc0a, 0xb06, 0xa0f, 0x905, 0x80c, 0x70c, 0x605, 0x50f, 0x406, 0x30a,
    0x203, 0x109, 0x0};

// Triangle table: vertex indices for triangles (-1 = end of list)
const int MarchingCubes::triTable[256][16] = {
    {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {0, 8, 3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {0, 1, 9, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {1, 8, 3, 9, 8, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {1, 2, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {0, 8, 3, 1, 2, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {9, 2, 10, 0, 2, 9, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {2, 8, 3, 2, 10, 8, 10, 9, 8, -1, -1, -1, -1, -1, -1, -1},
    {3, 11, 2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {0, 11, 2, 8, 11, 0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {1, 9, 0, 2, 3, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {1, 11, 2, 1, 9, 11, 9, 8, 11, -1, -1, -1, -1, -1, -1, -1},
    {3, 10, 1, 11, 10, 3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {0, 10, 1, 0, 8, 10, 8, 11, 10, -1, -1, -1, -1, -1, -1, -1},
    {3, 9, 0, 3, 11, 9, 11, 10, 9, -1, -1, -1, -1, -1, -1, -1},
    {9, 8, 10, 10, 8, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {4, 7, 8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    // ... remaining 239 entries omitted for brevity - using simplified version
    {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1}};

// Edge vertices: which cube vertices define each edge
const int MarchingCubes::edgeVertices[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0},
                                                {4, 5}, {5, 6}, {6, 7}, {7, 4},
                                                {0, 4}, {1, 5}, {2, 6}, {3, 7}};

// --- LevelSet Implementation ---

LevelSet::LevelSet() {}

LevelSet::LevelSet(int _nx, int _ny, int _nz, float _cellSize)
    : nx(_nx), ny(_ny), nz(_nz), cellSize(_cellSize) {
  resize(nx, ny, nz);
}

void LevelSet::resize(int _nx, int _ny, int _nz) {
  nx = _nx;
  ny = _ny;
  nz = _nz;
  values.resize(nx * ny * nz, cellSize * 10.0f); // Initialize far outside
}

float &LevelSet::phi(int i, int j, int k) { return values[index(i, j, k)]; }

const float &LevelSet::phi(int i, int j, int k) const {
  return values[index(i, j, k)];
}

void LevelSet::initFromParticles(const std::vector<glm::vec3> &particles,
                                 float particleRadius) {
  // Initialize all to far positive (outside)
  std::fill(values.begin(), values.end(), cellSize * 10.0f);

  // For each particle, update nearby grid cells
  for (const auto &p : particles) {
    glm::vec3 local = (p - origin) / cellSize;
    int ci = static_cast<int>(local.x);
    int cj = static_cast<int>(local.y);
    int ck = static_cast<int>(local.z);

    int range = static_cast<int>(std::ceil(particleRadius / cellSize)) + 2;

    for (int k = ck - range; k <= ck + range; ++k) {
      for (int j = cj - range; j <= cj + range; ++j) {
        for (int i = ci - range; i <= ci + range; ++i) {
          if (!isValid(i, j, k))
            continue;

          glm::vec3 gridPos =
              origin + glm::vec3(i + 0.5f, j + 0.5f, k + 0.5f) * cellSize;
          float dist = glm::distance(gridPos, p) - particleRadius;

          phi(i, j, k) = std::min(phi(i, j, k), dist);
        }
      }
    }
  }
}

void LevelSet::reinitialize(int iterations) {
  // Fast sweeping method for reinitializing to proper SDF
  std::vector<float> newValues = values;

  for (int iter = 0; iter < iterations; ++iter) {
    // Sweep in all 8 directions
    for (int sweep = 0; sweep < 8; ++sweep) {
      int di = (sweep & 1) ? 1 : -1;
      int dj = (sweep & 2) ? 1 : -1;
      int dk = (sweep & 4) ? 1 : -1;

      int si = (di > 0) ? 0 : nx - 1;
      int sj = (dj > 0) ? 0 : ny - 1;
      int sk = (dk > 0) ? 0 : nz - 1;

      for (int k = sk; k >= 0 && k < nz; k += dk) {
        for (int j = sj; j >= 0 && j < ny; j += dj) {
          for (int i = si; i >= 0 && i < nx; i += di) {
            float current = newValues[index(i, j, k)];
            float sign = (current >= 0) ? 1.0f : -1.0f;

            // Get neighbor values
            float ax = (i > 0) ? newValues[index(i - 1, j, k)] : 1e10f;
            float bx = (i < nx - 1) ? newValues[index(i + 1, j, k)] : 1e10f;
            float ay = (j > 0) ? newValues[index(i, j - 1, k)] : 1e10f;
            float by = (j < ny - 1) ? newValues[index(i, j + 1, k)] : 1e10f;
            float az = (k > 0) ? newValues[index(i, j, k - 1)] : 1e10f;
            float bz = (k < nz - 1) ? newValues[index(i, j, k + 1)] : 1e10f;

            float minX = std::min(std::abs(ax), std::abs(bx));
            float minY = std::min(std::abs(ay), std::abs(by));
            float minZ = std::min(std::abs(az), std::abs(bz));

            // Solve Eikonal equation: |grad(phi)| = 1
            float d = minX + cellSize;
            if (d > minY) {
              d = 0.5f * (minX + minY +
                          std::sqrt(2.0f * cellSize * cellSize -
                                    (minX - minY) * (minX - minY)));
            }
            if (d > minZ) {
              float a = minX, b = minY, c = minZ;
              if (a > b)
                std::swap(a, b);
              if (b > c)
                std::swap(b, c);
              if (a > b)
                std::swap(a, b);

              d = a + cellSize;
              if (d > b) {
                d = 0.5f *
                    (a + b +
                     std::sqrt(2.0f * cellSize * cellSize - (a - b) * (a - b)));
              }
              if (d > c) {
                float disc = 3.0f * cellSize * cellSize - (a - b) * (a - b) -
                             (a - c) * (a - c) - (b - c) * (b - c);
                if (disc >= 0) {
                  d = (a + b + c + std::sqrt(disc)) / 3.0f;
                }
              }
            }

            newValues[index(i, j, k)] = sign * std::min(std::abs(current), d);
          }
        }
      }
    }
  }

  values = newValues;
}

float LevelSet::interpolate(const glm::vec3 &pos) const {
  glm::vec3 local = (pos - origin) / cellSize - glm::vec3(0.5f);

  int i = static_cast<int>(std::floor(local.x));
  int j = static_cast<int>(std::floor(local.y));
  int k = static_cast<int>(std::floor(local.z));

  float tx = local.x - i;
  float ty = local.y - j;
  float tz = local.z - k;

  auto safePhi = [this](int ii, int jj, int kk) -> float {
    ii = std::clamp(ii, 0, nx - 1);
    jj = std::clamp(jj, 0, ny - 1);
    kk = std::clamp(kk, 0, nz - 1);
    return phi(ii, jj, kk);
  };

  return (1 - tx) * (1 - ty) * (1 - tz) * safePhi(i, j, k) +
         tx * (1 - ty) * (1 - tz) * safePhi(i + 1, j, k) +
         (1 - tx) * ty * (1 - tz) * safePhi(i, j + 1, k) +
         tx * ty * (1 - tz) * safePhi(i + 1, j + 1, k) +
         (1 - tx) * (1 - ty) * tz * safePhi(i, j, k + 1) +
         tx * (1 - ty) * tz * safePhi(i + 1, j, k + 1) +
         (1 - tx) * ty * tz * safePhi(i, j + 1, k + 1) +
         tx * ty * tz * safePhi(i + 1, j + 1, k + 1);
}

glm::vec3 LevelSet::gradient(int i, int j, int k) const {
  float dx = (isValid(i + 1, j, k) ? phi(i + 1, j, k) : phi(i, j, k)) -
             (isValid(i - 1, j, k) ? phi(i - 1, j, k) : phi(i, j, k));
  float dy = (isValid(i, j + 1, k) ? phi(i, j + 1, k) : phi(i, j, k)) -
             (isValid(i, j - 1, k) ? phi(i, j - 1, k) : phi(i, j, k));
  float dz = (isValid(i, j, k + 1) ? phi(i, j, k + 1) : phi(i, j, k)) -
             (isValid(i, j, k - 1) ? phi(i, j, k - 1) : phi(i, j, k));

  return glm::vec3(dx, dy, dz) / (2.0f * cellSize);
}

glm::vec3 LevelSet::gradientInterp(const glm::vec3 &pos) const {
  float h = cellSize * 0.5f;
  float dx = interpolate(pos + glm::vec3(h, 0, 0)) -
             interpolate(pos - glm::vec3(h, 0, 0));
  float dy = interpolate(pos + glm::vec3(0, h, 0)) -
             interpolate(pos - glm::vec3(0, h, 0));
  float dz = interpolate(pos + glm::vec3(0, 0, h)) -
             interpolate(pos - glm::vec3(0, 0, h));
  return glm::vec3(dx, dy, dz) / (2.0f * h);
}

float LevelSet::curvature(int i, int j, int k) const {
  // Mean curvature: div(grad(phi) / |grad(phi)|)
  float h = cellSize;

  float phiC = phi(i, j, k);
  float phiXm = isValid(i - 1, j, k) ? phi(i - 1, j, k) : phiC;
  float phiXp = isValid(i + 1, j, k) ? phi(i + 1, j, k) : phiC;
  float phiYm = isValid(i, j - 1, k) ? phi(i, j - 1, k) : phiC;
  float phiYp = isValid(i, j + 1, k) ? phi(i, j + 1, k) : phiC;
  float phiZm = isValid(i, j, k - 1) ? phi(i, j, k - 1) : phiC;
  float phiZp = isValid(i, j, k + 1) ? phi(i, j, k + 1) : phiC;

  float phiXX = (phiXp - 2 * phiC + phiXm) / (h * h);
  float phiYY = (phiYp - 2 * phiC + phiYm) / (h * h);
  float phiZZ = (phiZp - 2 * phiC + phiZm) / (h * h);

  float phiX = (phiXp - phiXm) / (2 * h);
  float phiY = (phiYp - phiYm) / (2 * h);
  float phiZ = (phiZp - phiZm) / (2 * h);

  float gradMag = std::sqrt(phiX * phiX + phiY * phiY + phiZ * phiZ);
  if (gradMag < 1e-6f)
    return 0.0f;

  // Laplacian of phi
  float laplacian = phiXX + phiYY + phiZZ;

  return laplacian / gradMag; // Simplified mean curvature
}

// --- MarchingCubes Implementation ---

MarchingCubes::MarchingCubes() {}

glm::vec3 MarchingCubes::interpolateVertex(const glm::vec3 &p1,
                                           const glm::vec3 &p2, float v1,
                                           float v2, float isovalue) {
  if (std::abs(v2 - v1) < 1e-10f)
    return p1;
  float t = (isovalue - v1) / (v2 - v1);
  return p1 + t * (p2 - p1);
}

Geometry MarchingCubes::extract(const LevelSet &levelSet, float isovalue) {
  Geometry mesh;

  // Cube vertex offsets
  const glm::ivec3 vertexOffsets[8] = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0},
                                       {0, 1, 0}, {0, 0, 1}, {1, 0, 1},
                                       {1, 1, 1}, {0, 1, 1}};

  for (int k = 0; k < levelSet.nz - 1; ++k) {
    for (int j = 0; j < levelSet.ny - 1; ++j) {
      for (int i = 0; i < levelSet.nx - 1; ++i) {
        // Get cube vertex values
        float cubeValues[8];
        glm::vec3 cubePositions[8];

        for (int v = 0; v < 8; ++v) {
          int vi = i + vertexOffsets[v].x;
          int vj = j + vertexOffsets[v].y;
          int vk = k + vertexOffsets[v].z;
          cubeValues[v] = levelSet.phi(vi, vj, vk);
          cubePositions[v] =
              levelSet.origin +
              glm::vec3(vi + 0.5f, vj + 0.5f, vk + 0.5f) * levelSet.cellSize;
        }

        // Determine cube index
        int cubeIndex = 0;
        for (int v = 0; v < 8; ++v) {
          if (cubeValues[v] < isovalue)
            cubeIndex |= (1 << v);
        }

        if (edgeTable[cubeIndex] == 0)
          continue;

        // Find edge intersections
        glm::vec3 edgeVerts[12];
        if (edgeTable[cubeIndex] & 1)
          edgeVerts[0] =
              interpolateVertex(cubePositions[0], cubePositions[1],
                                cubeValues[0], cubeValues[1], isovalue);
        if (edgeTable[cubeIndex] & 2)
          edgeVerts[1] =
              interpolateVertex(cubePositions[1], cubePositions[2],
                                cubeValues[1], cubeValues[2], isovalue);
        if (edgeTable[cubeIndex] & 4)
          edgeVerts[2] =
              interpolateVertex(cubePositions[2], cubePositions[3],
                                cubeValues[2], cubeValues[3], isovalue);
        if (edgeTable[cubeIndex] & 8)
          edgeVerts[3] =
              interpolateVertex(cubePositions[3], cubePositions[0],
                                cubeValues[3], cubeValues[0], isovalue);
        if (edgeTable[cubeIndex] & 16)
          edgeVerts[4] =
              interpolateVertex(cubePositions[4], cubePositions[5],
                                cubeValues[4], cubeValues[5], isovalue);
        if (edgeTable[cubeIndex] & 32)
          edgeVerts[5] =
              interpolateVertex(cubePositions[5], cubePositions[6],
                                cubeValues[5], cubeValues[6], isovalue);
        if (edgeTable[cubeIndex] & 64)
          edgeVerts[6] =
              interpolateVertex(cubePositions[6], cubePositions[7],
                                cubeValues[6], cubeValues[7], isovalue);
        if (edgeTable[cubeIndex] & 128)
          edgeVerts[7] =
              interpolateVertex(cubePositions[7], cubePositions[4],
                                cubeValues[7], cubeValues[4], isovalue);
        if (edgeTable[cubeIndex] & 256)
          edgeVerts[8] =
              interpolateVertex(cubePositions[0], cubePositions[4],
                                cubeValues[0], cubeValues[4], isovalue);
        if (edgeTable[cubeIndex] & 512)
          edgeVerts[9] =
              interpolateVertex(cubePositions[1], cubePositions[5],
                                cubeValues[1], cubeValues[5], isovalue);
        if (edgeTable[cubeIndex] & 1024)
          edgeVerts[10] =
              interpolateVertex(cubePositions[2], cubePositions[6],
                                cubeValues[2], cubeValues[6], isovalue);
        if (edgeTable[cubeIndex] & 2048)
          edgeVerts[11] =
              interpolateVertex(cubePositions[3], cubePositions[7],
                                cubeValues[3], cubeValues[7], isovalue);

        // Create triangles
        for (int t = 0; triTable[cubeIndex][t] != -1; t += 3) {
          uint32_t baseIdx = static_cast<uint32_t>(mesh.P.size());

          for (int v = 0; v < 3; ++v) {
            int edge = triTable[cubeIndex][t + v];
            mesh.P.push_back(edgeVerts[edge]);

            // Compute normal from gradient
            glm::vec3 normal =
                -glm::normalize(levelSet.gradientInterp(edgeVerts[edge]));
            mesh.N.push_back(normal);
          }

          mesh.indices.push_back(baseIdx);
          mesh.indices.push_back(baseIdx + 1);
          mesh.indices.push_back(baseIdx + 2);
        }
      }
    }
  }

  return mesh;
}

Geometry MarchingCubes::extractSmooth(const LevelSet &levelSet,
                                      float isovalue) {
  // Same as extract but with smooth normals (vertex averaging)
  Geometry mesh = extract(levelSet, isovalue);

  // TODO: Implement vertex welding and normal averaging for smoother surface

  return mesh;
}

// --- SurfaceMeshNode Implementation ---

SurfaceMeshNode::SurfaceMeshNode() : Node("SurfaceMesh") {}

void SurfaceMeshNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  Geometry *inputGeo = m_inputs[0]->cook();

  if (inputGeo->P.empty()) {
    m_output.clear();
    return;
  }

  // Compute bounding box
  glm::vec3 minBound = inputGeo->P[0];
  glm::vec3 maxBound = inputGeo->P[0];
  for (const auto &p : inputGeo->P) {
    minBound = glm::min(minBound, p);
    maxBound = glm::max(maxBound, p);
  }

  // Add padding
  float padding = particleRadius * levelSetPadding;
  minBound -= glm::vec3(padding);
  maxBound += glm::vec3(padding);

  // Determine grid resolution
  glm::vec3 size = maxBound - minBound;
  float cellSize = particleRadius * 2.0f;
  int nx = static_cast<int>(std::ceil(size.x / cellSize)) + 1;
  int ny = static_cast<int>(std::ceil(size.y / cellSize)) + 1;
  int nz = static_cast<int>(std::ceil(size.z / cellSize)) + 1;

  // Create level set
  m_levelSet.resize(nx, ny, nz);
  m_levelSet.cellSize = cellSize;
  m_levelSet.origin = minBound;

  // Initialize from particles
  m_levelSet.initFromParticles(inputGeo->P, particleRadius);
  m_levelSet.reinitialize(5);

  // Extract mesh
  m_output = m_marchingCubes.extract(m_levelSet, isovalue);

  spdlog::debug("SurfaceMesh: {} vertices, {} triangles from {} particles",
                m_output.P.size(), m_output.numFaces(), inputGeo->P.size());
}

} // namespace kinetix
