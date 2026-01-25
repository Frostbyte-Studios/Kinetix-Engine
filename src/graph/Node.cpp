#include "Node.h"
#include "../gpu/GPUCompute.h"
#include <cmath>
#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <random>
#include <sol/sol.hpp>
#include <spdlog/spdlog.h>

namespace kinetix {

uint64_t Node::s_nextId = 1;

Node::Node(const std::string &name) : m_id(s_nextId++), m_name(name) {}

Geometry *Node::cook() {
  if (m_dirty) {
    spdlog::debug("Cooking node: {}", m_name);
    // Cook inputs first
    for (auto &input : m_inputs) {
      input->cook();
    }
    doCook();
    m_dirty = false;
  }
  return &m_output;
}

void Node::markDirty() {
  if (!m_dirty) {
    m_dirty = true;
    spdlog::trace("Node '{}' marked dirty", m_name);
    for (auto *output : m_outputs) {
      output->markDirty();
    }
  }
}

void Node::addInput(std::shared_ptr<Node> input) {
  m_inputs.push_back(input);
  input->m_outputs.push_back(this);
}

// --- BoxNode ---

BoxNode::BoxNode(float size) : Node("Box"), size(size) {}

void BoxNode::doCook() { m_output = Geometry::createBox(size); }

// --- TransformNode ---

TransformNode::TransformNode() : Node("Transform") {}

void TransformNode::doCook() {
  if (!m_inputs.empty()) {
    m_output = *m_inputs[0]->cook();

    // Build transformation matrix
    glm::mat4 transform = glm::mat4(1.0f);
    transform = glm::translate(transform, translate);
    transform =
        glm::rotate(transform, glm::radians(rotate.x), glm::vec3(1, 0, 0));
    transform =
        glm::rotate(transform, glm::radians(rotate.y), glm::vec3(0, 1, 0));
    transform =
        glm::rotate(transform, glm::radians(rotate.z), glm::vec3(0, 0, 1));
    transform = glm::scale(transform, scale);

    // Apply to all points
    for (auto &p : m_output.P) {
      glm::vec4 pos = transform * glm::vec4(p, 1.0f);
      p = glm::vec3(pos);
    }

    // Transform normals (using mat3 for direction vectors)
    glm::mat3 normalMatrix = glm::transpose(glm::inverse(glm::mat3(transform)));
    for (auto &n : m_output.N) {
      n = glm::normalize(normalMatrix * n);
    }
  }
}

// --- SphereNode ---

SphereNode::SphereNode(float radius, int rows, int cols)
    : Node("Sphere"), radius(radius), rows(rows), cols(cols) {}

void SphereNode::doCook() {
  m_output.P.clear();
  m_output.N.clear();
  m_output.uv.clear();
  m_output.indices.clear();

  // Generate sphere vertices
  for (int r = 0; r <= rows; ++r) {
    float phi =
        glm::pi<float>() * static_cast<float>(r) / static_cast<float>(rows);
    for (int c = 0; c <= cols; ++c) {
      float theta = 2.0f * glm::pi<float>() * static_cast<float>(c) /
                    static_cast<float>(cols);

      float x = radius * sin(phi) * cos(theta);
      float y = radius * cos(phi);
      float z = radius * sin(phi) * sin(theta);

      m_output.P.push_back({x, y, z});
      m_output.N.push_back(glm::normalize(glm::vec3(x, y, z)));
      m_output.uv.push_back(
          {static_cast<float>(c) / cols, static_cast<float>(r) / rows});
    }
  }

  // Generate indices
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      uint32_t tl = r * (cols + 1) + c;
      uint32_t tr = tl + 1;
      uint32_t bl = (r + 1) * (cols + 1) + c;
      uint32_t br = bl + 1;

      m_output.indices.insert(m_output.indices.end(), {tl, bl, tr, tr, bl, br});
    }
  }
}

// --- GridNode ---

GridNode::GridNode(int rows, int cols, float spacing)
    : Node("Grid"), rows(rows), cols(cols), spacing(spacing) {}

void GridNode::doCook() {
  m_output = Geometry::createGrid(rows, cols, spacing);
}

// --- Phase 2A SOP Nodes ---

// --- MergeNode ---

MergeNode::MergeNode() : Node("Merge") {}

void MergeNode::doCook() {
  m_output.clear();

  // Merge all inputs into one geometry
  for (auto &input : m_inputs) {
    Geometry *inputGeo = input->cook();
    if (inputGeo) {
      m_output.merge(*inputGeo);
    }
  }

  spdlog::debug("Merged {} inputs into {} points", m_inputs.size(),
                m_output.numPoints());
}

// --- DeleteNode ---

DeleteNode::DeleteNode() : Node("Delete") {}

void DeleteNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  m_output = *m_inputs[0]->cook();

  // TODO: Implement actual deletion based on groups/expressions
  // For now, just a stub that copies input
  spdlog::debug("DeleteNode: {} points (deletion logic pending)",
                m_output.numPoints());
}

// --- GroupNode ---

GroupNode::GroupNode() : Node("Group") {}

void GroupNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  m_output = *m_inputs[0]->cook();

  // Create a point group attribute (stored as int: 1 = in group, 0 = not)
  if (createPointGroup) {
    auto &groupData = m_output.createPointAttrib<int>(groupName);

    // Parse pattern and set group membership
    // For now, put all points in the group
    for (size_t i = 0; i < groupData.size(); ++i) {
      groupData[i] = 1; // TODO: Parse pattern like "0-10" or expressions
    }
  }

  spdlog::debug("Created group '{}' on {} points", groupName,
                m_output.numPoints());
}

// --- CopyToPointsNode ---

CopyToPointsNode::CopyToPointsNode() : Node("CopyToPoints") {}

void CopyToPointsNode::doCook() {
  // Expects: input 0 = template geometry, input 1 = target points
  if (m_inputs.size() < 2) {
    spdlog::warn("CopyToPoints requires 2 inputs (template, target points)");
    if (!m_inputs.empty()) {
      m_output = *m_inputs[0]->cook();
    }
    return;
  }

  Geometry *templateGeo = m_inputs[0]->cook();
  Geometry *targetGeo = m_inputs[1]->cook();

  m_output.clear();

  // Copy template to each target point
  for (const auto &targetPos : targetGeo->P) {
    // Create a translated copy of the template
    for (size_t i = 0; i < templateGeo->P.size(); ++i) {
      m_output.P.push_back(templateGeo->P[i] + targetPos);
      if (i < templateGeo->N.size()) {
        m_output.N.push_back(templateGeo->N[i]);
      }
      if (i < templateGeo->uv.size()) {
        m_output.uv.push_back(templateGeo->uv[i]);
      }
    }

    // Copy indices with offset
    uint32_t offset =
        static_cast<uint32_t>(m_output.P.size() - templateGeo->P.size());
    for (uint32_t idx : templateGeo->indices) {
      m_output.indices.push_back(idx + offset);
    }
  }

  spdlog::debug("Copied template to {} points, result: {} points",
                targetGeo->numPoints(), m_output.numPoints());
}

// --- ScatterNode ---

ScatterNode::ScatterNode(int count) : Node("Scatter"), count(count) {}

void ScatterNode::doCook() {
  m_output.clear();

  if (m_inputs.empty()) {
    spdlog::warn("ScatterNode requires an input surface");
    return;
  }

  Geometry *inputGeo = m_inputs[0]->cook();
  if (inputGeo->indices.empty()) {
    spdlog::warn("ScatterNode requires triangulated input");
    return;
  }

  // Simple random scatter on triangles
  std::srand(seed);

  size_t numTris = inputGeo->numFaces();
  for (int i = 0; i < count; ++i) {
    // Pick a random triangle
    size_t triIdx = std::rand() % numTris;
    uint32_t i0 = inputGeo->indices[triIdx * 3];
    uint32_t i1 = inputGeo->indices[triIdx * 3 + 1];
    uint32_t i2 = inputGeo->indices[triIdx * 3 + 2];

    // Random barycentric coordinates
    float u = static_cast<float>(std::rand()) / RAND_MAX;
    float v = static_cast<float>(std::rand()) / RAND_MAX;
    if (u + v > 1.0f) {
      u = 1.0f - u;
      v = 1.0f - v;
    }
    float w = 1.0f - u - v;

    // Interpolate position
    glm::vec3 pos =
        inputGeo->P[i0] * u + inputGeo->P[i1] * v + inputGeo->P[i2] * w;
    m_output.P.push_back(pos);

    // Interpolate normal if available
    if (!inputGeo->N.empty()) {
      glm::vec3 normal = glm::normalize(
          inputGeo->N[i0] * u + inputGeo->N[i1] * v + inputGeo->N[i2] * w);
      m_output.N.push_back(normal);
    }
  }

  spdlog::debug("Scattered {} points on surface", count);
}

// --- AttributeWrangleNode ---

AttributeWrangleNode::AttributeWrangleNode() : Node("AttributeWrangle") {}

void AttributeWrangleNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  m_output = *m_inputs[0]->cook();

  if (script.empty()) {
    return;
  }

  // Create a new Lua state for this execution
  sol::state lua;
  lua.open_libraries(sol::lib::base, sol::lib::math, sol::lib::string);

  // Register vec3 type for point manipulation
  lua.new_usertype<glm::vec3>(
      "vec3", sol::constructors<glm::vec3(), glm::vec3(float, float, float)>(),
      "x", &glm::vec3::x, "y", &glm::vec3::y, "z", &glm::vec3::z);

  // Register helper functions
  lua.set_function("length", [](const glm::vec3 &v) { return glm::length(v); });
  lua.set_function("normalize",
                   [](const glm::vec3 &v) { return glm::normalize(v); });
  lua.set_function("dot", [](const glm::vec3 &a, const glm::vec3 &b) {
    return glm::dot(a, b);
  });
  lua.set_function("cross", [](const glm::vec3 &a, const glm::vec3 &b) {
    return glm::cross(a, b);
  });
  lua.set_function("sin", [](float x) { return std::sin(x); });
  lua.set_function("cos", [](float x) { return std::cos(x); });
  lua.set_function("noise", [](float x, float y, float z) {
    // Simple pseudo-noise for demonstration
    return std::sin(x * 12.9898f + y * 78.233f + z * 43.758f) * 43758.5453f;
  });

  size_t numPoints = m_output.numPoints();
  lua["numpt"] = numPoints;

  if (runMode == RunMode::PerPoint) {
    // Run script for each point
    for (size_t i = 0; i < numPoints; ++i) {
      lua["ptnum"] = i;
      lua["P"] = m_output.P[i];

      if (i < m_output.N.size()) {
        lua["N"] = m_output.N[i];
      }

      try {
        lua.script(script);

        // Read back modified values
        m_output.P[i] = lua["P"].get<glm::vec3>();
        if (i < m_output.N.size() && lua["N"].valid()) {
          m_output.N[i] = lua["N"].get<glm::vec3>();
        }
      } catch (const sol::error &e) {
        spdlog::error("Lua error at point {}: {}", i, e.what());
        break;
      }
    }
  } else {
    // Run script once with access to all points
    // Create Lua tables for P and N arrays
    sol::table P_table = lua.create_table();
    sol::table N_table = lua.create_table();

    for (size_t i = 0; i < numPoints; ++i) {
      P_table[i + 1] = m_output.P[i]; // Lua is 1-indexed
      if (i < m_output.N.size()) {
        N_table[i + 1] = m_output.N[i];
      }
    }

    lua["P"] = P_table;
    lua["N"] = N_table;

    try {
      lua.script(script);

      // Read back modified values
      for (size_t i = 0; i < numPoints; ++i) {
        if (lua["P"][i + 1].valid()) {
          m_output.P[i] = lua["P"][i + 1].get<glm::vec3>();
        }
        if (i < m_output.N.size() && lua["N"][i + 1].valid()) {
          m_output.N[i] = lua["N"][i + 1].get<glm::vec3>();
        }
      }
    } catch (const sol::error &e) {
      spdlog::error("Lua error: {}", e.what());
    }
  }

  spdlog::debug("AttributeWrangle executed on {} points", numPoints);
}

// --- HeightfieldNode ---

HeightfieldNode::HeightfieldNode(int resolution, float size)
    : Node("Heightfield"), resolutionX(resolution), resolutionZ(resolution),
      sizeX(size), sizeZ(size) {}

void HeightfieldNode::doCook() {
  // Create heightfield grid
  m_output.P.clear();
  m_output.N.clear();
  m_output.uv.clear();
  m_output.indices.clear();

  // Generate height values using noise
  std::vector<float> heights(resolutionX * resolutionZ, 0.0f);

  if (enableNoise) {
    for (int z = 0; z < resolutionZ; ++z) {
      for (int x = 0; x < resolutionX; ++x) {
        float wx = static_cast<float>(x) / resolutionX * sizeX;
        float wz = static_cast<float>(z) / resolutionZ * sizeZ;

        // FBM noise
        float value = 0.0f;
        float amp = 1.0f;
        float freq = noiseFrequency;
        float maxAmp = 0.0f;

        for (int o = 0; o < noiseOctaves; ++o) {
          // Simple hash-based noise
          int ix = static_cast<int>(std::floor(wx * freq));
          int iz = static_cast<int>(std::floor(wz * freq));
          float fx = wx * freq - ix;
          float fz = wz * freq - iz;
          fx = fx * fx * (3.0f - 2.0f * fx);
          fz = fz * fz * (3.0f - 2.0f * fz);

          int n = ix + iz * 57 + noiseSeed;
          auto hash = [](int n) -> float {
            n = (n << 13) ^ n;
            return (1.0f -
                    ((n * (n * n * 15731 + 789221) + 1376312589) & 0x7fffffff) /
                        1073741824.0f);
          };

          float a = hash(n);
          float b = hash(n + 1);
          float c = hash(n + 57);
          float d = hash(n + 58);
          float noise =
              a + (b - a) * fx + (c - a) * fz + (a - b - c + d) * fx * fz;

          value += noise * amp;
          maxAmp += amp;
          amp *= 0.5f;
          freq *= 2.0f;
        }

        heights[z * resolutionX + x] = (value / maxAmp) * noiseAmplitude;
      }
    }
  }

  // Simple erosion if enabled
  if (enableErosion) {
    spdlog::debug("HeightfieldNode: running {} erosion iterations",
                  erosionIterations);
    // Simplified thermal erosion
    float talusAngle = 45.0f;
    float maxDelta =
        std::tan(talusAngle * 3.14159f / 180.0f) * (sizeX / resolutionX);

    for (int iter = 0; iter < erosionIterations; ++iter) {
      for (int z = 1; z < resolutionZ - 1; ++z) {
        for (int x = 1; x < resolutionX - 1; ++x) {
          int idx = z * resolutionX + x;
          float h = heights[idx];

          int dx[] = {-1, 0, 1, 0};
          int dz[] = {0, -1, 0, 1};

          for (int d = 0; d < 4; ++d) {
            int ni = (z + dz[d]) * resolutionX + (x + dx[d]);
            float hn = heights[ni];
            float delta = h - hn;
            if (delta > maxDelta) {
              float transfer = (delta - maxDelta) * 0.5f;
              heights[idx] -= transfer * 0.5f;
              heights[ni] += transfer * 0.5f;
            }
          }
        }
      }
    }
  }

  // Generate mesh from heightfield
  int step = std::max(1, lodLevel);
  for (int z = 0; z < resolutionZ; z += step) {
    for (int x = 0; x < resolutionX; x += step) {
      float wx = (static_cast<float>(x) / (resolutionX - 1) - 0.5f) * sizeX;
      float wz = (static_cast<float>(z) / (resolutionZ - 1) - 0.5f) * sizeZ;
      float h = heights[z * resolutionX + x];

      m_output.P.push_back(glm::vec3(wx, h, wz));
      m_output.uv.push_back(glm::vec2(static_cast<float>(x) / resolutionX,
                                      static_cast<float>(z) / resolutionZ));
    }
  }

  // Generate indices and normals
  int cols = (resolutionX + step - 1) / step;
  int rows = (resolutionZ + step - 1) / step;

  for (int z = 0; z < rows - 1; ++z) {
    for (int x = 0; x < cols - 1; ++x) {
      uint32_t i0 = z * cols + x;
      uint32_t i1 = i0 + 1;
      uint32_t i2 = i0 + cols;
      uint32_t i3 = i2 + 1;

      m_output.indices.push_back(i0);
      m_output.indices.push_back(i2);
      m_output.indices.push_back(i1);
      m_output.indices.push_back(i1);
      m_output.indices.push_back(i2);
      m_output.indices.push_back(i3);
    }
  }

  // Compute normals
  m_output.N.resize(m_output.P.size(), glm::vec3(0, 1, 0));
  float cellSize = sizeX / resolutionX * step;

  for (size_t i = 0; i < m_output.P.size(); ++i) {
    int x = i % cols;
    int z = i / cols;

    float hL = (x > 0) ? m_output.P[z * cols + x - 1].y : m_output.P[i].y;
    float hR =
        (x < cols - 1) ? m_output.P[z * cols + x + 1].y : m_output.P[i].y;
    float hD = (z > 0) ? m_output.P[(z - 1) * cols + x].y : m_output.P[i].y;
    float hU =
        (z < rows - 1) ? m_output.P[(z + 1) * cols + x].y : m_output.P[i].y;

    m_output.N[i] =
        glm::normalize(glm::vec3(hL - hR, 2.0f * cellSize, hD - hU));
  }

  spdlog::info("HeightfieldNode: generated {}x{} terrain, {} vertices",
               resolutionX, resolutionZ, m_output.P.size());
}

// --- HeightfieldErodeNode ---

HeightfieldErodeNode::HeightfieldErodeNode() : Node("HeightfieldErode") {}

void HeightfieldErodeNode::doCook() {
  if (m_inputs.empty())
    return;

  Geometry *inputGeo = m_inputs[0]->cook();
  m_output = *inputGeo;

  if (type == ErosionType::Hydraulic && useGPU && m_gpuManager &&
      m_gpuManager->device != VK_NULL_HANDLE) {
    // Detect resolution
    int res = static_cast<int>(std::sqrt(m_output.P.size()));
    if (res * res != m_output.P.size()) {
      spdlog::warn("HeightfieldErodeNode: Input geometry is not a square grid. "
                   "Skipping GPU erosion.");
      return;
    }

    std::vector<float> heights(m_output.P.size());
    for (size_t i = 0; i < m_output.P.size(); ++i)
      heights[i] = m_output.P[i].y;

    GPUHeightfieldErosion gpuEros(*m_gpuManager);
    gpuEros.initialize(res, res);
    gpuEros.uploadHeight(heights);

    // Run simulation steps
    float dt = 0.1f;
    for (int i = 0; i < iterations / 10; ++i) {
      gpuEros.step(dt, 0.01f, 1.0f, 1.0f, 9.81f, sedimentCapacity, erosionRate,
                   0.05f, 0.02f);
    }

    gpuEros.downloadHeight(heights);
    for (size_t i = 0; i < m_output.P.size(); ++i)
      m_output.P[i].y = heights[i];

    // Recompute normals
    spdlog::info("HeightfieldErodeNode: GPU erosion completed ({}x{} grid)",
                 res, res);
  } else {
    spdlog::debug("HeightfieldErodeNode: CPU erosion");
  }
}

// --- TerrainScatterNode ---

TerrainScatterNode::TerrainScatterNode() : Node("TerrainScatter") {}

void TerrainScatterNode::doCook() {
  if (m_inputs.empty())
    return;
  m_output = *m_inputs[0]->cook();

  // Add scatter points as a separate point cloud in detail attrib
  spdlog::debug("TerrainScatterNode: scatter applied (placeholder)");
}

// --- OceanSpectrumNode ---

OceanSpectrumNode::OceanSpectrumNode(int res, float sz)
    : Node("OceanSpectrum"), resolution(res), size(sz) {}

void OceanSpectrumNode::doCook() {
  m_output.P.clear();
  m_output.N.clear();
  m_output.indices.clear();

  // Generate simple wave mesh
  for (int z = 0; z < resolution; ++z) {
    for (int x = 0; x < resolution; ++x) {
      float wx = static_cast<float>(x) / resolution * size - size * 0.5f;
      float wz = static_cast<float>(z) / resolution * size - size * 0.5f;

      // Simple Gerstner wave approximation
      float k = 2.0f * 3.14159f / (size * 0.1f);
      float omega = std::sqrt(9.81f * k);
      float A = windSpeed * 0.01f;

      float phase =
          k * (wx * windDirection.x + wz * windDirection.y) - omega * time;
      float h = A * std::sin(phase);

      m_output.P.push_back(glm::vec3(wx, h, wz));
      m_output.N.push_back(glm::normalize(
          glm::vec3(-A * k * std::cos(phase) * windDirection.x, 1.0f,
                    -A * k * std::cos(phase) * windDirection.y)));
    }
  }

  // Generate indices
  for (int z = 0; z < resolution - 1; ++z) {
    for (int x = 0; x < resolution - 1; ++x) {
      uint32_t i0 = z * resolution + x;
      uint32_t i1 = i0 + 1;
      uint32_t i2 = i0 + resolution;
      uint32_t i3 = i2 + 1;

      m_output.indices.push_back(i0);
      m_output.indices.push_back(i2);
      m_output.indices.push_back(i1);
      m_output.indices.push_back(i1);
      m_output.indices.push_back(i2);
      m_output.indices.push_back(i3);
    }
  }

  spdlog::debug("OceanSpectrumNode: generated {}x{} ocean mesh", resolution,
                resolution);
}

// --- HairGenerateNode ---

HairGenerateNode::HairGenerateNode() : Node("HairGenerate") {}

void HairGenerateNode::doCook() {
  if (m_inputs.empty())
    return;

  const Geometry *scalp = m_inputs[0]->cook();
  m_output.P.clear();
  m_output.indices.clear();

  std::mt19937 rng(seed);
  std::uniform_real_distribution<float> dist(0.0f, 1.0f);

  // Generate hair strands as polylines
  int numScalpPoints = scalp->P.size();
  if (numScalpPoints == 0)
    return;

  for (int h = 0; h < hairCount; ++h) {
    // Pick random point on scalp
    int rootIdx = static_cast<int>(dist(rng) * numScalpPoints) % numScalpPoints;
    glm::vec3 rootPos = scalp->P[rootIdx];
    glm::vec3 normal =
        (rootIdx < scalp->N.size()) ? scalp->N[rootIdx] : glm::vec3(0, 1, 0);

    float hairLen = length * (1.0f + (dist(rng) - 0.5f) * lengthVariation);
    float segLen = hairLen / segmentsPerHair;

    uint32_t baseIdx = m_output.P.size();

    // Generate segments
    glm::vec3 pos = rootPos;
    glm::vec3 dir = normal;

    for (int s = 0; s <= segmentsPerHair; ++s) {
      m_output.P.push_back(pos);

      if (s > 0) {
        m_output.indices.push_back(baseIdx + s - 1);
        m_output.indices.push_back(baseIdx + s);
      }

      // Add some curl/noise
      dir += glm::vec3((dist(rng) - 0.5f) * 0.1f,
                       -0.05f, // gravity
                       (dist(rng) - 0.5f) * 0.1f);
      dir = glm::normalize(dir);
      pos += dir * segLen;
    }
  }

  m_output.N.resize(m_output.P.size(), glm::vec3(0, 1, 0));
  spdlog::info("HairGenerateNode: generated {} hairs, {} points", hairCount,
               m_output.P.size());
}

} // namespace kinetix
