#include "VOPNodes.h"
#include <algorithm>
#include <cmath>
#include <queue>
#include <spdlog/spdlog.h>
#include <sstream>

namespace kinetix {

// --- VOPNode Base ---

VOPNode::VOPNode(const std::string &name) : name(name) {}

void VOPNode::addInput(const std::string &name, VOPDataType type,
                       VOPValue defaultVal) {
  VOPConnector c;
  c.name = name;
  c.type = type;
  c.defaultValue = defaultVal;
  inputs.push_back(c);
}

void VOPNode::addOutput(const std::string &name, VOPDataType type) {
  VOPConnector c;
  c.name = name;
  c.type = type;
  outputs.push_back(c);
}

// --- Math VOPs ---

AddVOP::AddVOP() : VOPNode("Add") {
  addInput("A", VOPDataType::Vec3, glm::vec3(0));
  addInput("B", VOPDataType::Vec3, glm::vec3(0));
  addOutput("Result", VOPDataType::Vec3);
}

void AddVOP::evaluate(const std::vector<VOPValue> &in,
                      std::vector<VOPValue> &out) {
  auto a = std::get<glm::vec3>(in[0]);
  auto b = std::get<glm::vec3>(in[1]);
  out.push_back(a + b);
}

std::string AddVOP::generateCode(const std::vector<std::string> &in,
                                 std::vector<std::string> &out) {
  std::string varName = "add_" + std::to_string(id);
  out.push_back(varName);
  return "vec3 " + varName + " = " + in[0] + " + " + in[1] + ";\n";
}

MultiplyVOP::MultiplyVOP() : VOPNode("Multiply") {
  addInput("A", VOPDataType::Vec3, glm::vec3(1));
  addInput("B", VOPDataType::Float, 1.0f);
  addOutput("Result", VOPDataType::Vec3);
}

void MultiplyVOP::evaluate(const std::vector<VOPValue> &in,
                           std::vector<VOPValue> &out) {
  auto a = std::get<glm::vec3>(in[0]);
  auto b = std::get<float>(in[1]);
  out.push_back(a * b);
}

std::string MultiplyVOP::generateCode(const std::vector<std::string> &in,
                                      std::vector<std::string> &out) {
  std::string varName = "mul_" + std::to_string(id);
  out.push_back(varName);
  return "vec3 " + varName + " = " + in[0] + " * " + in[1] + ";\n";
}

DotVOP::DotVOP() : VOPNode("Dot") {
  addInput("A", VOPDataType::Vec3, glm::vec3(0));
  addInput("B", VOPDataType::Vec3, glm::vec3(0));
  addOutput("Result", VOPDataType::Float);
}

void DotVOP::evaluate(const std::vector<VOPValue> &in,
                      std::vector<VOPValue> &out) {
  auto a = std::get<glm::vec3>(in[0]);
  auto b = std::get<glm::vec3>(in[1]);
  out.push_back(glm::dot(a, b));
}

std::string DotVOP::generateCode(const std::vector<std::string> &in,
                                 std::vector<std::string> &out) {
  std::string varName = "dot_" + std::to_string(id);
  out.push_back(varName);
  return "float " + varName + " = dot(" + in[0] + ", " + in[1] + ");\n";
}

NormalizeVOP::NormalizeVOP() : VOPNode("Normalize") {
  addInput("Vector", VOPDataType::Vec3, glm::vec3(0, 1, 0));
  addOutput("Result", VOPDataType::Vec3);
}

void NormalizeVOP::evaluate(const std::vector<VOPValue> &in,
                            std::vector<VOPValue> &out) {
  auto v = std::get<glm::vec3>(in[0]);
  out.push_back(glm::normalize(v));
}

std::string NormalizeVOP::generateCode(const std::vector<std::string> &in,
                                       std::vector<std::string> &out) {
  std::string varName = "norm_" + std::to_string(id);
  out.push_back(varName);
  return "vec3 " + varName + " = normalize(" + in[0] + ");\n";
}

LerpVOP::LerpVOP() : VOPNode("Lerp") {
  addInput("A", VOPDataType::Vec3, glm::vec3(0));
  addInput("B", VOPDataType::Vec3, glm::vec3(1));
  addInput("T", VOPDataType::Float, 0.5f);
  addOutput("Result", VOPDataType::Vec3);
}

void LerpVOP::evaluate(const std::vector<VOPValue> &in,
                       std::vector<VOPValue> &out) {
  auto a = std::get<glm::vec3>(in[0]);
  auto b = std::get<glm::vec3>(in[1]);
  auto t = std::get<float>(in[2]);
  out.push_back(glm::mix(a, b, t));
}

std::string LerpVOP::generateCode(const std::vector<std::string> &in,
                                  std::vector<std::string> &out) {
  std::string varName = "lerp_" + std::to_string(id);
  out.push_back(varName);
  return "vec3 " + varName + " = mix(" + in[0] + ", " + in[1] + ", " + in[2] +
         ");\n";
}

ClampVOP::ClampVOP() : VOPNode("Clamp") {
  addInput("Value", VOPDataType::Float, 0.5f);
  addInput("Min", VOPDataType::Float, 0.0f);
  addInput("Max", VOPDataType::Float, 1.0f);
  addOutput("Result", VOPDataType::Float);
}

void ClampVOP::evaluate(const std::vector<VOPValue> &in,
                        std::vector<VOPValue> &out) {
  auto v = std::get<float>(in[0]);
  auto minV = std::get<float>(in[1]);
  auto maxV = std::get<float>(in[2]);
  out.push_back(std::clamp(v, minV, maxV));
}

std::string ClampVOP::generateCode(const std::vector<std::string> &in,
                                   std::vector<std::string> &out) {
  std::string varName = "clamp_" + std::to_string(id);
  out.push_back(varName);
  return "float " + varName + " = clamp(" + in[0] + ", " + in[1] + ", " +
         in[2] + ");\n";
}

// --- Noise VOPs ---

// Simple hash function for noise
static float hash(float n) {
  return std::fmod(std::sin(n) * 43758.5453f, 1.0f);
}

static float perlin3D(glm::vec3 p) {
  glm::vec3 i = glm::floor(p);
  glm::vec3 f = glm::fract(p);
  f = f * f * (3.0f - 2.0f * f); // Smoothstep

  float n = i.x + i.y * 57.0f + i.z * 113.0f;
  return glm::mix(
      glm::mix(glm::mix(hash(n), hash(n + 1.0f), f.x),
               glm::mix(hash(n + 57.0f), hash(n + 58.0f), f.x), f.y),
      glm::mix(glm::mix(hash(n + 113.0f), hash(n + 114.0f), f.x),
               glm::mix(hash(n + 170.0f), hash(n + 171.0f), f.x), f.y),
      f.z);
}

PerlinNoiseVOP::PerlinNoiseVOP() : VOPNode("Perlin Noise") {
  addInput("Position", VOPDataType::Vec3, glm::vec3(0));
  addInput("Frequency", VOPDataType::Float, 1.0f);
  addInput("Octaves", VOPDataType::Int, 4);
  addOutput("Noise", VOPDataType::Float);
  addOutput("Noise3D", VOPDataType::Vec3);
}

void PerlinNoiseVOP::evaluate(const std::vector<VOPValue> &in,
                              std::vector<VOPValue> &out) {
  auto pos = std::get<glm::vec3>(in[0]);
  auto freq = std::get<float>(in[1]);
  auto octaves = std::get<int>(in[2]);

  float value = 0.0f;
  float amplitude = 1.0f;
  float maxValue = 0.0f;
  glm::vec3 p = pos * freq;

  for (int i = 0; i < octaves; ++i) {
    value += perlin3D(p) * amplitude;
    maxValue += amplitude;
    amplitude *= 0.5f;
    p *= 2.0f;
  }

  float noise = value / maxValue;
  out.push_back(noise);
  out.push_back(glm::vec3(noise));
}

std::string PerlinNoiseVOP::generateCode(const std::vector<std::string> &in,
                                         std::vector<std::string> &out) {
  std::string varName = "pnoise_" + std::to_string(id);
  out.push_back(varName);
  out.push_back(varName + "_3d");

  std::stringstream ss;
  ss << "float " << varName << " = fbm(" << in[0] << " * " << in[1] << ", "
     << in[2] << ");\n";
  ss << "vec3 " << varName << "_3d = vec3(" << varName << ");\n";
  return ss.str();
}

SimplexNoiseVOP::SimplexNoiseVOP() : VOPNode("Simplex Noise") {
  addInput("Position", VOPDataType::Vec3, glm::vec3(0));
  addInput("Frequency", VOPDataType::Float, 1.0f);
  addOutput("Noise", VOPDataType::Float);
}

void SimplexNoiseVOP::evaluate(const std::vector<VOPValue> &in,
                               std::vector<VOPValue> &out) {
  auto pos = std::get<glm::vec3>(in[0]);
  auto freq = std::get<float>(in[1]);
  float noise = perlin3D(pos * freq); // Simplified - use perlin for now
  out.push_back(noise);
}

std::string SimplexNoiseVOP::generateCode(const std::vector<std::string> &in,
                                          std::vector<std::string> &out) {
  std::string varName = "snoise_" + std::to_string(id);
  out.push_back(varName);
  return "float " + varName + " = snoise(" + in[0] + " * " + in[1] + ");\n";
}

WorleyNoiseVOP::WorleyNoiseVOP() : VOPNode("Worley Noise") {
  addInput("Position", VOPDataType::Vec3, glm::vec3(0));
  addInput("Frequency", VOPDataType::Float, 1.0f);
  addOutput("F1", VOPDataType::Float);
  addOutput("F2", VOPDataType::Float);
}

void WorleyNoiseVOP::evaluate(const std::vector<VOPValue> &in,
                              std::vector<VOPValue> &out) {
  auto pos = std::get<glm::vec3>(in[0]);
  auto freq = std::get<float>(in[1]);

  glm::vec3 p = pos * freq;
  glm::vec3 cell = glm::floor(p);

  float f1 = 1e10f, f2 = 1e10f;

  for (int z = -1; z <= 1; ++z) {
    for (int y = -1; y <= 1; ++y) {
      for (int x = -1; x <= 1; ++x) {
        glm::vec3 neighbor = cell + glm::vec3(x, y, z);
        glm::vec3 point =
            neighbor + glm::vec3(hash(neighbor.x + neighbor.y * 57.0f +
                                      neighbor.z * 113.0f),
                                 hash(neighbor.x * 2.0f + neighbor.y * 57.0f +
                                      neighbor.z * 113.0f),
                                 hash(neighbor.x * 3.0f + neighbor.y * 57.0f +
                                      neighbor.z * 113.0f));
        float d = glm::distance(p, point);
        if (d < f1) {
          f2 = f1;
          f1 = d;
        } else if (d < f2) {
          f2 = d;
        }
      }
    }
  }

  out.push_back(f1);
  out.push_back(f2);
}

std::string WorleyNoiseVOP::generateCode(const std::vector<std::string> &in,
                                         std::vector<std::string> &out) {
  std::string var1 = "worley_f1_" + std::to_string(id);
  std::string var2 = "worley_f2_" + std::to_string(id);
  out.push_back(var1);
  out.push_back(var2);

  std::stringstream ss;
  ss << "vec2 worley_" << id << " = worley(" << in[0] << " * " << in[1]
     << ");\n";
  ss << "float " << var1 << " = worley_" << id << ".x;\n";
  ss << "float " << var2 << " = worley_" << id << ".y;\n";
  return ss.str();
}

// --- Attribute VOPs ---

BindVOP::BindVOP() : VOPNode("Bind") { addOutput("Value", VOPDataType::Vec3); }

void BindVOP::evaluate(const std::vector<VOPValue> &in,
                       std::vector<VOPValue> &out) {
  // Would read from geometry context
  out.push_back(glm::vec3(0));
}

std::string BindVOP::generateCode(const std::vector<std::string> &in,
                                  std::vector<std::string> &out) {
  out.push_back(attributeName);
  return ""; // Attribute is directly available
}

ExportVOP::ExportVOP() : VOPNode("Export") {
  addInput("Value", VOPDataType::Vec3, glm::vec3(1));
}

void ExportVOP::evaluate(const std::vector<VOPValue> &in,
                         std::vector<VOPValue> &out) {
  // Would write to geometry context
}

std::string ExportVOP::generateCode(const std::vector<std::string> &in,
                                    std::vector<std::string> &out) {
  return attributeName + " = " + in[0] + ";\n";
}

// --- Shader Output ---

SurfaceOutputVOP::SurfaceOutputVOP() : VOPNode("Surface Output") {
  addInput("Albedo", VOPDataType::Color, glm::vec3(0.8f));
  addInput("Normal", VOPDataType::Vec3, glm::vec3(0, 0, 1));
  addInput("Metallic", VOPDataType::Float, 0.0f);
  addInput("Roughness", VOPDataType::Float, 0.5f);
  addInput("Emission", VOPDataType::Color, glm::vec3(0));
  addInput("Alpha", VOPDataType::Float, 1.0f);
}

void SurfaceOutputVOP::evaluate(const std::vector<VOPValue> &in,
                                std::vector<VOPValue> &out) {
  // Terminal node - no output
}

std::string SurfaceOutputVOP::generateCode(const std::vector<std::string> &in,
                                           std::vector<std::string> &out) {
  std::stringstream ss;
  ss << "outAlbedo = " << in[0] << ";\n";
  ss << "outNormal = " << in[1] << ";\n";
  ss << "outMetallic = " << in[2] << ";\n";
  ss << "outRoughness = " << in[3] << ";\n";
  ss << "outEmission = " << in[4] << ";\n";
  ss << "outAlpha = " << in[5] << ";\n";
  return ss.str();
}

// --- VOPNetwork ---

VOPNetwork::VOPNetwork(const std::string &name) : name(name) {}

int VOPNetwork::addNode(std::unique_ptr<VOPNode> node) {
  int id = m_nextId++;
  node->id = id;
  m_nodes[id] = std::move(node);
  return id;
}

void VOPNetwork::removeNode(int nodeId) {
  m_nodes.erase(nodeId);

  // Remove connections to/from this node
  m_connections.erase(std::remove_if(m_connections.begin(), m_connections.end(),
                                     [nodeId](const VOPConnection &c) {
                                       return c.sourceNodeId == nodeId ||
                                              c.destNodeId == nodeId;
                                     }),
                      m_connections.end());
}

VOPNode *VOPNetwork::getNode(int nodeId) {
  auto it = m_nodes.find(nodeId);
  return it != m_nodes.end() ? it->second.get() : nullptr;
}

bool VOPNetwork::connect(int sourceNode, int sourceOutput, int destNode,
                         int destInput) {
  VOPNode *src = getNode(sourceNode);
  VOPNode *dst = getNode(destNode);

  if (!src || !dst)
    return false;
  if (sourceOutput >= src->outputs.size() || destInput >= dst->inputs.size())
    return false;

  // Disconnect existing connection to this input
  disconnect(destNode, destInput);

  dst->inputs[destInput].connected = true;
  dst->inputs[destInput].sourceNode = src;
  dst->inputs[destInput].sourceOutputIndex = sourceOutput;

  m_connections.push_back({sourceNode, sourceOutput, destNode, destInput});
  return true;
}

void VOPNetwork::disconnect(int destNode, int destInput) {
  VOPNode *dst = getNode(destNode);
  if (dst && destInput < dst->inputs.size()) {
    dst->inputs[destInput].connected = false;
    dst->inputs[destInput].sourceNode = nullptr;
  }

  m_connections.erase(
      std::remove_if(m_connections.begin(), m_connections.end(),
                     [destNode, destInput](const VOPConnection &c) {
                       return c.destNodeId == destNode &&
                              c.destInputIndex == destInput;
                     }),
      m_connections.end());
}

std::vector<int> VOPNetwork::topologicalSort() {
  std::unordered_map<int, int> inDegree;
  for (auto &[id, _] : m_nodes)
    inDegree[id] = 0;

  for (const auto &c : m_connections) {
    inDegree[c.destNodeId]++;
  }

  std::queue<int> q;
  for (auto &[id, deg] : inDegree) {
    if (deg == 0)
      q.push(id);
  }

  std::vector<int> sorted;
  while (!q.empty()) {
    int id = q.front();
    q.pop();
    sorted.push_back(id);

    for (const auto &c : m_connections) {
      if (c.sourceNodeId == id) {
        if (--inDegree[c.destNodeId] == 0) {
          q.push(c.destNodeId);
        }
      }
    }
  }

  return sorted;
}

std::vector<VOPValue> VOPNetwork::gatherInputs(VOPNode *node) {
  std::vector<VOPValue> values;
  for (auto &input : node->inputs) {
    if (input.connected && input.sourceNode) {
      // Get from source's cached output
      values.push_back(input.defaultValue); // Simplified
    } else {
      values.push_back(input.defaultValue);
    }
  }
  return values;
}

void VOPNetwork::evaluate() {
  auto order = topologicalSort();

  for (int nodeId : order) {
    VOPNode *node = getNode(nodeId);
    if (!node)
      continue;

    auto inputs = gatherInputs(node);
    std::vector<VOPValue> outputs;
    node->evaluate(inputs, outputs);
  }
}

std::string VOPNetwork::generateShaderCode() {
  std::stringstream code;
  auto order = topologicalSort();

  for (int nodeId : order) {
    VOPNode *node = getNode(nodeId);
    if (!node)
      continue;

    std::vector<std::string> inputVars;
    for (auto &input : node->inputs) {
      if (input.connected && input.sourceNode) {
        inputVars.push_back("out_" + std::to_string(input.sourceNode->id) +
                            "_" + std::to_string(input.sourceOutputIndex));
      } else {
        // Use default value
        inputVars.push_back("vec3(0.0)"); // Simplified
      }
    }

    std::vector<std::string> outputVars;
    std::string nodeCode = node->generateCode(inputVars, outputVars);
    code << nodeCode;
  }

  return code.str();
}

std::vector<VOPNode *> VOPNetwork::allNodes() {
  std::vector<VOPNode *> result;
  for (auto &[_, node] : m_nodes) {
    result.push_back(node.get());
  }
  return result;
}

VOPNode *VOPNetwork::getOutputNode() {
  for (auto &[_, node] : m_nodes) {
    if (dynamic_cast<SurfaceOutputVOP *>(node.get())) {
      return node.get();
    }
  }
  return nullptr;
}

// --- VOPFactory ---

VOPFactory &VOPFactory::instance() {
  static VOPFactory factory;
  return factory;
}

std::unique_ptr<VOPNode> VOPFactory::createNode(const std::string &typeName) {
  auto it = m_creators.find(typeName);
  if (it != m_creators.end()) {
    return it->second();
  }
  return nullptr;
}

std::vector<std::string> VOPFactory::listTypes() const {
  std::vector<std::string> result;
  for (const auto &[name, _] : m_creators) {
    result.push_back(name);
  }
  return result;
}

std::vector<std::string>
VOPFactory::listTypesByCategory(const std::string &category) const {
  std::vector<std::string> result;
  for (const auto &[name, creator] : m_creators) {
    auto node = creator();
    if (node->category() == category) {
      result.push_back(name);
    }
  }
  return result;
}

void VOPFactory::registerBuiltins() {
  registerNode<AddVOP>("Add");
  registerNode<MultiplyVOP>("Multiply");
  registerNode<DotVOP>("Dot");
  registerNode<NormalizeVOP>("Normalize");
  registerNode<LerpVOP>("Lerp");
  registerNode<ClampVOP>("Clamp");
  registerNode<PerlinNoiseVOP>("Perlin Noise");
  registerNode<SimplexNoiseVOP>("Simplex Noise");
  registerNode<WorleyNoiseVOP>("Worley Noise");
  registerNode<BindVOP>("Bind");
  registerNode<ExportVOP>("Export");
  registerNode<SurfaceOutputVOP>("Surface Output");

  spdlog::info("VOPFactory: registered {} built-in types", m_creators.size());
}

} // namespace kinetix
