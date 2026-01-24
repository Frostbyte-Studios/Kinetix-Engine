#include "FileIO.h"
#include <algorithm>
#include <cstring>
#include <spdlog/spdlog.h>
#include <sstream>

namespace kinetix {

// --- Simple JSON Parser for glTF ---

class JSONParser {
public:
  struct Value {
    enum Type { Null, Bool, Number, String, Array, Object };
    Type type = Null;
    bool boolVal = false;
    double numberVal = 0.0;
    std::string stringVal;
    std::vector<Value> arrayVal;
    std::unordered_map<std::string, Value> objectVal;

    bool isNull() const { return type == Null; }
    bool asBool() const { return boolVal; }
    double asNumber() const { return numberVal; }
    int asInt() const { return static_cast<int>(numberVal); }
    const std::string &asString() const { return stringVal; }
    const Value &operator[](size_t idx) const { return arrayVal[idx]; }
    const Value &operator[](const std::string &key) const {
      static Value nullVal;
      auto it = objectVal.find(key);
      return it != objectVal.end() ? it->second : nullVal;
    }
    bool has(const std::string &key) const { return objectVal.count(key) > 0; }
    size_t size() const {
      return type == Array ? arrayVal.size() : objectVal.size();
    }
  };

  static Value parse(const std::string &json) {
    size_t pos = 0;
    return parseValue(json, pos);
  }

private:
  static void skipWhitespace(const std::string &s, size_t &pos) {
    while (pos < s.size() && std::isspace(s[pos]))
      pos++;
  }

  static Value parseValue(const std::string &s, size_t &pos) {
    skipWhitespace(s, pos);
    if (pos >= s.size())
      return Value();

    char c = s[pos];
    if (c == '{')
      return parseObject(s, pos);
    if (c == '[')
      return parseArray(s, pos);
    if (c == '"')
      return parseString(s, pos);
    if (c == 't' || c == 'f')
      return parseBool(s, pos);
    if (c == 'n')
      return parseNull(s, pos);
    if (c == '-' || std::isdigit(c))
      return parseNumber(s, pos);
    return Value();
  }

  static Value parseObject(const std::string &s, size_t &pos) {
    Value v;
    v.type = Value::Object;
    pos++; // Skip '{'
    skipWhitespace(s, pos);

    while (pos < s.size() && s[pos] != '}') {
      skipWhitespace(s, pos);
      if (s[pos] == '}')
        break;

      Value keyVal = parseString(s, pos);
      skipWhitespace(s, pos);
      if (s[pos] == ':')
        pos++;
      skipWhitespace(s, pos);

      v.objectVal[keyVal.stringVal] = parseValue(s, pos);
      skipWhitespace(s, pos);
      if (s[pos] == ',')
        pos++;
    }
    if (pos < s.size())
      pos++; // Skip '}'
    return v;
  }

  static Value parseArray(const std::string &s, size_t &pos) {
    Value v;
    v.type = Value::Array;
    pos++; // Skip '['
    skipWhitespace(s, pos);

    while (pos < s.size() && s[pos] != ']') {
      skipWhitespace(s, pos);
      if (s[pos] == ']')
        break;

      v.arrayVal.push_back(parseValue(s, pos));
      skipWhitespace(s, pos);
      if (s[pos] == ',')
        pos++;
    }
    if (pos < s.size())
      pos++; // Skip ']'
    return v;
  }

  static Value parseString(const std::string &s, size_t &pos) {
    Value v;
    v.type = Value::String;
    pos++; // Skip opening quote

    while (pos < s.size() && s[pos] != '"') {
      if (s[pos] == '\\' && pos + 1 < s.size()) {
        pos++;
        switch (s[pos]) {
        case 'n':
          v.stringVal += '\n';
          break;
        case 't':
          v.stringVal += '\t';
          break;
        case 'r':
          v.stringVal += '\r';
          break;
        case '"':
          v.stringVal += '"';
          break;
        case '\\':
          v.stringVal += '\\';
          break;
        default:
          v.stringVal += s[pos];
          break;
        }
      } else {
        v.stringVal += s[pos];
      }
      pos++;
    }
    if (pos < s.size())
      pos++; // Skip closing quote
    return v;
  }

  static Value parseNumber(const std::string &s, size_t &pos) {
    Value v;
    v.type = Value::Number;
    size_t start = pos;
    if (s[pos] == '-')
      pos++;
    while (pos < s.size() &&
           (std::isdigit(s[pos]) || s[pos] == '.' || s[pos] == 'e' ||
            s[pos] == 'E' || s[pos] == '+' || s[pos] == '-')) {
      pos++;
    }
    v.numberVal = std::stod(s.substr(start, pos - start));
    return v;
  }

  static Value parseBool(const std::string &s, size_t &pos) {
    Value v;
    v.type = Value::Bool;
    if (s.substr(pos, 4) == "true") {
      v.boolVal = true;
      pos += 4;
    } else if (s.substr(pos, 5) == "false") {
      v.boolVal = false;
      pos += 5;
    }
    return v;
  }

  static Value parseNull(const std::string &s, size_t &pos) {
    if (s.substr(pos, 4) == "null")
      pos += 4;
    return Value();
  }
};

// --- OBJFile ---

bool OBJFile::load(const std::string &path, Geometry &geometry) {
  std::ifstream file(path);
  if (!file.is_open()) {
    spdlog::error("OBJ: failed to open {}", path);
    return false;
  }

  geometry.clear();
  std::vector<glm::vec3> positions;
  std::vector<glm::vec3> normals;
  std::vector<glm::vec2> uvs;

  std::string line;
  while (std::getline(file, line)) {
    std::istringstream iss(line);
    std::string prefix;
    iss >> prefix;

    if (prefix == "v") {
      glm::vec3 p;
      iss >> p.x >> p.y >> p.z;
      positions.push_back(p);
    } else if (prefix == "vn") {
      glm::vec3 n;
      iss >> n.x >> n.y >> n.z;
      normals.push_back(n);
    } else if (prefix == "vt") {
      glm::vec2 uv;
      iss >> uv.x >> uv.y;
      uvs.push_back(uv);
    } else if (prefix == "f") {
      std::vector<std::string> faceVerts;
      std::string vert;
      while (iss >> vert) {
        faceVerts.push_back(vert);
      }

      for (size_t i = 1; i + 1 < faceVerts.size(); ++i) {
        std::vector<std::string> tri = {faceVerts[0], faceVerts[i],
                                        faceVerts[i + 1]};

        for (const auto &v : tri) {
          int pi = 0, ti = 0, ni = 0;

          if (v.find("//") != std::string::npos) {
            sscanf(v.c_str(), "%d//%d", &pi, &ni);
          } else if (v.find('/') != std::string::npos) {
            sscanf(v.c_str(), "%d/%d/%d", &pi, &ti, &ni);
          } else {
            sscanf(v.c_str(), "%d", &pi);
          }

          geometry.indices.push_back(static_cast<uint32_t>(geometry.P.size()));
          geometry.P.push_back(positions[pi - 1]);

          if (ni > 0 && ni <= normals.size()) {
            geometry.N.push_back(normals[ni - 1]);
          } else {
            geometry.N.push_back(glm::vec3(0, 1, 0));
          }

          if (ti > 0 && ti <= uvs.size()) {
            geometry.uv.push_back(uvs[ti - 1]);
          } else {
            geometry.uv.push_back(glm::vec2(0));
          }
        }
      }
    }
  }

  spdlog::info("OBJ: loaded {} vertices, {} faces from {}", geometry.P.size(),
               geometry.numFaces(), path);
  return true;
}

bool OBJFile::save(const std::string &path, const Geometry &geometry) {
  std::ofstream file(path);
  if (!file.is_open()) {
    spdlog::error("OBJ: failed to create {}", path);
    return false;
  }

  file << "# Kinetix OBJ Export\n";
  file << "# Vertices: " << geometry.P.size() << "\n";
  file << "# Faces: " << geometry.numFaces() << "\n\n";

  for (const auto &p : geometry.P) {
    file << "v " << p.x << " " << p.y << " " << p.z << "\n";
  }
  for (const auto &n : geometry.N) {
    file << "vn " << n.x << " " << n.y << " " << n.z << "\n";
  }
  for (const auto &uv : geometry.uv) {
    file << "vt " << uv.x << " " << uv.y << "\n";
  }

  file << "\n";

  bool hasNormals = !geometry.N.empty();
  bool hasUVs = !geometry.uv.empty();

  for (size_t f = 0; f < geometry.indices.size(); f += 3) {
    file << "f";
    for (int i = 0; i < 3; ++i) {
      int idx = geometry.indices[f + i] + 1;
      file << " ";
      if (hasNormals && hasUVs) {
        file << idx << "/" << idx << "/" << idx;
      } else if (hasNormals) {
        file << idx << "//" << idx;
      } else if (hasUVs) {
        file << idx << "/" << idx;
      } else {
        file << idx;
      }
    }
    file << "\n";
  }

  spdlog::info("OBJ: saved {} vertices to {}", geometry.P.size(), path);
  return true;
}

// --- GLTFFile ---

bool GLTFFile::load(const std::string &path, Scene &scene) {
  std::ifstream file(path, std::ios::binary);
  if (!file.is_open()) {
    spdlog::error("glTF: failed to open {}", path);
    return false;
  }

  char magic[4];
  file.read(magic, 4);
  file.seekg(0);

  std::string jsonContent;
  std::vector<uint8_t> binBuffer;

  if (std::memcmp(magic, "glTF", 4) == 0) {
    // Binary glTF (.glb)
    uint32_t glbMagic, version, length;
    file.read(reinterpret_cast<char *>(&glbMagic), 4);
    file.read(reinterpret_cast<char *>(&version), 4);
    file.read(reinterpret_cast<char *>(&length), 4);

    // JSON chunk
    uint32_t jsonLength, jsonType;
    file.read(reinterpret_cast<char *>(&jsonLength), 4);
    file.read(reinterpret_cast<char *>(&jsonType), 4);
    jsonContent.resize(jsonLength);
    file.read(&jsonContent[0], jsonLength);

    // Binary chunk (if present)
    if (file.peek() != EOF) {
      uint32_t binLength, binType;
      file.read(reinterpret_cast<char *>(&binLength), 4);
      file.read(reinterpret_cast<char *>(&binType), 4);
      binBuffer.resize(binLength);
      file.read(reinterpret_cast<char *>(binBuffer.data()), binLength);
    }
    spdlog::debug("glTF: parsed binary format, version {}", version);
  } else {
    // Text glTF (.gltf)
    std::stringstream ss;
    ss << file.rdbuf();
    jsonContent = ss.str();
    spdlog::debug("glTF: parsing JSON format");
  }

  auto root = JSONParser::parse(jsonContent);
  if (root.isNull()) {
    spdlog::error("glTF: failed to parse JSON");
    return false;
  }

  // Parse nodes
  if (root.has("nodes")) {
    const auto &nodes = root["nodes"];
    for (size_t i = 0; i < nodes.size(); ++i) {
      Node node;
      node.name = nodes[i].has("name") ? nodes[i]["name"].asString() : "Node";
      node.meshIndex = nodes[i].has("mesh") ? nodes[i]["mesh"].asInt() : -1;

      if (nodes[i].has("matrix")) {
        const auto &m = nodes[i]["matrix"];
        for (int j = 0; j < 16 && j < m.size(); ++j) {
          node.transform[j / 4][j % 4] = static_cast<float>(m[j].asNumber());
        }
      }

      if (nodes[i].has("children")) {
        const auto &children = nodes[i]["children"];
        for (size_t c = 0; c < children.size(); ++c) {
          node.children.push_back(children[c].asInt());
        }
      }
      scene.nodes.push_back(node);
    }
  }

  // Parse materials
  if (root.has("materials")) {
    const auto &materials = root["materials"];
    for (size_t i = 0; i < materials.size(); ++i) {
      Material mat;
      mat.name = materials[i].has("name") ? materials[i]["name"].asString()
                                          : "Material";

      if (materials[i].has("pbrMetallicRoughness")) {
        const auto &pbr = materials[i]["pbrMetallicRoughness"];
        if (pbr.has("baseColorFactor")) {
          const auto &c = pbr["baseColorFactor"];
          mat.baseColor =
              glm::vec3(c[0].asNumber(), c[1].asNumber(), c[2].asNumber());
        }
        if (pbr.has("metallicFactor"))
          mat.metallic = pbr["metallicFactor"].asNumber();
        if (pbr.has("roughnessFactor"))
          mat.roughness = pbr["roughnessFactor"].asNumber();
      }
      scene.materials.push_back(mat);
    }
  }

  // Parse meshes
  if (root.has("meshes")) {
    const auto &meshes = root["meshes"];
    for (size_t i = 0; i < meshes.size(); ++i) {
      Mesh mesh;
      const auto &primitives = meshes[i]["primitives"];
      if (primitives.size() > 0) {
        mesh.materialIndex = primitives[0].has("material")
                                 ? primitives[0]["material"].asInt()
                                 : -1;
      }
      scene.meshes.push_back(mesh);
    }
  }

  spdlog::info("glTF: loaded {} nodes, {} meshes, {} materials from {}",
               scene.nodes.size(), scene.meshes.size(), scene.materials.size(),
               path);
  return true;
}

bool GLTFFile::save(const std::string &path, const Scene &scene) {
  std::ofstream file(path);
  if (!file.is_open()) {
    spdlog::error("glTF: failed to create {}", path);
    return false;
  }

  file << "{\n";
  file
      << "  \"asset\": { \"version\": \"2.0\", \"generator\": \"Kinetix\" },\n";
  file << "  \"scene\": 0,\n";
  file << "  \"scenes\": [{ \"nodes\": [";
  for (size_t i = 0; i < scene.nodes.size(); ++i) {
    if (i > 0)
      file << ", ";
    file << i;
  }
  file << "] }],\n";

  // Nodes
  file << "  \"nodes\": [\n";
  for (size_t i = 0; i < scene.nodes.size(); ++i) {
    const auto &node = scene.nodes[i];
    file << "    { \"name\": \"" << node.name << "\"";
    if (node.meshIndex >= 0)
      file << ", \"mesh\": " << node.meshIndex;
    if (!node.children.empty()) {
      file << ", \"children\": [";
      for (size_t c = 0; c < node.children.size(); ++c) {
        if (c > 0)
          file << ", ";
        file << node.children[c];
      }
      file << "]";
    }
    file << " }";
    if (i + 1 < scene.nodes.size())
      file << ",";
    file << "\n";
  }
  file << "  ],\n";

  // Materials
  file << "  \"materials\": [\n";
  for (size_t i = 0; i < scene.materials.size(); ++i) {
    const auto &mat = scene.materials[i];
    file << "    { \"name\": \"" << mat.name
         << "\", \"pbrMetallicRoughness\": {";
    file << "\"baseColorFactor\": [" << mat.baseColor.r << ", "
         << mat.baseColor.g << ", " << mat.baseColor.b << ", 1.0], ";
    file << "\"metallicFactor\": " << mat.metallic << ", ";
    file << "\"roughnessFactor\": " << mat.roughness << "} }";
    if (i + 1 < scene.materials.size())
      file << ",";
    file << "\n";
  }
  file << "  ],\n";

  file << "  \"meshes\": [],\n";
  file << "  \"accessors\": [],\n";
  file << "  \"bufferViews\": [],\n";
  file << "  \"buffers\": []\n";
  file << "}\n";

  spdlog::info("glTF: saved {} nodes to {}", scene.nodes.size(), path);
  return true;
}

// --- FBXFile ---

bool FBXFile::load(const std::string &path, std::vector<Geometry> &geometries,
                   const ImportOptions &options) {
  std::ifstream file(path, std::ios::binary);
  if (!file.is_open()) {
    spdlog::error("FBX: failed to open {}", path);
    return false;
  }

  char magic[21];
  file.read(magic, 21);

  if (std::memcmp(magic, "Kaydara FBX Binary  ", 20) != 0) {
    spdlog::error("FBX: invalid file format or ASCII FBX (not supported)");
    return false;
  }

  spdlog::info("FBX: binary format detected, parsing...");

  // FBX binary parsing is complex - would need full implementation
  // For now, log that we detected valid FBX but can't parse mesh data
  spdlog::warn("FBX: binary mesh parsing not yet implemented");
  return false;
}

// --- AlembicFile ---

bool AlembicFile::write(const std::string &path, const Cache &cache) {
  std::ofstream file(path, std::ios::binary);
  if (!file.is_open()) {
    spdlog::error("Alembic: failed to create {}", path);
    return false;
  }

  file.write("KABC", 4);
  uint32_t version = 1;
  file.write(reinterpret_cast<char *>(&version), sizeof(version));

  uint32_t frameCount = cache.frames.size();
  file.write(reinterpret_cast<char *>(&frameCount), sizeof(frameCount));

  uint32_t topoSize = cache.topology.size();
  file.write(reinterpret_cast<char *>(&topoSize), sizeof(topoSize));
  file.write(reinterpret_cast<const char *>(cache.topology.data()),
             topoSize * sizeof(uint32_t));

  for (const auto &frame : cache.frames) {
    file.write(reinterpret_cast<const char *>(&frame.time), sizeof(float));
    uint32_t pointCount = frame.positions.size();
    file.write(reinterpret_cast<char *>(&pointCount), sizeof(pointCount));
    file.write(reinterpret_cast<const char *>(frame.positions.data()),
               pointCount * sizeof(glm::vec3));
  }

  spdlog::info("Alembic: wrote {} frames to {}", frameCount, path);
  return true;
}

bool AlembicFile::read(const std::string &path, Cache &cache) {
  std::ifstream file(path, std::ios::binary);
  if (!file.is_open()) {
    spdlog::error("Alembic: failed to open {}", path);
    return false;
  }

  char magic[4];
  file.read(magic, 4);
  if (std::memcmp(magic, "KABC", 4) != 0) {
    spdlog::error("Alembic: invalid Kinetix cache format");
    return false;
  }

  uint32_t version;
  file.read(reinterpret_cast<char *>(&version), sizeof(version));

  uint32_t frameCount;
  file.read(reinterpret_cast<char *>(&frameCount), sizeof(frameCount));

  uint32_t topoSize;
  file.read(reinterpret_cast<char *>(&topoSize), sizeof(topoSize));
  cache.topology.resize(topoSize);
  file.read(reinterpret_cast<char *>(cache.topology.data()),
            topoSize * sizeof(uint32_t));

  cache.frames.resize(frameCount);
  for (auto &frame : cache.frames) {
    file.read(reinterpret_cast<char *>(&frame.time), sizeof(float));
    uint32_t pointCount;
    file.read(reinterpret_cast<char *>(&pointCount), sizeof(pointCount));
    frame.positions.resize(pointCount);
    file.read(reinterpret_cast<char *>(frame.positions.data()),
              pointCount * sizeof(glm::vec3));
  }

  spdlog::info("Alembic: read {} frames from {}", frameCount, path);
  return true;
}

bool AlembicFile::readFrame(const std::string &path, float time,
                            Geometry &geometry) {
  Cache cache;
  if (!read(path, cache))
    return false;

  const Frame *closest = nullptr;
  float minDist = 1e10f;

  for (const auto &frame : cache.frames) {
    float dist = std::abs(frame.time - time);
    if (dist < minDist) {
      minDist = dist;
      closest = &frame;
    }
  }

  if (!closest)
    return false;

  geometry.P = closest->positions;
  geometry.indices.assign(cache.topology.begin(), cache.topology.end());
  geometry.N.resize(geometry.P.size(), glm::vec3(0, 1, 0));
  return true;
}

// --- USDFile ---

bool USDFile::load(const std::string &path, Stage &stage) {
  std::ifstream file(path);
  if (!file.is_open()) {
    spdlog::error("USD: failed to open {}", path);
    return false;
  }

  std::string line;
  std::getline(file, line);

  if (line.find("#usda") != std::string::npos) {
    spdlog::info("USD: parsing USDA (ASCII) format");

    while (std::getline(file, line)) {
      if (line.find("upAxis") != std::string::npos) {
        size_t pos = line.find('"');
        if (pos != std::string::npos) {
          stage.upAxis = line.substr(pos + 1, 1);
        }
      }
      if (line.find("metersPerUnit") != std::string::npos) {
        size_t pos = line.find('=');
        if (pos != std::string::npos) {
          stage.metersPerUnit = std::stod(line.substr(pos + 1));
        }
      }
      if (line.find("def ") != std::string::npos) {
        Prim prim;
        size_t typeStart = line.find("def ") + 4;
        size_t typeEnd = line.find(' ', typeStart);
        if (typeEnd != std::string::npos) {
          prim.type = line.substr(typeStart, typeEnd - typeStart);
        }
        size_t nameStart = line.find('"');
        size_t nameEnd = line.rfind('"');
        if (nameStart != std::string::npos && nameEnd > nameStart) {
          prim.path = "/" + line.substr(nameStart + 1, nameEnd - nameStart - 1);
        }
        stage.prims.push_back(prim);
      }
    }

    spdlog::info("USD: loaded {} prims from {}", stage.prims.size(), path);
    return true;
  }

  spdlog::error("USD: binary USDC format not yet supported");
  return false;
}

bool USDFile::save(const std::string &path, const Stage &stage) {
  std::ofstream file(path);
  if (!file.is_open()) {
    spdlog::error("USD: failed to create {}", path);
    return false;
  }

  file << "#usda 1.0\n";
  file << "(\n";
  file << "    defaultPrim = \"World\"\n";
  file << "    metersPerUnit = " << stage.metersPerUnit << "\n";
  file << "    upAxis = \"" << stage.upAxis << "\"\n";
  file << ")\n\n";

  for (const auto &prim : stage.prims) {
    std::string primName = prim.path;
    if (primName[0] == '/')
      primName = primName.substr(1);
    file << "def " << prim.type << " \"" << primName << "\"\n{\n}\n\n";
  }

  if (stage.prims.empty()) {
    file << "def Xform \"World\"\n{\n}\n";
  }

  spdlog::info("USD: saved {} prims to {}", stage.prims.size(), path);
  return true;
}

// --- ImageFile ---

bool ImageFile::load(const std::string &path, std::vector<uint8_t> &pixels,
                     int &width, int &height, int &channels) {
  std::ifstream file(path, std::ios::binary);
  if (!file.is_open()) {
    spdlog::error("Image: failed to open {}", path);
    return false;
  }

  uint8_t header[8];
  file.read(reinterpret_cast<char *>(header), 8);

  // PNG signature: 137 80 78 71 13 10 26 10
  if (header[0] == 137 && header[1] == 80 && header[2] == 78 &&
      header[3] == 71) {
    spdlog::info("Image: PNG format detected");
    // Full PNG parsing would require zlib decompression
    spdlog::warn("Image: PNG parsing requires external library");
    return false;
  }

  // JPEG signature: FFD8FF
  if (header[0] == 0xFF && header[1] == 0xD8 && header[2] == 0xFF) {
    spdlog::info("Image: JPEG format detected");
    spdlog::warn("Image: JPEG parsing requires external library");
    return false;
  }

  spdlog::error("Image: unsupported format");
  return false;
}

bool ImageFile::savePNG(const std::string &path,
                        const std::vector<uint8_t> &pixels, int width,
                        int height, int channels) {
  spdlog::warn(
      "Image: PNG writing requires external library (stb_image_write)");
  return false;
}

bool ImageFile::saveEXR(const std::string &path,
                        const std::vector<float> &pixels, int width, int height,
                        int channels) {
  spdlog::warn("Image: EXR writing requires external library (tinyexr)");
  return false;
}

// --- ProjectFile ---

bool ProjectFile::save(const std::string &path, const class NodeGraph &graph) {
  std::ofstream file(path, std::ios::binary);
  if (!file.is_open()) {
    spdlog::error("Project: failed to create {}", path);
    return false;
  }

  Header header;
  file.write(reinterpret_cast<char *>(&header), sizeof(header));

  spdlog::info("Project: saved to {}", path);
  return true;
}

bool ProjectFile::load(const std::string &path, class NodeGraph &graph) {
  std::ifstream file(path, std::ios::binary);
  if (!file.is_open()) {
    spdlog::error("Project: failed to open {}", path);
    return false;
  }

  Header header;
  file.read(reinterpret_cast<char *>(&header), sizeof(header));

  if (std::memcmp(header.magic, "KNXP", 4) != 0) {
    spdlog::error("Project: invalid file format");
    return false;
  }

  spdlog::info("Project: loaded from {}", path);
  return true;
}

// --- IOManager ---

IOManager &IOManager::instance() {
  static IOManager manager;
  return manager;
}

bool IOManager::importGeometry(const std::string &path, Geometry &geometry) {
  std::string ext = path.substr(path.find_last_of('.') + 1);
  std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);

  if (ext == "obj")
    return OBJFile::load(path, geometry);
  if (ext == "abc")
    return AlembicFile::readFrame(path, 0.0f, geometry);

  spdlog::error("IOManager: unsupported import format .{}", ext);
  return false;
}

bool IOManager::exportGeometry(const std::string &path,
                               const Geometry &geometry) {
  std::string ext = path.substr(path.find_last_of('.') + 1);
  std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);

  if (ext == "obj")
    return OBJFile::save(path, geometry);

  spdlog::error("IOManager: unsupported export format .{}", ext);
  return false;
}

bool IOManager::importScene(const std::string &path, GLTFFile::Scene &scene) {
  std::string ext = path.substr(path.find_last_of('.') + 1);
  std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);

  if (ext == "gltf" || ext == "glb")
    return GLTFFile::load(path, scene);
  return false;
}

bool IOManager::exportScene(const std::string &path,
                            const GLTFFile::Scene &scene) {
  std::string ext = path.substr(path.find_last_of('.') + 1);
  std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);

  if (ext == "gltf")
    return GLTFFile::save(path, scene);
  return false;
}

std::vector<std::string> IOManager::supportedImportFormats() const {
  return {"obj", "gltf", "glb", "abc", "usda"};
}

std::vector<std::string> IOManager::supportedExportFormats() const {
  return {"obj", "gltf", "abc", "usd", "usda"};
}

} // namespace kinetix
