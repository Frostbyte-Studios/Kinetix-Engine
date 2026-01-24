#pragma once

#include "../kernel/Geometry.h"
#include <fstream>
#include <glm/glm.hpp>
#include <memory>
#include <string>
#include <vector>

namespace kinetix {

/**
 * @brief Kinetix native project file format.
 */
class ProjectFile {
public:
  struct Header {
    char magic[4] = {'K', 'N', 'X', 'P'};
    uint32_t version = 1;
    uint32_t nodeCount = 0;
    uint32_t connectionCount = 0;
  };

  /// Save project to file
  static bool save(const std::string &path, const class Graph &graph);

  /// Load project from file
  static bool load(const std::string &path, class Graph &graph);
};

/**
 * @brief OBJ file format reader/writer.
 */
class OBJFile {
public:
  /// Load OBJ file
  static bool load(const std::string &path, Geometry &geometry);

  /// Save geometry to OBJ file
  static bool save(const std::string &path, const Geometry &geometry);
};

struct FBXImportOptions {
  bool importMeshes = true;
  bool importMaterials = true;
  bool importAnimations = true;
  float scale = 1.0f;
};

/**
 * @brief FBX file format reader (simplified).
 */
class FBXFile {
public:
  /// Load FBX file
  static bool load(const std::string &path, std::vector<Geometry> &geometries,
                   const FBXImportOptions &options = FBXImportOptions());
};

/**
 * @brief glTF 2.0 file format reader/writer.
 */
class GLTFFile {
public:
  struct Node {
    std::string name;
    glm::mat4 transform = glm::mat4(1.0f);
    int meshIndex = -1;
    std::vector<int> children;
  };

  struct Mesh {
    Geometry geometry;
    int materialIndex = -1;
  };

  struct Material {
    std::string name;
    glm::vec3 baseColor = {1, 1, 1};
    float metallic = 0.0f;
    float roughness = 0.5f;
    std::string albedoTexture;
    std::string normalTexture;
  };

  struct Scene {
    std::vector<Node> nodes;
    std::vector<Mesh> meshes;
    std::vector<Material> materials;
  };

  /// Load glTF/glb file
  static bool load(const std::string &path, Scene &scene);

  /// Save to glTF file
  static bool save(const std::string &path, const Scene &scene);
};

/**
 * @brief Alembic cache file format (simplified).
 */
class AlembicFile {
public:
  struct Frame {
    float time;
    std::vector<glm::vec3> positions;
    std::vector<glm::vec3> normals;
    std::vector<glm::vec3> velocities;
  };

  struct Cache {
    std::string objectPath;
    std::vector<uint32_t> topology; // Indices (static)
    std::vector<Frame> frames;
    float startTime = 0.0f;
    float endTime = 1.0f;
    float fps = 24.0f;
  };

  /// Write geometry sequence to Alembic
  static bool write(const std::string &path, const Cache &cache);

  /// Read Alembic file
  static bool read(const std::string &path, Cache &cache);

  /// Read single frame from Alembic
  static bool readFrame(const std::string &path, float time,
                        Geometry &geometry);
};

/**
 * @brief USD file format interface (simplified).
 */
class USDFile {
public:
  struct Prim {
    std::string path;
    std::string type; // "Mesh", "Xform", "Scope", etc.
    glm::mat4 transform = glm::mat4(1.0f);
    int meshIndex = -1;
  };

  struct Stage {
    std::string upAxis = "Y";
    double metersPerUnit = 0.01;
    std::vector<Prim> prims;
    std::vector<Geometry> meshes;
  };

  /// Load USD/USDA/USDC/USDZ file
  static bool load(const std::string &path, Stage &stage);

  /// Save to USD file
  static bool save(const std::string &path, const Stage &stage);
};

/**
 * @brief Image file I/O.
 */
class ImageFile {
public:
  /// Load image (PNG, JPG, EXR)
  static bool load(const std::string &path, std::vector<uint8_t> &pixels,
                   int &width, int &height, int &channels);

  /// Save PNG
  static bool savePNG(const std::string &path,
                      const std::vector<uint8_t> &pixels, int width, int height,
                      int channels);

  /// Save EXR (float)
  static bool saveEXR(const std::string &path, const std::vector<float> &pixels,
                      int width, int height, int channels);
};

/**
 * @brief Central file I/O manager.
 */
class IOManager {
public:
  static IOManager &instance();

  /// Import geometry from file (auto-detect format)
  bool importGeometry(const std::string &path, Geometry &geometry);

  /// Export geometry to file (based on extension)
  bool exportGeometry(const std::string &path, const Geometry &geometry);

  /// Import scene from file
  bool importScene(const std::string &path, GLTFFile::Scene &scene);

  /// Export scene to file
  bool exportScene(const std::string &path, const GLTFFile::Scene &scene);

  /// Get supported import formats
  std::vector<std::string> supportedImportFormats() const;

  /// Get supported export formats
  std::vector<std::string> supportedExportFormats() const;
};

} // namespace kinetix
