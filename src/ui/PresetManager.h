#pragma once

#include "Parameter.h"
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>
#include <unordered_map>

namespace kinetix {

/**
 * @brief Manages saving and loading of parameter presets.
 *
 * Presets are stored as JSON files in a presets directory.
 */
class PresetManager {
public:
  PresetManager();

  /// Set the presets directory
  void setPresetsDirectory(const std::filesystem::path &dir);

  /// Get list of available presets for a node type
  std::vector<std::string> getPresets(const std::string &nodeType) const;

  /// Save current parameters as a named preset
  bool savePreset(const std::string &nodeType, const std::string &presetName,
                  const ParameterSet &params);

  /// Load a preset into the given parameters
  bool loadPreset(const std::string &nodeType, const std::string &presetName,
                  ParameterSet &params);

  /// Delete a preset
  bool deletePreset(const std::string &nodeType, const std::string &presetName);

  /// Export parameters to JSON
  static nlohmann::json toJson(const ParameterSet &params);

  /// Import parameters from JSON
  static void fromJson(const nlohmann::json &json, ParameterSet &params);

private:
  std::filesystem::path m_presetsDir;

  std::filesystem::path getPresetPath(const std::string &nodeType,
                                      const std::string &presetName) const;
};

/**
 * @brief A single preset entry with metadata.
 */
struct PresetInfo {
  std::string name;
  std::string nodeType;
  std::string author;
  std::string description;
  std::filesystem::file_time_type modified;
};

} // namespace kinetix
