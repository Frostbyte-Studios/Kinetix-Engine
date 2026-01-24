#include "PresetManager.h"
#include <spdlog/spdlog.h>

namespace kinetix {

PresetManager::PresetManager() {
  // Default presets directory
  m_presetsDir = std::filesystem::path("presets");
}

void PresetManager::setPresetsDirectory(const std::filesystem::path &dir) {
  m_presetsDir = dir;
  if (!std::filesystem::exists(m_presetsDir)) {
    std::filesystem::create_directories(m_presetsDir);
  }
}

std::filesystem::path
PresetManager::getPresetPath(const std::string &nodeType,
                             const std::string &presetName) const {
  auto typeDir = m_presetsDir / nodeType;
  return typeDir / (presetName + ".json");
}

std::vector<std::string>
PresetManager::getPresets(const std::string &nodeType) const {
  std::vector<std::string> result;
  auto typeDir = m_presetsDir / nodeType;

  if (!std::filesystem::exists(typeDir)) {
    return result;
  }

  for (const auto &entry : std::filesystem::directory_iterator(typeDir)) {
    if (entry.path().extension() == ".json") {
      result.push_back(entry.path().stem().string());
    }
  }

  std::sort(result.begin(), result.end());
  return result;
}

bool PresetManager::savePreset(const std::string &nodeType,
                               const std::string &presetName,
                               const ParameterSet &params) {
  auto typeDir = m_presetsDir / nodeType;
  if (!std::filesystem::exists(typeDir)) {
    std::filesystem::create_directories(typeDir);
  }

  auto path = getPresetPath(nodeType, presetName);

  try {
    nlohmann::json json = toJson(params);
    json["_meta"] = {
        {"nodeType", nodeType}, {"presetName", presetName}, {"version", "1.0"}};

    std::ofstream file(path);
    file << json.dump(2);
    spdlog::info("Saved preset: {}/{}", nodeType, presetName);
    return true;
  } catch (const std::exception &e) {
    spdlog::error("Failed to save preset: {}", e.what());
    return false;
  }
}

bool PresetManager::loadPreset(const std::string &nodeType,
                               const std::string &presetName,
                               ParameterSet &params) {
  auto path = getPresetPath(nodeType, presetName);

  if (!std::filesystem::exists(path)) {
    spdlog::warn("Preset not found: {}/{}", nodeType, presetName);
    return false;
  }

  try {
    std::ifstream file(path);
    nlohmann::json json;
    file >> json;

    fromJson(json, params);
    spdlog::info("Loaded preset: {}/{}", nodeType, presetName);
    return true;
  } catch (const std::exception &e) {
    spdlog::error("Failed to load preset: {}", e.what());
    return false;
  }
}

bool PresetManager::deletePreset(const std::string &nodeType,
                                 const std::string &presetName) {
  auto path = getPresetPath(nodeType, presetName);

  if (std::filesystem::exists(path)) {
    std::filesystem::remove(path);
    spdlog::info("Deleted preset: {}/{}", nodeType, presetName);
    return true;
  }
  return false;
}

nlohmann::json PresetManager::toJson(const ParameterSet &params) {
  nlohmann::json json;

  for (const auto &param : params.all()) {
    nlohmann::json pJson;
    pJson["name"] = param.name();
    pJson["type"] = static_cast<int>(param.type());

    // Serialize value based on type
    switch (param.type()) {
    case ParameterType::Float:
      pJson["value"] = param.get<float>();
      break;
    case ParameterType::Int:
    case ParameterType::Menu:
      pJson["value"] = param.get<int>();
      break;
    case ParameterType::Bool:
      pJson["value"] = param.get<bool>();
      break;
    case ParameterType::String:
      pJson["value"] = param.get<std::string>();
      break;
    case ParameterType::Vector2: {
      auto v = param.get<glm::vec2>();
      pJson["value"] = {v.x, v.y};
      break;
    }
    case ParameterType::Vector3: {
      auto v = param.get<glm::vec3>();
      pJson["value"] = {v.x, v.y, v.z};
      break;
    }
    case ParameterType::Vector4:
    case ParameterType::Color: {
      auto v = param.get<glm::vec4>();
      pJson["value"] = {v.x, v.y, v.z, v.w};
      break;
    }
    case ParameterType::Ramp: {
      auto ramp = param.get<Ramp>();
      nlohmann::json rampJson = nlohmann::json::array();
      for (const auto &pt : ramp.points) {
        rampJson.push_back({{"pos", pt.position},
                            {"val", pt.value},
                            {"interp", static_cast<int>(pt.interp)}});
      }
      pJson["value"] = rampJson;
      break;
    }
    default:
      break;
    }

    json["params"].push_back(pJson);
  }

  return json;
}

void PresetManager::fromJson(const nlohmann::json &json, ParameterSet &params) {
  if (!json.contains("params"))
    return;

  for (const auto &pJson : json["params"]) {
    std::string name = pJson["name"];
    auto *param = params.get(name);
    if (!param)
      continue;

    ParameterType type = static_cast<ParameterType>(pJson["type"].get<int>());
    if (param->type() != type)
      continue; // Type mismatch

    switch (type) {
    case ParameterType::Float:
      param->set(pJson["value"].get<float>());
      break;
    case ParameterType::Int:
    case ParameterType::Menu:
      param->set(pJson["value"].get<int>());
      break;
    case ParameterType::Bool:
      param->set(pJson["value"].get<bool>());
      break;
    case ParameterType::String:
      param->set(pJson["value"].get<std::string>());
      break;
    case ParameterType::Vector2: {
      auto arr = pJson["value"];
      param->set(glm::vec2(arr[0], arr[1]));
      break;
    }
    case ParameterType::Vector3: {
      auto arr = pJson["value"];
      param->set(glm::vec3(arr[0], arr[1], arr[2]));
      break;
    }
    case ParameterType::Vector4:
    case ParameterType::Color: {
      auto arr = pJson["value"];
      param->set(glm::vec4(arr[0], arr[1], arr[2], arr[3]));
      break;
    }
    case ParameterType::Ramp: {
      Ramp ramp;
      ramp.points.clear();
      for (const auto &pt : pJson["value"]) {
        RampPoint point;
        point.position = pt["pos"];
        point.value = pt["val"];
        point.interp =
            static_cast<RampPoint::Interpolation>(pt["interp"].get<int>());
        ramp.points.push_back(point);
      }
      param->set(ramp);
      break;
    }
    default:
      break;
    }
  }
}

} // namespace kinetix
