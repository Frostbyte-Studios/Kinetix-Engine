#include "ScriptEngine.h"
#include <spdlog/spdlog.h>

namespace kinetix {

ScriptEngine::ScriptEngine() {
  // Open standard Lua libraries
  m_lua.open_libraries(sol::lib::base, sol::lib::math, sol::lib::string,
                       sol::lib::table);

  spdlog::info("ScriptEngine initialized (Lua {})", LUA_VERSION);
}

ScriptEngine::~ScriptEngine() { spdlog::debug("ScriptEngine destroyed."); }

bool ScriptEngine::execute(const std::string &script) {
  try {
    m_lua.script(script);
    return true;
  } catch (const sol::error &e) {
    spdlog::error("Lua error: {}", e.what());
    return false;
  }
}

bool ScriptEngine::loadFile(const std::string &path) {
  try {
    m_lua.script_file(path);
    spdlog::info("Loaded Lua script: {}", path);
    return true;
  } catch (const sol::error &e) {
    spdlog::error("Failed to load Lua file '{}': {}", path, e.what());
    return false;
  }
}

} // namespace kinetix
