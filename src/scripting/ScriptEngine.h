#pragma once

#include <functional>
#include <sol/sol.hpp>
#include <string>

namespace kinetix {

/**
 * @brief Scripting engine for CPU-side node logic.
 *
 * Uses Sol2 to embed Lua for parameter manipulation and control flow.
 * GPU-side code uses GLSL compute shaders.
 */
class ScriptEngine {
public:
  ScriptEngine();
  ~ScriptEngine();

  /// Executes a Lua script string.
  bool execute(const std::string &script);

  /// Loads and executes a Lua file.
  bool loadFile(const std::string &path);

  /// Registers a C++ function to be callable from Lua.
  template <typename F>
  void registerFunction(const std::string &name, F &&func) {
    m_lua.set_function(name, std::forward<F>(func));
  }

  /// Calls a Lua function by name.
  template <typename R, typename... Args>
  R call(const std::string &funcName, Args &&...args) {
    return m_lua[funcName](std::forward<Args>(args)...);
  }

  /// Returns the underlying Lua state.
  sol::state &getLua() { return m_lua; }

private:
  sol::state m_lua;
};

} // namespace kinetix
