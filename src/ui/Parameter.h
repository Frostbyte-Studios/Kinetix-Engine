#pragma once

#include <any>
#include <functional>
#include <glm/glm.hpp>
#include <string>
#include <variant>
#include <vector>

namespace kinetix {

/**
 * @brief Defines different parameter types available in the UI.
 */
enum class ParameterType {
  Float,
  Int,
  Bool,
  String,
  Vector2,
  Vector3,
  Vector4,
  Color,     // RGBA
  Ramp,      // Float ramp with control points
  Menu,      // Dropdown selection
  Button,    // Trigger action
  Separator, // Visual separator
  Label      // Display-only text
};

/**
 * @brief A single control point in a ramp parameter.
 */
struct RampPoint {
  float position = 0.0f; // 0-1 range
  float value = 0.0f;

  // Interpolation type for this segment
  enum class Interpolation { Linear, Smooth, Constant };
  Interpolation interp = Interpolation::Linear;
};

/**
 * @brief A ramp curve with multiple control points.
 */
struct Ramp {
  std::vector<RampPoint> points;

  /// Evaluate the ramp at position t (0-1)
  float evaluate(float t) const;

  /// Add a control point
  void
  addPoint(float position, float value,
           RampPoint::Interpolation interp = RampPoint::Interpolation::Linear);
};

/**
 * @brief Represents a single parameter on a node.
 *
 * Parameters are the UI-exposed values that users can modify.
 * Each parameter has a name, type, current value, default value,
 * and optional min/max ranges.
 */
class Parameter {
public:
  using Value = std::variant<float, int, bool, std::string, glm::vec2,
                             glm::vec3, glm::vec4, Ramp>;

  Parameter() = default;

  Parameter(const std::string &name, ParameterType type, Value defaultValue)
      : m_name(name), m_type(type), m_value(defaultValue),
        m_default(defaultValue) {}

  // --- Getters ---
  const std::string &name() const { return m_name; }
  ParameterType type() const { return m_type; }
  const Value &value() const { return m_value; }
  const Value &defaultValue() const { return m_default; }

  // --- Value Access ---
  template <typename T> T get() const { return std::get<T>(m_value); }

  template <typename T> void set(const T &val) {
    m_value = val;
    if (m_onChange)
      m_onChange();
  }

  // --- Range constraints (for numeric types) ---
  void setRange(float min, float max) {
    m_min = min;
    m_max = max;
    m_hasRange = true;
  }
  bool hasRange() const { return m_hasRange; }
  float minValue() const { return m_min; }
  float maxValue() const { return m_max; }

  // --- UI hints ---
  void setLabel(const std::string &label) { m_label = label; }
  const std::string &label() const {
    return m_label.empty() ? m_name : m_label;
  }

  void setTooltip(const std::string &tooltip) { m_tooltip = tooltip; }
  const std::string &tooltip() const { return m_tooltip; }

  // --- Menu items (for Menu type) ---
  void setMenuItems(const std::vector<std::string> &items) {
    m_menuItems = items;
  }
  const std::vector<std::string> &menuItems() const { return m_menuItems; }

  // --- Change callback ---
  void setOnChange(std::function<void()> callback) { m_onChange = callback; }

  // --- Reset to default ---
  void reset() {
    m_value = m_default;
    if (m_onChange)
      m_onChange();
  }

private:
  std::string m_name;
  ParameterType m_type = ParameterType::Float;
  Value m_value;
  Value m_default;

  bool m_hasRange = false;
  float m_min = 0.0f;
  float m_max = 1.0f;

  std::string m_label;
  std::string m_tooltip;
  std::vector<std::string> m_menuItems;

  std::function<void()> m_onChange;
};

/**
 * @brief A collection of parameters, typically owned by a Node.
 */
class ParameterSet {
public:
  /// Add a parameter
  Parameter &add(const std::string &name, ParameterType type,
                 Parameter::Value defaultValue);

  /// Add a float parameter with range
  Parameter &addFloat(const std::string &name, float defaultValue,
                      float min = 0.0f, float max = 1.0f);

  /// Add an int parameter with range
  Parameter &addInt(const std::string &name, int defaultValue, int min = 0,
                    int max = 100);

  /// Add a vec3 parameter
  Parameter &addVector3(const std::string &name, glm::vec3 defaultValue);

  /// Add a color parameter (RGBA)
  Parameter &addColor(const std::string &name, glm::vec4 defaultValue);

  /// Add a menu parameter
  Parameter &addMenu(const std::string &name,
                     const std::vector<std::string> &items,
                     int defaultIndex = 0);

  /// Add a ramp parameter
  Parameter &addRamp(const std::string &name);

  /// Get parameter by name
  Parameter *get(const std::string &name);
  const Parameter *get(const std::string &name) const;

  /// Get all parameters
  const std::vector<Parameter> &all() const { return m_params; }
  std::vector<Parameter> &all() { return m_params; }

  /// Check if parameter exists
  bool has(const std::string &name) const;

private:
  std::vector<Parameter> m_params;
};

} // namespace kinetix
