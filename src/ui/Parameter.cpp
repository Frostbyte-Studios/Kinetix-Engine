#include "Parameter.h"
#include <algorithm>

namespace kinetix {

// --- Ramp Implementation ---

float Ramp::evaluate(float t) const {
  if (points.empty())
    return 0.0f;
  if (points.size() == 1)
    return points[0].value;

  // Clamp t to [0, 1]
  t = std::clamp(t, 0.0f, 1.0f);

  // Find the two points we're between
  size_t i = 0;
  for (; i < points.size() - 1; ++i) {
    if (t < points[i + 1].position)
      break;
  }

  if (i >= points.size() - 1) {
    return points.back().value;
  }

  const auto &p0 = points[i];
  const auto &p1 = points[i + 1];

  // Calculate local t
  float localT = (t - p0.position) / (p1.position - p0.position);

  switch (p0.interp) {
  case RampPoint::Interpolation::Constant:
    return p0.value;
  case RampPoint::Interpolation::Smooth:
    // Smoothstep interpolation
    localT = localT * localT * (3.0f - 2.0f * localT);
    return p0.value + (p1.value - p0.value) * localT;
  case RampPoint::Interpolation::Linear:
  default:
    return p0.value + (p1.value - p0.value) * localT;
  }
}

void Ramp::addPoint(float position, float value,
                    RampPoint::Interpolation interp) {
  points.push_back({position, value, interp});
  // Keep points sorted by position
  std::sort(points.begin(), points.end(),
            [](const RampPoint &a, const RampPoint &b) {
              return a.position < b.position;
            });
}

// --- ParameterSet Implementation ---

Parameter &ParameterSet::add(const std::string &name, ParameterType type,
                             Parameter::Value defaultValue) {
  m_params.emplace_back(name, type, defaultValue);
  return m_params.back();
}

Parameter &ParameterSet::addFloat(const std::string &name, float defaultValue,
                                  float min, float max) {
  auto &p = add(name, ParameterType::Float, defaultValue);
  p.setRange(min, max);
  return p;
}

Parameter &ParameterSet::addInt(const std::string &name, int defaultValue,
                                int min, int max) {
  auto &p = add(name, ParameterType::Int, defaultValue);
  p.setRange(static_cast<float>(min), static_cast<float>(max));
  return p;
}

Parameter &ParameterSet::addVector3(const std::string &name,
                                    glm::vec3 defaultValue) {
  return add(name, ParameterType::Vector3, defaultValue);
}

Parameter &ParameterSet::addColor(const std::string &name,
                                  glm::vec4 defaultValue) {
  return add(name, ParameterType::Color, defaultValue);
}

Parameter &ParameterSet::addMenu(const std::string &name,
                                 const std::vector<std::string> &items,
                                 int defaultIndex) {
  auto &p = add(name, ParameterType::Menu, defaultIndex);
  p.setMenuItems(items);
  return p;
}

Parameter &ParameterSet::addRamp(const std::string &name) {
  Ramp ramp;
  ramp.addPoint(0.0f, 0.0f);
  ramp.addPoint(1.0f, 1.0f);
  return add(name, ParameterType::Ramp, ramp);
}

Parameter *ParameterSet::get(const std::string &name) {
  for (auto &p : m_params) {
    if (p.name() == name)
      return &p;
  }
  return nullptr;
}

const Parameter *ParameterSet::get(const std::string &name) const {
  for (const auto &p : m_params) {
    if (p.name() == name)
      return &p;
  }
  return nullptr;
}

bool ParameterSet::has(const std::string &name) const {
  return get(name) != nullptr;
}

} // namespace kinetix
