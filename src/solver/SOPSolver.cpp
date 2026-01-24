#include "SOPSolver.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <spdlog/spdlog.h>
#include <stack>

namespace kinetix {

// --- SOPSolverNode ---

SOPSolverNode::SOPSolverNode() : Node("SOPSolver") {}

void SOPSolverNode::reset() {
  if (!m_inputs.empty()) {
    m_state = *m_inputs[0]->cook();
  } else {
    m_state.clear();
  }
  m_prevState = m_state;
  m_lastFrame = timeContext.startFrame;
  spdlog::debug("SOPSolver: reset to frame {}", m_lastFrame);
}

void SOPSolverNode::step() {
  if (resetOnFirstFrame && timeContext.isFirstFrame()) {
    reset();
    return;
  }

  m_prevState = m_state;

  float subDt = timeContext.dt / substeps;
  TimeContext subCtx = timeContext;

  for (int s = 0; s < substeps; ++s) {
    subCtx.dt = subDt;
    subCtx.time = timeContext.time + s * subDt;

    if (m_processCallback) {
      m_processCallback(m_state, subCtx);
    }
  }

  m_lastFrame = timeContext.frame;
}

void SOPSolverNode::doCook() {
  if (timeContext.frame != m_lastFrame) {
    if (timeContext.frame < m_lastFrame || m_lastFrame < 0) {
      reset();
    }

    while (m_lastFrame < timeContext.frame) {
      timeContext.setFrame(m_lastFrame + 1);
      step();
    }
  }

  m_output = m_state;
}

// --- TimeExpression ---

TimeExpression::TimeExpression(const std::string &expr) { setExpression(expr); }

void TimeExpression::setExpression(const std::string &expr) {
  m_expression = expr;
  tokenize();
}

void TimeExpression::tokenize() {
  m_tokens.clear();
  size_t i = 0;

  while (i < m_expression.size()) {
    char c = m_expression[i];

    if (std::isspace(c)) {
      i++;
      continue;
    }

    if (c == '$') {
      std::string var;
      i++;
      while (i < m_expression.size() &&
             (std::isalnum(m_expression[i]) || m_expression[i] == '_')) {
        var += m_expression[i++];
      }
      m_tokens.push_back({TokenType::Variable, var});
    } else if (std::isdigit(c) || c == '.') {
      std::string num;
      while (i < m_expression.size() &&
             (std::isdigit(m_expression[i]) || m_expression[i] == '.')) {
        num += m_expression[i++];
      }
      m_tokens.push_back({TokenType::Number, num});
    } else if (c == '+' || c == '-' || c == '*' || c == '/' || c == '%') {
      m_tokens.push_back({TokenType::Op, std::string(1, c)});
      i++;
    } else if (c == '(') {
      m_tokens.push_back({TokenType::LParen, "("});
      i++;
    } else if (c == ')') {
      m_tokens.push_back({TokenType::RParen, ")"});
      i++;
    } else {
      i++;
    }
  }
}

float TimeExpression::evaluate(const TimeContext &ctx) const {
  return evaluateRPN(ctx);
}

float TimeExpression::evaluateRPN(const TimeContext &ctx) const {
  std::stack<float> valueStack;
  std::stack<Token> opStack;

  auto precedence = [](const std::string &op) -> int {
    if (op == "+" || op == "-")
      return 1;
    if (op == "*" || op == "/" || op == "%")
      return 2;
    return 0;
  };

  auto applyOp = [](float a, float b, const std::string &op) -> float {
    if (op == "+")
      return a + b;
    if (op == "-")
      return a - b;
    if (op == "*")
      return a * b;
    if (op == "/")
      return b != 0 ? a / b : 0;
    if (op == "%")
      return b != 0 ? std::fmod(a, b) : 0;
    return 0;
  };

  auto processOp = [&]() {
    if (valueStack.size() < 2)
      return;
    float b = valueStack.top();
    valueStack.pop();
    float a = valueStack.top();
    valueStack.pop();
    float result = applyOp(a, b, opStack.top().value);
    opStack.pop();
    valueStack.push(result);
  };

  for (const auto &token : m_tokens) {
    switch (token.type) {
    case TokenType::Number:
      valueStack.push(std::stof(token.value));
      break;

    case TokenType::Variable: {
      float val = 0;
      if (token.value == "F" || token.value == "FRAME")
        val = ctx.frame;
      else if (token.value == "T" || token.value == "TIME")
        val = ctx.time;
      else if (token.value == "FPS")
        val = ctx.fps;
      else if (token.value == "DT")
        val = ctx.dt;
      else if (token.value == "SF" || token.value == "STARTFRAME")
        val = ctx.startFrame;
      else if (token.value == "EF" || token.value == "ENDFRAME")
        val = ctx.endFrame;
      valueStack.push(val);
      break;
    }

    case TokenType::Op:
      while (!opStack.empty() && opStack.top().type == TokenType::Op &&
             precedence(opStack.top().value) >= precedence(token.value)) {
        processOp();
      }
      opStack.push(token);
      break;

    case TokenType::LParen:
      opStack.push(token);
      break;

    case TokenType::RParen:
      while (!opStack.empty() && opStack.top().type != TokenType::LParen) {
        processOp();
      }
      if (!opStack.empty())
        opStack.pop();
      break;
    }
  }

  while (!opStack.empty()) {
    processOp();
  }

  return valueStack.empty() ? 0 : valueStack.top();
}

// --- SolverLoop ---

SolverLoop::SolverLoop() {}

void SolverLoop::addSolver(SOPSolverNode *solver) {
  m_solvers.push_back(solver);
}

void SolverLoop::removeSolver(SOPSolverNode *solver) {
  m_solvers.erase(std::remove(m_solvers.begin(), m_solvers.end(), solver),
                  m_solvers.end());
}

void SolverLoop::reset() {
  for (auto *solver : m_solvers) {
    solver->reset();
  }
  cache.clear();
  m_simulatedFrame = context.startFrame;
  spdlog::info("SolverLoop: reset, cleared {} cached frames", cache.size());
}

void SolverLoop::simulateTo(float targetFrame) {
  if (targetFrame < m_simulatedFrame) {
    reset();
  }

  while (m_simulatedFrame < targetFrame) {
    context.setFrame(m_simulatedFrame + 1);

    for (auto *solver : m_solvers) {
      solver->timeContext = context;
      solver->step();
    }

    if (!m_solvers.empty()) {
      int frameInt = static_cast<int>(context.frame);
      cache[frameInt] = m_solvers.back()->getState();

      if (cache.size() > maxCacheFrames) {
        auto oldest = cache.begin();
        cache.erase(oldest);
      }
    }

    m_simulatedFrame = context.frame;
  }
}

const Geometry *SolverLoop::getFrame(int frame) const {
  auto it = cache.find(frame);
  return it != cache.end() ? &it->second : nullptr;
}

void SolverLoop::clearCache() { cache.clear(); }

bool SolverLoop::saveCache(const std::string &path) {
  std::ofstream file(path, std::ios::binary);
  if (!file.is_open())
    return false;

  file.write("KCSH", 4);
  uint32_t version = 1;
  file.write(reinterpret_cast<char *>(&version), sizeof(version));

  uint32_t frameCount = cache.size();
  file.write(reinterpret_cast<char *>(&frameCount), sizeof(frameCount));

  for (const auto &[frameNum, geo] : cache) {
    int32_t fn = frameNum;
    file.write(reinterpret_cast<char *>(&fn), sizeof(fn));

    uint32_t pointCount = geo.P.size();
    file.write(reinterpret_cast<char *>(&pointCount), sizeof(pointCount));
    file.write(reinterpret_cast<const char *>(geo.P.data()),
               pointCount * sizeof(glm::vec3));

    uint32_t indexCount = geo.indices.size();
    file.write(reinterpret_cast<char *>(&indexCount), sizeof(indexCount));
    file.write(reinterpret_cast<const char *>(geo.indices.data()),
               indexCount * sizeof(uint32_t));
  }

  spdlog::info("SolverLoop: saved {} frames to {}", frameCount, path);
  return true;
}

bool SolverLoop::loadCache(const std::string &path) {
  std::ifstream file(path, std::ios::binary);
  if (!file.is_open())
    return false;

  char magic[4];
  file.read(magic, 4);
  if (std::memcmp(magic, "KCSH", 4) != 0)
    return false;

  uint32_t version;
  file.read(reinterpret_cast<char *>(&version), sizeof(version));

  uint32_t frameCount;
  file.read(reinterpret_cast<char *>(&frameCount), sizeof(frameCount));

  cache.clear();
  for (uint32_t i = 0; i < frameCount; ++i) {
    int32_t frameNum;
    file.read(reinterpret_cast<char *>(&frameNum), sizeof(frameNum));

    Geometry geo;
    uint32_t pointCount;
    file.read(reinterpret_cast<char *>(&pointCount), sizeof(pointCount));
    geo.P.resize(pointCount);
    file.read(reinterpret_cast<char *>(geo.P.data()),
              pointCount * sizeof(glm::vec3));

    uint32_t indexCount;
    file.read(reinterpret_cast<char *>(&indexCount), sizeof(indexCount));
    geo.indices.resize(indexCount);
    file.read(reinterpret_cast<char *>(geo.indices.data()),
              indexCount * sizeof(uint32_t));

    cache[frameNum] = geo;
  }

  spdlog::info("SolverLoop: loaded {} frames from {}", frameCount, path);
  return true;
}

// --- TrailNode ---

TrailNode::TrailNode() : Node("Trail") {}

void TrailNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  Geometry input = *m_inputs[0]->cook();
  float currentFrame = timeContext ? timeContext->frame : 1.0f;

  if (currentFrame < m_lastFrame || m_lastFrame < 0) {
    m_trailHistory.clear();
  }

  if (currentFrame != m_lastFrame) {
    m_trailHistory.push_back(input.P);

    while (m_trailHistory.size() > static_cast<size_t>(trailLength)) {
      m_trailHistory.erase(m_trailHistory.begin());
    }

    m_lastFrame = currentFrame;
  }

  m_output.clear();

  for (size_t pid = 0; pid < input.P.size(); ++pid) {
    std::vector<glm::vec3> trail;

    for (size_t h = 0; h < m_trailHistory.size(); ++h) {
      if (pid < m_trailHistory[h].size()) {
        trail.push_back(m_trailHistory[h][pid]);
      }
    }

    if (trail.size() >= 2) {
      for (size_t i = 0; i < trail.size() - 1; ++i) {
        uint32_t base = m_output.P.size();
        m_output.P.push_back(trail[i]);
        m_output.P.push_back(trail[i + 1]);
        m_output.indices.push_back(base);
        m_output.indices.push_back(base + 1);

        if (computeVelocity && i > 0) {
          glm::vec3 vel = trail[i] - trail[i - 1];
          m_output.N.push_back(glm::normalize(vel));
        } else {
          m_output.N.push_back(glm::vec3(0, 1, 0));
        }
        m_output.N.push_back(m_output.N.back());
      }
    }
  }

  spdlog::debug("Trail: {} points, {} trail segments", input.P.size(),
                m_output.P.size() / 2);
}

// --- TimeNoiseNode ---

TimeNoiseNode::TimeNoiseNode() : Node("TimeNoise") {}

float TimeNoiseNode::noise3D(float x, float y, float z) const {
  auto hash = [](int n) -> float {
    return std::fmod(std::sin(static_cast<float>(n) * 12.9898f) * 43758.5453f,
                     1.0f);
  };

  int ix = static_cast<int>(std::floor(x));
  int iy = static_cast<int>(std::floor(y));
  int iz = static_cast<int>(std::floor(z));

  float fx = x - ix;
  float fy = y - iy;
  float fz = z - iz;

  fx = fx * fx * (3.0f - 2.0f * fx);
  fy = fy * fy * (3.0f - 2.0f * fy);
  fz = fz * fz * (3.0f - 2.0f * fz);

  auto sample = [&](int dx, int dy, int dz) -> float {
    return hash((ix + dx) + (iy + dy) * 57 + (iz + dz) * 113);
  };

  float a = sample(0, 0, 0);
  float b = sample(1, 0, 0);
  float c = sample(0, 1, 0);
  float d = sample(1, 1, 0);
  float e = sample(0, 0, 1);
  float f = sample(1, 0, 1);
  float g = sample(0, 1, 1);
  float h = sample(1, 1, 1);

  float ab = a + (b - a) * fx;
  float cd = c + (d - c) * fx;
  float ef = e + (f - e) * fx;
  float gh = g + (h - g) * fx;

  float abcd = ab + (cd - ab) * fy;
  float efgh = ef + (gh - ef) * fy;

  return abcd + (efgh - abcd) * fz;
}

void TimeNoiseNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  m_output = *m_inputs[0]->cook();

  float t = timeContext ? timeContext->time * timeScale : 0.0f;

  if (attribute == "P") {
    for (auto &p : m_output.P) {
      glm::vec3 samplePos = (p + offset) * frequency;
      float nx =
          noise3D(samplePos.x, samplePos.y, samplePos.z + t) * 2.0f - 1.0f;
      float ny =
          noise3D(samplePos.x + 100, samplePos.y, samplePos.z + t) * 2.0f -
          1.0f;
      float nz =
          noise3D(samplePos.x + 200, samplePos.y, samplePos.z + t) * 2.0f -
          1.0f;
      p += glm::vec3(nx, ny, nz) * amplitude;
    }
  } else if (attribute == "Cd" && !m_output.Cd.empty()) {
    for (size_t i = 0; i < m_output.Cd.size(); ++i) {
      glm::vec3 samplePos = m_output.P[i] * frequency;
      float n = noise3D(samplePos.x, samplePos.y, samplePos.z + t);
      m_output.Cd[i] = glm::mix(m_output.Cd[i], glm::vec3(n), amplitude);
    }
  }

  spdlog::debug("TimeNoise: {} points modified with time offset {}",
                m_output.P.size(), t);
}

} // namespace kinetix
