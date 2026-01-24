#pragma once

#include "../graph/Node.h"
#include <functional>
#include <glm/glm.hpp>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace kinetix {

/**
 * @brief Time context for simulation and expressions.
 */
struct TimeContext {
  float frame = 1.0f;      // Current frame ($F)
  float time = 0.0f;       // Time in seconds ($T)
  float fps = 24.0f;       // Frames per second
  float dt = 1.0f / 24.0f; // Delta time per frame
  float startFrame = 1.0f;
  float endFrame = 240.0f;

  void setFrame(float f) {
    frame = f;
    time = (frame - startFrame) / fps;
    dt = 1.0f / fps;
  }

  void advance() { setFrame(frame + 1.0f); }
  bool isFirstFrame() const { return frame <= startFrame; }
};

/**
 * @brief SOP Solver - enables time-dependent geometry operations.
 *
 * Unlike regular SOPs which are stateless, the SOP Solver maintains
 * geometry state between frames, enabling effects like:
 * - Growing geometry
 * - Particle trails
 * - Custom dynamics
 * - Erosion/deposition
 */
class SOPSolverNode : public Node {
public:
  SOPSolverNode();

  /// Time context for the solver
  TimeContext timeContext;

  /// Reset to initial state on frame 1
  bool resetOnFirstFrame = true;

  /// Number of substeps per frame
  int substeps = 1;

  /// Set the processing callback
  using ProcessCallback =
      std::function<void(Geometry &geo, const TimeContext &time)>;
  void setProcessCallback(ProcessCallback cb) { m_processCallback = cb; }

  /// Initialize solver state
  void reset();

  /// Step the solver forward one frame
  void step();

  /// Get current solver state
  const Geometry &getState() const { return m_state; }

protected:
  void doCook() override;

private:
  Geometry m_state;
  Geometry m_prevState;
  ProcessCallback m_processCallback;
  float m_lastFrame = -1.0f;
};

/**
 * @brief Time expression evaluator.
 * Supports variables: $F (frame), $T (time), $FPS, $DT
 */
class TimeExpression {
public:
  TimeExpression() = default;
  TimeExpression(const std::string &expr);

  /// Parse and set expression string
  void setExpression(const std::string &expr);

  /// Evaluate expression with given time context
  float evaluate(const TimeContext &ctx) const;

  /// Get raw expression string
  const std::string &getExpression() const { return m_expression; }

private:
  std::string m_expression;

  enum class TokenType { Number, Variable, Op, LParen, RParen };
  struct Token {
    TokenType type;
    std::string value;
  };
  std::vector<Token> m_tokens;

  void tokenize();
  float evaluateRPN(const TimeContext &ctx) const;
};

/**
 * @brief Solver loop for controlling multi-frame simulation cache.
 */
class SolverLoop {
public:
  SolverLoop();

  TimeContext context;

  /// Cache of geometry per frame
  std::unordered_map<int, Geometry> cache;

  /// Maximum frames to cache
  int maxCacheFrames = 500;

  /// Whether to use disk caching
  bool useDiskCache = false;
  std::string cachePath;

  /// Add a solver to the loop
  void addSolver(SOPSolverNode *solver);

  /// Remove a solver
  void removeSolver(SOPSolverNode *solver);

  /// Reset all solvers and clear cache
  void reset();

  /// Simulate to target frame
  void simulateTo(float targetFrame);

  /// Get cached geometry for a frame
  const Geometry *getFrame(int frame) const;

  /// Clear cache
  void clearCache();

  /// Save cache to disk
  bool saveCache(const std::string &path);

  /// Load cache from disk
  bool loadCache(const std::string &path);

private:
  std::vector<SOPSolverNode *> m_solvers;
  float m_simulatedFrame = 0.0f;
};

/**
 * @brief Trail SOP - creates trails from moving points.
 * Uses SOP Solver pattern internally.
 */
class TrailNode : public Node {
public:
  TrailNode();

  int trailLength = 10; // Number of frames to trail
  bool computeVelocity = true;

  TimeContext *timeContext = nullptr;

protected:
  void doCook() override;

private:
  std::vector<std::vector<glm::vec3>> m_trailHistory;
  float m_lastFrame = -1.0f;
};

/**
 * @brief Attribute Noise over time.
 */
class TimeNoiseNode : public Node {
public:
  TimeNoiseNode();

  std::string attribute = "P";
  float amplitude = 1.0f;
  float frequency = 1.0f;
  float timeScale = 1.0f;
  glm::vec3 offset = {0, 0, 0};

  TimeContext *timeContext = nullptr;

protected:
  void doCook() override;

private:
  float noise3D(float x, float y, float z) const;
};

} // namespace kinetix
