#pragma once

#include <QOpenGLWidget>

namespace kinetix {

/**
 * @brief Bridge class for integrating Dear ImGui with Qt's OpenGL context.
 *
 * Handles ImGui initialization, frame management, and input forwarding.
 */
class ImGuiQt {
public:
  /// Initialize ImGui for use with a QOpenGLWidget.
  static void init(QOpenGLWidget *widget);

  /// Shutdown ImGui and release resources.
  static void shutdown();

  /// Begin a new ImGui frame. Call before any ImGui/ImGuizmo rendering.
  static void beginFrame(int width, int height);

  /// End the ImGui frame and render draw data. Call after all ImGui rendering.
  static void endFrame();

  /// Forward a Qt mouse event to ImGui (devicePixelRatio for Retina scaling).
  static void processMouseEvent(QMouseEvent *event,
                                float devicePixelRatio = 1.0f);

  /// Forward a Qt wheel event to ImGui.
  static void processWheelEvent(QWheelEvent *event);

  /// Forward a Qt key event to ImGui.
  static void processKeyEvent(QKeyEvent *event, bool pressed);
};

} // namespace kinetix
