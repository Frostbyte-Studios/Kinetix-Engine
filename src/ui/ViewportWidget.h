#pragma once

#include <QMatrix4x4>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <QVector3D>

namespace kinetix {

class Geometry;

/**
 * @brief 3D Viewport widget for rendering geometry.
 *
 * Uses Qt's OpenGL integration for real-time rendering.
 * Supports orbit camera, pan, and zoom.
 */
class ViewportWidget : public QOpenGLWidget, protected QOpenGLFunctions {
  Q_OBJECT

public:
  explicit ViewportWidget(QWidget *parent = nullptr);
  ~ViewportWidget() override;

  /// Sets the geometry to render.
  void setGeometry(const Geometry *geo);

  /// Resets the camera to the default view.
  void resetCamera();

protected:
  // OpenGL overrides
  void initializeGL() override;
  void resizeGL(int w, int h) override;
  void paintGL() override;

  // Mouse input
  void mousePressEvent(QMouseEvent *event);
  void mouseMoveEvent(QMouseEvent *event);
  void wheelEvent(QWheelEvent *event);

private:
  void updateViewMatrix();
  void renderInfiniteGrid();

  // Camera state
  QVector3D m_cameraPos = {5.0f, 5.0f, 5.0f};
  QVector3D m_cameraTarget = {0.0f, 0.0f, 0.0f};
  QVector3D m_cameraUp = {0.0f, 1.0f, 0.0f};

  float m_orbitRadius = 10.0f;
  float m_orbitTheta = 45.0f; // Horizontal angle (degrees)
  float m_orbitPhi = 45.0f;   // Vertical angle (degrees)

  // Matrices
  QMatrix4x4 m_projectionMatrix;
  QMatrix4x4 m_viewMatrix;

  // Shaders
  std::unique_ptr<QOpenGLShaderProgram> m_gridShader;

  // Mouse tracking
  QPoint m_lastMousePos;

  // Geometry to render
  const Geometry *m_geometry = nullptr;
};

} // namespace kinetix
