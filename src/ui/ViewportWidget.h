#pragma once

#include <imgui.h>
#include <ImGuizmo.h>
#include <QMatrix4x4>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <QVector3D>

namespace kinetix {

class Geometry;
class Node;
class TransformNode;

/**
 * @brief 3D Viewport widget for rendering geometry.
 *
 * Uses Qt's OpenGL integration for real-time rendering.
 * Supports orbit camera, pan, and zoom with ImGuizmo transform handles.
 */
class ViewportWidget : public QOpenGLWidget, protected QOpenGLFunctions {
  Q_OBJECT

public:
  explicit ViewportWidget(QWidget *parent = nullptr);
  ~ViewportWidget() override;

  /// Sets the geometry to render.
  void setGeometry(const Geometry *geo);

  /// Sets the selected node for gizmo manipulation.
  void setSelectedNode(Node *node);

  /// Resets the camera to the default view.
  void resetCamera();

protected:
  // OpenGL overrides
  void initializeGL() override;
  void resizeGL(int w, int h) override;
  void paintGL() override;

  // Input events
  void mousePressEvent(QMouseEvent *event) override;
  void mouseReleaseEvent(QMouseEvent *event) override;
  void mouseMoveEvent(QMouseEvent *event) override;
  void wheelEvent(QWheelEvent *event) override;
  void keyPressEvent(QKeyEvent *event) override;

private:
  void updateViewMatrix();
  void renderInfiniteGrid();
  void renderGizmo();
  void computeGeometryCentroid();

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
  QVector3D m_geometryCentroid = {0.0f, 0.0f, 0.0f};

  // Node selection (for gizmo manipulation)
  Node *m_selectedNode = nullptr;

  // Gizmo state
  ImGuizmo::OPERATION m_gizmoOperation = ImGuizmo::TRANSLATE;
  ImGuizmo::MODE m_gizmoMode = ImGuizmo::WORLD;
  float m_objectMatrix[16] = {1, 0, 0, 0, 0, 1, 0, 0,
                              0, 0, 1, 0, 0, 0, 0, 1}; // Identity
  bool m_gizmoInitialized = false;
  bool m_gizmoDragging = false; // Track when gizmo drag started (timing fix)
};

} // namespace kinetix
