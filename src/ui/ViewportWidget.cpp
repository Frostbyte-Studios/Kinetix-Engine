#include "ViewportWidget.h"
#include "../graph/Node.h"
#include "../kernel/Geometry.h"
#include "ImGuiQt.h"
#include <ImGuizmo.h>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QWheelEvent>
#include <cmath>
#include <imgui.h>
#include <spdlog/spdlog.h>

namespace kinetix {

ViewportWidget::ViewportWidget(QWidget *parent) : QOpenGLWidget(parent) {
  setMinimumSize(400, 300);
  setFocusPolicy(Qt::StrongFocus); // Enable keyboard focus
}

ViewportWidget::~ViewportWidget() {
  makeCurrent();
  ImGuiQt::shutdown();
  doneCurrent();
}

void ViewportWidget::setGeometry(const Geometry *geo) {
  m_geometry = geo;
  if (m_geometry && !m_geometry->P.empty()) {
    computeGeometryCentroid();
    // Initialize gizmo matrix at geometry centroid
    m_objectMatrix[12] = m_geometryCentroid.x();
    m_objectMatrix[13] = m_geometryCentroid.y();
    m_objectMatrix[14] = m_geometryCentroid.z();
    m_gizmoInitialized = true;
  }
  update();
}

void ViewportWidget::setSelectedNode(Node *node) {
  m_selectedNode = node;

  // If it's a TransformNode, initialize gizmo matrix from its parameters
  if (auto *transformNode = dynamic_cast<TransformNode *>(node)) {
    // Reset to identity
    for (int i = 0; i < 16; ++i) {
      m_objectMatrix[i] = (i % 5 == 0) ? 1.0f : 0.0f;
    }

    // Set translation from node parameters
    m_objectMatrix[12] = transformNode->translate.x;
    m_objectMatrix[13] = transformNode->translate.y;
    m_objectMatrix[14] = transformNode->translate.z;

    m_gizmoInitialized = true;
    update();
  }
}

void ViewportWidget::resetCamera() {
  m_orbitRadius = 10.0f;
  m_orbitTheta = 45.0f;
  m_orbitPhi = 45.0f;
  updateViewMatrix();
  update();
}

void ViewportWidget::initializeGL() {
  initializeOpenGLFunctions();
  glClearColor(0.15f, 0.15f, 0.15f, 1.0f);
  glEnable(GL_DEPTH_TEST);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

  // Initialize ImGui
  ImGuiQt::init(this);

  // Load grid shaders
  m_gridShader = std::make_unique<QOpenGLShaderProgram>();
  if (!m_gridShader->addShaderFromSourceFile(QOpenGLShader::Vertex,
                                             "shaders/infinite_grid.vert")) {
    qWarning() << "Failed to load vertex shader:" << m_gridShader->log();
  }
  if (!m_gridShader->addShaderFromSourceFile(QOpenGLShader::Fragment,
                                             "shaders/infinite_grid.frag")) {
    qWarning() << "Failed to load fragment shader:" << m_gridShader->log();
  }
  if (!m_gridShader->link()) {
    qWarning() << "Failed to link shader program:" << m_gridShader->log();
  }
}

void ViewportWidget::resizeGL(int w, int h) {
  m_projectionMatrix.setToIdentity();
  m_projectionMatrix.perspective(45.0f, float(w) / float(h), 0.1f, 1000.0f);
}

void ViewportWidget::paintGL() {
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

  updateViewMatrix();

  // Render the actual geometry with gizmo transform applied
  if (m_geometry) {
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);

    // Apply gizmo transform relative to centroid
    glPushMatrix();
    if (m_gizmoInitialized) {
      // Move to centroid, apply full gizmo transform, move back
      glTranslatef(m_geometryCentroid.x(), m_geometryCentroid.y(),
                   m_geometryCentroid.z());

      // Apply the full gizmo matrix (rotation, scale, translation offset)
      float deltaMatrix[16];
      for (int i = 0; i < 16; ++i)
        deltaMatrix[i] = m_objectMatrix[i];
      // Adjust translation to be relative
      deltaMatrix[12] -= m_geometryCentroid.x();
      deltaMatrix[13] -= m_geometryCentroid.y();
      deltaMatrix[14] -= m_geometryCentroid.z();
      glMultMatrixf(deltaMatrix);

      glTranslatef(-m_geometryCentroid.x(), -m_geometryCentroid.y(),
                   -m_geometryCentroid.z());
    }

    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_COLOR_MATERIAL);

    GLfloat lightPos[] = {m_cameraPos.x(), m_cameraPos.y(), m_cameraPos.z(),
                          1.0f};
    glLightfv(GL_LIGHT0, GL_POSITION, lightPos);

    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glBegin(GL_TRIANGLES);
    for (uint32_t idx : m_geometry->indices) {
      if (idx < m_geometry->P.size()) {
        if (idx < m_geometry->Cd.size()) {
          glColor3f(m_geometry->Cd[idx].x, m_geometry->Cd[idx].y,
                    m_geometry->Cd[idx].z);
        } else {
          glColor3f(0.6f, 0.6f, 0.6f); // Default gray
        }

        if (idx < m_geometry->N.size()) {
          glNormal3f(m_geometry->N[idx].x, m_geometry->N[idx].y,
                     m_geometry->N[idx].z);
        }

        glVertex3f(m_geometry->P[idx].x, m_geometry->P[idx].y,
                   m_geometry->P[idx].z);
      }
    }
    glEnd();

    glDisable(GL_LIGHTING);

    // Draw wireframe overlay (subtle)
    int numTris = m_geometry->numFaces();
    if (numTris < 50000) { // Only draw wireframe for manageable densities
      glEnable(GL_POLYGON_OFFSET_FILL);
      glPolygonOffset(1.0, 1.0);
      glColor3f(0.1f, 0.1f, 0.1f);
      glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
      glBegin(GL_TRIANGLES);
      for (uint32_t idx : m_geometry->indices) {
        if (idx < m_geometry->P.size()) {
          glVertex3f(m_geometry->P[idx].x, m_geometry->P[idx].y,
                     m_geometry->P[idx].z);
        }
      }
      glEnd();
      glDisable(GL_POLYGON_OFFSET_FILL);
    }
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);

    // Draw points (subtle)
    if (m_geometry->P.size() < 100000) {
      glPointSize(2.0f);
      glBegin(GL_POINTS);
      glColor4f(1.0f, 1.0f, 1.0f, 0.5f);
      for (const auto &p : m_geometry->P) {
        glVertex3f(p.x, p.y, p.z);
      }
      glEnd();
    }

    glPopMatrix(); // Restore matrix after transform
  }

  // Render Infinite Grid AFTER geometry so it can be occluded properly
  renderInfiniteGrid();

  // Render ImGuizmo gizmo overlay (replaces legacy coordinate axes)
  renderGizmo();
}

void ViewportWidget::renderGizmo() {
  if (!m_gizmoInitialized || !m_geometry) {
    return;
  }

  // Get actual pixel dimensions (critical for Retina/HiDPI displays)
  float dpr = devicePixelRatio();
  float vpWidth = width() * dpr;
  float vpHeight = height() * dpr;

  ImGuiQt::beginFrame(static_cast<int>(vpWidth), static_cast<int>(vpHeight));

  ImGuizmo::BeginFrame();
  ImGuizmo::SetRect(0, 0, vpWidth, vpHeight);

  // Gizmo size: 0.15 = 15% of screen (balanced for visibility and interaction)
  ImGuizmo::SetGizmoSizeClipSpace(0.15f);

  // Convert QMatrix4x4 to float arrays
  float view[16];
  float proj[16];
  for (int i = 0; i < 16; ++i) {
    view[i] = m_viewMatrix.constData()[i];
    proj[i] = m_projectionMatrix.constData()[i];
  }

  bool manipulated = ImGuizmo::Manipulate(view, proj, m_gizmoOperation,
                                          m_gizmoMode, m_objectMatrix);
  if (manipulated) {
    // Write the gizmo transform back to the selected TransformNode
    if (auto *transformNode = dynamic_cast<TransformNode *>(m_selectedNode)) {
      // Extract translation from the matrix (column-major, bottom row)
      transformNode->translate.x = m_objectMatrix[12];
      transformNode->translate.y = m_objectMatrix[13];
      transformNode->translate.z = m_objectMatrix[14];

      // Mark the node as dirty to trigger re-cooking
      transformNode->markDirty();

      spdlog::debug("Updated TransformNode: translate=({}, {}, {})",
                    transformNode->translate.x, transformNode->translate.y,
                    transformNode->translate.z);
    }

    update(); // Trigger repaint to show geometry movement
  }

  ImGuiQt::endFrame();
}

void ViewportWidget::computeGeometryCentroid() {
  if (!m_geometry || m_geometry->P.empty()) {
    m_geometryCentroid = {0.0f, 0.0f, 0.0f};
    return;
  }

  // Compute bounding box center
  float minX = m_geometry->P[0].x, maxX = m_geometry->P[0].x;
  float minY = m_geometry->P[0].y, maxY = m_geometry->P[0].y;
  float minZ = m_geometry->P[0].z, maxZ = m_geometry->P[0].z;

  for (const auto &p : m_geometry->P) {
    minX = std::min(minX, p.x);
    maxX = std::max(maxX, p.x);
    minY = std::min(minY, p.y);
    maxY = std::max(maxY, p.y);
    minZ = std::min(minZ, p.z);
    maxZ = std::max(maxZ, p.z);
  }

  m_geometryCentroid = QVector3D((minX + maxX) / 2.0f, (minY + maxY) / 2.0f,
                                 (minZ + maxZ) / 2.0f);
}

void ViewportWidget::renderInfiniteGrid() {
  if (!m_gridShader || !m_gridShader->isLinked())
    return;

  m_gridShader->bind();
  m_gridShader->setUniformValue("cameraPos", m_cameraPos);

  // Note: For GLSL 120, we use fixed-function matrices
  // gl_ModelViewProjectionMatrix They are automatically populated by the
  // fixed-function stack.

  // Draw a very large quad at the origin
  float s = 2000.0f;
  float yOffset = -0.01f; // Avoid z-fighting with terrain
  glBegin(GL_QUADS);
  glVertex3f(-s, yOffset, -s);
  glVertex3f(s, yOffset, -s);
  glVertex3f(s, yOffset, s);
  glVertex3f(-s, yOffset, s);
  glEnd();

  m_gridShader->release();
}

void ViewportWidget::updateViewMatrix() {
  float thetaRad = qDegreesToRadians(m_orbitTheta);
  float phiRad = qDegreesToRadians(m_orbitPhi);

  m_cameraPos.setX(m_cameraTarget.x() +
                   m_orbitRadius * std::cos(phiRad) * std::cos(thetaRad));
  m_cameraPos.setY(m_cameraTarget.y() + m_orbitRadius * std::sin(phiRad));
  m_cameraPos.setZ(m_cameraTarget.z() +
                   m_orbitRadius * std::cos(phiRad) * std::sin(thetaRad));

  m_viewMatrix.setToIdentity();
  m_viewMatrix.lookAt(m_cameraPos, m_cameraTarget, m_cameraUp);

  glMatrixMode(GL_PROJECTION);
  glLoadMatrixf(m_projectionMatrix.constData());
  glMatrixMode(GL_MODELVIEW);
  glLoadMatrixf(m_viewMatrix.constData());
}

void ViewportWidget::mousePressEvent(QMouseEvent *event) {
  ImGuiQt::processMouseEvent(event, devicePixelRatio());

  // Start gizmo drag if mouse is over gizmo
  if (event->button() == Qt::LeftButton && ImGuizmo::IsOver()) {
    m_gizmoDragging = true;
    update(); // Trigger a repaint to start the gizmo manipulation
    return;
  }

  // Block camera if gizmo is being used
  if (ImGuizmo::IsUsing() || m_gizmoDragging)
    return;

  m_lastMousePos = event->pos();
}

void ViewportWidget::mouseReleaseEvent(QMouseEvent *event) {
  ImGuiQt::processMouseEvent(event, devicePixelRatio());

  // Stop gizmo drag on release
  if (event->button() == Qt::LeftButton) {
    m_gizmoDragging = false;
  }
  update();
}

void ViewportWidget::mouseMoveEvent(QMouseEvent *event) {
  ImGuiQt::processMouseEvent(event, devicePixelRatio());

  // Block camera if gizmo is being dragged
  if (ImGuizmo::IsUsing() || m_gizmoDragging) {
    update();
    return;
  }

  int dx = event->pos().x() - m_lastMousePos.x();
  int dy = event->pos().y() - m_lastMousePos.y();

  if (event->buttons() & Qt::LeftButton) {
    if (event->modifiers() & Qt::ControlModifier) {
      // Pan camera
      QVector3D forward = (m_cameraTarget - m_cameraPos).normalized();
      QVector3D right =
          QVector3D::crossProduct(forward, m_cameraUp).normalized();
      QVector3D localUp = QVector3D::crossProduct(right, forward).normalized();

      float panSpeed = m_orbitRadius * 0.001f;
      m_cameraTarget -= right * dx * panSpeed;
      m_cameraTarget += localUp * dy * panSpeed;
      update();
    } else {
      // Orbit camera
      m_orbitTheta += dx * 0.5f;
      m_orbitPhi += dy * 0.5f;
      m_orbitPhi = std::clamp(m_orbitPhi, -89.0f, 89.0f);
      update();
    }
  } else if (event->buttons() & Qt::MiddleButton) {
    // Standard pan
    QVector3D forward = (m_cameraTarget - m_cameraPos).normalized();
    QVector3D right = QVector3D::crossProduct(forward, m_cameraUp).normalized();
    QVector3D localUp = QVector3D::crossProduct(right, forward).normalized();

    float panSpeed = m_orbitRadius * 0.001f;
    m_cameraTarget -= right * dx * panSpeed;
    m_cameraTarget += localUp * dy * panSpeed;
    update();
  }

  m_lastMousePos = event->pos();
}

void ViewportWidget::wheelEvent(QWheelEvent *event) {
  ImGuiQt::processWheelEvent(event);
  float factor = std::pow(1.001f, -event->angleDelta().y());
  m_orbitRadius *= factor;

  m_orbitRadius = std::clamp(m_orbitRadius, 1.0f, 500.0f);
  update();
}

void ViewportWidget::keyPressEvent(QKeyEvent *event) {
  ImGuiQt::processKeyEvent(event, true);

  // Gizmo mode hotkeys
  switch (event->key()) {
  case Qt::Key_T:
    m_gizmoOperation = ImGuizmo::TRANSLATE;
    break;
  case Qt::Key_R:
    m_gizmoOperation = ImGuizmo::ROTATE;
    break;
  case Qt::Key_S:
    m_gizmoOperation = ImGuizmo::SCALE;
    break;
  case Qt::Key_W:
    m_gizmoMode = ImGuizmo::WORLD;
    break;
  case Qt::Key_L:
    m_gizmoMode = ImGuizmo::LOCAL;
    break;
  default:
    break;
  }
  update();
}

} // namespace kinetix
