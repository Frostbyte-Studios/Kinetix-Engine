#include "ViewportWidget.h"
#include "../kernel/Geometry.h"
#include <QMouseEvent>
#include <QWheelEvent>
#include <cmath>

namespace kinetix {

ViewportWidget::ViewportWidget(QWidget *parent) : QOpenGLWidget(parent) {
  setMinimumSize(400, 300);
}

ViewportWidget::~ViewportWidget() = default;

void ViewportWidget::setGeometry(const Geometry *geo) {
  m_geometry = geo;
  update(); // Trigger repaint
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

  // Render the actual geometry first
  if (m_geometry) {
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE); // Ensure writing to depth

    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_COLOR_MATERIAL);

    // Simple headlamp lighting
    GLfloat lightPos[] = {m_cameraPos.x(), m_cameraPos.y(), m_cameraPos.z(),
                          1.0f};
    glLightfv(GL_LIGHT0, GL_POSITION, lightPos);

    // Draw shaded triangles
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
  }

  // Render Infinite Grid AFTER geometry so it can be occluded properly
  // Since it has alpha, it must be rendered after opaque objects.
  renderInfiniteGrid();

  // Draw coordinate axes
  glBegin(GL_LINES);
  // X axis (red)
  glColor3f(1.0f, 0.2f, 0.2f);
  glVertex3f(0.0f, 0.0f, 0.0f);
  glVertex3f(2.0f, 0.0f, 0.0f);
  // Y axis (green)
  glColor3f(0.2f, 1.0f, 0.2f);
  glVertex3f(0.0f, 0.0f, 0.0f);
  glVertex3f(0.0f, 2.0f, 0.0f);
  // Z axis (blue)
  glColor3f(0.2f, 0.2f, 1.0f);
  glVertex3f(0.0f, 0.0f, 0.0f);
  glVertex3f(0.0f, 0.0f, 2.0f);
  glEnd();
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
  m_lastMousePos = event->pos();
}

void ViewportWidget::mouseMoveEvent(QMouseEvent *event) {
  int dx = event->pos().x() - m_lastMousePos.x();
  int dy = event->pos().y() - m_lastMousePos.y();

  if (event->buttons() & Qt::LeftButton) {
    if (event->modifiers() & Qt::ControlModifier) {
      // Pan camera
      float thetaRad = qDegreesToRadians(m_orbitTheta);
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
    float thetaRad = qDegreesToRadians(m_orbitTheta);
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
  float factor = std::pow(1.001f, -event->angleDelta().y());
  m_orbitRadius *= factor;

  m_orbitRadius = std::clamp(m_orbitRadius, 1.0f, 500.0f);
  update();
}

} // namespace kinetix
