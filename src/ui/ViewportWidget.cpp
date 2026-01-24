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
}

void ViewportWidget::resizeGL(int w, int h) {
  m_projectionMatrix.setToIdentity();
  m_projectionMatrix.perspective(45.0f, float(w) / float(h), 0.1f, 1000.0f);
}

void ViewportWidget::paintGL() {
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

  updateViewMatrix();

  // TODO: Implement actual geometry rendering
  // For now, just draw a grid placeholder
  glBegin(GL_LINES);
  glColor3f(0.3f, 0.3f, 0.3f);

  // Draw grid lines
  for (int i = -10; i <= 10; ++i) {
    glVertex3f(float(i), 0.0f, -10.0f);
    glVertex3f(float(i), 0.0f, 10.0f);
    glVertex3f(-10.0f, 0.0f, float(i));
    glVertex3f(10.0f, 0.0f, float(i));
  }
  glEnd();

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

void ViewportWidget::updateViewMatrix() {
  // Calculate camera position from orbit parameters
  float thetaRad = qDegreesToRadians(m_orbitTheta);
  float phiRad = qDegreesToRadians(m_orbitPhi);

  m_cameraPos.setX(m_orbitRadius * std::cos(phiRad) * std::cos(thetaRad));
  m_cameraPos.setY(m_orbitRadius * std::sin(phiRad));
  m_cameraPos.setZ(m_orbitRadius * std::cos(phiRad) * std::sin(thetaRad));

  m_viewMatrix.setToIdentity();
  m_viewMatrix.lookAt(m_cameraPos, m_cameraTarget, m_cameraUp);

  // Apply to OpenGL (legacy fixed-function for simplicity)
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
    // Orbit camera
    m_orbitTheta += dx * 0.5f;
    m_orbitPhi += dy * 0.5f;

    // Clamp vertical angle
    m_orbitPhi = std::clamp(m_orbitPhi, -89.0f, 89.0f);

    update();
  } else if (event->buttons() & Qt::MiddleButton) {
    // Pan camera (simplified)
    m_cameraTarget.setX(m_cameraTarget.x() - dx * 0.01f);
    m_cameraTarget.setY(m_cameraTarget.y() + dy * 0.01f);
    update();
  }

  m_lastMousePos = event->pos();
}

void ViewportWidget::wheelEvent(QWheelEvent *event) {
  // Zoom
  m_orbitRadius -= event->angleDelta().y() * 0.01f;
  m_orbitRadius = std::clamp(m_orbitRadius, 1.0f, 100.0f);
  update();
}

} // namespace kinetix
