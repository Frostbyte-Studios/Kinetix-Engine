#include "ImGuiQt.h"
#include <QKeyEvent>
#include <QMouseEvent>
#include <QWheelEvent>
#include <imgui.h>
#include <imgui_impl_opengl2.h>

namespace kinetix {

static bool s_initialized = false;

void ImGuiQt::init(QOpenGLWidget *widget) {
  if (s_initialized)
    return;

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGuiIO &io = ImGui::GetIO();
  io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

  // Style
  ImGui::StyleColorsDark();

  // Initialize OpenGL2 backend
  ImGui_ImplOpenGL2_Init();

  s_initialized = true;
}

void ImGuiQt::shutdown() {
  if (!s_initialized)
    return;

  ImGui_ImplOpenGL2_Shutdown();
  ImGui::DestroyContext();
  s_initialized = false;
}

void ImGuiQt::beginFrame(int width, int height) {
  ImGuiIO &io = ImGui::GetIO();
  io.DisplaySize =
      ImVec2(static_cast<float>(width), static_cast<float>(height));

  ImGui_ImplOpenGL2_NewFrame();
  ImGui::NewFrame();
}

void ImGuiQt::endFrame() {
  ImGui::Render();
  ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());
}

void ImGuiQt::processMouseEvent(QMouseEvent *event, float devicePixelRatio) {
  ImGuiIO &io = ImGui::GetIO();
  // Scale mouse coordinates by devicePixelRatio for Retina/HiDPI displays
  io.MousePos = ImVec2(static_cast<float>(event->pos().x()) * devicePixelRatio,
                       static_cast<float>(event->pos().y()) * devicePixelRatio);

  if (event->type() == QEvent::MouseButtonPress ||
      event->type() == QEvent::MouseButtonRelease) {
    bool pressed = (event->type() == QEvent::MouseButtonPress);
    if (event->button() == Qt::LeftButton)
      io.MouseDown[0] = pressed;
    if (event->button() == Qt::RightButton)
      io.MouseDown[1] = pressed;
    if (event->button() == Qt::MiddleButton)
      io.MouseDown[2] = pressed;
  }
}

void ImGuiQt::processWheelEvent(QWheelEvent *event) {
  ImGuiIO &io = ImGui::GetIO();
  io.MouseWheel += event->angleDelta().y() / 120.0f;
}

void ImGuiQt::processKeyEvent(QKeyEvent *event, bool pressed) {
  ImGuiIO &io = ImGui::GetIO();
  int key = event->key();

  // Map Qt keys to ImGui keys (basic subset)
  if (key >= Qt::Key_A && key <= Qt::Key_Z) {
    io.AddKeyEvent(static_cast<ImGuiKey>(ImGuiKey_A + (key - Qt::Key_A)),
                   pressed);
  }
  if (key == Qt::Key_Escape) {
    io.AddKeyEvent(ImGuiKey_Escape, pressed);
  }
}

} // namespace kinetix
