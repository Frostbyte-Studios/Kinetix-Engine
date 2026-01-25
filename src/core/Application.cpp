#include "Application.h"
#include "../ui/MainWindow.h"
#include <QApplication>
#include <QTimer>
#include <spdlog/spdlog.h>

namespace kinetix {

Application::Application(int &argc, char **argv, const std::string &projectPath)
    : m_projectPath(projectPath), m_running(true) {
  spdlog::info("Kinetix Engine v{}", getVersion());
  spdlog::info("Project path: {}", m_projectPath);

  m_qtApp = std::make_unique<QApplication>(argc, argv);
  m_mainWindow = std::make_unique<MainWindow>();
}

Application::~Application() { spdlog::info("Shutting down Kinetix Engine."); }

int Application::run() {
  spdlog::info("Starting main loop...");

  // Setup heartbeat timer (60 FPS) for real-time GPU proceduralism
  QTimer timer;
  QObject::connect(&timer, &QTimer::timeout, [&]() {
    // Pulse the graph for simulations (Ocean, Fluids, Crowds)
    m_mainWindow->update();
  });
  timer.start(16);

  m_mainWindow->show();
  return m_qtApp->exec();
}

} // namespace kinetix
