#include "Application.h"
#include "../ui/MainWindow.h"
#include <QApplication>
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

  m_mainWindow->show();
  return m_qtApp->exec();
}

} // namespace kinetix
