#include "Application.h"
#include <spdlog/spdlog.h>

namespace kinetix {

Application::Application(const std::string &projectPath)
    : m_projectPath(projectPath), m_running(true) {
  spdlog::info("Kinetix Engine v{}", getVersion());
  spdlog::info("Project path: {}", m_projectPath);
}

Application::~Application() { spdlog::info("Shutting down Kinetix Engine."); }

int Application::run() {
  spdlog::info("Starting main loop...");

  while (m_running) {
    // TODO: Process events
    // TODO: Evaluate graph
    // TODO: Render
    m_running = false; // Exit immediately for now
  }

  return 0;
}

} // namespace kinetix
