#include "core/Application.h"
#include <spdlog/spdlog.h>

int main(int argc, char *argv[]) {
  spdlog::set_level(spdlog::level::debug);

  std::string projectPath = ".";
  if (argc > 1) {
    projectPath = argv[1];
  }

  kinetix::Application app(argc, argv, projectPath);
  return app.run();
}
