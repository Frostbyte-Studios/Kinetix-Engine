#include <memory>
#include <string>

class QApplication;

namespace kinetix {

class MainWindow;

/**
 * @brief The main Application class for the Kinetix Engine.
 *
 * Handles initialization, main loop, and shutdown of all subsystems.
 */
class Application {
public:
  Application(int &argc, char **argv, const std::string &projectPath);
  ~Application();

  /// Runs the main application loop.
  int run();

  /// Returns the current version string.
  static const char *getVersion() { return "0.1.0"; }

private:
  std::string m_projectPath;
  bool m_running = false;

  std::unique_ptr<QApplication> m_qtApp;
  std::unique_ptr<MainWindow> m_mainWindow;
};

} // namespace kinetix
