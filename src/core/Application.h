#pragma once

#include <string>

namespace kinetix {

/**
 * @brief The main Application class for the Kinetix Engine.
 * 
 * Handles initialization, main loop, and shutdown of all subsystems.
 */
class Application {
public:
    Application(const std::string& projectPath);
    ~Application();

    /// Runs the main application loop.
    int run();

    /// Returns the current version string.
    static const char* getVersion() { return "0.1.0"; }

private:
    std::string m_projectPath;
    bool m_running = false;
};

} // namespace kinetix
