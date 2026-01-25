#pragma once

#include <QMainWindow>

class QSplitter;
class QDockWidget;

namespace kinetix {

class ViewportWidget;
class Graph;

/**
 * @brief Main application window for Kinetix.
 *
 * Contains the 3D viewport, node editor, and parameter panel.
 */
class MainWindow : public QMainWindow {
  Q_OBJECT

public:
  explicit MainWindow(QWidget *parent = nullptr);
  ~MainWindow() override;

private slots:
  void onNewProject();
  void onOpenProject();
  void onSaveProject();

private:
  void setupUI();
  void setupMenus();
  void setupDockWidgets();

  // Child widgets
  ViewportWidget *m_viewport = nullptr;
  QDockWidget *m_nodeDock = nullptr;
  QDockWidget *m_paramsDock = nullptr;

  // Engine state
  std::unique_ptr<Graph> m_graph;
  std::unique_ptr<class GPUComputeManager> m_gpuManager;
};

} // namespace kinetix
