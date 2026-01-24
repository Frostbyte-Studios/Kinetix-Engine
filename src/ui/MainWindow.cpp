#include "MainWindow.h"
#include "../graph/Graph.h"
#include "ViewportWidget.h"
#include <QDockWidget>
#include <QLabel>
#include <QMenuBar>
#include <QSplitter>
#include <QStatusBar>

namespace kinetix {

MainWindow::MainWindow(QWidget *parent) : QMainWindow(parent) {
  m_graph = std::make_unique<Graph>();
  setupUI();
  setupMenus();
  setupDockWidgets();
}

MainWindow::~MainWindow() = default;

void MainWindow::setupUI() {
  setWindowTitle("Kinetix Engine");
  resize(1400, 900);

  // Central widget is the 3D viewport
  m_viewport = new ViewportWidget(this);
  setCentralWidget(m_viewport);

  // Status Bar
  statusBar()->showMessage("Ready");
}

void MainWindow::setupMenus() {
  // File Menu
  auto *fileMenu = menuBar()->addMenu("&File");
  fileMenu->addAction("&New Project", this, &MainWindow::onNewProject,
                      QKeySequence::New);
  fileMenu->addAction("&Open Project...", this, &MainWindow::onOpenProject,
                      QKeySequence::Open);
  fileMenu->addAction("&Save Project", this, &MainWindow::onSaveProject,
                      QKeySequence::Save);
  fileMenu->addSeparator();
  fileMenu->addAction("E&xit", this, &QMainWindow::close, QKeySequence::Quit);

  // Edit Menu
  auto *editMenu = menuBar()->addMenu("&Edit");
  editMenu->addAction("&Undo");
  editMenu->addAction("&Redo");

  // View Menu
  auto *viewMenu = menuBar()->addMenu("&View");
  viewMenu->addAction("Reset Camera", m_viewport, &ViewportWidget::resetCamera);

  // Help Menu
  auto *helpMenu = menuBar()->addMenu("&Help");
  helpMenu->addAction("&About Kinetix");
}

void MainWindow::setupDockWidgets() {
  // Node Editor Dock (placeholder for QtNodes integration)
  m_nodeDock = new QDockWidget("Node Graph", this);
  m_nodeDock->setWidget(
      new QLabel("Node Editor (QtNodes integration pending)"));
  m_nodeDock->setMinimumWidth(300);
  addDockWidget(Qt::BottomDockWidgetArea, m_nodeDock);

  // Parameters Dock
  m_paramsDock = new QDockWidget("Parameters", this);
  m_paramsDock->setWidget(new QLabel("Parameter Editor"));
  m_paramsDock->setMinimumWidth(250);
  addDockWidget(Qt::RightDockWidgetArea, m_paramsDock);
}

void MainWindow::onNewProject() {
  m_graph = std::make_unique<Graph>();
  statusBar()->showMessage("New project created");
}

void MainWindow::onOpenProject() {
  // TODO: Implement file dialog and loading
  statusBar()->showMessage("Open project not implemented yet");
}

void MainWindow::onSaveProject() {
  // TODO: Implement file dialog and saving
  statusBar()->showMessage("Save project not implemented yet");
}

} // namespace kinetix
