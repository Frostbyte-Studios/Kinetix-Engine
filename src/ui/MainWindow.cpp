#include "MainWindow.h"
#include "../graph/Graph.h"
#include "../io/FileIO.h"
#include "ViewportWidget.h"
#include <QDockWidget>
#include <QFileDialog>
#include <QLabel>
#include <QMenuBar>
#include <QMessageBox>
#include <QSplitter>
#include <QStatusBar>

#include "../graph/Node.h"

namespace kinetix {

MainWindow::MainWindow(QWidget *parent) : QMainWindow(parent) {
  m_graph = std::make_unique<Graph>();
  setupUI();
  setupMenus();
  setupDockWidgets();

  // Temporary: Create a test node and add it to the graph
  auto box = m_graph->createNode<BoxNode>(2.0f);
  m_graph->setOutputNode(box);
  m_viewport->setGeometry(m_graph->evaluate());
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
  QString fileName = QFileDialog::getOpenFileName(
      this, "Open Project", "", "Kinetix Project (*.knxp);;All Files (*)");

  if (fileName.isEmpty())
    return;

  if (ProjectFile::load(fileName.toStdString(), *m_graph)) {
    statusBar()->showMessage(QString("Project loaded: %1").arg(fileName));
  } else {
    QMessageBox::critical(this, "Error", "Failed to load project file.");
  }
}

void MainWindow::onSaveProject() {
  QString fileName = QFileDialog::getSaveFileName(
      this, "Save Project", "", "Kinetix Project (*.knxp);;All Files (*)");

  if (fileName.isEmpty())
    return;

  // Add extension if missing
  if (!fileName.endsWith(".knxp")) {
    fileName += ".knxp";
  }

  if (ProjectFile::save(fileName.toStdString(), *m_graph)) {
    statusBar()->showMessage(QString("Project saved: %1").arg(fileName));
  } else {
    QMessageBox::critical(this, "Error", "Failed to save project file.");
  }
}

} // namespace kinetix
