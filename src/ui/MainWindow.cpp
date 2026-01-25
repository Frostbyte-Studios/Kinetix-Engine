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

#include "../gpu/GPUCompute.h"
#include "../graph/Node.h"
#include <spdlog/spdlog.h>

namespace kinetix {

MainWindow::MainWindow(QWidget *parent) : QMainWindow(parent) {
  m_gpuManager = std::make_unique<GPUComputeManager>();
  if (!m_gpuManager->initialize()) {
    spdlog::error("Failed to initialize GPU Compute");
  }

  m_graph = std::make_unique<Graph>();
  m_graph->setGPUManager(m_gpuManager.get());

  setupUI();
  setupMenus();
  setupDockWidgets();

  // Temporary: Create a test graph with GPU Erosion
  auto hf = m_graph->createNode<HeightfieldNode>(512, 100.0f);
  hf->noiseAmplitude = 40.0f;
  hf->noiseFrequency = 0.015f;

  auto erode = m_graph->createNode<HeightfieldErodeNode>();
  erode->iterations = 500; // 500 steps of erosion!
  erode->useGPU = true;
  erode->addInput(hf);

  m_graph->setOutputNode(erode);

  auto result = m_graph->evaluate();
  if (result) {
    m_viewport->setGeometry(result);
  }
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
