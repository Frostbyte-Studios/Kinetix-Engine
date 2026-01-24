#pragma once

#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace kinetix {

/**
 * @brief Single work item in PDG.
 */
struct WorkItem {
  int id = -1;
  std::string name;

  enum class State { Pending, Queued, Cooking, Complete, Failed };
  State state = State::Pending;

  std::unordered_map<std::string, std::string> attributes;
  std::vector<int> dependencies;
  std::vector<int> outputs;

  std::string command;
  std::string workingDir;
  int priority = 0;
  int batchIndex = 0;

  std::function<bool(WorkItem &item)> cookFunction;

  float cookTime = 0.0f;
  std::string errorMessage;
};

/**
 * @brief PDG node that generates work items.
 */
class TOPNode {
public:
  TOPNode(const std::string &name);
  virtual ~TOPNode() = default;

  std::string name;
  std::vector<TOPNode *> inputs;
  std::vector<WorkItem> workItems;

  bool isDirty = true;

  virtual void generate() = 0;
  virtual void cook(WorkItem &item) = 0;

  void addInput(TOPNode *node) { inputs.push_back(node); }
  void clearWorkItems() { workItems.clear(); }

protected:
  int m_nextId = 0;
  WorkItem &createWorkItem();
};

/**
 * @brief File pattern node - generates work items from files.
 */
class FilePatternTOP : public TOPNode {
public:
  FilePatternTOP();

  std::string pattern = "*.obj";
  std::string directory = ".";
  bool recursive = false;

  void generate() override;
  void cook(WorkItem &item) override;
};

/**
 * @brief Wedge node - creates parameter variations.
 */
class WedgeTOP : public TOPNode {
public:
  WedgeTOP();

  struct WedgeAttribute {
    std::string name;
    std::vector<std::string> values;
  };

  std::vector<WedgeAttribute> wedgeAttribs;
  int wedgeCount = 10;
  bool useRandom = false;
  int seed = 0;

  void generate() override;
  void cook(WorkItem &item) override;
};

/**
 * @brief Generic processor node.
 */
class GenericProcessorTOP : public TOPNode {
public:
  GenericProcessorTOP();

  std::function<bool(WorkItem &)> processor;

  void generate() override;
  void cook(WorkItem &item) override;
};

/**
 * @brief Command execution node.
 */
class CommandTOP : public TOPNode {
public:
  CommandTOP();

  std::string commandTemplate;

  void generate() override;
  void cook(WorkItem &item) override;

private:
  std::string expandCommand(const WorkItem &item) const;
};

/**
 * @brief Wait for all inputs node.
 */
class WaitForAllTOP : public TOPNode {
public:
  WaitForAllTOP();

  void generate() override;
  void cook(WorkItem &item) override;
};

/**
 * @brief PDG scheduler for work item execution.
 */
class PDGScheduler {
public:
  PDGScheduler();
  ~PDGScheduler();

  enum class Mode { Serial, Parallel, LocalFarm };
  Mode mode = Mode::Parallel;
  int maxThreads = 4;

  std::function<void(const WorkItem &)> onItemComplete;
  std::function<void(const WorkItem &)> onItemFailed;
  std::function<void(float)> onProgressUpdate;

  void schedule(TOPNode *rootNode);
  void cook();
  void cancel();

  bool isRunning() const { return m_running; }
  float progress() const { return m_progress; }
  int completedCount() const { return m_completedCount; }
  int totalCount() const { return m_totalCount; }

private:
  std::vector<TOPNode *> m_nodes;
  std::queue<WorkItem *> m_workQueue;
  std::mutex m_mutex;
  std::condition_variable m_cv;
  std::vector<std::thread> m_workers;
  std::atomic<bool> m_running{false};
  std::atomic<int> m_completedCount{0};
  int m_totalCount = 0;
  float m_progress = 0.0f;

  void topologicalSort(TOPNode *node, std::vector<TOPNode *> &sorted,
                       std::unordered_map<TOPNode *, bool> &visited);
  void workerThread();
};

/**
 * @brief PDG graph container.
 */
class PDGGraph {
public:
  PDGGraph();

  std::vector<std::unique_ptr<TOPNode>> nodes;
  PDGScheduler scheduler;

  template <typename T, typename... Args> T *createNode(Args &&...args) {
    auto node = std::make_unique<T>(std::forward<Args>(args)...);
    T *ptr = node.get();
    nodes.push_back(std::move(node));
    return ptr;
  }

  void cook();
  void dirtyAll();
};

} // namespace kinetix
