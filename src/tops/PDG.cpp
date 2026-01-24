#include "PDG.h"
#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <random>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- TOPNode ---

TOPNode::TOPNode(const std::string &name) : name(name) {}

WorkItem &TOPNode::createWorkItem() {
  WorkItem item;
  item.id = m_nextId++;
  item.name = name + "_" + std::to_string(item.id);
  workItems.push_back(item);
  return workItems.back();
}

// --- FilePatternTOP ---

FilePatternTOP::FilePatternTOP() : TOPNode("FilePattern") {}

void FilePatternTOP::generate() {
  clearWorkItems();

  try {
    std::filesystem::path dir(directory);
    if (!std::filesystem::exists(dir)) {
      spdlog::error("FilePatternTOP: directory not found: {}", directory);
      return;
    }

    auto matchPattern = [this](const std::string &filename) -> bool {
      if (pattern.empty() || pattern == "*")
        return true;
      std::string pat = pattern;
      if (pat[0] == '*') {
        std::string ext = pat.substr(1);
        return filename.size() >= ext.size() &&
               filename.substr(filename.size() - ext.size()) == ext;
      }
      return filename == pattern;
    };

    if (recursive) {
      for (auto &entry : std::filesystem::recursive_directory_iterator(dir)) {
        if (entry.is_regular_file() &&
            matchPattern(entry.path().filename().string())) {
          auto &item = createWorkItem();
          item.attributes["file"] = entry.path().string();
          item.attributes["filename"] = entry.path().filename().string();
          item.attributes["directory"] = entry.path().parent_path().string();
        }
      }
    } else {
      for (auto &entry : std::filesystem::directory_iterator(dir)) {
        if (entry.is_regular_file() &&
            matchPattern(entry.path().filename().string())) {
          auto &item = createWorkItem();
          item.attributes["file"] = entry.path().string();
          item.attributes["filename"] = entry.path().filename().string();
          item.attributes["directory"] = entry.path().parent_path().string();
        }
      }
    }
  } catch (const std::exception &e) {
    spdlog::error("FilePatternTOP: {}", e.what());
  }

  spdlog::info("FilePatternTOP: found {} files", workItems.size());
}

void FilePatternTOP::cook(WorkItem &item) {
  item.state = WorkItem::State::Complete;
}

// --- WedgeTOP ---

WedgeTOP::WedgeTOP() : TOPNode("Wedge") {}

void WedgeTOP::generate() {
  clearWorkItems();

  std::vector<WorkItem> inputItems;
  for (auto *input : inputs) {
    for (auto &item : input->workItems) {
      inputItems.push_back(item);
    }
  }

  if (inputItems.empty()) {
    WorkItem base;
    base.id = 0;
    inputItems.push_back(base);
  }

  std::mt19937 rng(seed);

  for (const auto &baseItem : inputItems) {
    if (useRandom) {
      for (int w = 0; w < wedgeCount; ++w) {
        auto &item = createWorkItem();
        item.attributes = baseItem.attributes;
        item.attributes["wedgeindex"] = std::to_string(w);

        for (const auto &attrib : wedgeAttribs) {
          if (!attrib.values.empty()) {
            std::uniform_int_distribution<int> dist(0,
                                                    attrib.values.size() - 1);
            item.attributes[attrib.name] = attrib.values[dist(rng)];
          }
        }
      }
    } else {
      std::vector<std::vector<int>> combinations;
      std::vector<int> current;

      std::function<void(int)> generateCombinations = [&](int attrIdx) {
        if (attrIdx >= wedgeAttribs.size()) {
          combinations.push_back(current);
          return;
        }
        for (int i = 0; i < wedgeAttribs[attrIdx].values.size(); ++i) {
          current.push_back(i);
          generateCombinations(attrIdx + 1);
          current.pop_back();
        }
      };

      if (!wedgeAttribs.empty()) {
        generateCombinations(0);
      } else {
        combinations.push_back({});
      }

      for (size_t c = 0; c < combinations.size(); ++c) {
        auto &item = createWorkItem();
        item.attributes = baseItem.attributes;
        item.attributes["wedgeindex"] = std::to_string(c);

        for (size_t a = 0;
             a < wedgeAttribs.size() && a < combinations[c].size(); ++a) {
          item.attributes[wedgeAttribs[a].name] =
              wedgeAttribs[a].values[combinations[c][a]];
        }
      }
    }
  }

  spdlog::info("WedgeTOP: generated {} work items", workItems.size());
}

void WedgeTOP::cook(WorkItem &item) { item.state = WorkItem::State::Complete; }

// --- GenericProcessorTOP ---

GenericProcessorTOP::GenericProcessorTOP() : TOPNode("GenericProcessor") {}

void GenericProcessorTOP::generate() {
  clearWorkItems();

  for (auto *input : inputs) {
    for (auto &inputItem : input->workItems) {
      auto &item = createWorkItem();
      item.attributes = inputItem.attributes;
      item.dependencies.push_back(inputItem.id);
    }
  }
}

void GenericProcessorTOP::cook(WorkItem &item) {
  if (processor) {
    if (processor(item)) {
      item.state = WorkItem::State::Complete;
    } else {
      item.state = WorkItem::State::Failed;
    }
  } else {
    item.state = WorkItem::State::Complete;
  }
}

// --- CommandTOP ---

CommandTOP::CommandTOP() : TOPNode("Command") {}

void CommandTOP::generate() {
  clearWorkItems();

  for (auto *input : inputs) {
    for (auto &inputItem : input->workItems) {
      auto &item = createWorkItem();
      item.attributes = inputItem.attributes;
      item.dependencies.push_back(inputItem.id);
      item.command = expandCommand(inputItem);
    }
  }
}

void CommandTOP::cook(WorkItem &item) {
  std::string cmd = expandCommand(item);
  spdlog::info("CommandTOP: executing {}", cmd);

  int result = std::system(cmd.c_str());

  if (result == 0) {
    item.state = WorkItem::State::Complete;
  } else {
    item.state = WorkItem::State::Failed;
    item.errorMessage = "Command returned " + std::to_string(result);
  }
}

std::string CommandTOP::expandCommand(const WorkItem &item) const {
  std::string result = commandTemplate;

  for (const auto &[key, value] : item.attributes) {
    std::string placeholder = "@" + key;
    size_t pos;
    while ((pos = result.find(placeholder)) != std::string::npos) {
      result.replace(pos, placeholder.length(), value);
    }
  }

  return result;
}

// --- WaitForAllTOP ---

WaitForAllTOP::WaitForAllTOP() : TOPNode("WaitForAll") {}

void WaitForAllTOP::generate() {
  clearWorkItems();

  auto &item = createWorkItem();
  item.name = "WaitForAll";

  for (auto *input : inputs) {
    for (auto &inputItem : input->workItems) {
      item.dependencies.push_back(inputItem.id);
    }
  }
}

void WaitForAllTOP::cook(WorkItem &item) {
  item.state = WorkItem::State::Complete;
}

// --- PDGScheduler ---

PDGScheduler::PDGScheduler() {}

PDGScheduler::~PDGScheduler() { cancel(); }

void PDGScheduler::topologicalSort(
    TOPNode *node, std::vector<TOPNode *> &sorted,
    std::unordered_map<TOPNode *, bool> &visited) {
  if (visited[node])
    return;
  visited[node] = true;

  for (auto *input : node->inputs) {
    topologicalSort(input, sorted, visited);
  }

  sorted.push_back(node);
}

void PDGScheduler::schedule(TOPNode *rootNode) {
  m_nodes.clear();
  std::unordered_map<TOPNode *, bool> visited;
  topologicalSort(rootNode, m_nodes, visited);

  for (auto *node : m_nodes) {
    if (node->isDirty) {
      node->generate();
      node->isDirty = false;
    }
  }

  m_totalCount = 0;
  for (auto *node : m_nodes) {
    m_totalCount += node->workItems.size();
  }

  spdlog::info("PDGScheduler: scheduled {} nodes, {} total work items",
               m_nodes.size(), m_totalCount);
}

void PDGScheduler::cook() {
  m_running = true;
  m_completedCount = 0;
  m_progress = 0;

  if (mode == Mode::Serial) {
    for (auto *node : m_nodes) {
      for (auto &item : node->workItems) {
        if (!m_running)
          break;

        item.state = WorkItem::State::Cooking;
        node->cook(item);

        if (item.state == WorkItem::State::Complete) {
          m_completedCount++;
          if (onItemComplete)
            onItemComplete(item);
        } else if (item.state == WorkItem::State::Failed) {
          if (onItemFailed)
            onItemFailed(item);
        }

        m_progress = static_cast<float>(m_completedCount) / m_totalCount;
        if (onProgressUpdate)
          onProgressUpdate(m_progress);
      }
    }
  } else {
    int numThreads = std::min(
        maxThreads, static_cast<int>(std::thread::hardware_concurrency()));

    for (auto *node : m_nodes) {
      for (auto &item : node->workItems) {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_workQueue.push(&item);
      }
    }

    for (int i = 0; i < numThreads; ++i) {
      m_workers.emplace_back(&PDGScheduler::workerThread, this);
    }

    for (auto &worker : m_workers) {
      if (worker.joinable())
        worker.join();
    }
    m_workers.clear();
  }

  m_running = false;
  spdlog::info("PDGScheduler: completed {} / {} items", m_completedCount.load(),
               m_totalCount);
}

void PDGScheduler::workerThread() {
  while (m_running) {
    WorkItem *item = nullptr;

    {
      std::unique_lock<std::mutex> lock(m_mutex);
      if (m_workQueue.empty()) {
        if (!m_running)
          break;
        m_cv.wait_for(lock, std::chrono::milliseconds(100));
        continue;
      }
      item = m_workQueue.front();
      m_workQueue.pop();
    }

    if (item) {
      for (auto *node : m_nodes) {
        for (auto &nodeItem : node->workItems) {
          if (&nodeItem == item) {
            item->state = WorkItem::State::Cooking;
            node->cook(*item);

            if (item->state == WorkItem::State::Complete) {
              m_completedCount++;
              if (onItemComplete)
                onItemComplete(*item);
            } else if (item->state == WorkItem::State::Failed) {
              if (onItemFailed)
                onItemFailed(*item);
            }

            m_progress = static_cast<float>(m_completedCount) / m_totalCount;
            if (onProgressUpdate)
              onProgressUpdate(m_progress);
            break;
          }
        }
      }
    }

    if (m_completedCount >= m_totalCount)
      break;
  }
}

void PDGScheduler::cancel() {
  m_running = false;
  m_cv.notify_all();

  for (auto &worker : m_workers) {
    if (worker.joinable())
      worker.join();
  }
  m_workers.clear();
}

// --- PDGGraph ---

PDGGraph::PDGGraph() {}

void PDGGraph::cook() {
  if (nodes.empty())
    return;
  scheduler.schedule(nodes.back().get());
  scheduler.cook();
}

void PDGGraph::dirtyAll() {
  for (auto &node : nodes) {
    node->isDirty = true;
  }
}

} // namespace kinetix
