#include "Graph.h"
#include <algorithm>
#include <queue>
#include <spdlog/spdlog.h>
#include <unordered_map>
#include <unordered_set>

namespace kinetix {

Graph::Graph() { spdlog::debug("Graph created."); }

void Graph::connect(std::shared_ptr<Node> source,
                    std::shared_ptr<Node> target) {
  target->addInput(source);
  m_links.emplace_back(source, target);
  spdlog::debug("Connected '{}' -> '{}'", source->getName(), target->getName());
}

Geometry *Graph::evaluate() {
  if (m_outputNode) {
    spdlog::info("Evaluating graph from output node: {}",
                 m_outputNode->getName());
    return m_outputNode->cook();
  }
  spdlog::warn("No output node set for graph evaluation.");
  return nullptr;
}

std::vector<std::shared_ptr<Node>> Graph::getTopologicalOrder() const {
  std::vector<std::shared_ptr<Node>> result;
  std::unordered_set<Node *> visited;
  std::unordered_set<Node *> inStack;

  // Depth-first search for topological sort
  std::function<bool(std::shared_ptr<Node>)> visit;
  visit = [&](std::shared_ptr<Node> node) -> bool {
    if (inStack.count(node.get())) {
      spdlog::error("Cycle detected in graph at node '{}'", node->getName());
      return false; // Cycle detected
    }
    if (visited.count(node.get())) {
      return true; // Already processed
    }

    inStack.insert(node.get());

    // Visit all nodes that this node depends on (via links)
    for (const auto &link : m_links) {
      if (auto target = link.targetNode.lock()) {
        if (target.get() == node.get()) {
          if (auto source = link.sourceNode.lock()) {
            if (!visit(source)) {
              return false;
            }
          }
        }
      }
    }

    inStack.erase(node.get());
    visited.insert(node.get());
    result.push_back(node);
    return true;
  };

  // Start from output and work backwards
  if (m_outputNode) {
    visit(m_outputNode);
  }

  return result;
}

} // namespace kinetix
