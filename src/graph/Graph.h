#pragma once

#include "Link.h"
#include "Node.h"
#include <memory>
#include <vector>

namespace kinetix {

/**
 * @brief The main procedural graph container.
 *
 * Manages a collection of nodes and provides the "output" node for evaluation.
 */
class Graph {
public:
  Graph();

  /// Adds a node to the graph and returns a shared pointer.
  template <typename T, typename... Args>
  std::shared_ptr<T> createNode(Args &&...args) {
    auto node = std::make_shared<T>(std::forward<Args>(args)...);
    node->setGPUManager(m_gpuManager);
    m_nodes.push_back(node);
    return node;
  }

  /// Connects two nodes (source output -> target input).
  void connect(std::shared_ptr<Node> source, std::shared_ptr<Node> target);

  /// Returns all links in the graph.
  const std::vector<Link> &getLinks() const { return m_links; }

  /// Cooks the output node and returns the final geometry.
  Geometry *evaluate();

  /// Sets the output node of the graph.
  void setOutputNode(std::shared_ptr<Node> node) { m_outputNode = node; }

  /// Returns a topologically sorted list of nodes (dependencies first).
  std::vector<std::shared_ptr<Node>> getTopologicalOrder() const;

  /// Sets the GPU manager for the graph (and its nodes).
  void
  setGPUManager(class GPUComputeManager *manager) { // Use forward decl pointer
    m_gpuManager = manager;
  }
  class GPUComputeManager *getGPUManager() const { return m_gpuManager; }

private:
  std::vector<std::shared_ptr<Node>> m_nodes;
  std::vector<Link> m_links;
  std::shared_ptr<Node> m_outputNode;
  class GPUComputeManager *m_gpuManager = nullptr;
};

} // namespace kinetix
