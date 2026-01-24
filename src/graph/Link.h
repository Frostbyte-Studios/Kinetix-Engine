#pragma once

#include <memory>
#include <string>

namespace kinetix {

class Node;

/**
 * @brief Represents a connection between two nodes in the DAG.
 *
 * Links are directional: data flows from the source node's output
 * to the target node's input slot.
 */
struct Link {
  std::weak_ptr<Node> sourceNode; // The node providing data
  std::weak_ptr<Node> targetNode; // The node receiving data
  std::string sourcePort = "output";
  std::string targetPort = "input0";

  Link() = default;
  Link(std::shared_ptr<Node> source, std::shared_ptr<Node> target,
       const std::string &srcPort = "output",
       const std::string &tgtPort = "input0")
      : sourceNode(source), targetNode(target), sourcePort(srcPort),
        targetPort(tgtPort) {}

  /// Returns true if the link is still valid (both nodes exist).
  bool isValid() const {
    return !sourceNode.expired() && !targetNode.expired();
  }
};

} // namespace kinetix
