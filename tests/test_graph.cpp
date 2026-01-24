#include "Graph.h"
#include "Node.h"
#include <cassert>
#include <spdlog/spdlog.h>

void test_dirty_propagation() {
  kinetix::Graph graph;

  auto box = graph.createNode<kinetix::BoxNode>(1.0f);
  auto transform = graph.createNode<kinetix::TransformNode>();

  transform->addInput(box);
  graph.setOutputNode(transform);

  // Initial cook
  auto *geo = graph.evaluate();
  assert(geo != nullptr && "Graph should produce output");
  assert(!transform->isDirty() && "Transform should be clean after cook");

  // Mark box dirty and verify propagation
  box->markDirty();
  assert(transform->isDirty() &&
         "Transform should be dirty after box is dirtied");

  spdlog::info("test_dirty_propagation PASSED");
}

int main() {
  spdlog::set_level(spdlog::level::info);
  test_dirty_propagation();
  spdlog::info("All graph tests passed!");
  return 0;
}
