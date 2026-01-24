#include "Geometry.h"
#include <cassert>
#include <spdlog/spdlog.h>

void test_box_creation() {
  auto box = kinetix::Geometry::createBox(2.0f);
  assert(box.numPoints() == 8 && "Box should have 8 vertices");
  assert(box.numFaces() == 12 && "Box should have 12 triangles");
  spdlog::info("test_box_creation PASSED");
}

void test_grid_creation() {
  auto grid = kinetix::Geometry::createGrid(4, 4, 1.0f);
  assert(grid.numPoints() == 25 && "4x4 grid should have 25 vertices");
  assert(grid.numFaces() == 32 && "4x4 grid should have 32 triangles");
  spdlog::info("test_grid_creation PASSED");
}

int main() {
  spdlog::set_level(spdlog::level::info);
  test_box_creation();
  test_grid_creation();
  spdlog::info("All geometry tests passed!");
  return 0;
}
