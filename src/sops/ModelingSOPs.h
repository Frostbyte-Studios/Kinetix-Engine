#pragma once

#include "../graph/Node.h"
#include <glm/glm.hpp>
#include <map>
#include <set>
#include <unordered_map>
#include <vector>

namespace kinetix {

/**
 * @brief Subdivide SOP - Catmull-Clark subdivision surface.
 *
 * Implements smooth subdivision that:
 * - Creates new face points at face centers
 * - Creates new edge points along edges
 * - Moves original vertices toward neighbors
 */
class SubdivideNode : public Node {
public:
  SubdivideNode();

  int iterations = 1;         // Number of subdivision passes
  bool smoothBoundary = true; // Smooth boundary edges

protected:
  void doCook() override;

private:
  void subdivideOnce(Geometry &geo);
};

/**
 * @brief Boolean SOP - CSG (Constructive Solid Geometry) operations.
 */
class BooleanNode : public Node {
public:
  BooleanNode();

  enum class Operation { Union, Intersection, Subtract };
  Operation operation = Operation::Subtract;

protected:
  void doCook() override;

private:
  bool triangleIntersectsTriangle(const glm::vec3 &a0, const glm::vec3 &a1,
                                  const glm::vec3 &a2, const glm::vec3 &b0,
                                  const glm::vec3 &b1, const glm::vec3 &b2);
  bool pointInMesh(const glm::vec3 &point, const Geometry &mesh);
};

/**
 * @brief PolyExtrude SOP - Extrude faces along normals.
 */
class PolyExtrudeNode : public Node {
public:
  PolyExtrudeNode();

  float distance = 1.0f;    // Extrusion distance
  float inset = 0.0f;       // Inset amount (0 = no inset)
  bool outputFront = true;  // Create front faces
  bool outputSide = true;   // Create side faces
  bool outputBack = false;  // Keep original faces
  bool localNormals = true; // Use per-face normals

  std::string group; // Optional group to extrude

protected:
  void doCook() override;

private:
  glm::vec3 computeFaceNormal(const Geometry &geo, size_t faceIdx);
};

/**
 * @brief PolyBevel SOP - Bevel edges and corners.
 */
class PolyBevelNode : public Node {
public:
  PolyBevelNode();

  float offset = 0.1f; // Bevel offset distance
  int divisions = 1;   // Number of bevel divisions

  enum class Type { Solid, Chamfer, Round };
  Type type = Type::Chamfer;

protected:
  void doCook() override;
};

/**
 * @brief Fuse SOP - Merge nearby points into one.
 */
class FuseNode : public Node {
public:
  FuseNode();

  float tolerance = 0.001f; // Distance threshold for merging
  bool snapToFirst = true;  // Snap to first point or average

protected:
  void doCook() override;
};

/**
 * @brief Clean SOP - Remove degenerate geometry.
 */
class CleanNode : public Node {
public:
  CleanNode();

  bool removeDegenerate = true; // Remove zero-area faces
  bool removeUnused = true;     // Remove unused points
  bool removeNaN = true;        // Remove NaN positions
  float degenerateThreshold = 1e-6f;

protected:
  void doCook() override;
};

/**
 * @brief Normal SOP - Recompute normals.
 */
class NormalNode : public Node {
public:
  NormalNode();

  enum class Method { FaceArea, Angle, Uniform };
  Method method = Method::FaceArea;

  bool cusp = false;        // Create hard edges at threshold
  float cuspAngle = 60.0f;  // Angle threshold for cusping
  bool flipNormals = false; // Reverse normal direction

protected:
  void doCook() override;
};

/**
 * @brief UV Project SOP - Project UVs onto geometry.
 */
class UVProjectNode : public Node {
public:
  UVProjectNode();

  enum class ProjectionType { Planar, Cylindrical, Spherical, Box };
  ProjectionType projection = ProjectionType::Planar;

  glm::vec3 center = {0, 0, 0};
  glm::vec3 axis = {0, 1, 0};
  glm::vec2 scale = {1, 1};

protected:
  void doCook() override;
};

/**
 * @brief UV Unwrap SOP - Automatic UV unwrapping.
 */
class UVUnwrapNode : public Node {
public:
  UVUnwrapNode();

  enum class Method { ABF, LSCM, Angle };
  Method method = Method::LSCM;

  float seamAngle = 90.0f; // Angle for automatic seam detection

protected:
  void doCook() override;
};

} // namespace kinetix
