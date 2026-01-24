#include "FluidPhysics.h"
#include "RBDSolver.h"
#include <algorithm>
#include <cmath>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- SPH Kernel Functions ---

float FluidPhysics::kernelPoly6(float r, float h) {
  if (r >= h)
    return 0.0f;
  float diff = h * h - r * r;
  float coeff = 315.0f / (64.0f * 3.14159265f * std::pow(h, 9.0f));
  return coeff * diff * diff * diff;
}

glm::vec3 FluidPhysics::kernelSpikyGrad(const glm::vec3 &r, float h) {
  float rLen = glm::length(r);
  if (rLen >= h || rLen < 1e-6f)
    return glm::vec3(0);
  float diff = h - rLen;
  float coeff = -45.0f / (3.14159265f * std::pow(h, 6.0f));
  return coeff * diff * diff * (r / rLen);
}

float FluidPhysics::kernelViscosityLaplacian(float r, float h) {
  if (r >= h)
    return 0.0f;
  float coeff = 45.0f / (3.14159265f * std::pow(h, 6.0f));
  return coeff * (h - r);
}

// --- Surface Tension ---

void FluidPhysics::applySurfaceTension(std::vector<FLIPParticle> &particles,
                                       const LevelSet &levelSet,
                                       float surfaceTension, float dt) {
  // Only apply to particles near the surface
  for (auto &p : particles) {
    float phi = levelSet.interpolate(p.position);

    // Only affect particles near surface (within a few cells)
    if (std::abs(phi) > levelSet.cellSize * 3.0f)
      continue;

    // Get curvature and normal
    glm::vec3 normal = levelSet.gradientInterp(p.position);
    float gradMag = glm::length(normal);
    if (gradMag < 1e-6f)
      continue;
    normal /= gradMag;

    // Approximate curvature from level set
    // F = sigma * kappa * n (inward for positive curvature)
    float h = levelSet.cellSize;
    float phiCenter = phi;
    float laplacian = 0.0f;

    for (int d = 0; d < 3; ++d) {
      glm::vec3 offset(0);
      offset[d] = h;
      float phiPlus = levelSet.interpolate(p.position + offset);
      float phiMinus = levelSet.interpolate(p.position - offset);
      laplacian += (phiPlus - 2.0f * phiCenter + phiMinus) / (h * h);
    }

    float kappa = laplacian / gradMag;

    // Apply surface tension force
    glm::vec3 force = surfaceTension * kappa * normal / p.mass;
    p.velocity += force * dt;
  }
}

void FluidPhysics::applyCohesion(std::vector<FLIPParticle> &particles,
                                 float cohesionStrength, float kernelRadius,
                                 float dt) {
  int n = particles.size();
  std::vector<glm::vec3> forces(n, glm::vec3(0));

  // O(n^2) - should use spatial hash in production
  for (int i = 0; i < n; ++i) {
    for (int j = i + 1; j < n; ++j) {
      glm::vec3 r = particles[j].position - particles[i].position;
      float dist = glm::length(r);

      if (dist < kernelRadius && dist > 1e-6f) {
        float w = kernelPoly6(dist, kernelRadius);
        glm::vec3 force = cohesionStrength * w * (r / dist);

        forces[i] += force;
        forces[j] -= force;
      }
    }
  }

  for (int i = 0; i < n; ++i) {
    particles[i].velocity += forces[i] * dt / particles[i].mass;
  }
}

// --- Viscosity ---

void FluidPhysics::applyExplicitViscosity(MACGrid &grid, float viscosity,
                                          float dt) {
  float scale = viscosity * dt / (grid.cellSize * grid.cellSize);

  // Apply Laplacian to each velocity component
  std::vector<float> uNew = grid.u;
  std::vector<float> vNew = grid.v;
  std::vector<float> wNew = grid.w;

  // U component
  for (int k = 0; k < grid.nz; ++k) {
    for (int j = 0; j < grid.ny; ++j) {
      for (int i = 1; i < grid.nx; ++i) {
        float laplacian = 0.0f;
        float center = grid.U(i, j, k);

        if (i > 0)
          laplacian += grid.U(i - 1, j, k) - center;
        if (i < grid.nx)
          laplacian += grid.U(i + 1, j, k) - center;
        if (j > 0)
          laplacian += grid.U(i, j - 1, k) - center;
        if (j < grid.ny - 1)
          laplacian += grid.U(i, j + 1, k) - center;
        if (k > 0)
          laplacian += grid.U(i, j, k - 1) - center;
        if (k < grid.nz - 1)
          laplacian += grid.U(i, j, k + 1) - center;

        uNew[grid.uIndex(i, j, k)] = center + scale * laplacian;
      }
    }
  }

  // Similarly for V and W...
  for (int k = 0; k < grid.nz; ++k) {
    for (int j = 1; j < grid.ny; ++j) {
      for (int i = 0; i < grid.nx; ++i) {
        float laplacian = 0.0f;
        float center = grid.V(i, j, k);

        if (i > 0)
          laplacian += grid.V(i - 1, j, k) - center;
        if (i < grid.nx - 1)
          laplacian += grid.V(i + 1, j, k) - center;
        if (j > 0)
          laplacian += grid.V(i, j - 1, k) - center;
        if (j < grid.ny)
          laplacian += grid.V(i, j + 1, k) - center;
        if (k > 0)
          laplacian += grid.V(i, j, k - 1) - center;
        if (k < grid.nz - 1)
          laplacian += grid.V(i, j, k + 1) - center;

        vNew[grid.vIndex(i, j, k)] = center + scale * laplacian;
      }
    }
  }

  for (int k = 1; k < grid.nz; ++k) {
    for (int j = 0; j < grid.ny; ++j) {
      for (int i = 0; i < grid.nx; ++i) {
        float laplacian = 0.0f;
        float center = grid.W(i, j, k);

        if (i > 0)
          laplacian += grid.W(i - 1, j, k) - center;
        if (i < grid.nx - 1)
          laplacian += grid.W(i + 1, j, k) - center;
        if (j > 0)
          laplacian += grid.W(i, j - 1, k) - center;
        if (j < grid.ny - 1)
          laplacian += grid.W(i, j + 1, k) - center;
        if (k > 0)
          laplacian += grid.W(i, j, k - 1) - center;
        if (k < grid.nz)
          laplacian += grid.W(i, j, k + 1) - center;

        wNew[grid.wIndex(i, j, k)] = center + scale * laplacian;
      }
    }
  }

  grid.u = uNew;
  grid.v = vNew;
  grid.w = wNew;
}

void FluidPhysics::applyImplicitViscosity(MACGrid &grid, float viscosity,
                                          float dt) {
  // For high viscosity, use implicit solver (conjugate gradient)
  // This is more stable for honey/lava type fluids

  // For now, use multiple explicit iterations as approximation
  int iterations = std::max(1, static_cast<int>(viscosity * dt / 0.1f));
  float subViscosity = viscosity / iterations;

  for (int i = 0; i < iterations; ++i) {
    applyExplicitViscosity(grid, subViscosity, dt / iterations);
  }
}

void FluidPhysics::applyXSPHViscosity(std::vector<FLIPParticle> &particles,
                                      float xsphFactor, float kernelRadius) {
  int n = particles.size();
  std::vector<glm::vec3> smoothedVel(n);

  // Compute smoothed velocities
  for (int i = 0; i < n; ++i) {
    glm::vec3 avgVel(0);
    float totalWeight = 0.0f;

    for (int j = 0; j < n; ++j) {
      if (i == j)
        continue;

      float dist = glm::distance(particles[i].position, particles[j].position);
      if (dist < kernelRadius) {
        float w = kernelPoly6(dist, kernelRadius);
        avgVel += w * particles[j].velocity;
        totalWeight += w;
      }
    }

    if (totalWeight > 1e-6f) {
      avgVel /= totalWeight;
      smoothedVel[i] = glm::mix(particles[i].velocity, avgVel, xsphFactor);
    } else {
      smoothedVel[i] = particles[i].velocity;
    }
  }

  for (int i = 0; i < n; ++i) {
    particles[i].velocity = smoothedVel[i];
  }
}

// --- Vorticity Confinement ---

void FluidPhysics::applyVorticityConfinement(MACGrid &grid,
                                             float vorticityStrength,
                                             float dt) {
  float h = grid.cellSize;
  float halfH = h * 0.5f;

  // Compute curl (vorticity) at cell centers
  std::vector<glm::vec3> omega(grid.nx * grid.ny * grid.nz);

  for (int k = 1; k < grid.nz - 1; ++k) {
    for (int j = 1; j < grid.ny - 1; ++j) {
      for (int i = 1; i < grid.nx - 1; ++i) {
        int idx = i + j * grid.nx + k * grid.nx * grid.ny;

        // curl = (dw/dy - dv/dz, du/dz - dw/dx, dv/dx - du/dy)
        float dwdy = (grid.W(i, j + 1, k) - grid.W(i, j - 1, k)) / (2 * h);
        float dvdz = (grid.V(i, j, k + 1) - grid.V(i, j, k - 1)) / (2 * h);
        float dudz = (grid.U(i, j, k + 1) - grid.U(i, j, k - 1)) / (2 * h);
        float dwdx = (grid.W(i + 1, j, k) - grid.W(i - 1, j, k)) / (2 * h);
        float dvdx = (grid.V(i + 1, j, k) - grid.V(i - 1, j, k)) / (2 * h);
        float dudy = (grid.U(i, j + 1, k) - grid.U(i, j - 1, k)) / (2 * h);

        omega[idx] = glm::vec3(dwdy - dvdz, dudz - dwdx, dvdx - dudy);
      }
    }
  }

  // Compute vorticity confinement force: f = epsilon * (N x omega)
  // where N = gradient of |omega| (normalized)
  for (int k = 2; k < grid.nz - 2; ++k) {
    for (int j = 2; j < grid.ny - 2; ++j) {
      for (int i = 2; i < grid.nx - 2; ++i) {
        int idx = i + j * grid.nx + k * grid.nx * grid.ny;

        // Gradient of vorticity magnitude
        float omegaXp = glm::length(omega[idx + 1]);
        float omegaXm = glm::length(omega[idx - 1]);
        float omegaYp = glm::length(omega[idx + grid.nx]);
        float omegaYm = glm::length(omega[idx - grid.nx]);
        float omegaZp = glm::length(omega[idx + grid.nx * grid.ny]);
        float omegaZm = glm::length(omega[idx - grid.nx * grid.ny]);

        glm::vec3 N(omegaXp - omegaXm, omegaYp - omegaYm, omegaZp - omegaZm);
        float NLen = glm::length(N);
        if (NLen < 1e-6f)
          continue;
        N /= NLen;

        glm::vec3 force = vorticityStrength * h * glm::cross(N, omega[idx]);

        // Apply to velocity faces
        grid.U(i, j, k) += force.x * dt;
        grid.U(i + 1, j, k) += force.x * dt;
        grid.V(i, j, k) += force.y * dt;
        grid.V(i, j + 1, k) += force.y * dt;
        grid.W(i, j, k) += force.z * dt;
        grid.W(i, j, k + 1) += force.z * dt;
      }
    }
  }
}

// --- OctreeNode ---

OctreeNode::OctreeNode(const glm::vec3 &min, const glm::vec3 &max, int _depth)
    : minBound(min), maxBound(max), depth(_depth) {
  center = (min + max) * 0.5f;
  size = maxBound.x - minBound.x;
}

void OctreeNode::subdivide() {
  if (!isLeaf || depth >= maxDepth)
    return;

  isLeaf = false;
  glm::vec3 half = (maxBound - minBound) * 0.5f;

  for (int i = 0; i < 8; ++i) {
    glm::vec3 childMin = minBound;
    if (i & 1)
      childMin.x += half.x;
    if (i & 2)
      childMin.y += half.y;
    if (i & 4)
      childMin.z += half.z;
    glm::vec3 childMax = childMin + half;

    children[i] = std::make_unique<OctreeNode>(childMin, childMax, depth + 1);
    children[i]->maxDepth = maxDepth;
  }
}

bool OctreeNode::shouldSubdivide(int particleCount, int maxPerNode) const {
  return isLeaf && particleCount > maxPerNode && depth < maxDepth;
}

bool OctreeNode::contains(const glm::vec3 &point) const {
  return point.x >= minBound.x && point.x <= maxBound.x &&
         point.y >= minBound.y && point.y <= maxBound.y &&
         point.z >= minBound.z && point.z <= maxBound.z;
}

OctreeNode *OctreeNode::getLeaf(const glm::vec3 &point) {
  if (!contains(point))
    return nullptr;
  if (isLeaf)
    return this;

  for (int i = 0; i < 8; ++i) {
    if (children[i] && children[i]->contains(point)) {
      return children[i]->getLeaf(point);
    }
  }
  return this;
}

// --- AdaptiveFLIPSolver ---

AdaptiveFLIPSolver::AdaptiveFLIPSolver() {}

void AdaptiveFLIPSolver::buildOctree(
    const std::vector<FLIPParticle> &particles) {
  if (particles.empty())
    return;

  // Compute bounds
  glm::vec3 minBound = particles[0].position;
  glm::vec3 maxBound = particles[0].position;
  for (const auto &p : particles) {
    minBound = glm::min(minBound, p.position);
    maxBound = glm::max(maxBound, p.position);
  }

  // Add padding
  glm::vec3 padding(m_kernelRadius * 2);
  minBound -= padding;
  maxBound += padding;

  // Make it cubic
  float maxSize = std::max({maxBound.x - minBound.x, maxBound.y - minBound.y,
                            maxBound.z - minBound.z});
  maxBound = minBound + glm::vec3(maxSize);

  m_root = std::make_unique<OctreeNode>(minBound, maxBound, 0);

  // Insert particles
  for (size_t i = 0; i < particles.size(); ++i) {
    OctreeNode *leaf = m_root->getLeaf(particles[i].position);
    if (leaf) {
      leaf->particleIndices.push_back(static_cast<int>(i));

      // Subdivide if needed
      if (leaf->shouldSubdivide(leaf->particleIndices.size())) {
        leaf->subdivide();

        // Redistribute particles to children
        for (int idx : leaf->particleIndices) {
          for (int c = 0; c < 8; ++c) {
            if (leaf->children[c]->contains(particles[idx].position)) {
              leaf->children[c]->particleIndices.push_back(idx);
              break;
            }
          }
        }
        leaf->particleIndices.clear();
      }
    }
  }
}

std::vector<int> AdaptiveFLIPSolver::queryNeighbors(const glm::vec3 &pos,
                                                    float radius) {
  std::vector<int> result;
  if (!m_root)
    return result;

  // TODO: Implement proper octree range query
  OctreeNode *leaf = m_root->getLeaf(pos);
  if (leaf) {
    result = leaf->particleIndices;
  }

  return result;
}

void AdaptiveFLIPSolver::adaptParticles(std::vector<FLIPParticle> &particles,
                                        float targetSpacing,
                                        float densityThreshold) {
  // Remove particles in high density regions
  std::vector<bool> keep(particles.size(), true);

  for (size_t i = 0; i < particles.size(); ++i) {
    if (!keep[i])
      continue;

    int neighbors = 0;
    for (size_t j = i + 1; j < particles.size(); ++j) {
      if (!keep[j])
        continue;

      float dist = glm::distance(particles[i].position, particles[j].position);
      if (dist < targetSpacing * 0.5f) {
        // Too close, remove one
        keep[j] = false;
        neighbors++;
      }
    }
  }

  // Compact
  std::vector<FLIPParticle> newParticles;
  for (size_t i = 0; i < particles.size(); ++i) {
    if (keep[i]) {
      newParticles.push_back(particles[i]);
    }
  }

  particles = newParticles;
  spdlog::debug("Adaptive: {} particles after density reduction",
                particles.size());
}

// --- FluidRBDCoupling ---

void FluidRBDCoupling::fluidToRigidBody(
    const std::vector<FLIPParticle> &particles, RigidBodyPiece &body,
    float particleMass) {
  glm::vec3 momentum(0);
  glm::vec3 angularMomentum(0);
  int count = 0;

  // Accumulate momentum from nearby particles
  for (const auto &p : particles) {
    // Simple distance check (should use body collision shape)
    float dist = glm::distance(p.position, body.position);
    if (dist < 1.0f) { // Assume body radius ~1
      momentum += p.velocity * particleMass;

      glm::vec3 r = p.position - body.position;
      angularMomentum += glm::cross(r, p.velocity * particleMass);
      count++;
    }
  }

  if (count > 0) {
    // Transfer momentum to rigid body
    body.linearVelocity += momentum / body.mass * 0.1f; // Coupling factor
    body.angularVelocity += angularMomentum * 0.01f;
  }
}

void FluidRBDCoupling::rigidBodyToFluid(const RigidBodyPiece &body,
                                        std::vector<FLIPParticle> &particles,
                                        float influenceRadius) {
  for (auto &p : particles) {
    float dist = glm::distance(p.position, body.position);
    if (dist < influenceRadius) {
      // Blend particle velocity with body velocity at that point
      glm::vec3 r = p.position - body.position;
      glm::vec3 bodyVelAtPoint =
          body.linearVelocity + glm::cross(body.angularVelocity, r);

      float blend = 1.0f - dist / influenceRadius;
      p.velocity = glm::mix(p.velocity, bodyVelAtPoint, blend * 0.5f);
    }
  }
}

glm::vec3 FluidRBDCoupling::computeBuoyancy(const RigidBodyPiece &body,
                                            const LevelSet &fluidSurface,
                                            float fluidDensity) {
  // Sample level set around body to estimate submerged volume
  float submergedVolume = 0.0f;
  float sampleSize = 0.1f;
  int samples = 10;

  for (int i = 0; i < samples; ++i) {
    for (int j = 0; j < samples; ++j) {
      for (int k = 0; k < samples; ++k) {
        glm::vec3 offset =
            (glm::vec3(i, j, k) / float(samples - 1) - 0.5f) * body.scale;
        glm::vec3 samplePos = body.position + offset;

        float phi = fluidSurface.interpolate(samplePos);
        if (phi < 0) { // Inside fluid
          submergedVolume += sampleSize * sampleSize * sampleSize;
        }
      }
    }
  }

  // Buoyancy: F = rho_fluid * g * V_submerged
  glm::vec3 gravity(0, -9.81f, 0);
  return -fluidDensity * gravity * submergedVolume;
}

} // namespace kinetix
