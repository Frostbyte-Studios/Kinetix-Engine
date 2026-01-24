#include "FLIPSolver.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <spdlog/spdlog.h>

namespace kinetix {

// --- MACGrid Implementation ---

MACGrid::MACGrid() {}

MACGrid::MACGrid(int _nx, int _ny, int _nz, float _cellSize)
    : nx(_nx), ny(_ny), nz(_nz), cellSize(_cellSize) {
  resize(nx, ny, nz);
}

void MACGrid::resize(int _nx, int _ny, int _nz) {
  nx = _nx;
  ny = _ny;
  nz = _nz;

  u.resize((nx + 1) * ny * nz, 0.0f);
  v.resize(nx * (ny + 1) * nz, 0.0f);
  w.resize(nx * ny * (nz + 1), 0.0f);

  uWeight.resize(u.size(), 0.0f);
  vWeight.resize(v.size(), 0.0f);
  wWeight.resize(w.size(), 0.0f);

  pressure.resize(nx * ny * nz, 0.0f);
  cellType.resize(nx * ny * nz, 0); // Air
}

void MACGrid::clear() {
  std::fill(u.begin(), u.end(), 0.0f);
  std::fill(v.begin(), v.end(), 0.0f);
  std::fill(w.begin(), w.end(), 0.0f);
  std::fill(uWeight.begin(), uWeight.end(), 0.0f);
  std::fill(vWeight.begin(), vWeight.end(), 0.0f);
  std::fill(wWeight.begin(), wWeight.end(), 0.0f);
  std::fill(pressure.begin(), pressure.end(), 0.0f);
  std::fill(cellType.begin(), cellType.end(), 0);
}

float &MACGrid::U(int i, int j, int k) { return u[uIndex(i, j, k)]; }
float &MACGrid::V(int i, int j, int k) { return v[vIndex(i, j, k)]; }
float &MACGrid::W(int i, int j, int k) { return w[wIndex(i, j, k)]; }
float &MACGrid::P(int i, int j, int k) { return pressure[cellIndex(i, j, k)]; }
int &MACGrid::type(int i, int j, int k) { return cellType[cellIndex(i, j, k)]; }

const float &MACGrid::U(int i, int j, int k) const {
  return u[uIndex(i, j, k)];
}
const float &MACGrid::V(int i, int j, int k) const {
  return v[vIndex(i, j, k)];
}
const float &MACGrid::W(int i, int j, int k) const {
  return w[wIndex(i, j, k)];
}
const float &MACGrid::P(int i, int j, int k) const {
  return pressure[cellIndex(i, j, k)];
}
const int &MACGrid::type(int i, int j, int k) const {
  return cellType[cellIndex(i, j, k)];
}

glm::vec3 MACGrid::cellCenter(int i, int j, int k) const {
  return origin + glm::vec3((i + 0.5f) * cellSize, (j + 0.5f) * cellSize,
                            (k + 0.5f) * cellSize);
}

glm::vec3 MACGrid::uPosition(int i, int j, int k) const {
  return origin +
         glm::vec3(i * cellSize, (j + 0.5f) * cellSize, (k + 0.5f) * cellSize);
}

glm::vec3 MACGrid::vPosition(int i, int j, int k) const {
  return origin +
         glm::vec3((i + 0.5f) * cellSize, j * cellSize, (k + 0.5f) * cellSize);
}

glm::vec3 MACGrid::wPosition(int i, int j, int k) const {
  return origin +
         glm::vec3((i + 0.5f) * cellSize, (j + 0.5f) * cellSize, k * cellSize);
}

GridIndex MACGrid::positionToCell(const glm::vec3 &pos) const {
  glm::vec3 local = (pos - origin) / cellSize;
  return GridIndex(static_cast<int>(std::floor(local.x)),
                   static_cast<int>(std::floor(local.y)),
                   static_cast<int>(std::floor(local.z)));
}

bool MACGrid::isValidCell(int i, int j, int k) const {
  return i >= 0 && i < nx && j >= 0 && j < ny && k >= 0 && k < nz;
}

bool MACGrid::isSolid(int i, int j, int k) const {
  if (!isValidCell(i, j, k))
    return true; // Boundary = solid
  return type(i, j, k) == 2;
}

bool MACGrid::isFluid(int i, int j, int k) const {
  if (!isValidCell(i, j, k))
    return false;
  return type(i, j, k) == 1;
}

float MACGrid::interpolateU(const glm::vec3 &pos) const {
  glm::vec3 local = (pos - origin) / cellSize;
  float fx = local.x;
  float fy = local.y - 0.5f;
  float fz = local.z - 0.5f;

  int i = static_cast<int>(std::floor(fx));
  int j = static_cast<int>(std::floor(fy));
  int k = static_cast<int>(std::floor(fz));

  float tx = fx - i;
  float ty = fy - j;
  float tz = fz - k;

  auto safeU = [this](int ii, int jj, int kk) -> float {
    ii = std::clamp(ii, 0, nx);
    jj = std::clamp(jj, 0, ny - 1);
    kk = std::clamp(kk, 0, nz - 1);
    return U(ii, jj, kk);
  };

  // Trilinear interpolation
  return (1 - tx) * (1 - ty) * (1 - tz) * safeU(i, j, k) +
         tx * (1 - ty) * (1 - tz) * safeU(i + 1, j, k) +
         (1 - tx) * ty * (1 - tz) * safeU(i, j + 1, k) +
         tx * ty * (1 - tz) * safeU(i + 1, j + 1, k) +
         (1 - tx) * (1 - ty) * tz * safeU(i, j, k + 1) +
         tx * (1 - ty) * tz * safeU(i + 1, j, k + 1) +
         (1 - tx) * ty * tz * safeU(i, j + 1, k + 1) +
         tx * ty * tz * safeU(i + 1, j + 1, k + 1);
}

float MACGrid::interpolateV(const glm::vec3 &pos) const {
  glm::vec3 local = (pos - origin) / cellSize;
  float fx = local.x - 0.5f;
  float fy = local.y;
  float fz = local.z - 0.5f;

  int i = static_cast<int>(std::floor(fx));
  int j = static_cast<int>(std::floor(fy));
  int k = static_cast<int>(std::floor(fz));

  float tx = fx - i;
  float ty = fy - j;
  float tz = fz - k;

  auto safeV = [this](int ii, int jj, int kk) -> float {
    ii = std::clamp(ii, 0, nx - 1);
    jj = std::clamp(jj, 0, ny);
    kk = std::clamp(kk, 0, nz - 1);
    return V(ii, jj, kk);
  };

  return (1 - tx) * (1 - ty) * (1 - tz) * safeV(i, j, k) +
         tx * (1 - ty) * (1 - tz) * safeV(i + 1, j, k) +
         (1 - tx) * ty * (1 - tz) * safeV(i, j + 1, k) +
         tx * ty * (1 - tz) * safeV(i + 1, j + 1, k) +
         (1 - tx) * (1 - ty) * tz * safeV(i, j, k + 1) +
         tx * (1 - ty) * tz * safeV(i + 1, j, k + 1) +
         (1 - tx) * ty * tz * safeV(i, j + 1, k + 1) +
         tx * ty * tz * safeV(i + 1, j + 1, k + 1);
}

float MACGrid::interpolateW(const glm::vec3 &pos) const {
  glm::vec3 local = (pos - origin) / cellSize;
  float fx = local.x - 0.5f;
  float fy = local.y - 0.5f;
  float fz = local.z;

  int i = static_cast<int>(std::floor(fx));
  int j = static_cast<int>(std::floor(fy));
  int k = static_cast<int>(std::floor(fz));

  float tx = fx - i;
  float ty = fy - j;
  float tz = fz - k;

  auto safeW = [this](int ii, int jj, int kk) -> float {
    ii = std::clamp(ii, 0, nx - 1);
    jj = std::clamp(jj, 0, ny - 1);
    kk = std::clamp(kk, 0, nz);
    return W(ii, jj, kk);
  };

  return (1 - tx) * (1 - ty) * (1 - tz) * safeW(i, j, k) +
         tx * (1 - ty) * (1 - tz) * safeW(i + 1, j, k) +
         (1 - tx) * ty * (1 - tz) * safeW(i, j + 1, k) +
         tx * ty * (1 - tz) * safeW(i + 1, j + 1, k) +
         (1 - tx) * (1 - ty) * tz * safeW(i, j, k + 1) +
         tx * (1 - ty) * tz * safeW(i + 1, j, k + 1) +
         (1 - tx) * ty * tz * safeW(i, j + 1, k + 1) +
         tx * ty * tz * safeW(i + 1, j + 1, k + 1);
}

glm::vec3 MACGrid::interpolateVelocity(const glm::vec3 &pos) const {
  return glm::vec3(interpolateU(pos), interpolateV(pos), interpolateW(pos));
}

// --- PressureSolver Implementation ---

float PressureSolver::computeDivergence(const MACGrid &grid, int i, int j,
                                        int k) {
  float scale = 1.0f / grid.cellSize;
  return scale * (grid.U(i + 1, j, k) - grid.U(i, j, k) + grid.V(i, j + 1, k) -
                  grid.V(i, j, k) + grid.W(i, j, k + 1) - grid.W(i, j, k));
}

void PressureSolver::solve(MACGrid &grid, int maxIterations, float tolerance) {
  int n = grid.nx * grid.ny * grid.nz;
  m_divergence.resize(n);
  m_residual.resize(n);
  m_search.resize(n);
  m_temp.resize(n);

  float scale = grid.cellSize * grid.cellSize;

  // Compute divergence
  for (int k = 0; k < grid.nz; ++k) {
    for (int j = 0; j < grid.ny; ++j) {
      for (int i = 0; i < grid.nx; ++i) {
        int idx = grid.cellIndex(i, j, k);
        if (grid.isFluid(i, j, k)) {
          m_divergence[idx] = -computeDivergence(grid, i, j, k);
        } else {
          m_divergence[idx] = 0.0f;
        }
      }
    }
  }

  // Initialize pressure and residual
  std::fill(grid.pressure.begin(), grid.pressure.end(), 0.0f);
  m_residual = m_divergence;
  m_search = m_residual;

  float rsold = 0.0f;
  for (float r : m_residual)
    rsold += r * r;

  // Conjugate gradient iteration
  for (int iter = 0; iter < maxIterations; ++iter) {
    if (std::sqrt(rsold) < tolerance)
      break;

    // Apply Laplacian: temp = A * search
    for (int k = 0; k < grid.nz; ++k) {
      for (int j = 0; j < grid.ny; ++j) {
        for (int i = 0; i < grid.nx; ++i) {
          int idx = grid.cellIndex(i, j, k);
          if (!grid.isFluid(i, j, k)) {
            m_temp[idx] = 0.0f;
            continue;
          }

          float diag = 0.0f;
          float off = 0.0f;

          // 6-connected neighbors
          if (i > 0 && grid.isFluid(i - 1, j, k)) {
            diag += 1.0f;
            off -= m_search[grid.cellIndex(i - 1, j, k)];
          } else if (i > 0 && !grid.isSolid(i - 1, j, k)) {
            diag += 1.0f;
          }

          if (i < grid.nx - 1 && grid.isFluid(i + 1, j, k)) {
            diag += 1.0f;
            off -= m_search[grid.cellIndex(i + 1, j, k)];
          } else if (i < grid.nx - 1 && !grid.isSolid(i + 1, j, k)) {
            diag += 1.0f;
          }

          if (j > 0 && grid.isFluid(i, j - 1, k)) {
            diag += 1.0f;
            off -= m_search[grid.cellIndex(i, j - 1, k)];
          } else if (j > 0 && !grid.isSolid(i, j - 1, k)) {
            diag += 1.0f;
          }

          if (j < grid.ny - 1 && grid.isFluid(i, j + 1, k)) {
            diag += 1.0f;
            off -= m_search[grid.cellIndex(i, j + 1, k)];
          } else if (j < grid.ny - 1 && !grid.isSolid(i, j + 1, k)) {
            diag += 1.0f;
          }

          if (k > 0 && grid.isFluid(i, j, k - 1)) {
            diag += 1.0f;
            off -= m_search[grid.cellIndex(i, j, k - 1)];
          } else if (k > 0 && !grid.isSolid(i, j, k - 1)) {
            diag += 1.0f;
          }

          if (k < grid.nz - 1 && grid.isFluid(i, j, k + 1)) {
            diag += 1.0f;
            off -= m_search[grid.cellIndex(i, j, k + 1)];
          } else if (k < grid.nz - 1 && !grid.isSolid(i, j, k + 1)) {
            diag += 1.0f;
          }

          m_temp[idx] = diag * m_search[idx] + off;
        }
      }
    }

    // alpha = rsold / (search . temp)
    float dot = 0.0f;
    for (int idx = 0; idx < n; ++idx) {
      dot += m_search[idx] * m_temp[idx];
    }
    if (std::abs(dot) < 1e-10f)
      break;
    float alpha = rsold / dot;

    // Update pressure and residual
    float rsnew = 0.0f;
    for (int idx = 0; idx < n; ++idx) {
      grid.pressure[idx] += alpha * m_search[idx];
      m_residual[idx] -= alpha * m_temp[idx];
      rsnew += m_residual[idx] * m_residual[idx];
    }

    // Update search direction
    float beta = rsnew / rsold;
    for (int idx = 0; idx < n; ++idx) {
      m_search[idx] = m_residual[idx] + beta * m_search[idx];
    }

    rsold = rsnew;
  }
}

void PressureSolver::project(MACGrid &grid) {
  float scale = 1.0f / grid.cellSize;

  // Subtract pressure gradient from velocity
  for (int k = 0; k < grid.nz; ++k) {
    for (int j = 0; j < grid.ny; ++j) {
      for (int i = 0; i <= grid.nx; ++i) {
        if (i > 0 && i < grid.nx) {
          if (grid.isFluid(i - 1, j, k) || grid.isFluid(i, j, k)) {
            float p0 = (i > 0) ? grid.P(i - 1, j, k) : 0.0f;
            float p1 = (i < grid.nx) ? grid.P(i, j, k) : 0.0f;
            grid.U(i, j, k) -= scale * (p1 - p0);
          }
        }
      }
    }
  }

  for (int k = 0; k < grid.nz; ++k) {
    for (int j = 0; j <= grid.ny; ++j) {
      for (int i = 0; i < grid.nx; ++i) {
        if (j > 0 && j < grid.ny) {
          if (grid.isFluid(i, j - 1, k) || grid.isFluid(i, j, k)) {
            float p0 = (j > 0) ? grid.P(i, j - 1, k) : 0.0f;
            float p1 = (j < grid.ny) ? grid.P(i, j, k) : 0.0f;
            grid.V(i, j, k) -= scale * (p1 - p0);
          }
        }
      }
    }
  }

  for (int k = 0; k <= grid.nz; ++k) {
    for (int j = 0; j < grid.ny; ++j) {
      for (int i = 0; i < grid.nx; ++i) {
        if (k > 0 && k < grid.nz) {
          if (grid.isFluid(i, j, k - 1) || grid.isFluid(i, j, k)) {
            float p0 = (k > 0) ? grid.P(i, j, k - 1) : 0.0f;
            float p1 = (k < grid.nz) ? grid.P(i, j, k) : 0.0f;
            grid.W(i, j, k) -= scale * (p1 - p0);
          }
        }
      }
    }
  }
}

// --- FLIPSolverNode Implementation ---

FLIPSolverNode::FLIPSolverNode() : Node("FLIPSolver") {}

void FLIPSolverNode::initialize() {
  m_grid.resize(gridResolution, gridResolution, gridResolution);
  m_grid.cellSize = cellSize;
  m_grid.origin = gridOrigin;

  m_prevGrid = m_grid;
  m_initialized = true;
  m_accumulatedTime = 0.0f;

  spdlog::info("FLIPSolver initialized: {}x{}x{} grid, {} particles",
               gridResolution, gridResolution, gridResolution,
               particles.size());
}

void FLIPSolverNode::reset() {
  particles.clear();
  m_grid.clear();
  m_prevGrid.clear();
  m_accumulatedTime = 0.0f;
}

void FLIPSolverNode::addParticlesInBox(const glm::vec3 &min,
                                       const glm::vec3 &max,
                                       int particlesPerCell) {
  std::mt19937 rng(12345);
  std::uniform_real_distribution<float> dist(0.0f, 1.0f);

  int nx = static_cast<int>(std::ceil((max.x - min.x) / cellSize));
  int ny = static_cast<int>(std::ceil((max.y - min.y) / cellSize));
  int nz = static_cast<int>(std::ceil((max.z - min.z) / cellSize));

  for (int k = 0; k < nz; ++k) {
    for (int j = 0; j < ny; ++j) {
      for (int i = 0; i < nx; ++i) {
        glm::vec3 cellMin = min + glm::vec3(i, j, k) * cellSize;

        for (int p = 0; p < particlesPerCell; ++p) {
          FLIPParticle particle;
          particle.position =
              cellMin + glm::vec3(dist(rng) * cellSize, dist(rng) * cellSize,
                                  dist(rng) * cellSize);
          particle.velocity = glm::vec3(0);
          particles.push_back(particle);
        }
      }
    }
  }
}

void FLIPSolverNode::step(float deltaTime) {
  if (!m_initialized) {
    initialize();
  }

  float subDt = deltaTime / static_cast<float>(substeps);

  for (int s = 0; s < substeps; ++s) {
    markFluidCells();
    transferParticlesToGrid();
    m_prevGrid = m_grid; // Save for FLIP
    addForces(subDt);
    enforceBoundary();
    pressureSolve();
    enforceBoundary();
    transferGridToParticles();
    advectParticles(subDt);
  }
}

void FLIPSolverNode::markFluidCells() {
  std::fill(m_grid.cellType.begin(), m_grid.cellType.end(), 0); // All air

  for (const auto &p : particles) {
    auto cell = m_grid.positionToCell(p.position);
    if (m_grid.isValidCell(cell.i, cell.j, cell.k)) {
      m_grid.type(cell.i, cell.j, cell.k) = 1; // Fluid
    }
  }
}

void FLIPSolverNode::transferParticlesToGrid() {
  // Clear grid
  std::fill(m_grid.u.begin(), m_grid.u.end(), 0.0f);
  std::fill(m_grid.v.begin(), m_grid.v.end(), 0.0f);
  std::fill(m_grid.w.begin(), m_grid.w.end(), 0.0f);
  std::fill(m_grid.uWeight.begin(), m_grid.uWeight.end(), 0.0f);
  std::fill(m_grid.vWeight.begin(), m_grid.vWeight.end(), 0.0f);
  std::fill(m_grid.wWeight.begin(), m_grid.wWeight.end(), 0.0f);

  // Splat particle velocities to grid
  for (const auto &p : particles) {
    // Transfer U component
    glm::vec3 uLocal = (p.position - m_grid.origin) / m_grid.cellSize;
    uLocal.y -= 0.5f;
    uLocal.z -= 0.5f;

    int i = static_cast<int>(std::floor(uLocal.x));
    int j = static_cast<int>(std::floor(uLocal.y));
    int k = static_cast<int>(std::floor(uLocal.z));

    // Simplified: just use nearest cell
    if (i >= 0 && i <= m_grid.nx && j >= 0 && j < m_grid.ny && k >= 0 &&
        k < m_grid.nz) {
      int idx = m_grid.uIndex(i, j, k);
      m_grid.u[idx] += p.velocity.x;
      m_grid.uWeight[idx] += 1.0f;
    }

    // Transfer V component
    glm::vec3 vLocal = (p.position - m_grid.origin) / m_grid.cellSize;
    vLocal.x -= 0.5f;
    vLocal.z -= 0.5f;

    i = static_cast<int>(std::floor(vLocal.x));
    j = static_cast<int>(std::floor(vLocal.y));
    k = static_cast<int>(std::floor(vLocal.z));

    if (i >= 0 && i < m_grid.nx && j >= 0 && j <= m_grid.ny && k >= 0 &&
        k < m_grid.nz) {
      int idx = m_grid.vIndex(i, j, k);
      m_grid.v[idx] += p.velocity.y;
      m_grid.vWeight[idx] += 1.0f;
    }

    // Transfer W component
    glm::vec3 wLocal = (p.position - m_grid.origin) / m_grid.cellSize;
    wLocal.x -= 0.5f;
    wLocal.y -= 0.5f;

    i = static_cast<int>(std::floor(wLocal.x));
    j = static_cast<int>(std::floor(wLocal.y));
    k = static_cast<int>(std::floor(wLocal.z));

    if (i >= 0 && i < m_grid.nx && j >= 0 && j < m_grid.ny && k >= 0 &&
        k <= m_grid.nz) {
      int idx = m_grid.wIndex(i, j, k);
      m_grid.w[idx] += p.velocity.z;
      m_grid.wWeight[idx] += 1.0f;
    }
  }

  // Normalize by weights
  for (size_t i = 0; i < m_grid.u.size(); ++i) {
    if (m_grid.uWeight[i] > 0)
      m_grid.u[i] /= m_grid.uWeight[i];
  }
  for (size_t i = 0; i < m_grid.v.size(); ++i) {
    if (m_grid.vWeight[i] > 0)
      m_grid.v[i] /= m_grid.vWeight[i];
  }
  for (size_t i = 0; i < m_grid.w.size(); ++i) {
    if (m_grid.wWeight[i] > 0)
      m_grid.w[i] /= m_grid.wWeight[i];
  }
}

void FLIPSolverNode::addForces(float dt) {
  // Add gravity to v component
  for (int k = 0; k < m_grid.nz; ++k) {
    for (int j = 0; j <= m_grid.ny; ++j) {
      for (int i = 0; i < m_grid.nx; ++i) {
        m_grid.V(i, j, k) += gravity.y * dt;
      }
    }
  }
}

void FLIPSolverNode::enforceBoundary() {
  // Solid walls at domain boundaries
  for (int k = 0; k < m_grid.nz; ++k) {
    for (int j = 0; j < m_grid.ny; ++j) {
      m_grid.U(0, j, k) = 0;
      m_grid.U(m_grid.nx, j, k) = 0;
    }
  }

  for (int k = 0; k < m_grid.nz; ++k) {
    for (int i = 0; i < m_grid.nx; ++i) {
      m_grid.V(i, 0, k) = 0;
      m_grid.V(i, m_grid.ny, k) = 0;
    }
  }

  for (int j = 0; j < m_grid.ny; ++j) {
    for (int i = 0; i < m_grid.nx; ++i) {
      m_grid.W(i, j, 0) = 0;
      m_grid.W(i, j, m_grid.nz) = 0;
    }
  }
}

void FLIPSolverNode::pressureSolve() {
  m_pressureSolver.solve(m_grid);
  m_pressureSolver.project(m_grid);
}

void FLIPSolverNode::transferGridToParticles() {
  for (auto &p : particles) {
    glm::vec3 gridVel = m_grid.interpolateVelocity(p.position);
    glm::vec3 prevGridVel = m_prevGrid.interpolateVelocity(p.position);

    // FLIP: particle velocity + grid velocity change
    // PIC: just grid velocity
    glm::vec3 flipVel = p.velocity + (gridVel - prevGridVel);
    glm::vec3 picVel = gridVel;

    p.velocity = flipRatio * flipVel + (1.0f - flipRatio) * picVel;
  }
}

void FLIPSolverNode::advectParticles(float dt) {
  float halfGrid = m_grid.nx * m_grid.cellSize * 0.5f;

  for (auto &p : particles) {
    // RK2 advection
    glm::vec3 midPos = p.position + 0.5f * dt * p.velocity;
    glm::vec3 midVel = m_grid.interpolateVelocity(midPos);
    p.position += dt * midVel;

    // Clamp to domain
    glm::vec3 minBound = m_grid.origin + glm::vec3(particleRadius);
    glm::vec3 maxBound =
        m_grid.origin +
        glm::vec3(m_grid.nx, m_grid.ny, m_grid.nz) * m_grid.cellSize -
        glm::vec3(particleRadius);

    for (int d = 0; d < 3; ++d) {
      if (p.position[d] < minBound[d]) {
        p.position[d] = minBound[d];
        p.velocity[d] = 0;
      }
      if (p.position[d] > maxBound[d]) {
        p.position[d] = maxBound[d];
        p.velocity[d] = 0;
      }
    }
  }
}

void FLIPSolverNode::updateGeometry() {
  m_output.clear();

  for (const auto &p : particles) {
    m_output.P.push_back(p.position);
    m_output.N.push_back(glm::normalize(p.velocity + glm::vec3(0, 0.001f, 0)));
  }

  // Add velocity attribute
  auto &vel = m_output.createPointAttrib<glm::vec3>("v");
  for (size_t i = 0; i < particles.size(); ++i) {
    vel[i] = particles[i].velocity;
  }
}

void FLIPSolverNode::doCook() {
  step(dt);
  updateGeometry();
  spdlog::debug("FLIPSolver: {} particles simulated", particles.size());
}

// --- FLIPSourceNode Implementation ---

FLIPSourceNode::FLIPSourceNode() : Node("FLIPSource") {}

void FLIPSourceNode::doCook() {
  if (m_inputs.empty()) {
    m_output.clear();
    return;
  }

  m_output = *m_inputs[0]->cook();
  spdlog::debug("FLIPSource: configured with {} particles per cell",
                particlesPerCell);
}

} // namespace kinetix
