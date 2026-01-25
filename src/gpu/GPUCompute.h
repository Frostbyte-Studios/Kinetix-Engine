#pragma once

#include <glm/glm.hpp>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include <vulkan/vulkan.h>

namespace kinetix {

/**
 * @brief GPU buffer for compute shader data.
 */
struct ComputeBuffer {
  VkBuffer buffer = VK_NULL_HANDLE;
  VkDeviceMemory memory = VK_NULL_HANDLE;
  VkDeviceSize size = 0;
  void *mapped = nullptr;

  bool isValid() const { return buffer != VK_NULL_HANDLE; }
};

/**
 * @brief Vulkan compute shader pipeline.
 */
class ComputePipeline {
public:
  ComputePipeline() = default;
  ~ComputePipeline();

  /// Create pipeline from SPIR-V shader
  bool create(VkDevice device, const std::vector<uint32_t> &spirv,
              const std::vector<VkDescriptorSetLayoutBinding> &bindings);

  /// Destroy pipeline resources
  void destroy();

  /// Bind the pipeline for execution
  void bind(VkCommandBuffer cmd);

  /// Dispatch compute work
  void dispatch(VkCommandBuffer cmd, uint32_t groupsX, uint32_t groupsY = 1,
                uint32_t groupsZ = 1);

  VkPipeline pipeline = VK_NULL_HANDLE;
  VkPipelineLayout pipelineLayout = VK_NULL_HANDLE;
  VkDescriptorSetLayout descriptorSetLayout = VK_NULL_HANDLE;
  VkDescriptorPool descriptorPool = VK_NULL_HANDLE;
  VkDescriptorSet descriptorSet = VK_NULL_HANDLE;

private:
  VkDevice m_device = VK_NULL_HANDLE;
  VkShaderModule m_shaderModule = VK_NULL_HANDLE;
};

/**
 * @brief Manager for GPU compute resources.
 */
class GPUComputeManager {
public:
  GPUComputeManager();
  ~GPUComputeManager();

  /// Initialize Vulkan compute resources
  bool initialize();

  /// Shutdown and cleanup
  void shutdown();

  /// Create a GPU buffer
  ComputeBuffer createBuffer(VkDeviceSize size, VkBufferUsageFlags usage,
                             VkMemoryPropertyFlags properties);

  /// Destroy a buffer
  void destroyBuffer(ComputeBuffer &buffer);

  /// Upload data to GPU buffer
  void uploadToBuffer(ComputeBuffer &buffer, const void *data,
                      VkDeviceSize size);

  /// Download data from GPU buffer
  void downloadFromBuffer(const ComputeBuffer &buffer, void *data,
                          VkDeviceSize size);

  /// Create and cache a compute pipeline
  ComputePipeline *getOrCreatePipeline(
      const std::string &name, const std::vector<uint32_t> &spirv,
      const std::vector<VkDescriptorSetLayoutBinding> &bindings);

  /// Begin recording commands
  VkCommandBuffer beginCompute();

  /// End and submit commands, wait for completion
  void endCompute(VkCommandBuffer cmd);

  /// Begin async compute (don't wait)
  void submitAsync(VkCommandBuffer cmd);

  /// Wait for all async work
  void waitIdle();

  // Vulkan objects
  VkInstance instance = VK_NULL_HANDLE;
  VkPhysicalDevice physicalDevice = VK_NULL_HANDLE;
  VkDevice device = VK_NULL_HANDLE;
  VkQueue computeQueue = VK_NULL_HANDLE;
  uint32_t computeQueueFamily = 0;
  VkCommandPool commandPool = VK_NULL_HANDLE;

private:
  std::unordered_map<std::string, std::unique_ptr<ComputePipeline>> m_pipelines;
  std::vector<VkCommandBuffer> m_commandBuffers;
  VkFence m_fence = VK_NULL_HANDLE;

  bool createInstance();
  bool selectPhysicalDevice();
  bool createDevice();
  bool createCommandPool();
  uint32_t findMemoryType(uint32_t typeFilter,
                          VkMemoryPropertyFlags properties);
};

/**
 * @brief GPU-accelerated particle system.
 */
class GPUParticleSystem {
public:
  GPUParticleSystem(GPUComputeManager &manager);
  ~GPUParticleSystem();

  /// Initialize with particle count
  void initialize(size_t maxParticles);

  /// Upload particle data to GPU
  void upload(const std::vector<glm::vec4> &positions,
              const std::vector<glm::vec4> &velocities);

  /// Run simulation step on GPU
  void simulate(float dt, const glm::vec3 &gravity);

  /// Download particle data from GPU
  void download(std::vector<glm::vec4> &positions,
                std::vector<glm::vec4> &velocities);

  /// Current particle count
  size_t particleCount = 0;

private:
  GPUComputeManager &m_manager;
  ComputeBuffer m_positionBuffer;
  ComputeBuffer m_velocityBuffer;
  ComputeBuffer m_uniformBuffer;
  ComputePipeline *m_integrateKernel = nullptr;
};

/**
 * @brief GPU-accelerated fluid grid operations.
 */
class GPUFluidGrid {
public:
  GPUFluidGrid(GPUComputeManager &manager);
  ~GPUFluidGrid();

  /// Initialize grid
  void initialize(int nx, int ny, int nz, float cellSize);

  /// Upload velocity field to GPU
  void uploadVelocity(const std::vector<float> &u, const std::vector<float> &v,
                      const std::vector<float> &w);

  /// Run pressure solve on GPU
  void solvePressure(int iterations);

  /// Download results
  void downloadVelocity(std::vector<float> &u, std::vector<float> &v,
                        std::vector<float> &w);

private:
  GPUComputeManager &m_manager;
  int m_nx = 0, m_ny = 0, m_nz = 0;
  float m_cellSize = 1.0f;

  ComputeBuffer m_uBuffer, m_vBuffer, m_wBuffer;
  ComputeBuffer m_pressureBuffer;
  ComputeBuffer m_divergenceBuffer;
  ComputeBuffer m_uniformBuffer;

  ComputePipeline *m_divergenceKernel = nullptr;
  ComputePipeline *m_jacobiKernel = nullptr;
  ComputePipeline *m_projectKernel = nullptr;
};

/**
 * @brief GPU-accelerated hydraulic erosion (Virtual Pipe model).
 */
class GPUHeightfieldErosion {
public:
  GPUHeightfieldErosion(GPUComputeManager &manager);
  ~GPUHeightfieldErosion();

  /// Initialize with heightfield resolution
  void initialize(uint32_t resX, uint32_t resZ);

  /// Synchronize height data from CPU to GPU
  void uploadHeight(const std::vector<float> &heights);

  /// Step the simulation on GPU
  void step(float dt, float rainAmount, float pipeLength, float pipeArea,
            float gravity, float kc, float ks, float kd, float evaporation);

  /// Download modified height data from GPU
  void downloadHeight(std::vector<float> &heights);

private:
  GPUComputeManager &m_manager;
  uint32_t m_resX = 0, m_resZ = 0;

  // Persistent Buffers
  ComputeBuffer m_heightBuffer;    // binding 0
  ComputeBuffer m_waterBuffer;     // binding 1
  ComputeBuffer m_fluxBuffer;      // binding 2
  ComputeBuffer m_velocityBuffer;  // binding 3
  ComputeBuffer m_sedimentBufferA; // binding 4
  ComputeBuffer m_sedimentBufferB; // binding 5
  bool m_useBufferA = true;

  // Shaders
  ComputePipeline *m_fluxKernel = nullptr;
  ComputePipeline *m_updateKernel = nullptr;
  ComputePipeline *m_erosionKernel = nullptr;
  ComputePipeline *m_advectionKernel = nullptr;
  ComputePipeline *m_evaporationKernel = nullptr;

  void loadKernels();
};

} // namespace kinetix
