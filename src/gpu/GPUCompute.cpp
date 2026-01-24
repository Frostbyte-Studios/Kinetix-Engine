#include "GPUCompute.h"
#include <cstring>
#include <spdlog/spdlog.h>
#include <stdexcept>

namespace kinetix {

// --- ComputePipeline ---

ComputePipeline::~ComputePipeline() { destroy(); }

bool ComputePipeline::create(
    VkDevice device, const std::vector<uint32_t> &spirv,
    const std::vector<VkDescriptorSetLayoutBinding> &bindings) {
  m_device = device;

  // Create shader module
  VkShaderModuleCreateInfo moduleInfo = {};
  moduleInfo.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
  moduleInfo.codeSize = spirv.size() * sizeof(uint32_t);
  moduleInfo.pCode = spirv.data();

  if (vkCreateShaderModule(device, &moduleInfo, nullptr, &m_shaderModule) !=
      VK_SUCCESS) {
    spdlog::error("Failed to create shader module");
    return false;
  }

  // Create descriptor set layout
  VkDescriptorSetLayoutCreateInfo layoutInfo = {};
  layoutInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
  layoutInfo.bindingCount = static_cast<uint32_t>(bindings.size());
  layoutInfo.pBindings = bindings.data();

  if (vkCreateDescriptorSetLayout(device, &layoutInfo, nullptr,
                                  &descriptorSetLayout) != VK_SUCCESS) {
    spdlog::error("Failed to create descriptor set layout");
    return false;
  }

  // Create pipeline layout
  VkPipelineLayoutCreateInfo pipelineLayoutInfo = {};
  pipelineLayoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
  pipelineLayoutInfo.setLayoutCount = 1;
  pipelineLayoutInfo.pSetLayouts = &descriptorSetLayout;

  if (vkCreatePipelineLayout(device, &pipelineLayoutInfo, nullptr,
                             &pipelineLayout) != VK_SUCCESS) {
    spdlog::error("Failed to create pipeline layout");
    return false;
  }

  // Create compute pipeline
  VkPipelineShaderStageCreateInfo stageInfo = {};
  stageInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
  stageInfo.stage = VK_SHADER_STAGE_COMPUTE_BIT;
  stageInfo.module = m_shaderModule;
  stageInfo.pName = "main";

  VkComputePipelineCreateInfo pipelineInfo = {};
  pipelineInfo.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
  pipelineInfo.stage = stageInfo;
  pipelineInfo.layout = pipelineLayout;

  if (vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &pipelineInfo,
                               nullptr, &pipeline) != VK_SUCCESS) {
    spdlog::error("Failed to create compute pipeline");
    return false;
  }

  // Create descriptor pool
  VkDescriptorPoolSize poolSize = {};
  poolSize.type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  poolSize.descriptorCount = 16;

  VkDescriptorPoolCreateInfo poolInfo = {};
  poolInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
  poolInfo.poolSizeCount = 1;
  poolInfo.pPoolSizes = &poolSize;
  poolInfo.maxSets = 1;

  if (vkCreateDescriptorPool(device, &poolInfo, nullptr, &descriptorPool) !=
      VK_SUCCESS) {
    spdlog::error("Failed to create descriptor pool");
    return false;
  }

  // Allocate descriptor set
  VkDescriptorSetAllocateInfo allocInfo = {};
  allocInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
  allocInfo.descriptorPool = descriptorPool;
  allocInfo.descriptorSetCount = 1;
  allocInfo.pSetLayouts = &descriptorSetLayout;

  if (vkAllocateDescriptorSets(device, &allocInfo, &descriptorSet) !=
      VK_SUCCESS) {
    spdlog::error("Failed to allocate descriptor set");
    return false;
  }

  return true;
}

void ComputePipeline::destroy() {
  if (m_device == VK_NULL_HANDLE)
    return;

  if (descriptorPool)
    vkDestroyDescriptorPool(m_device, descriptorPool, nullptr);
  if (pipeline)
    vkDestroyPipeline(m_device, pipeline, nullptr);
  if (pipelineLayout)
    vkDestroyPipelineLayout(m_device, pipelineLayout, nullptr);
  if (descriptorSetLayout)
    vkDestroyDescriptorSetLayout(m_device, descriptorSetLayout, nullptr);
  if (m_shaderModule)
    vkDestroyShaderModule(m_device, m_shaderModule, nullptr);

  descriptorPool = VK_NULL_HANDLE;
  pipeline = VK_NULL_HANDLE;
  pipelineLayout = VK_NULL_HANDLE;
  descriptorSetLayout = VK_NULL_HANDLE;
  m_shaderModule = VK_NULL_HANDLE;
}

void ComputePipeline::bind(VkCommandBuffer cmd) {
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipelineLayout,
                          0, 1, &descriptorSet, 0, nullptr);
}

void ComputePipeline::dispatch(VkCommandBuffer cmd, uint32_t groupsX,
                               uint32_t groupsY, uint32_t groupsZ) {
  vkCmdDispatch(cmd, groupsX, groupsY, groupsZ);
}

// --- GPUComputeManager ---

GPUComputeManager::GPUComputeManager() {}

GPUComputeManager::~GPUComputeManager() { shutdown(); }

bool GPUComputeManager::initialize() {
  if (!createInstance())
    return false;
  if (!selectPhysicalDevice())
    return false;
  if (!createDevice())
    return false;
  if (!createCommandPool())
    return false;

  // Create fence for synchronization
  VkFenceCreateInfo fenceInfo = {};
  fenceInfo.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
  if (vkCreateFence(device, &fenceInfo, nullptr, &m_fence) != VK_SUCCESS) {
    spdlog::error("Failed to create fence");
    return false;
  }

  spdlog::info("GPU compute manager initialized");
  return true;
}

void GPUComputeManager::shutdown() {
  if (device) {
    vkDeviceWaitIdle(device);

    for (auto &[name, pipeline] : m_pipelines) {
      pipeline->destroy();
    }
    m_pipelines.clear();

    if (m_fence)
      vkDestroyFence(device, m_fence, nullptr);
    if (commandPool)
      vkDestroyCommandPool(device, commandPool, nullptr);
    vkDestroyDevice(device, nullptr);
  }

  if (instance)
    vkDestroyInstance(instance, nullptr);

  device = VK_NULL_HANDLE;
  instance = VK_NULL_HANDLE;
}

bool GPUComputeManager::createInstance() {
  VkApplicationInfo appInfo = {};
  appInfo.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
  appInfo.pApplicationName = "Kinetix Compute";
  appInfo.applicationVersion = VK_MAKE_VERSION(1, 0, 0);
  appInfo.pEngineName = "Kinetix";
  appInfo.engineVersion = VK_MAKE_VERSION(1, 0, 0);
  appInfo.apiVersion = VK_API_VERSION_1_2;

  VkInstanceCreateInfo createInfo = {};
  createInfo.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
  createInfo.pApplicationInfo = &appInfo;

  if (vkCreateInstance(&createInfo, nullptr, &instance) != VK_SUCCESS) {
    spdlog::error("Failed to create Vulkan instance");
    return false;
  }

  return true;
}

bool GPUComputeManager::selectPhysicalDevice() {
  uint32_t deviceCount = 0;
  vkEnumeratePhysicalDevices(instance, &deviceCount, nullptr);

  if (deviceCount == 0) {
    spdlog::error("No Vulkan-capable GPU found");
    return false;
  }

  std::vector<VkPhysicalDevice> devices(deviceCount);
  vkEnumeratePhysicalDevices(instance, &deviceCount, devices.data());

  // Select first device with compute queue
  for (const auto &dev : devices) {
    uint32_t queueFamilyCount = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(dev, &queueFamilyCount, nullptr);

    std::vector<VkQueueFamilyProperties> queueFamilies(queueFamilyCount);
    vkGetPhysicalDeviceQueueFamilyProperties(dev, &queueFamilyCount,
                                             queueFamilies.data());

    for (uint32_t i = 0; i < queueFamilyCount; ++i) {
      if (queueFamilies[i].queueFlags & VK_QUEUE_COMPUTE_BIT) {
        physicalDevice = dev;
        computeQueueFamily = i;

        VkPhysicalDeviceProperties props;
        vkGetPhysicalDeviceProperties(dev, &props);
        spdlog::info("Selected GPU: {}", props.deviceName);
        return true;
      }
    }
  }

  spdlog::error("No compute-capable GPU found");
  return false;
}

bool GPUComputeManager::createDevice() {
  float queuePriority = 1.0f;
  VkDeviceQueueCreateInfo queueCreateInfo = {};
  queueCreateInfo.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
  queueCreateInfo.queueFamilyIndex = computeQueueFamily;
  queueCreateInfo.queueCount = 1;
  queueCreateInfo.pQueuePriorities = &queuePriority;

  VkPhysicalDeviceFeatures deviceFeatures = {};

  VkDeviceCreateInfo createInfo = {};
  createInfo.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
  createInfo.queueCreateInfoCount = 1;
  createInfo.pQueueCreateInfos = &queueCreateInfo;
  createInfo.pEnabledFeatures = &deviceFeatures;

  if (vkCreateDevice(physicalDevice, &createInfo, nullptr, &device) !=
      VK_SUCCESS) {
    spdlog::error("Failed to create logical device");
    return false;
  }

  vkGetDeviceQueue(device, computeQueueFamily, 0, &computeQueue);
  return true;
}

bool GPUComputeManager::createCommandPool() {
  VkCommandPoolCreateInfo poolInfo = {};
  poolInfo.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
  poolInfo.queueFamilyIndex = computeQueueFamily;
  poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;

  if (vkCreateCommandPool(device, &poolInfo, nullptr, &commandPool) !=
      VK_SUCCESS) {
    spdlog::error("Failed to create command pool");
    return false;
  }

  return true;
}

uint32_t GPUComputeManager::findMemoryType(uint32_t typeFilter,
                                           VkMemoryPropertyFlags properties) {
  VkPhysicalDeviceMemoryProperties memProperties;
  vkGetPhysicalDeviceMemoryProperties(physicalDevice, &memProperties);

  for (uint32_t i = 0; i < memProperties.memoryTypeCount; ++i) {
    if ((typeFilter & (1 << i)) && (memProperties.memoryTypes[i].propertyFlags &
                                    properties) == properties) {
      return i;
    }
  }

  throw std::runtime_error("Failed to find suitable memory type");
}

ComputeBuffer
GPUComputeManager::createBuffer(VkDeviceSize size, VkBufferUsageFlags usage,
                                VkMemoryPropertyFlags properties) {
  ComputeBuffer buffer;
  buffer.size = size;

  VkBufferCreateInfo bufferInfo = {};
  bufferInfo.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
  bufferInfo.size = size;
  bufferInfo.usage = usage;
  bufferInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;

  if (vkCreateBuffer(device, &bufferInfo, nullptr, &buffer.buffer) !=
      VK_SUCCESS) {
    spdlog::error("Failed to create buffer");
    return buffer;
  }

  VkMemoryRequirements memRequirements;
  vkGetBufferMemoryRequirements(device, buffer.buffer, &memRequirements);

  VkMemoryAllocateInfo allocInfo = {};
  allocInfo.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
  allocInfo.allocationSize = memRequirements.size;
  allocInfo.memoryTypeIndex =
      findMemoryType(memRequirements.memoryTypeBits, properties);

  if (vkAllocateMemory(device, &allocInfo, nullptr, &buffer.memory) !=
      VK_SUCCESS) {
    spdlog::error("Failed to allocate buffer memory");
    return buffer;
  }

  vkBindBufferMemory(device, buffer.buffer, buffer.memory, 0);

  // Map if host visible
  if (properties & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) {
    vkMapMemory(device, buffer.memory, 0, size, 0, &buffer.mapped);
  }

  return buffer;
}

void GPUComputeManager::destroyBuffer(ComputeBuffer &buffer) {
  if (buffer.mapped) {
    vkUnmapMemory(device, buffer.memory);
  }
  if (buffer.buffer)
    vkDestroyBuffer(device, buffer.buffer, nullptr);
  if (buffer.memory)
    vkFreeMemory(device, buffer.memory, nullptr);
  buffer = ComputeBuffer();
}

void GPUComputeManager::uploadToBuffer(ComputeBuffer &buffer, const void *data,
                                       VkDeviceSize size) {
  if (buffer.mapped) {
    memcpy(buffer.mapped, data, size);
  }
}

void GPUComputeManager::downloadFromBuffer(const ComputeBuffer &buffer,
                                           void *data, VkDeviceSize size) {
  if (buffer.mapped) {
    memcpy(data, buffer.mapped, size);
  }
}

ComputePipeline *GPUComputeManager::getOrCreatePipeline(
    const std::string &name, const std::vector<uint32_t> &spirv,
    const std::vector<VkDescriptorSetLayoutBinding> &bindings) {
  auto it = m_pipelines.find(name);
  if (it != m_pipelines.end()) {
    return it->second.get();
  }

  auto pipeline = std::make_unique<ComputePipeline>();
  if (!pipeline->create(device, spirv, bindings)) {
    return nullptr;
  }

  ComputePipeline *ptr = pipeline.get();
  m_pipelines[name] = std::move(pipeline);
  return ptr;
}

VkCommandBuffer GPUComputeManager::beginCompute() {
  VkCommandBufferAllocateInfo allocInfo = {};
  allocInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
  allocInfo.commandPool = commandPool;
  allocInfo.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
  allocInfo.commandBufferCount = 1;

  VkCommandBuffer cmd;
  vkAllocateCommandBuffers(device, &allocInfo, &cmd);

  VkCommandBufferBeginInfo beginInfo = {};
  beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
  beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;

  vkBeginCommandBuffer(cmd, &beginInfo);
  return cmd;
}

void GPUComputeManager::endCompute(VkCommandBuffer cmd) {
  vkEndCommandBuffer(cmd);

  VkSubmitInfo submitInfo = {};
  submitInfo.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
  submitInfo.commandBufferCount = 1;
  submitInfo.pCommandBuffers = &cmd;

  vkResetFences(device, 1, &m_fence);
  vkQueueSubmit(computeQueue, 1, &submitInfo, m_fence);
  vkWaitForFences(device, 1, &m_fence, VK_TRUE, UINT64_MAX);

  vkFreeCommandBuffers(device, commandPool, 1, &cmd);
}

void GPUComputeManager::submitAsync(VkCommandBuffer cmd) {
  vkEndCommandBuffer(cmd);

  VkSubmitInfo submitInfo = {};
  submitInfo.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
  submitInfo.commandBufferCount = 1;
  submitInfo.pCommandBuffers = &cmd;

  vkQueueSubmit(computeQueue, 1, &submitInfo, VK_NULL_HANDLE);
  m_commandBuffers.push_back(cmd);
}

void GPUComputeManager::waitIdle() {
  vkQueueWaitIdle(computeQueue);

  if (!m_commandBuffers.empty()) {
    vkFreeCommandBuffers(device, commandPool,
                         static_cast<uint32_t>(m_commandBuffers.size()),
                         m_commandBuffers.data());
    m_commandBuffers.clear();
  }
}

// --- GPUParticleSystem ---

GPUParticleSystem::GPUParticleSystem(GPUComputeManager &manager)
    : m_manager(manager) {}

GPUParticleSystem::~GPUParticleSystem() {
  m_manager.destroyBuffer(m_positionBuffer);
  m_manager.destroyBuffer(m_velocityBuffer);
  m_manager.destroyBuffer(m_uniformBuffer);
}

void GPUParticleSystem::initialize(size_t maxParticles) {
  particleCount = maxParticles;

  VkDeviceSize bufferSize = maxParticles * sizeof(glm::vec4);

  m_positionBuffer =
      m_manager.createBuffer(bufferSize, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                             VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                 VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);

  m_velocityBuffer =
      m_manager.createBuffer(bufferSize, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                             VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                 VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);

  m_uniformBuffer = m_manager.createBuffer(
      sizeof(float) * 8, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
          VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
}

void GPUParticleSystem::upload(const std::vector<glm::vec4> &positions,
                               const std::vector<glm::vec4> &velocities) {
  particleCount = positions.size();
  m_manager.uploadToBuffer(m_positionBuffer, positions.data(),
                           positions.size() * sizeof(glm::vec4));
  m_manager.uploadToBuffer(m_velocityBuffer, velocities.data(),
                           velocities.size() * sizeof(glm::vec4));
}

void GPUParticleSystem::simulate(float dt, const glm::vec3 &gravity) {
  // Upload uniforms
  struct {
    float dt;
    float gravityX, gravityY, gravityZ;
    uint32_t particleCount;
    float _pad[3];
  } uniforms = {
      dt, gravity.x, gravity.y, gravity.z, static_cast<uint32_t>(particleCount),
      0,  0,         0};

  m_manager.uploadToBuffer(m_uniformBuffer, &uniforms, sizeof(uniforms));

  // TODO: Dispatch compute shader when SPIR-V is loaded
  spdlog::debug("GPU particle simulation: {} particles", particleCount);
}

void GPUParticleSystem::download(std::vector<glm::vec4> &positions,
                                 std::vector<glm::vec4> &velocities) {
  positions.resize(particleCount);
  velocities.resize(particleCount);

  m_manager.downloadFromBuffer(m_positionBuffer, positions.data(),
                               particleCount * sizeof(glm::vec4));
  m_manager.downloadFromBuffer(m_velocityBuffer, velocities.data(),
                               particleCount * sizeof(glm::vec4));
}

// --- GPUFluidGrid ---

GPUFluidGrid::GPUFluidGrid(GPUComputeManager &manager) : m_manager(manager) {}

GPUFluidGrid::~GPUFluidGrid() {
  m_manager.destroyBuffer(m_uBuffer);
  m_manager.destroyBuffer(m_vBuffer);
  m_manager.destroyBuffer(m_wBuffer);
  m_manager.destroyBuffer(m_pressureBuffer);
  m_manager.destroyBuffer(m_divergenceBuffer);
  m_manager.destroyBuffer(m_uniformBuffer);
}

void GPUFluidGrid::initialize(int nx, int ny, int nz, float cellSize) {
  m_nx = nx;
  m_ny = ny;
  m_nz = nz;
  m_cellSize = cellSize;

  VkDeviceSize uSize = (nx + 1) * ny * nz * sizeof(float);
  VkDeviceSize vSize = nx * (ny + 1) * nz * sizeof(float);
  VkDeviceSize wSize = nx * ny * (nz + 1) * sizeof(float);
  VkDeviceSize cellSize_ = nx * ny * nz * sizeof(float);

  auto flags = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
               VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;

  m_uBuffer =
      m_manager.createBuffer(uSize, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, flags);
  m_vBuffer =
      m_manager.createBuffer(vSize, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, flags);
  m_wBuffer =
      m_manager.createBuffer(wSize, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, flags);
  m_pressureBuffer = m_manager.createBuffer(
      cellSize_, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, flags);
  m_divergenceBuffer = m_manager.createBuffer(
      cellSize_, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, flags);
  m_uniformBuffer =
      m_manager.createBuffer(64, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, flags);
}

void GPUFluidGrid::uploadVelocity(const std::vector<float> &u,
                                  const std::vector<float> &v,
                                  const std::vector<float> &w) {
  m_manager.uploadToBuffer(m_uBuffer, u.data(), u.size() * sizeof(float));
  m_manager.uploadToBuffer(m_vBuffer, v.data(), v.size() * sizeof(float));
  m_manager.uploadToBuffer(m_wBuffer, w.data(), w.size() * sizeof(float));
}

void GPUFluidGrid::solvePressure(int iterations) {
  // TODO: Dispatch compute shaders for pressure solve
  spdlog::debug("GPU pressure solve: {} iterations on {}x{}x{} grid",
                iterations, m_nx, m_ny, m_nz);
}

void GPUFluidGrid::downloadVelocity(std::vector<float> &u,
                                    std::vector<float> &v,
                                    std::vector<float> &w) {
  u.resize((m_nx + 1) * m_ny * m_nz);
  v.resize(m_nx * (m_ny + 1) * m_nz);
  w.resize(m_nx * m_ny * (m_nz + 1));

  m_manager.downloadFromBuffer(m_uBuffer, u.data(), u.size() * sizeof(float));
  m_manager.downloadFromBuffer(m_vBuffer, v.data(), v.size() * sizeof(float));
  m_manager.downloadFromBuffer(m_wBuffer, w.data(), w.size() * sizeof(float));
}

} // namespace kinetix
