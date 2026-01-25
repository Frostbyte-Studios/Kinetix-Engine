#include "GPUCompute.h"
#include <cstring>
#include <fstream>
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

  std::vector<const char *> extensions;
#ifdef __APPLE__
  extensions.push_back(VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME);
  extensions.push_back(VK_KHR_GET_PHYSICAL_DEVICE_PROPERTIES_2_EXTENSION_NAME);
#endif

  VkInstanceCreateInfo createInfo = {};
  createInfo.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
  createInfo.pApplicationInfo = &appInfo;
  createInfo.enabledExtensionCount = static_cast<uint32_t>(extensions.size());
  createInfo.ppEnabledExtensionNames = extensions.data();

#ifdef __APPLE__
  createInfo.flags |= VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR;
#endif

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

// --- GPUHeightfieldErosion ---

static std::vector<uint32_t> loadShaderBinary(const std::string &path) {
  std::ifstream file(path, std::ios::binary | std::ios::ate);
  if (!file.is_open()) {
    spdlog::error("Failed to open shader file: {}", path);
    return {};
  }
  size_t fileSize = (size_t)file.tellg();
  std::vector<uint32_t> buffer(fileSize / sizeof(uint32_t));
  file.seekg(0);
  file.read((char *)buffer.data(), fileSize);
  return buffer;
}

GPUHeightfieldErosion::GPUHeightfieldErosion(GPUComputeManager &manager)
    : m_manager(manager) {}

GPUHeightfieldErosion::~GPUHeightfieldErosion() {
  m_manager.destroyBuffer(m_heightBuffer);
  m_manager.destroyBuffer(m_waterBuffer);
  m_manager.destroyBuffer(m_fluxBuffer);
  m_manager.destroyBuffer(m_velocityBuffer);
  m_manager.destroyBuffer(m_sedimentBufferA);
  m_manager.destroyBuffer(m_sedimentBufferB);
}

void GPUHeightfieldErosion::initialize(uint32_t resX, uint32_t resZ) {
  m_resX = resX;
  m_resZ = resZ;
  size_t count = resX * resZ;

  auto flags = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
               VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;

  m_heightBuffer = m_manager.createBuffer(
      count * sizeof(float), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, flags);
  m_waterBuffer = m_manager.createBuffer(
      count * sizeof(float), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, flags);
  m_fluxBuffer = m_manager.createBuffer(
      count * sizeof(float) * 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, flags);
  m_velocityBuffer = m_manager.createBuffer(
      count * sizeof(float) * 2, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, flags);
  m_sedimentBufferA = m_manager.createBuffer(
      count * sizeof(float), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, flags);
  m_sedimentBufferB = m_manager.createBuffer(
      count * sizeof(float), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, flags);

  loadKernels();
}

void GPUHeightfieldErosion::loadKernels() {
  auto fluxSpv = loadShaderBinary("shaders/erosion_1_water_flux.spv");
  auto updateSpv = loadShaderBinary("shaders/erosion_2_water_update.spv");
  auto erosionSpv =
      loadShaderBinary("shaders/erosion_3_erosion_deposition.spv");
  auto advectionSpv = loadShaderBinary("shaders/erosion_4_advection.spv");
  auto evaporationSpv = loadShaderBinary("shaders/erosion_5_evaporation.spv");

  // Bindings: 0(H), 1(W), 2(F)
  std::vector<VkDescriptorSetLayoutBinding> b1 = {
      {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr}};
  m_fluxKernel = m_manager.getOrCreatePipeline("erosion_flux", fluxSpv, b1);

  // Bindings: 0(W), 1(F), 2(V)
  std::vector<VkDescriptorSetLayoutBinding> b2 = {
      {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr}};
  m_updateKernel =
      m_manager.getOrCreatePipeline("erosion_update", updateSpv, b2);

  // Bindings: 0(H), 1(W), 2(V), 3(S)
  std::vector<VkDescriptorSetLayoutBinding> b3 = {
      {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr}};
  m_erosionKernel =
      m_manager.getOrCreatePipeline("erosion_apply", erosionSpv, b3);

  // Bindings: 0(Sin), 1(Sout), 2(V)
  std::vector<VkDescriptorSetLayoutBinding> b4 = {
      {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr}};
  m_advectionKernel =
      m_manager.getOrCreatePipeline("erosion_adv", advectionSpv, b4);

  // Bindings: 0(W)
  std::vector<VkDescriptorSetLayoutBinding> b5 = {
      {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr}};
  m_evaporationKernel =
      m_manager.getOrCreatePipeline("erosion_evap", evaporationSpv, b5);
}

void GPUHeightfieldErosion::uploadHeight(const std::vector<float> &heights) {
  m_manager.uploadToBuffer(m_heightBuffer, heights.data(),
                           heights.size() * sizeof(float));
}

void GPUHeightfieldErosion::downloadHeight(std::vector<float> &heights) {
  heights.resize(m_resX * m_resZ);
  m_manager.downloadFromBuffer(m_heightBuffer, heights.data(),
                               m_heightBuffer.size);
}

void GPUHeightfieldErosion::step(float dt, float rainAmount, float pipeLength,
                                 float pipeArea, float gravity, float kc,
                                 float ks, float kd, float evaporation) {
  if (!m_fluxKernel)
    return;

  uint32_t groupsX = (m_resX + 15) / 16;
  uint32_t groupsZ = (m_resZ + 15) / 16;

  VkCommandBuffer cmd = m_manager.beginCompute();

  auto updateSet = [&](ComputePipeline *pipe,
                       const std::vector<ComputeBuffer *> &buffers) {
    std::vector<VkWriteDescriptorSet> writes;
    std::vector<VkDescriptorBufferInfo> infos(buffers.size());
    for (size_t i = 0; i < buffers.size(); ++i) {
      infos[i] = {buffers[i]->buffer, 0, buffers[i]->size};
      VkWriteDescriptorSet w = {};
      w.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
      w.dstSet = pipe->descriptorSet;
      w.dstBinding = (uint32_t)i;
      w.descriptorCount = 1;
      w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
      w.pBufferInfo = &infos[i];
      writes.push_back(w);
    }
    vkUpdateDescriptorSets(m_manager.device, (uint32_t)writes.size(),
                           writes.data(), 0, nullptr);
  };

  // Flux
  updateSet(m_fluxKernel, {&m_heightBuffer, &m_waterBuffer, &m_fluxBuffer});
  m_fluxKernel->bind(cmd);
  struct {
    uint32_t x, z;
    float dt, g, l, a, r;
  } pc1 = {m_resX, m_resZ, dt, gravity, pipeLength, pipeArea, rainAmount};
  vkCmdPushConstants(cmd, m_fluxKernel->pipelineLayout,
                     VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(pc1), &pc1);
  m_fluxKernel->dispatch(cmd, groupsX, groupsZ);

  // Update
  updateSet(m_updateKernel, {&m_waterBuffer, &m_fluxBuffer, &m_velocityBuffer});
  m_updateKernel->bind(cmd);
  struct {
    uint32_t x, z;
    float dt;
  } pc2 = {m_resX, m_resZ, dt};
  vkCmdPushConstants(cmd, m_updateKernel->pipelineLayout,
                     VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(pc2), &pc2);
  m_updateKernel->dispatch(cmd, groupsX, groupsZ);

  // Erosion
  ComputeBuffer *sCur = m_useBufferA ? &m_sedimentBufferA : &m_sedimentBufferB;
  updateSet(m_erosionKernel,
            {&m_heightBuffer, &m_waterBuffer, &m_velocityBuffer, sCur});
  m_erosionKernel->bind(cmd);
  struct {
    uint32_t x, z;
    float kc, ks, kd;
  } pc3 = {m_resX, m_resZ, kc, ks, kd};
  vkCmdPushConstants(cmd, m_erosionKernel->pipelineLayout,
                     VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(pc3), &pc3);
  m_erosionKernel->dispatch(cmd, groupsX, groupsZ);

  // Advection
  ComputeBuffer *sIn = m_useBufferA ? &m_sedimentBufferA : &m_sedimentBufferB;
  ComputeBuffer *sOut = m_useBufferA ? &m_sedimentBufferB : &m_sedimentBufferA;
  updateSet(m_advectionKernel, {sIn, sOut, &m_velocityBuffer});
  m_advectionKernel->bind(cmd);
  vkCmdPushConstants(cmd, m_advectionKernel->pipelineLayout,
                     VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(pc2), &pc2);
  m_advectionKernel->dispatch(cmd, groupsX, groupsZ);
  m_useBufferA = !m_useBufferA;

  // Evaporation
  updateSet(m_evaporationKernel, {&m_waterBuffer});
  m_evaporationKernel->bind(cmd);
  struct {
    uint32_t x, z;
    float dt, evap;
  } pc5 = {m_resX, m_resZ, dt, evaporation};
  vkCmdPushConstants(cmd, m_evaporationKernel->pipelineLayout,
                     VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(pc5), &pc5);
  m_evaporationKernel->dispatch(cmd, groupsX, groupsZ);

  m_manager.endCompute(cmd);
}

} // namespace kinetix
