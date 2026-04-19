#include "renderer/VulkanRenderer.h"
#include <SDL3/SDL.h>

#include <algorithm>
#include <array>
#include <cassert>
#include <cstring>
#include <fstream>
#include <functional>
#include <limits>
#include <set>
#include <stdexcept>

namespace ArcadeRacer {

// ============================================================
//  Validation layer list
// ============================================================
static const std::vector<const char*> kValidationLayers = {
    "VK_LAYER_KHRONOS_validation"
};

static const std::vector<const char*> kDeviceExtensions = {
    VK_KHR_SWAPCHAIN_EXTENSION_NAME
};

// ============================================================
//  Constructor / Destructor
// ============================================================
VulkanRenderer::VulkanRenderer(SDL_Window* window, RendererConfig config)
    : m_window(window), m_config(config) {}

VulkanRenderer::~VulkanRenderer() {
    Shutdown();
}

// ============================================================
//  Init
// ============================================================
bool VulkanRenderer::Init() {
    if (!CreateInstance())       return false;
    if (m_config.enableValidation && !SetupDebugMessenger()) return false;
    if (!CreateSurface())        return false;
    if (!PickPhysicalDevice())   return false;
    if (!CreateLogicalDevice())  return false;
    if (!CreateSwapchain())      return false;
    if (!CreateMsaaResources())  return false;
    if (!CreateRenderPass())     return false;
    if (!CreateFramebuffers())   return false;
    if (!CreateCommandPools())   return false;
    if (!CreateSyncObjects())    return false;
    SDL_Log("[VulkanRenderer] Initialised — MSAA %dx, frames-in-flight %u",
            static_cast<int>(m_config.msaaSamples),
            m_config.maxFramesInFlight);
    return true;
}

// ============================================================
//  Frame
// ============================================================
bool VulkanRenderer::BeginFrame() {
    FrameData& frame = m_frames[m_currentFrame];

    // Wait for this frame's GPU work to finish
    vkWaitForFences(m_device, 1, &frame.inFlightFence, VK_TRUE, UINT64_MAX);

    // Acquire next swapchain image
    VkResult result = vkAcquireNextImageKHR(
        m_device, m_swapchain, UINT64_MAX,
        frame.imageAvailable, VK_NULL_HANDLE, &m_imageIndex);

    if (result == VK_ERROR_OUT_OF_DATE_KHR) {
        RecreateSwapchain();
        return false;
    }
    if (result != VK_SUCCESS && result != VK_SUBOPTIMAL_KHR) {
        SDL_Log("[VulkanRenderer] vkAcquireNextImageKHR failed: %d", result);
        return false;
    }

    vkResetFences(m_device, 1, &frame.inFlightFence);
    vkResetCommandPool(m_device, frame.commandPool, 0);

    // Begin recording
    VkCommandBufferBeginInfo beginInfo{};
    beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(frame.commandBuffer, &beginInfo);

    // ---- Begin the forward render pass ----
    std::array<VkClearValue, 3> clearValues{};
    clearValues[0].color        = {{ 0.20f, 0.20f, 0.20f, 1.0f }}; // MSAA colour
    clearValues[1].depthStencil = { 0.0f, 0 };                      // depth (reversed-Z)
    clearValues[2].color        = {{ 0.20f, 0.20f, 0.20f, 1.0f }}; // resolve

    VkRenderPassBeginInfo rpInfo{};
    rpInfo.sType             = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    rpInfo.renderPass        = m_renderPass;
    rpInfo.framebuffer       = m_framebuffers[m_imageIndex];
    rpInfo.renderArea.offset = { 0, 0 };
    rpInfo.renderArea.extent = m_swapchainExtent;
    rpInfo.clearValueCount   = static_cast<uint32_t>(clearValues.size());
    rpInfo.pClearValues      = clearValues.data();

    vkCmdBeginRenderPass(frame.commandBuffer, &rpInfo, VK_SUBPASS_CONTENTS_INLINE);

    // Set dynamic viewport & scissor
    VkViewport viewport{};
    viewport.x        = 0.0f;
    viewport.y        = 0.0f;
    viewport.width    = static_cast<float>(m_swapchainExtent.width);
    viewport.height   = static_cast<float>(m_swapchainExtent.height);
    viewport.minDepth = 0.0f;
    viewport.maxDepth = 1.0f;
    vkCmdSetViewport(frame.commandBuffer, 0, 1, &viewport);

    VkRect2D scissor{};
    scissor.offset = { 0, 0 };
    scissor.extent = m_swapchainExtent;
    vkCmdSetScissor(frame.commandBuffer, 0, 1, &scissor);

    return true;
}

void VulkanRenderer::EndFrame() {
    FrameData& frame = m_frames[m_currentFrame];

    vkCmdEndRenderPass(frame.commandBuffer);
    vkEndCommandBuffer(frame.commandBuffer);

    // Submit
    VkPipelineStageFlags waitStage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    VkSubmitInfo submitInfo{};
    submitInfo.sType                = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submitInfo.waitSemaphoreCount   = 1;
    submitInfo.pWaitSemaphores      = &frame.imageAvailable;
    submitInfo.pWaitDstStageMask    = &waitStage;
    submitInfo.commandBufferCount   = 1;
    submitInfo.pCommandBuffers      = &frame.commandBuffer;
    submitInfo.signalSemaphoreCount = 1;
    submitInfo.pSignalSemaphores    = &frame.renderFinished;

    vkQueueSubmit(m_graphicsQueue, 1, &submitInfo, frame.inFlightFence);

    // Present
    VkPresentInfoKHR presentInfo{};
    presentInfo.sType              = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
    presentInfo.waitSemaphoreCount = 1;
    presentInfo.pWaitSemaphores    = &frame.renderFinished;
    presentInfo.swapchainCount     = 1;
    presentInfo.pSwapchains        = &m_swapchain;
    presentInfo.pImageIndices      = &m_imageIndex;

    VkResult result = vkQueuePresentKHR(m_presentQueue, &presentInfo);
    if (result == VK_ERROR_OUT_OF_DATE_KHR || result == VK_SUBOPTIMAL_KHR
        || m_framebufferResized) {
        m_framebufferResized = false;
        RecreateSwapchain();
    }

    m_currentFrame = (m_currentFrame + 1) % m_config.maxFramesInFlight;
}

VkCommandBuffer VulkanRenderer::GetCurrentCommandBuffer() const {
    return m_frames[m_currentFrame].commandBuffer;
}

// ============================================================
//  Shader loader
// ============================================================
VkShaderModule VulkanRenderer::LoadShader(const std::string& spirvPath) {
    auto it = m_shaderCache.find(spirvPath);
    if (it != m_shaderCache.end()) return it->second;

    auto code = ReadFile(spirvPath);
    if (code.empty()) {
        SDL_Log("[ShaderLoader] Failed to read '%s'", spirvPath.c_str());
        return VK_NULL_HANDLE;
    }

    VkShaderModuleCreateInfo createInfo{};
    createInfo.sType    = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    createInfo.codeSize = code.size();
    createInfo.pCode    = reinterpret_cast<const uint32_t*>(code.data());

    VkShaderModule mod;
    if (vkCreateShaderModule(m_device, &createInfo, nullptr, &mod) != VK_SUCCESS) {
        SDL_Log("[ShaderLoader] vkCreateShaderModule failed for '%s'", spirvPath.c_str());
        return VK_NULL_HANDLE;
    }

    m_shaderCache[spirvPath] = mod;
    SDL_Log("[ShaderLoader] Loaded '%s' (%zu bytes)", spirvPath.c_str(), code.size());
    return mod;
}

VkPipeline VulkanRenderer::GetOrCreatePipeline(const GraphicsPipelineDesc& desc,
                                                VkPipelineLayout layout) {
    // Simple hash: combine shader path hashes + topology + cullMode bits
    size_t seed = 0;
    for (auto& s : desc.shaderStages) {
        seed ^= std::hash<std::string>{}(s.spirvPath) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
        seed ^= std::hash<int>{}(static_cast<int>(s.stage))  + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    }
    seed ^= std::hash<int>{}(static_cast<int>(desc.topology))   + 0x9e3779b9;
    seed ^= std::hash<int>{}(static_cast<int>(desc.cullMode))   + 0x9e3779b9;
    seed ^= std::hash<int>{}(static_cast<int>(desc.depthTest))  + 0x9e3779b9;

    auto it = m_pipelineCache.find(seed);
    if (it != m_pipelineCache.end()) return it->second;

    // ---- Build pipeline stages ----
    std::vector<VkPipelineShaderStageCreateInfo> stages;
    std::vector<VkShaderModule> loadedModules; // keep alive until create

    for (auto& sd : desc.shaderStages) {
        VkShaderModule mod = LoadShader(sd.spirvPath);
        if (mod == VK_NULL_HANDLE) return VK_NULL_HANDLE;

        VkPipelineShaderStageCreateInfo stageInfo{};
        stageInfo.sType  = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stageInfo.stage  = sd.stage;
        stageInfo.module = mod;
        stageInfo.pName  = "main";
        stages.push_back(stageInfo);
        loadedModules.push_back(mod);
    }

    // Vertex input
    VkPipelineVertexInputStateCreateInfo vertexInput{};
    vertexInput.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    vertexInput.vertexBindingDescriptionCount   = static_cast<uint32_t>(desc.vertexBindings.size());
    vertexInput.pVertexBindingDescriptions      = desc.vertexBindings.data();
    vertexInput.vertexAttributeDescriptionCount = static_cast<uint32_t>(desc.vertexAttributes.size());
    vertexInput.pVertexAttributeDescriptions    = desc.vertexAttributes.data();

    VkPipelineInputAssemblyStateCreateInfo inputAssembly{};
    inputAssembly.sType    = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    inputAssembly.topology = desc.topology;

    // Dynamic viewport/scissor
    std::array<VkDynamicState, 2> dynStates = { VK_DYNAMIC_STATE_VIEWPORT,
                                                 VK_DYNAMIC_STATE_SCISSOR };
    VkPipelineDynamicStateCreateInfo dynState{};
    dynState.sType             = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dynState.dynamicStateCount = static_cast<uint32_t>(dynStates.size());
    dynState.pDynamicStates    = dynStates.data();

    VkPipelineViewportStateCreateInfo viewportState{};
    viewportState.sType         = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    viewportState.viewportCount = 1;
    viewportState.scissorCount  = 1;

    VkPipelineRasterizationStateCreateInfo rasterizer{};
    rasterizer.sType       = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    rasterizer.polygonMode = desc.polygonMode;
    rasterizer.cullMode    = desc.cullMode;
    rasterizer.frontFace   = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    rasterizer.lineWidth   = 1.0f;

    // MSAA – match renderer sample count
    VkPipelineMultisampleStateCreateInfo msaa{};
    msaa.sType                = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    msaa.rasterizationSamples = m_config.msaaSamples;
    msaa.sampleShadingEnable  = VK_TRUE;
    msaa.minSampleShading     = 0.2f; // smooth shading across samples

    // Depth
    VkPipelineDepthStencilStateCreateInfo depth{};
    depth.sType            = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    depth.depthTestEnable  = desc.depthTest  ? VK_TRUE : VK_FALSE;
    depth.depthWriteEnable = desc.depthWrite ? VK_TRUE : VK_FALSE;
    depth.depthCompareOp   = VK_COMPARE_OP_GREATER;

    // Blend (opaque)
    VkPipelineColorBlendAttachmentState blendAttach{};
    blendAttach.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT
                               | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    blendAttach.blendEnable    = VK_FALSE;

    VkPipelineColorBlendStateCreateInfo blend{};
    blend.sType           = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    blend.attachmentCount = 1;
    blend.pAttachments    = &blendAttach;

    VkGraphicsPipelineCreateInfo pipelineInfo{};
    pipelineInfo.sType               = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    pipelineInfo.stageCount          = static_cast<uint32_t>(stages.size());
    pipelineInfo.pStages             = stages.data();
    pipelineInfo.pVertexInputState   = &vertexInput;
    pipelineInfo.pInputAssemblyState = &inputAssembly;
    pipelineInfo.pViewportState      = &viewportState;
    pipelineInfo.pRasterizationState = &rasterizer;
    pipelineInfo.pMultisampleState   = &msaa;
    pipelineInfo.pDepthStencilState  = &depth;
    pipelineInfo.pColorBlendState    = &blend;
    pipelineInfo.pDynamicState       = &dynState;
    pipelineInfo.layout              = layout;
    pipelineInfo.renderPass          = m_renderPass;
    pipelineInfo.subpass             = 0;

    VkPipeline pipeline;
    if (vkCreateGraphicsPipelines(m_device, VK_NULL_HANDLE, 1,
                                  &pipelineInfo, nullptr, &pipeline) != VK_SUCCESS) {
        SDL_Log("[VulkanRenderer] vkCreateGraphicsPipelines failed");
        return VK_NULL_HANDLE;
    }

    m_pipelineCache[seed] = pipeline;
    return pipeline;
}

void VulkanRenderer::FlushPipelineCache() {
    vkDeviceWaitIdle(m_device);
    for (auto& [hash, pipeline] : m_pipelineCache) {
        vkDestroyPipeline(m_device, pipeline, nullptr);
    }
    m_pipelineCache.clear();
    SDL_Log("[VulkanRenderer] Pipeline cache flushed");
}

// ============================================================
//  Instance creation
// ============================================================
bool VulkanRenderer::CreateInstance() {
    VkApplicationInfo appInfo{};
    appInfo.sType              = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    appInfo.pApplicationName   = "ArcadeRacer";
    appInfo.applicationVersion = VK_MAKE_VERSION(1, 0, 0);
    appInfo.pEngineName        = "ArcadeRacerEngine";
    appInfo.engineVersion      = VK_MAKE_VERSION(1, 0, 0);
    appInfo.apiVersion         = VK_API_VERSION_1_3;

    // Gather required extensions from SDL3
    uint32_t extCount = 0;
    const char* const* sdlExts = SDL_Vulkan_GetInstanceExtensions(&extCount);
    std::vector<const char*> extensions(sdlExts, sdlExts + extCount);

    if (m_config.enableValidation) {
        extensions.push_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
    }

    VkInstanceCreateInfo createInfo{};
    createInfo.sType                   = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    createInfo.pApplicationInfo        = &appInfo;
    createInfo.enabledExtensionCount   = static_cast<uint32_t>(extensions.size());
    createInfo.ppEnabledExtensionNames = extensions.data();

    if (m_config.enableValidation) {
        createInfo.enabledLayerCount   = static_cast<uint32_t>(kValidationLayers.size());
        createInfo.ppEnabledLayerNames = kValidationLayers.data();
    }

    if (vkCreateInstance(&createInfo, nullptr, &m_instance) != VK_SUCCESS) {
        SDL_Log("[VulkanRenderer] vkCreateInstance failed");
        return false;
    }
    return true;
}

// ============================================================
//  Debug messenger
// ============================================================
bool VulkanRenderer::SetupDebugMessenger() {
    auto fn = reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(
        vkGetInstanceProcAddr(m_instance, "vkCreateDebugUtilsMessengerEXT"));
    if (!fn) return true; // non-fatal

    VkDebugUtilsMessengerCreateInfoEXT ci{};
    ci.sType           = VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT;
    ci.messageSeverity = VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT
                       | VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
    ci.messageType     = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT
                       | VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT
                       | VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
    ci.pfnUserCallback = DebugCallback;

    fn(m_instance, &ci, nullptr, &m_debugMessenger);
    return true;
}

VKAPI_ATTR VkBool32 VKAPI_CALL VulkanRenderer::DebugCallback(
    VkDebugUtilsMessageSeverityFlagBitsEXT severity,
    VkDebugUtilsMessageTypeFlagsEXT,
    const VkDebugUtilsMessengerCallbackDataEXT* data,
    void*)
{
    if (severity >= VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT) {
        SDL_Log("[Vulkan Validation] %s", data->pMessage);
    }
    return VK_FALSE;
}

// ============================================================
//  Surface
// ============================================================
bool VulkanRenderer::CreateSurface() {
    if (!SDL_Vulkan_CreateSurface(m_window, m_instance, nullptr, &m_surface)) {
        SDL_Log("[VulkanRenderer] SDL_Vulkan_CreateSurface failed: %s", SDL_GetError());
        return false;
    }
    return true;
}

// ============================================================
//  Physical device selection
// ============================================================
QueueFamilyIndices VulkanRenderer::FindQueueFamilies(VkPhysicalDevice dev) const {
    QueueFamilyIndices idx;
    uint32_t count = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(dev, &count, nullptr);
    std::vector<VkQueueFamilyProperties> families(count);
    vkGetPhysicalDeviceQueueFamilyProperties(dev, &count, families.data());

    for (uint32_t i = 0; i < count; ++i) {
        if (families[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) idx.graphics = i;
        VkBool32 present = VK_FALSE;
        vkGetPhysicalDeviceSurfaceSupportKHR(dev, i, m_surface, &present);
        if (present) idx.present = i;
        if (idx.IsComplete()) break;
    }
    return idx;
}

bool VulkanRenderer::IsDeviceSuitable(VkPhysicalDevice dev) const {
    // Check extensions
    uint32_t extCount = 0;
    vkEnumerateDeviceExtensionProperties(dev, nullptr, &extCount, nullptr);
    std::vector<VkExtensionProperties> avail(extCount);
    vkEnumerateDeviceExtensionProperties(dev, nullptr, &extCount, avail.data());

    std::set<std::string> required(kDeviceExtensions.begin(), kDeviceExtensions.end());
    for (auto& ext : avail) required.erase(ext.extensionName);
    if (!required.empty()) return false;

    // Swapchain adequate
    VkSurfaceCapabilitiesKHR caps;
    vkGetPhysicalDeviceSurfaceCapabilitiesKHR(dev, m_surface, &caps);
    uint32_t fmtCount = 0, pmCount = 0;
    vkGetPhysicalDeviceSurfaceFormatsKHR(dev, m_surface, &fmtCount, nullptr);
    vkGetPhysicalDeviceSurfacePresentModesKHR(dev, m_surface, &pmCount, nullptr);
    if (fmtCount == 0 || pmCount == 0) return false;

    return FindQueueFamilies(dev).IsComplete();
}

bool VulkanRenderer::PickPhysicalDevice() {
    uint32_t count = 0;
    vkEnumeratePhysicalDevices(m_instance, &count, nullptr);
    if (count == 0) { SDL_Log("[VulkanRenderer] No Vulkan-capable GPU"); return false; }

    std::vector<VkPhysicalDevice> devices(count);
    vkEnumeratePhysicalDevices(m_instance, &count, devices.data());

    // Prefer discrete GPU
    for (auto dev : devices) {
        VkPhysicalDeviceProperties props;
        vkGetPhysicalDeviceProperties(dev, &props);
        if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU &&
            IsDeviceSuitable(dev)) {
            m_physicalDevice = dev;
            SDL_Log("[VulkanRenderer] Selected GPU: %s", props.deviceName);
            return true;
        }
    }
    // Fallback to anything suitable
    for (auto dev : devices) {
        if (IsDeviceSuitable(dev)) { m_physicalDevice = dev; return true; }
    }
    SDL_Log("[VulkanRenderer] No suitable GPU found");
    return false;
}

// ============================================================
//  Logical device
// ============================================================
bool VulkanRenderer::CreateLogicalDevice() {
    auto idx = FindQueueFamilies(m_physicalDevice);
    std::set<uint32_t> uniqueQueues = { *idx.graphics, *idx.present };

    float priority = 1.0f;
    std::vector<VkDeviceQueueCreateInfo> queueInfos;
    for (uint32_t qf : uniqueQueues) {
        VkDeviceQueueCreateInfo qi{};
        qi.sType            = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
        qi.queueFamilyIndex = qf;
        qi.queueCount       = 1;
        qi.pQueuePriorities = &priority;
        queueInfos.push_back(qi);
    }

    VkPhysicalDeviceFeatures features{};
    features.samplerAnisotropy = VK_TRUE;
    features.sampleRateShading = VK_TRUE; // needed for per-sample shading (MSAA quality)

    VkDeviceCreateInfo ci{};
    ci.sType                   = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
    ci.queueCreateInfoCount    = static_cast<uint32_t>(queueInfos.size());
    ci.pQueueCreateInfos       = queueInfos.data();
    ci.pEnabledFeatures        = &features;
    ci.enabledExtensionCount   = static_cast<uint32_t>(kDeviceExtensions.size());
    ci.ppEnabledExtensionNames = kDeviceExtensions.data();

    if (vkCreateDevice(m_physicalDevice, &ci, nullptr, &m_device) != VK_SUCCESS) {
        SDL_Log("[VulkanRenderer] vkCreateDevice failed");
        return false;
    }

    vkGetDeviceQueue(m_device, *idx.graphics, 0, &m_graphicsQueue);
    vkGetDeviceQueue(m_device, *idx.present,  0, &m_presentQueue);
    return true;
}

// ============================================================
//  Swapchain
// ============================================================
bool VulkanRenderer::CreateSwapchain() {
    VkSurfaceCapabilitiesKHR caps;
    vkGetPhysicalDeviceSurfaceCapabilitiesKHR(m_physicalDevice, m_surface, &caps);

    // Choose surface format (prefer SRGB)
    uint32_t fmtCount = 0;
    vkGetPhysicalDeviceSurfaceFormatsKHR(m_physicalDevice, m_surface, &fmtCount, nullptr);
    std::vector<VkSurfaceFormatKHR> formats(fmtCount);
    vkGetPhysicalDeviceSurfaceFormatsKHR(m_physicalDevice, m_surface, &fmtCount, formats.data());

    VkSurfaceFormatKHR chosenFmt = formats[0];
    for (auto& f : formats) {
        if (f.format == VK_FORMAT_B8G8R8A8_SRGB &&
            f.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) {
            chosenFmt = f; break;
        }
    }

    // Present mode
    uint32_t pmCount = 0;
    vkGetPhysicalDeviceSurfacePresentModesKHR(m_physicalDevice, m_surface, &pmCount, nullptr);
    std::vector<VkPresentModeKHR> presentModes(pmCount);
    vkGetPhysicalDeviceSurfacePresentModesKHR(m_physicalDevice, m_surface, &pmCount, presentModes.data());

    VkPresentModeKHR chosenMode = VK_PRESENT_MODE_FIFO_KHR; // guaranteed, vsync
    if (!m_config.vsync) {
        for (auto pm : presentModes) {
            if (pm == VK_PRESENT_MODE_MAILBOX_KHR) { chosenMode = pm; break; }
        }
    }

    // Extent
    if (caps.currentExtent.width != std::numeric_limits<uint32_t>::max()) {
        m_swapchainExtent = caps.currentExtent;
    } else {
        int w, h;
        SDL_GetWindowSizeInPixels(m_window, &w, &h);
        m_swapchainExtent.width  = std::clamp(static_cast<uint32_t>(w),
                                               caps.minImageExtent.width,
                                               caps.maxImageExtent.width);
        m_swapchainExtent.height = std::clamp(static_cast<uint32_t>(h),
                                               caps.minImageExtent.height,
                                               caps.maxImageExtent.height);
    }

    uint32_t imageCount = caps.minImageCount + 1;
    if (caps.maxImageCount > 0 && imageCount > caps.maxImageCount)
        imageCount = caps.maxImageCount;

    VkSwapchainCreateInfoKHR ci{};
    ci.sType            = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
    ci.surface          = m_surface;
    ci.minImageCount    = imageCount;
    ci.imageFormat      = chosenFmt.format;
    ci.imageColorSpace  = chosenFmt.colorSpace;
    ci.imageExtent      = m_swapchainExtent;
    ci.imageArrayLayers = 1;
    ci.imageUsage       = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;

    auto idx = FindQueueFamilies(m_physicalDevice);
    uint32_t queueFamilyIndices[] = { *idx.graphics, *idx.present };
    if (idx.graphics != idx.present) {
        ci.imageSharingMode      = VK_SHARING_MODE_CONCURRENT;
        ci.queueFamilyIndexCount = 2;
        ci.pQueueFamilyIndices   = queueFamilyIndices;
    } else {
        ci.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
    }

    ci.preTransform   = caps.currentTransform;
    ci.compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
    ci.presentMode    = chosenMode;
    ci.clipped        = VK_TRUE;

    if (vkCreateSwapchainKHR(m_device, &ci, nullptr, &m_swapchain) != VK_SUCCESS) {
        SDL_Log("[VulkanRenderer] vkCreateSwapchainKHR failed");
        return false;
    }

    m_swapchainFormat = chosenFmt.format;

    uint32_t imgCount = 0;
    vkGetSwapchainImagesKHR(m_device, m_swapchain, &imgCount, nullptr);
    m_swapchainImages.resize(imgCount);
    vkGetSwapchainImagesKHR(m_device, m_swapchain, &imgCount, m_swapchainImages.data());

    m_swapchainImageViews.resize(imgCount);
    for (uint32_t i = 0; i < imgCount; ++i) {
        m_swapchainImageViews[i] = CreateImageView(
            m_swapchainImages[i], m_swapchainFormat, VK_IMAGE_ASPECT_COLOR_BIT);
    }
    return true;
}

// ============================================================
//  MSAA resources (colour + depth)
// ============================================================
VkSampleCountFlagBits VulkanRenderer::GetMaxSupportedSampleCount() const {
    VkPhysicalDeviceProperties props;
    vkGetPhysicalDeviceProperties(m_physicalDevice, &props);
    VkSampleCountFlags counts =
        props.limits.framebufferColorSampleCounts &
        props.limits.framebufferDepthSampleCounts;

    for (auto c : { VK_SAMPLE_COUNT_64_BIT, VK_SAMPLE_COUNT_32_BIT,
                    VK_SAMPLE_COUNT_16_BIT, VK_SAMPLE_COUNT_8_BIT,
                    VK_SAMPLE_COUNT_4_BIT,  VK_SAMPLE_COUNT_2_BIT }) {
        if (counts & c) return c;
    }
    return VK_SAMPLE_COUNT_1_BIT;
}

bool VulkanRenderer::CreateMsaaResources() {
    // Clamp requested samples to hardware maximum
    VkSampleCountFlagBits maxSamples = GetMaxSupportedSampleCount();
    if (m_config.msaaSamples > maxSamples) {
        SDL_Log("[VulkanRenderer] Requested MSAA not supported; falling back");
        m_config.msaaSamples = maxSamples;
    }

    // Colour
    CreateImage(m_swapchainExtent.width, m_swapchainExtent.height,
                m_swapchainFormat,
                m_config.msaaSamples,
                VK_IMAGE_USAGE_TRANSIENT_ATTACHMENT_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT,
                VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
                m_msaaColorImage, m_msaaColorMemory);
    m_msaaColorView = CreateImageView(m_msaaColorImage, m_swapchainFormat,
                                      VK_IMAGE_ASPECT_COLOR_BIT);

    // Depth
    m_depthFormat = FindDepthFormat();
    if (m_depthFormat == VK_FORMAT_UNDEFINED) {
        SDL_Log("[VulkanRenderer] CreateMsaaResources: no depth format — aborting");
        return false;
    }
    CreateImage(m_swapchainExtent.width, m_swapchainExtent.height,
                m_depthFormat,
                m_config.msaaSamples,
                VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,
                VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
                m_depthImage, m_depthMemory);
    m_depthView = CreateImageView(m_depthImage, m_depthFormat,
                                  VK_IMAGE_ASPECT_DEPTH_BIT);
    return true;
}

// ============================================================
//  Render pass – Forward path with MSAA resolve
//  Attachment layout:
//    0  → MSAA colour  (multisampled, transient)
//    1  → MSAA depth   (multisampled)
//    2  → Resolve      (swapchain image, single-sample)
// ============================================================
bool VulkanRenderer::CreateRenderPass() {
    // MSAA colour attachment
    VkAttachmentDescription colorAttach{};
    colorAttach.format         = m_swapchainFormat;
    colorAttach.samples        = m_config.msaaSamples;
    colorAttach.loadOp         = VK_ATTACHMENT_LOAD_OP_CLEAR;
    colorAttach.storeOp        = VK_ATTACHMENT_STORE_OP_DONT_CARE; // transient
    colorAttach.stencilLoadOp  = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    colorAttach.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    colorAttach.initialLayout  = VK_IMAGE_LAYOUT_UNDEFINED;
    colorAttach.finalLayout    = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;

    // Depth attachment
    VkAttachmentDescription depthAttach{};
    depthAttach.format         = m_depthFormat;
    depthAttach.samples        = m_config.msaaSamples;
    depthAttach.loadOp         = VK_ATTACHMENT_LOAD_OP_CLEAR;
    depthAttach.storeOp        = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    depthAttach.stencilLoadOp  = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    depthAttach.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    depthAttach.initialLayout  = VK_IMAGE_LAYOUT_UNDEFINED;
    depthAttach.finalLayout    = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;

    // Resolve attachment (swapchain)
    VkAttachmentDescription resolveAttach{};
    resolveAttach.format         = m_swapchainFormat;
    resolveAttach.samples        = VK_SAMPLE_COUNT_1_BIT;
    resolveAttach.loadOp         = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    resolveAttach.storeOp        = VK_ATTACHMENT_STORE_OP_STORE;
    resolveAttach.stencilLoadOp  = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    resolveAttach.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    resolveAttach.initialLayout  = VK_IMAGE_LAYOUT_UNDEFINED;
    resolveAttach.finalLayout    = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;

    std::array<VkAttachmentDescription, 3> attachments =
        { colorAttach, depthAttach, resolveAttach };

    VkAttachmentReference colorRef   { 0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL };
    VkAttachmentReference depthRef   { 1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL };
    VkAttachmentReference resolveRef { 2, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL };

    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint       = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount    = 1;
    subpass.pColorAttachments       = &colorRef;
    subpass.pDepthStencilAttachment = &depthRef;
    subpass.pResolveAttachments     = &resolveRef; // GPU resolves MSAA → swapchain

    VkSubpassDependency dep{};
    dep.srcSubpass    = VK_SUBPASS_EXTERNAL;
    dep.dstSubpass    = 0;
    dep.srcStageMask  = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT
                      | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
    dep.srcAccessMask = 0;
    dep.dstStageMask  = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT
                      | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
    dep.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT
                      | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;

    VkRenderPassCreateInfo rpInfo{};
    rpInfo.sType           = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    rpInfo.attachmentCount = static_cast<uint32_t>(attachments.size());
    rpInfo.pAttachments    = attachments.data();
    rpInfo.subpassCount    = 1;
    rpInfo.pSubpasses      = &subpass;
    rpInfo.dependencyCount = 1;
    rpInfo.pDependencies   = &dep;

    if (vkCreateRenderPass(m_device, &rpInfo, nullptr, &m_renderPass) != VK_SUCCESS) {
        SDL_Log("[VulkanRenderer] vkCreateRenderPass failed");
        return false;
    }
    return true;
}

// ============================================================
//  Framebuffers
// ============================================================
bool VulkanRenderer::CreateFramebuffers() {
    m_framebuffers.resize(m_swapchainImageViews.size());
    for (size_t i = 0; i < m_swapchainImageViews.size(); ++i) {
        // Order must match render pass attachment declarations
        std::array<VkImageView, 3> attachments = {
            m_msaaColorView,
            m_depthView,
            m_swapchainImageViews[i]
        };
        VkFramebufferCreateInfo fbInfo{};
        fbInfo.sType           = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
        fbInfo.renderPass      = m_renderPass;
        fbInfo.attachmentCount = static_cast<uint32_t>(attachments.size());
        fbInfo.pAttachments    = attachments.data();
        fbInfo.width           = m_swapchainExtent.width;
        fbInfo.height          = m_swapchainExtent.height;
        fbInfo.layers          = 1;

        if (vkCreateFramebuffer(m_device, &fbInfo, nullptr, &m_framebuffers[i]) != VK_SUCCESS) {
            SDL_Log("[VulkanRenderer] vkCreateFramebuffer[%zu] failed", i);
            return false;
        }
    }
    return true;
}

// ============================================================
//  Command pools & sync objects
// ============================================================
bool VulkanRenderer::CreateCommandPools() {
    auto idx = FindQueueFamilies(m_physicalDevice);
    m_frames.resize(m_config.maxFramesInFlight);
    for (auto& frame : m_frames) {
        VkCommandPoolCreateInfo poolInfo{};
        poolInfo.sType            = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
        poolInfo.queueFamilyIndex = *idx.graphics;
        poolInfo.flags            = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;

        if (vkCreateCommandPool(m_device, &poolInfo, nullptr, &frame.commandPool) != VK_SUCCESS)
            return false;

        VkCommandBufferAllocateInfo allocInfo{};
        allocInfo.sType              = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
        allocInfo.commandPool        = frame.commandPool;
        allocInfo.level              = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        allocInfo.commandBufferCount = 1;

        if (vkAllocateCommandBuffers(m_device, &allocInfo, &frame.commandBuffer) != VK_SUCCESS)
            return false;
    }
    return true;
}

bool VulkanRenderer::CreateSyncObjects() {
    VkSemaphoreCreateInfo semInfo{ VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO };
    VkFenceCreateInfo     fenceInfo{ VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
    fenceInfo.flags = VK_FENCE_CREATE_SIGNALED_BIT;

    for (auto& frame : m_frames) {
        vkCreateSemaphore(m_device, &semInfo, nullptr, &frame.imageAvailable);
        vkCreateSemaphore(m_device, &semInfo, nullptr, &frame.renderFinished);
        vkCreateFence    (m_device, &fenceInfo, nullptr, &frame.inFlightFence);
    }
    return true;
}

// ============================================================
//  Swapchain recreation (resize / minimise)
// ============================================================
void VulkanRenderer::CleanupSwapchain() {
    vkDestroyImageView(m_device, m_msaaColorView, nullptr);
    vkDestroyImage    (m_device, m_msaaColorImage, nullptr);
    vkFreeMemory      (m_device, m_msaaColorMemory, nullptr);

    vkDestroyImageView(m_device, m_depthView, nullptr);
    vkDestroyImage    (m_device, m_depthImage, nullptr);
    vkFreeMemory      (m_device, m_depthMemory, nullptr);

    for (auto fb : m_framebuffers)        vkDestroyFramebuffer (m_device, fb, nullptr);
    for (auto iv : m_swapchainImageViews) vkDestroyImageView   (m_device, iv, nullptr);
    vkDestroySwapchainKHR(m_device, m_swapchain, nullptr);
}

bool VulkanRenderer::RecreateSwapchain() {
    // Pause while minimised
    int w = 0, h = 0;
    SDL_GetWindowSizeInPixels(m_window, &w, &h);
    while (w == 0 || h == 0) {
        SDL_GetWindowSizeInPixels(m_window, &w, &h);
        SDL_Delay(16);
    }

    vkDeviceWaitIdle(m_device);
    CleanupSwapchain();

    bool ok = CreateSwapchain() && CreateMsaaResources() && CreateFramebuffers();
    // Render pass is compatible after resize (same format/samples); no need to recreate.
    return ok;
}

// ============================================================
//  Shutdown
// ============================================================
void VulkanRenderer::Shutdown() {
    if (m_device == VK_NULL_HANDLE) return;
    vkDeviceWaitIdle(m_device);

    FlushPipelineCache();
    for (auto& [path, mod] : m_shaderCache) vkDestroyShaderModule(m_device, mod, nullptr);
    m_shaderCache.clear();

    for (auto& frame : m_frames) {
        vkDestroySemaphore  (m_device, frame.imageAvailable, nullptr);
        vkDestroySemaphore  (m_device, frame.renderFinished, nullptr);
        vkDestroyFence      (m_device, frame.inFlightFence,  nullptr);
        vkDestroyCommandPool(m_device, frame.commandPool,    nullptr);
    }

    CleanupSwapchain();
    vkDestroyRenderPass(m_device, m_renderPass, nullptr);
    vkDestroyDevice    (m_device, nullptr);
    vkDestroySurfaceKHR(m_instance, m_surface, nullptr);

    if (m_debugMessenger) {
        auto fn = reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(
            vkGetInstanceProcAddr(m_instance, "vkDestroyDebugUtilsMessengerEXT"));
        if (fn) fn(m_instance, m_debugMessenger, nullptr);
    }

    vkDestroyInstance(m_instance, nullptr);
    m_device   = VK_NULL_HANDLE;
    m_instance = VK_NULL_HANDLE;
}

// ============================================================
//  Helper utilities
// ============================================================
VkFormat VulkanRenderer::FindDepthFormat() const {
    return FindSupportedFormat(
        { VK_FORMAT_D32_SFLOAT, VK_FORMAT_D32_SFLOAT_S8_UINT, VK_FORMAT_D24_UNORM_S8_UINT },
        VK_IMAGE_TILING_OPTIMAL,
        VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT);
}

VkFormat VulkanRenderer::FindSupportedFormat(const std::vector<VkFormat>& candidates,
                                              VkImageTiling tiling,
                                              VkFormatFeatureFlags features) const {
    for (auto fmt : candidates) {
        VkFormatProperties props;
        vkGetPhysicalDeviceFormatProperties(m_physicalDevice, fmt, &props);
        if (tiling == VK_IMAGE_TILING_OPTIMAL &&
            (props.optimalTilingFeatures & features) == features) return fmt;
        if (tiling == VK_IMAGE_TILING_LINEAR  &&
            (props.linearTilingFeatures  & features) == features) return fmt;
    }
    SDL_Log("[VulkanRenderer] No supported depth format found — returning UNDEFINED");
    return VK_FORMAT_UNDEFINED;
}

void VulkanRenderer::CreateImage(uint32_t w, uint32_t h, VkFormat fmt,
                                  VkSampleCountFlagBits samples,
                                  VkImageUsageFlags usage,
                                  VkMemoryPropertyFlags props,
                                  VkImage& outImg, VkDeviceMemory& outMem) const {
    VkImageCreateInfo ci{};
    ci.sType         = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ci.imageType     = VK_IMAGE_TYPE_2D;
    ci.extent        = { w, h, 1 };
    ci.mipLevels     = 1;
    ci.arrayLayers   = 1;
    ci.format        = fmt;
    ci.tiling        = VK_IMAGE_TILING_OPTIMAL;
    ci.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    ci.usage         = usage;
    ci.sharingMode   = VK_SHARING_MODE_EXCLUSIVE;
    ci.samples       = samples;

    vkCreateImage(m_device, &ci, nullptr, &outImg);

    VkMemoryRequirements memReqs;
    vkGetImageMemoryRequirements(m_device, outImg, &memReqs);

    VkMemoryAllocateInfo allocInfo{};
    allocInfo.sType           = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    allocInfo.allocationSize  = memReqs.size;
    allocInfo.memoryTypeIndex = FindMemoryType(memReqs.memoryTypeBits, props);

    vkAllocateMemory (m_device, &allocInfo, nullptr, &outMem);
    vkBindImageMemory(m_device, outImg, outMem, 0);
}

VkImageView VulkanRenderer::CreateImageView(VkImage img, VkFormat fmt,
                                             VkImageAspectFlags aspect) const {
    VkImageViewCreateInfo ci{};
    ci.sType                           = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    ci.image                           = img;
    ci.viewType                        = VK_IMAGE_VIEW_TYPE_2D;
    ci.format                          = fmt;
    ci.subresourceRange.aspectMask     = aspect;
    ci.subresourceRange.baseMipLevel   = 0;
    ci.subresourceRange.levelCount     = 1;
    ci.subresourceRange.baseArrayLayer = 0;
    ci.subresourceRange.layerCount     = 1;

    VkImageView view;
    vkCreateImageView(m_device, &ci, nullptr, &view);
    return view;
}

uint32_t VulkanRenderer::FindMemoryType(uint32_t filter,
                                         VkMemoryPropertyFlags props) const {
    VkPhysicalDeviceMemoryProperties memProps;
    vkGetPhysicalDeviceMemoryProperties(m_physicalDevice, &memProps);
    for (uint32_t i = 0; i < memProps.memoryTypeCount; ++i) {
        if ((filter & (1 << i)) &&
            (memProps.memoryTypes[i].propertyFlags & props) == props) return i;
    }
    SDL_Log("[VulkanRenderer] Failed to find suitable memory type for filter=0x%x props=0x%x",
            filter, static_cast<unsigned>(props));
    return UINT32_MAX;  // caller must check vkAllocateMemory result
}

std::vector<char> VulkanRenderer::ReadFile(const std::string& path) {
    std::ifstream file(path, std::ios::ate | std::ios::binary);
    if (!file.is_open()) return {};
    size_t size = static_cast<size_t>(file.tellg());
    std::vector<char> buf(size);
    file.seekg(0);
    file.read(buf.data(), static_cast<std::streamsize>(size));
    return buf;
}

} // namespace ArcadeRacer