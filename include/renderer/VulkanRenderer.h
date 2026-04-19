#pragma once

#include <vulkan/vulkan.h>
#include <SDL3/SDL.h>
#include <SDL3/SDL_vulkan.h>

#include <string>
#include <vector>
#include <unordered_map>
#include <optional>
#include <functional>
#include <cstdint>
#include <span>

namespace ArcadeRacer {

// ============================================================
//  Forward declarations
// ============================================================
struct FrameStats;

// ============================================================
//  Configuration
// ============================================================
struct RendererConfig {
    VkSampleCountFlagBits msaaSamples    = VK_SAMPLE_COUNT_4_BIT; // 4× MSAA default
    uint32_t              maxFramesInFlight = 2;
    bool                  enableValidation  = true;   // flip to false for shipping
    bool                  vsync             = true;
};

// ============================================================
//  Shader pipeline description
// ============================================================
struct ShaderStageDesc {
    std::string  spirvPath;   // path to .spv on disk
    VkShaderStageFlagBits stage;
};

struct GraphicsPipelineDesc {
    std::vector<ShaderStageDesc>          shaderStages;
    VkPrimitiveTopology                   topology    = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPolygonMode                         polygonMode = VK_POLYGON_MODE_FILL;
    VkCullModeFlags                       cullMode    = VK_CULL_MODE_BACK_BIT;
    bool                                  depthTest   = true;
    bool                                  depthWrite  = true;
    std::vector<VkVertexInputBindingDescription>   vertexBindings;
    std::vector<VkVertexInputAttributeDescription> vertexAttributes;
};

// ============================================================
//  Queue family indices
// ============================================================
struct QueueFamilyIndices {
    std::optional<uint32_t> graphics;
    std::optional<uint32_t> present;
    bool IsComplete() const { return graphics.has_value() && present.has_value(); }
};

// ============================================================
//  Per-frame sync primitives
// ============================================================
struct FrameData {
    VkCommandPool   commandPool    = VK_NULL_HANDLE;
    VkCommandBuffer commandBuffer  = VK_NULL_HANDLE;
    VkSemaphore     imageAvailable = VK_NULL_HANDLE;
    VkSemaphore     renderFinished = VK_NULL_HANDLE;
    VkFence         inFlightFence  = VK_NULL_HANDLE;
};

// ============================================================
//  VulkanRenderer
//
//  Forward-rendering path with MSAA resolve.
//  Architecture:
//    • MSAA colour attachment   (VK_SAMPLE_COUNT_Nx)
//    • MSAA depth attachment    (VK_SAMPLE_COUNT_Nx)
//    • Resolve → swapchain image
//  No G-buffer, no temporal reprojection → zero ghosting artefacts.
// ============================================================
class VulkanRenderer {
public:
    explicit VulkanRenderer(SDL_Window* window, RendererConfig config = {});
    ~VulkanRenderer();

    // Non-copyable, non-movable (owns Vulkan handles)
    VulkanRenderer(const VulkanRenderer&)            = delete;
    VulkanRenderer& operator=(const VulkanRenderer&) = delete;

    // ---- Lifecycle ----
    bool Init();
    void Shutdown();

    // ---- Frame ----
    // Call BeginFrame / EndFrame around your draw calls.
    // Returns false when the swapchain needs recreation (window resize).
    bool BeginFrame();
    void EndFrame();

    // ---- Shader / Pipeline API ----
    // Load a SPIR-V shader and cache its VkShaderModule.
    // Returns VK_NULL_HANDLE on failure.
    VkShaderModule LoadShader(const std::string& spirvPath);

    // Build a graphics pipeline from a descriptor.
    // Pipelines are cached by a hash of the descriptor.
    VkPipeline GetOrCreatePipeline(const GraphicsPipelineDesc& desc,
                                   VkPipelineLayout             layout);

    // Flush the pipeline cache (e.g. after a hot-reload)
    void FlushPipelineCache();

    // ---- Accessors ----
    VkInstance       GetInstance()       const { return m_instance; }
    VkDevice         GetDevice()         const { return m_device; }
    VkPhysicalDevice GetPhysicalDevice() const { return m_physicalDevice; }
    VkRenderPass     GetRenderPass()     const { return m_renderPass; }

    // Graphics queue — used for mesh uploads and draw submission
    VkQueue          GetGraphicsQueue()  const { return m_graphicsQueue; }

    // Command pool for frame 0 — safe to use for one-shot upload commands
    // at load time (before the render loop starts).
    VkCommandPool    GetCommandPool()    const {
        return m_frames.empty() ? VK_NULL_HANDLE : m_frames[0].commandPool;
    }

    VkCommandBuffer  GetCurrentCommandBuffer() const;
    uint32_t         GetCurrentFrameIndex()    const { return m_currentFrame; }
    VkExtent2D       GetSwapchainExtent()      const { return m_swapchainExtent; }

private:
    // ---- Init sub-steps ----
    bool CreateInstance();
    bool SetupDebugMessenger();
    bool CreateSurface();
    bool PickPhysicalDevice();
    bool CreateLogicalDevice();
    bool CreateSwapchain();
    bool CreateMsaaResources();   // colour + depth MSAA attachments
    bool CreateRenderPass();      // forward pass with MSAA resolve subpass
    bool CreateFramebuffers();
    bool CreateCommandPools();
    bool CreateSyncObjects();

    // ---- Swapchain recreation (resize) ----
    bool RecreateSwapchain();
    void CleanupSwapchain();

    // ---- Helpers ----
    QueueFamilyIndices      FindQueueFamilies(VkPhysicalDevice dev) const;
    bool                    IsDeviceSuitable(VkPhysicalDevice dev) const;
    VkSampleCountFlagBits   GetMaxSupportedSampleCount() const;
    VkFormat                FindDepthFormat() const;
    VkFormat                FindSupportedFormat(const std::vector<VkFormat>& candidates,
                                                VkImageTiling tiling,
                                                VkFormatFeatureFlags features) const;
    void                    CreateImage(uint32_t w, uint32_t h, VkFormat fmt,
                                        VkSampleCountFlagBits samples,
                                        VkImageUsageFlags usage,
                                        VkMemoryPropertyFlags props,
                                        VkImage& outImg, VkDeviceMemory& outMem) const;
    VkImageView             CreateImageView(VkImage img, VkFormat fmt,
                                            VkImageAspectFlags aspect) const;
    uint32_t                FindMemoryType(uint32_t filter,
                                           VkMemoryPropertyFlags props) const;
    static std::vector<char> ReadFile(const std::string& path);

    // ---- Data ----
    SDL_Window*      m_window         = nullptr;
    RendererConfig   m_config;

    VkInstance               m_instance        = VK_NULL_HANDLE;
    VkDebugUtilsMessengerEXT m_debugMessenger  = VK_NULL_HANDLE;
    VkSurfaceKHR             m_surface         = VK_NULL_HANDLE;
    VkPhysicalDevice         m_physicalDevice  = VK_NULL_HANDLE;
    VkDevice                 m_device          = VK_NULL_HANDLE;
    VkQueue                  m_graphicsQueue   = VK_NULL_HANDLE;
    VkQueue                  m_presentQueue    = VK_NULL_HANDLE;

    // Swapchain
    VkSwapchainKHR           m_swapchain       = VK_NULL_HANDLE;
    VkFormat                 m_swapchainFormat = VK_FORMAT_UNDEFINED;
    VkExtent2D               m_swapchainExtent = {};
    std::vector<VkImage>     m_swapchainImages;
    std::vector<VkImageView> m_swapchainImageViews;

    // MSAA colour attachment (one shared; we resolve into the swapchain)
    VkImage        m_msaaColorImage  = VK_NULL_HANDLE;
    VkDeviceMemory m_msaaColorMemory = VK_NULL_HANDLE;
    VkImageView    m_msaaColorView   = VK_NULL_HANDLE;

    // Depth attachment (MSAA sample count to match colour)
    VkImage        m_depthImage      = VK_NULL_HANDLE;
    VkDeviceMemory m_depthMemory     = VK_NULL_HANDLE;
    VkImageView    m_depthView       = VK_NULL_HANDLE;
    VkFormat       m_depthFormat     = VK_FORMAT_UNDEFINED;

    VkRenderPass             m_renderPass    = VK_NULL_HANDLE;
    std::vector<VkFramebuffer> m_framebuffers;

    // Per-frame data (double/triple buffering)
    std::vector<FrameData>   m_frames;
    uint32_t                 m_currentFrame   = 0;
    uint32_t                 m_imageIndex     = 0;

    // Shader / pipeline cache
    std::unordered_map<std::string, VkShaderModule> m_shaderCache;
    std::unordered_map<size_t,      VkPipeline>     m_pipelineCache;

    bool m_framebufferResized = false;

    // Debug callback
    static VKAPI_ATTR VkBool32 VKAPI_CALL DebugCallback(
        VkDebugUtilsMessageSeverityFlagBitsEXT      severity,
        VkDebugUtilsMessageTypeFlagsEXT             type,
        const VkDebugUtilsMessengerCallbackDataEXT* data,
        void*                                       userData);
};

} // namespace ArcadeRacer