#pragma once
#include <vulkan/vulkan.h>
#include <stdexcept>

namespace ArcadeRacer {
    class GpuUploader {
    public:
        GpuUploader() = default;
        ~GpuUploader() { Cleanup(); }

        void Init(VkDevice device, uint32_t transferQueueFamilyIndex, VkQueue transferQueue);
        void UploadBuffer(VkBuffer src, VkBuffer dst, VkDeviceSize size);
        void Cleanup();

    private:
        VkDevice device = VK_NULL_HANDLE;
        VkQueue transferQueue = VK_NULL_HANDLE;
        VkCommandPool transferCommandPool = VK_NULL_HANDLE; // The "Grocery Notepad"
    };
}