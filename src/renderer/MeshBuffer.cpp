// ---- VMA implementation (include exactly once in your project) ----
// If you already have this in another .cpp, remove the two lines below
// and add VMA_IMPLEMENTATION define to that file instead.
#define VMA_IMPLEMENTATION
#include "renderer/MeshBuffer.h"
#include "vk_mem_alloc.h"

#include <SDL3/SDL.h>
#include <cstring>
#include <stdexcept>

namespace ArcadeRacer {

// ============================================================
//  GpuUploader::Init
// ============================================================
bool GpuUploader::Init(VkInstance instance, VkPhysicalDevice physDev, VkDevice device) {
    VmaAllocatorCreateInfo ci{};
    ci.instance         = instance;
    ci.physicalDevice   = physDev;
    ci.device           = device;
    // Use Vulkan 1.3 functions if available (better defrag, buffer device address)
    ci.vulkanApiVersion = VK_API_VERSION_1_3;

    if (vmaCreateAllocator(&ci, &m_allocator) != VK_SUCCESS) {
        SDL_Log("[GpuUploader] vmaCreateAllocator failed");
        return false;
    }
    SDL_Log("[GpuUploader] VMA allocator ready");
    return true;
}

void GpuUploader::Destroy() {
    if (m_allocator) {
        vmaDestroyAllocator(m_allocator);
        m_allocator = nullptr;
    }
}

bool GpuUploader::UploadMesh(MeshBuffer&               outMesh,
                               VkDevice                  device,
                               VkQueue                   transferQueue,
                               VkCommandPool             transferCmdPool,
                               std::span<const Vertex>   vertices,
                               std::span<const uint32_t> indices) {
    return outMesh.Upload(m_allocator, device, transferQueue,
                          transferCmdPool, vertices, indices);
}

// ============================================================
//  AllocatedBuffer factory
// ============================================================
AllocatedBuffer MeshBuffer::CreateBuffer(VmaAllocator          allocator,
                                          VkDeviceSize          size,
                                          VkBufferUsageFlags    usage,
                                          VmaMemoryUsage        memUsage,
                                          VmaAllocationCreateFlags flags) {
    VkBufferCreateInfo bci{};
    bci.sType       = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    bci.size        = size;
    bci.usage       = usage;
    bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;

    VmaAllocationCreateInfo aci{};
    aci.usage = memUsage;
    aci.flags = flags;

    AllocatedBuffer out;
    out.size = size;
    if (vmaCreateBuffer(allocator, &bci, &aci, &out.buffer, &out.allocation, nullptr)
        != VK_SUCCESS) {
        SDL_Log("[MeshBuffer] vmaCreateBuffer failed (size=%llu)", (unsigned long long)size);
    }
    return out;
}

// ============================================================
//  One-shot command buffer helpers
// ============================================================
VkCommandBuffer MeshBuffer::BeginOneTimeCommands(VkDevice device, VkCommandPool pool) {
    VkCommandBufferAllocateInfo ai{};
    ai.sType              = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    ai.commandPool        = pool;
    ai.level              = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    ai.commandBufferCount = 1;

    VkCommandBuffer cmd;
    vkAllocateCommandBuffers(device, &ai, &cmd);

    VkCommandBufferBeginInfo bi{};
    bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &bi);
    return cmd;
}

void MeshBuffer::EndOneTimeCommands(VkDevice device, VkCommandPool pool,
                                     VkQueue queue, VkCommandBuffer cmd) {
    vkEndCommandBuffer(cmd);

    VkSubmitInfo si{};
    si.sType              = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    si.commandBufferCount = 1;
    si.pCommandBuffers    = &cmd;

    // A fence here lets the CPU wait for the GPU to finish the copy.
    // For a load-time upload this is the simplest correct approach.
    VkFenceCreateInfo fi{ VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
    VkFence fence;
    vkCreateFence(device, &fi, nullptr, &fence);

    vkQueueSubmit(queue, 1, &si, fence);
    vkWaitForFences(device, 1, &fence, VK_TRUE, UINT64_MAX);

    vkDestroyFence(device, fence, nullptr);
    vkFreeCommandBuffers(device, pool, 1, &cmd);
}

// ============================================================
//  MeshBuffer::Upload
//
//  Correct data flow:
//    1. Map a HOST_VISIBLE staging buffer and memcpy vertices + indices.
//    2. Record a vkCmdCopyBuffer into a one-shot command buffer.
//    3. Submit and fence-wait.
//    4. Destroy the staging buffers (no longer needed on CPU).
//
//  The DEVICE_LOCAL buffers stay alive until Destroy() is called.
// ============================================================
bool MeshBuffer::Upload(VmaAllocator          allocator,
                         VkDevice              device,
                         VkQueue               transferQueue,
                         VkCommandPool         transferCmdPool,
                         std::span<const Vertex>   vertices,
                         std::span<const uint32_t> indices) {
    if (vertices.empty()) {
        SDL_Log("[MeshBuffer] Upload called with empty vertex data");
        return false;
    }

    m_vertexCount = static_cast<uint32_t>(vertices.size());
    m_indexCount  = static_cast<uint32_t>(indices.size());

    const VkDeviceSize vertexBytes = vertices.size_bytes();
    const VkDeviceSize indexBytes  = indices.size_bytes();

    // ---- Staging buffers (CPU-visible, write-only) ----
    AllocatedBuffer stagingVB = CreateBuffer(
        allocator, vertexBytes,
        VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
        VMA_MEMORY_USAGE_AUTO,
        VMA_ALLOCATION_CREATE_HOST_ACCESS_SEQUENTIAL_WRITE_BIT |
        VMA_ALLOCATION_CREATE_MAPPED_BIT);

    AllocatedBuffer stagingIB{};
    if (indexBytes > 0) {
        stagingIB = CreateBuffer(
            allocator, indexBytes,
            VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
            VMA_MEMORY_USAGE_AUTO,
            VMA_ALLOCATION_CREATE_HOST_ACCESS_SEQUENTIAL_WRITE_BIT |
            VMA_ALLOCATION_CREATE_MAPPED_BIT);
    }

    // ---- Map and fill staging buffers ----
    // VMA_ALLOCATION_CREATE_MAPPED_BIT means the memory is already mapped;
    // retrieve the pointer via AllocationInfo.
    VmaAllocationInfo allocInfo{};
    vmaGetAllocationInfo(allocator, stagingVB.allocation, &allocInfo);
    std::memcpy(allocInfo.pMappedData, vertices.data(), vertexBytes);
    vmaFlushAllocation(allocator, stagingVB.allocation, 0, VK_WHOLE_SIZE);

    if (indexBytes > 0) {
        VmaAllocationInfo iAllocInfo{};
        vmaGetAllocationInfo(allocator, stagingIB.allocation, &iAllocInfo);
        std::memcpy(iAllocInfo.pMappedData, indices.data(), indexBytes);
        vmaFlushAllocation(allocator, stagingIB.allocation, 0, VK_WHOLE_SIZE);
    }

    // ---- Device-local destination buffers ----
    m_vertexBuffer = CreateBuffer(
        allocator, vertexBytes,
        VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
        VMA_MEMORY_USAGE_AUTO_PREFER_DEVICE,
        VMA_ALLOCATION_CREATE_DEDICATED_MEMORY_BIT);

    if (indexBytes > 0) {
        m_indexBuffer = CreateBuffer(
            allocator, indexBytes,
            VK_BUFFER_USAGE_INDEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
            VMA_MEMORY_USAGE_AUTO_PREFER_DEVICE,
            VMA_ALLOCATION_CREATE_DEDICATED_MEMORY_BIT);
    }

    // ---- Record and submit the copy ----
    VkCommandBuffer cmd = BeginOneTimeCommands(device, transferCmdPool);

    VkBufferCopy vCopy{ 0, 0, vertexBytes };
    vkCmdCopyBuffer(cmd, stagingVB.buffer, m_vertexBuffer.buffer, 1, &vCopy);

    if (indexBytes > 0) {
        VkBufferCopy iCopy{ 0, 0, indexBytes };
        vkCmdCopyBuffer(cmd, stagingIB.buffer, m_indexBuffer.buffer, 1, &iCopy);
    }

    EndOneTimeCommands(device, transferCmdPool, transferQueue, cmd);

    // ---- Destroy staging buffers ----
    vmaDestroyBuffer(allocator, stagingVB.buffer, stagingVB.allocation);
    if (indexBytes > 0) {
        vmaDestroyBuffer(allocator, stagingIB.buffer, stagingIB.allocation);
    }

    SDL_Log("[MeshBuffer] Uploaded %u vertices (%llu B) + %u indices (%llu B) → DEVICE_LOCAL",
            m_vertexCount, (unsigned long long)vertexBytes,
            m_indexCount,  (unsigned long long)indexBytes);
    return true;
}

// ============================================================
//  MeshBuffer::Bind
// ============================================================
void MeshBuffer::Bind(VkCommandBuffer cmd) const {
    VkDeviceSize offset = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &m_vertexBuffer.buffer, &offset);
    if (m_indexBuffer.IsValid()) {
        vkCmdBindIndexBuffer(cmd, m_indexBuffer.buffer, 0, VK_INDEX_TYPE_UINT32);
    }
}

// ============================================================
//  MeshBuffer::Destroy
// ============================================================
void MeshBuffer::Destroy(VmaAllocator allocator) {
    if (m_vertexBuffer.IsValid()) {
        vmaDestroyBuffer(allocator, m_vertexBuffer.buffer, m_vertexBuffer.allocation);
        m_vertexBuffer = {};
    }
    if (m_indexBuffer.IsValid()) {
        vmaDestroyBuffer(allocator, m_indexBuffer.buffer, m_indexBuffer.allocation);
        m_indexBuffer = {};
    }
    m_vertexCount = m_indexCount = 0;
}

} // namespace ArcadeRacer
