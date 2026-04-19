#pragma once

// Always include vk_mem_alloc.h BEFORE vulkan.h (it includes it internally)
#include <vk_mem_alloc.h>
#include <vulkan/vulkan.h>

#include <cstdint>
#include <span>
#include <string>
#include <array>

namespace ArcadeRacer {

// ============================================================
//  Vertex layout – matches our forward.vert inputs:
//    location 0  vec3  position
//    location 1  vec3  normal
//    location 2  vec2  texCoord
//    location 3  vec4  color
// ============================================================
struct Vertex {
    float position[3];  // 12 bytes
    float normal[3];    // 12 bytes
    float texCoord[2];  // 8  bytes
    float color[4];     // 16 bytes
};                      // 48 bytes total, naturally aligned

// Convenience: describe the vertex layout once, reference everywhere
inline VkVertexInputBindingDescription GetVertexBindingDescription() {
    VkVertexInputBindingDescription desc{};
    desc.binding   = 0;
    desc.stride    = sizeof(Vertex);
    desc.inputRate = VK_VERTEX_INPUT_RATE_VERTEX;
    return desc;
}

inline std::array<VkVertexInputAttributeDescription, 4> GetVertexAttributeDescriptions() {
    std::array<VkVertexInputAttributeDescription, 4> attrs{};
    // location 0 – position
    attrs[0].location = 0;
    attrs[0].binding  = 0;
    attrs[0].format   = VK_FORMAT_R32G32B32_SFLOAT;
    attrs[0].offset   = offsetof(Vertex, position);
    // location 1 – normal
    attrs[1].location = 1;
    attrs[1].binding  = 0;
    attrs[1].format   = VK_FORMAT_R32G32B32_SFLOAT;
    attrs[1].offset   = offsetof(Vertex, normal);
    // location 2 – texCoord
    attrs[2].location = 2;
    attrs[2].binding  = 0;
    attrs[2].format   = VK_FORMAT_R32G32_SFLOAT;
    attrs[2].offset   = offsetof(Vertex, texCoord);
    // location 3 – color
    attrs[3].location = 3;
    attrs[3].binding  = 0;
    attrs[3].format   = VK_FORMAT_R32G32B32A32_SFLOAT;
    attrs[3].offset   = offsetof(Vertex, color);
    return attrs;
}

// ============================================================
//  AllocatedBuffer – thin RAII wrapper around a VMA allocation
// ============================================================
struct AllocatedBuffer {
    VkBuffer      buffer     = VK_NULL_HANDLE;
    VmaAllocation allocation = VK_NULL_HANDLE;
    VkDeviceSize  size       = 0;

    bool IsValid() const { return buffer != VK_NULL_HANDLE; }
};

// ============================================================
//  MeshBuffer
//
//  Owns device-local vertex + index buffers.  Upload path:
//    CPU data → staging buffer (HOST_VISIBLE) ──▶ GPU buffer (DEVICE_LOCAL)
//  The staging buffer is destroyed immediately after the copy.
//
//  Usage:
//    MeshBuffer mesh;
//    mesh.Upload(allocator, device, graphicsQueue, cmdPool, vertices, indices);
//    // later in render loop:
//    mesh.Bind(cmd);
//    vkCmdDrawIndexed(cmd, mesh.IndexCount(), 1, 0, 0, 0);
//    // at shutdown:
//    mesh.Destroy(allocator);
// ============================================================
class MeshBuffer {
public:
    MeshBuffer() = default;
    ~MeshBuffer() = default;  // call Destroy() explicitly

    // Upload vertices + indices to device-local memory.
    // Blocks until the transfer queue finishes (fine for load time).
    bool Upload(VmaAllocator          allocator,
                VkDevice              device,
                VkQueue               transferQueue,
                VkCommandPool         transferCmdPool,
                std::span<const Vertex>   vertices,
                std::span<const uint32_t> indices);

    // Bind vertex and index buffers for a draw call
    void Bind(VkCommandBuffer cmd) const;

    // Free GPU memory
    void Destroy(VmaAllocator allocator);

    uint32_t VertexCount() const { return m_vertexCount; }
    uint32_t IndexCount()  const { return m_indexCount;  }
    bool     IsValid()     const { return m_vertexBuffer.IsValid(); }

private:
    // Helper: create a buffer with VMA
    static AllocatedBuffer CreateBuffer(VmaAllocator          allocator,
                                         VkDeviceSize          size,
                                         VkBufferUsageFlags    usage,
                                         VmaMemoryUsage        memUsage,
                                         VmaAllocationCreateFlags flags = 0);

    // Helper: single-shot command buffer submit (for staging copies)
    static VkCommandBuffer BeginOneTimeCommands(VkDevice device, VkCommandPool pool);
    static void            EndOneTimeCommands  (VkDevice device, VkCommandPool pool,
                                                VkQueue queue, VkCommandBuffer cmd);

    AllocatedBuffer m_vertexBuffer;
    AllocatedBuffer m_indexBuffer;
    uint32_t        m_vertexCount = 0;
    uint32_t        m_indexCount  = 0;
};

// ============================================================
//  GpuUploader
//
//  Convenience helper for the GPU-side VMA initialisation.
//  Call Init() once after the logical device is created.
// ============================================================
class GpuUploader {
public:
    bool Init(VkInstance instance, VkPhysicalDevice physDev, VkDevice device);
    void Destroy();

    VmaAllocator GetAllocator() const { return m_allocator; }

    // Shortcut: allocate + upload a mesh in one call
    bool UploadMesh(MeshBuffer&               outMesh,
                    VkDevice                  device,
                    VkQueue                   transferQueue,
                    VkCommandPool             transferCmdPool,
                    std::span<const Vertex>   vertices,
                    std::span<const uint32_t> indices);

private:
    VmaAllocator m_allocator = nullptr;
};

} // namespace ArcadeRacer
