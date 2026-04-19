#pragma once

#include <Jolt/Jolt.h>
#include <Jolt/Core/Core.h>
#include <Jolt/Renderer/DebugRenderer.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyManager.h>

// Jolt debug renderer interface (only available when JPH_DEBUG_RENDERER is defined)
#ifdef JPH_DEBUG_RENDERER

#include <vulkan/vulkan.h>
#include <vk_mem_alloc.h>

#include "physics/VehicleController.h"

#include <vector>
#include <cstdint>
#include <array>

namespace ArcadeRacer {

// ============================================================
//  DebugVertex  – minimal line vertex
// ============================================================
struct DebugVertex {
    float position[3];
    float color[4];   // RGBA
};

// ============================================================
//  JoltDebugRenderer
//
//  Implements JPH::DebugRenderer to collect lines from Jolt,
//  then flushes them into a dynamic Vulkan line-draw each frame.
//
//  Usage:
//    // Init (once):
//    JoltDebugRenderer dbg;
//    dbg.Init(device, allocator, renderPass, graphicsQueue, cmdPool);
//
//    // Physics tick:
//    physicsSystem.DrawBodies(dbg, ...)           // fills line buffer
//    dbg.DrawVehicleDebug(vehicle, physicsSystem) // suspension rays
//
//    // Render tick (inside BeginFrame / EndFrame):
//    dbg.Flush(commandBuffer, projViewMatrix);
// ============================================================
class JoltDebugRenderer : public JPH::DebugRenderer {
public:
    JoltDebugRenderer() { Initialize(); }   // JPH::DebugRenderer base ctor
    ~JoltDebugRenderer() { Destroy(); }

    // ---- Vulkan init ----
    bool Init(VkDevice          device,
              VmaAllocator      allocator,
              VkRenderPass      renderPass,
              VkQueue           graphicsQueue,
              VkCommandPool     cmdPool);

    void Destroy();

    // ---- Called each physics tick to gather debug geometry ----
    // Call PhysicsSystem::DrawBodies() or DrawConstraints() externally;
    // this collects all line primitives emitted by Jolt.

    // Draw suspension raycasts and contact points for a vehicle
    void DrawVehicleDebug(const VehicleController& vehicle,
                           const JPH::PhysicsSystem& physics);

    // ---- Called once per render frame to submit line draws ----
    // pushConst[16] = column-major float[16] view-projection matrix
    void Flush(VkCommandBuffer cmd, const float projView[16]);

    // Toggle sections on/off at runtime
    bool drawBodies      = true;
    bool drawSuspension  = true;
    bool drawVelocity    = false;

private:
    // ============================================================
    //  JPH::DebugRenderer overrides
    //  Jolt calls these internally when you call DrawBodies() etc.
    // ============================================================
    void DrawLine(JPH::RVec3Arg from, JPH::RVec3Arg to, JPH::ColorArg color) override;

    void DrawTriangle(JPH::RVec3Arg v1, JPH::RVec3Arg v2, JPH::RVec3Arg v3,
                      JPH::ColorArg color, ECastShadow castShadow) override;

    Batch CreateTriangleBatch(const Triangle* triangles,
                               int             triangleCount) override;

    Batch CreateTriangleBatch(const Vertex*   vertices,
                               int             vertexCount,
                               const uint32_t* indices,
                               int             indexCount) override;

    void DrawGeometry(JPH::RMat44Arg             modelMatrix,
                      const JPH::AABox&          worldSpaceBounds,
                      float                      LODScaleSq,
                      JPH::ColorArg              modelColor,
                      const GeometryRef&         geometry,
                      ECullMode                  cullMode,
                      ECastShadow                castShadow,
                      EDrawMode                  drawMode) override;

    void DrawText3D(JPH::RVec3Arg               position,
                    const std::string_view&     string,
                    JPH::ColorArg               color,
                    float                       height) override;

    // ---- Vulkan helpers ----
    bool CreateLinePipeline(VkRenderPass renderPass);
    void UploadLineVertices();

    // ---- State ----
    VkDevice      m_device    = VK_NULL_HANDLE;
    VmaAllocator  m_allocator = nullptr;
    VkQueue       m_queue     = VK_NULL_HANDLE;
    VkCommandPool m_cmdPool   = VK_NULL_HANDLE;

    VkPipeline       m_linePipeline       = VK_NULL_HANDLE;
    VkPipelineLayout m_linePipelineLayout = VK_NULL_HANDLE;

    // Dynamic CPU-side line list, uploaded each frame
    std::vector<DebugVertex>  m_lines;           // pairs of vertices (A, B, A, B …)
    static constexpr uint32_t kMaxLineVerts = 65536;

    struct PerFrameBuffer {
        AllocatedBuffer buffer;
        void*           mapped = nullptr;
    };
    std::array<PerFrameBuffer, 2> m_lineBuffers; // double-buffered
    uint32_t m_currentBuffer = 0;

    // Push constant layout:  mat4 projView (64 bytes)
    static constexpr uint32_t kPushConstantSize = 64;
};

} // namespace ArcadeRacer

#endif // JPH_DEBUG_RENDERER
