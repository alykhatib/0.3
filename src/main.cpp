#include <iostream>
#include <cstdint>
#ifndef JPH_JOLT_H
    #include <Jolt/Jolt.h>
#endif
#include "core/GameLoop.h"
#include "renderer/VulkanRenderer.h"
#include "renderer/MeshBuffer.h"
#include "physics/VehicleController.h"
#include "physics/PhysicsInterpolation.h"
#include "physics/JoltIntegration.h"
#include "input/InputManager.h"
#include "camera/Camera.h"

#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include <SDL3/SDL_log.h>
#include <memory>
#include <string>
#include <thread>
#include <cstdarg>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <algorithm>
#if defined(_WIN32)
#include <windows.h>
#endif

using namespace ArcadeRacer;
JPH_SUPPRESS_WARNINGS

static void JoltTraceImpl(const char* inFMT, ...) {
    char buffer[2048];
    va_list args;
    va_start(args, inFMT);
    std::vsnprintf(buffer, sizeof(buffer), inFMT, args);
    va_end(args);
    SDL_Log("[Jolt] %s", buffer);
}

static bool JoltAssertFailedImpl(const char* inExpression,
                                 const char* inMessage,
                                 const char* inFile,
                                 unsigned int inLine) {
    SDL_LogError(SDL_LOG_CATEGORY_ERROR,
        "[Jolt Assert] %s | %s (%u) | %s",
        inExpression ? inExpression : "(null)",
        inFile ? inFile : "(unknown file)",
        inLine,
        inMessage ? inMessage : "(no message)");
#if defined(_WIN32)
    return ::IsDebuggerPresent() != 0;
#else
    return false;
#endif
}

static std::string gLastFatalError;

static bool FailInit(const char* stage) {
    const char* sdlErr = SDL_GetError();
    gLastFatalError = "[Init] ";
    gLastFatalError += stage;
    if (sdlErr && sdlErr[0] != '\0') {
        gLastFatalError += "\nSDL: ";
        gLastFatalError += sdlErr;
    }
    SDL_LogError(SDL_LOG_CATEGORY_ERROR, "%s", gLastFatalError.c_str());
    return false;
}

static void ShowFatalMessageBox(const std::string& message) {
#if defined(_WIN32)
    ::MessageBoxA(nullptr,
                  message.c_str(),
                  "ArcadeRacerGlueTest - Startup Error",
                  MB_OK | MB_ICONERROR | MB_TASKMODAL | MB_SETFOREGROUND);
#else
    (void)message;
#endif
}

// ================================================================
//  Jolt broadphase / object-layer glue
// ================================================================
static constexpr JPH::ObjectLayer kObjNonMoving = 0;
static constexpr JPH::ObjectLayer kObjMoving    = 1;
static constexpr JPH::BroadPhaseLayer kBPNon(0);
static constexpr JPH::BroadPhaseLayer kBPMov(1);

class BPLayerIface final : public JPH::BroadPhaseLayerInterface {
public:
    uint32_t GetNumBroadPhaseLayers() const override { return 2; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer l) const override {
        return (l == kObjNonMoving) ? kBPNon : kBPMov;
    }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer l) const override {
        return (l == kBPNon) ? "NON_MOVING" : "MOVING";
    }
#endif
};
class ObjVsBPFilt final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::BroadPhaseLayer b) const override {
        return (a == kObjNonMoving) ? (b == kBPMov) : true;
    }
};
class ObjPairFilt final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override {
        return (a == kObjNonMoving) ? (b == kObjMoving) : true;
    }
};

// ================================================================
//  Entity
// ================================================================
struct Entity {
    JPH::BodyID        bodyID;
    VehicleController* vehicle   = nullptr;
    float              speedKmh  = 0.0f;
    bool               isPlayer  = false;
};

// ================================================================
//  AppState
// ================================================================
struct AppState {
    // ---- Renderer ----
    std::unique_ptr<VulkanRenderer> renderer;
    std::unique_ptr<GpuUploader>    uploader;
    MeshBuffer                      playerMesh;
    MeshBuffer                      opponentMesh;
    MeshBuffer                      roadMesh;
    VkPipelineLayout                pipelineLayout = VK_NULL_HANDLE;
    VkPipeline                      pipeline       = VK_NULL_HANDLE;

    // ---- Physics ----
    std::unique_ptr<JPH::PhysicsSystem> physicsSystem;
    PhysicsStepController               stepper;
    TransformCache                      transformCache;
    BPLayerIface bpIface;
    ObjVsBPFilt  objVsBP;
    ObjPairFilt  objPair;

    // ---- Vehicles ----
    std::unique_ptr<VehicleController> playerVehicle;
    std::unique_ptr<VehicleController> opponentVehicle;
    Entity playerEntity;
    Entity opponentEntity;
    JPH::BodyID roadBodyID;

    // ---- Input ----
    InputManager inputMgr;
    VehicleInput playerInput;

    // ---- AI ----
    AiFollowState opponentAI;

    // ---- Time ----
    // TimeManager lives here and is queried by the GameLoop's
    // TimeScaleProvider each frame.  It is updated in PostPhysicsCallback
    // (after all physics steps, before the render callback).
    TimeManager timeManager;

    // ---- Camera ----
    Camera      camera;
    ChaseCamera chaseCamera;

    // ---- Takedown ----
    TakedownSequence takedown;

    // ---- Flags ----
    bool takedownAvailable = true;

    // ---- Visual FX ----
    float engineVibPhase = 0.0f;
};

// ================================================================
//  TriggerTakedown
// ================================================================
static void TriggerTakedown(AppState& app) {
    if (app.takedown.IsActive() || !app.takedownAvailable) return;

    auto& bi = app.physicsSystem->GetBodyInterface();
    JPH::Vec3 playerPos = bi.GetPosition(app.playerEntity.bodyID);
    JPH::Vec3 targetPos = bi.GetPosition(app.opponentEntity.bodyID);
    JPH::Quat targetRot = bi.GetRotation(app.opponentEntity.bodyID);
    JPH::Vec3 hitDir = (targetPos - playerPos);
    float hitLen = hitDir.Length();
    if (hitLen > 0.001f) {
        hitDir = hitDir / hitLen;
    } else {
        hitDir = JPH::Vec3(0, 0, 1);
    }
    const JPH::Vec3 impulse = hitDir * 10000.0f + JPH::Vec3(0, 6000.0f, 0);
    bi.AddImpulse(app.opponentEntity.bodyID, impulse);

    JPH::Vec3 rollAxis = JPH::Vec3(0, 1, 0).Cross(hitDir).Normalized();
    JPH::Vec3 av = bi.GetAngularVelocity(app.opponentEntity.bodyID);
    bi.SetAngularVelocity(app.opponentEntity.bodyID,
                          av + rollAxis * 8.0f + JPH::Vec3(0.0f, 3.0f, 0.0f));

    SDL_Log("[Takedown] Triggered at (%.1f, %.1f, %.1f)",
            targetPos.GetX(), targetPos.GetY(), targetPos.GetZ());

    app.takedown.Trigger(targetPos, targetRot, app.chaseCamera, app.timeManager);
    app.takedownAvailable = false;
    app.opponentAI.behaviour = AiFollowState::Behaviour::Brake;
}

// ================================================================
//  Main
// ================================================================
int main(int, char**) {
    gLastFatalError.clear();

    JPH::Trace = JoltTraceImpl;
    JPH_IF_ENABLE_ASSERTS(JPH::AssertFailed = JoltAssertFailedImpl;)

    JPH::RegisterDefaultAllocator();
    JPH::Factory::sInstance = new JPH::Factory();
    JPH::RegisterTypes();

    AppState app;
    GameLoop loop("Arcade Racer — Takedown Edition", 1280, 720, SDL_WINDOW_VULKAN);

    const char* logToFile = std::getenv("ARCADE_LOG_TO_FILE");
    if (logToFile && logToFile[0] != '\0') {
        std::freopen("arcade_log.txt", "w", stdout);
        std::freopen("arcade_log.txt", "a", stderr);
        SDL_Log("[App] Logging redirected to arcade_log.txt");
    }

    // ============================================================
    //  TIME SCALE PROVIDER
    //
    //  The GameLoop calls this once at the start of every Tick.
    //  It reads app.timeManager.timeScale — the SMOOTHED current
    //  scale (not the target), so the transition is gradual.
    //
    //  The loop then computes:
    //    scaledDt = PHYSICS_TIMESTEP * timeScale
    //  and passes scaledDt to every physics callback this frame.
    //
    //  The render callback always receives real wall-clock values.
    // ============================================================
    loop.SetTimeScaleProvider([&]() -> float {
        return app.timeManager.timeScale;
    });

    // ============================================================
    //  INIT
    // ============================================================
    loop.SetInitCallback([&]() -> bool {
        SDL_Log("DEBUG: Init starting...");

        // ---- Renderer ----
        RendererConfig rCfg;
        rCfg.msaaSamples       = VK_SAMPLE_COUNT_4_BIT;
        rCfg.maxFramesInFlight = 2;
        rCfg.enableValidation  = false;
        app.renderer = std::make_unique<VulkanRenderer>(loop.GetWindow(), rCfg);
        if (!app.renderer->Init()) return FailInit("VulkanRenderer::Init failed");
        SDL_Log("DEBUG: VulkanRenderer OK");

        // ---- VMA ----
        app.uploader = std::make_unique<GpuUploader>();
        if (!app.uploader->Init(app.renderer->GetInstance(),
                                 app.renderer->GetPhysicalDevice(),
                                 app.renderer->GetDevice())) {
            return FailInit("GpuUploader::Init failed");
        }
        SDL_Log("DEBUG: GpuUploader OK");

        // ---- Placeholder meshes ----
        auto makeBox = [](float hx, float hy, float hz, std::array<float,4> c) {
            std::vector<Vertex> v = {
                // Front (z = -hz)
                {{-hx,-hy,-hz},{0,0,-1},{0,0},{c[0],c[1],c[2],c[3]}},
                {{ hx,-hy,-hz},{0,0,-1},{1,0},{c[0],c[1],c[2],c[3]}},
                {{ hx, hy,-hz},{0,0,-1},{1,1},{c[0],c[1],c[2],c[3]}},
                {{-hx, hy,-hz},{0,0,-1},{0,1},{c[0],c[1],c[2],c[3]}},
                // Back (z = +hz)
                {{ hx,-hy, hz},{0,0, 1},{0,0},{c[0],c[1],c[2],c[3]}},
                {{-hx,-hy, hz},{0,0, 1},{1,0},{c[0],c[1],c[2],c[3]}},
                {{-hx, hy, hz},{0,0, 1},{1,1},{c[0],c[1],c[2],c[3]}},
                {{ hx, hy, hz},{0,0, 1},{0,1},{c[0],c[1],c[2],c[3]}},
                // Top (y = +hy)
                {{-hx, hy,-hz},{0, 1,0},{0,0},{c[0],c[1],c[2],c[3]}},
                {{ hx, hy,-hz},{0, 1,0},{1,0},{c[0],c[1],c[2],c[3]}},
                {{ hx, hy, hz},{0, 1,0},{1,1},{c[0],c[1],c[2],c[3]}},
                {{-hx, hy, hz},{0, 1,0},{0,1},{c[0],c[1],c[2],c[3]}},
                // Bottom (y = -hy)
                {{-hx,-hy, hz},{0,-1,0},{0,0},{c[0],c[1],c[2],c[3]}},
                {{ hx,-hy, hz},{0,-1,0},{1,0},{c[0],c[1],c[2],c[3]}},
                {{ hx,-hy,-hz},{0,-1,0},{1,1},{c[0],c[1],c[2],c[3]}},
                {{-hx,-hy,-hz},{0,-1,0},{0,1},{c[0],c[1],c[2],c[3]}},
                // Right (x = +hx)
                {{ hx,-hy,-hz},{ 1,0,0},{0,0},{c[0],c[1],c[2],c[3]}},
                {{ hx,-hy, hz},{ 1,0,0},{1,0},{c[0],c[1],c[2],c[3]}},
                {{ hx, hy, hz},{ 1,0,0},{1,1},{c[0],c[1],c[2],c[3]}},
                {{ hx, hy,-hz},{ 1,0,0},{0,1},{c[0],c[1],c[2],c[3]}},
                // Left (x = -hx)
                {{-hx,-hy, hz},{-1,0,0},{0,0},{c[0],c[1],c[2],c[3]}},
                {{-hx,-hy,-hz},{-1,0,0},{1,0},{c[0],c[1],c[2],c[3]}},
                {{-hx, hy,-hz},{-1,0,0},{1,1},{c[0],c[1],c[2],c[3]}},
                {{-hx, hy, hz},{-1,0,0},{0,1},{c[0],c[1],c[2],c[3]}},
            };
            std::vector<uint32_t> idx;
            for (uint32_t face = 0; face < 6; ++face) {
                uint32_t b = face * 4;
                idx.insert(idx.end(), {b,b+1,b+2, b+2,b+3,b});
            }
            return std::make_pair(v, idx);
        };
        {
            auto [v,i] = makeBox(1.1f, 0.5f, 2.3f, {1.0f,0.55f,0.0f,1.0f});
            app.uploader->UploadMesh(app.playerMesh,
                app.renderer->GetDevice(), app.renderer->GetGraphicsQueue(),
                app.renderer->GetCommandPool(), v, i);
        }
        {
            auto [v,i] = makeBox(1.1f, 0.5f, 2.3f, {0.9f,0.1f,0.1f,1.0f});
            app.uploader->UploadMesh(app.opponentMesh,
                app.renderer->GetDevice(), app.renderer->GetGraphicsQueue(),
                app.renderer->GetCommandPool(), v, i);
        }
        {
            const float s = 100.0f;
            const std::array<float,4> roadCol = {0.25f, 0.25f, 0.27f, 1.0f};
            std::vector<Vertex> v = {
                {{-s, 0.0f, -s},{0,1,0},{0,0},{roadCol[0],roadCol[1],roadCol[2],roadCol[3]}},
                {{ s, 0.0f, -s},{0,1,0},{1,0},{roadCol[0],roadCol[1],roadCol[2],roadCol[3]}},
                {{ s, 0.0f,  s},{0,1,0},{1,1},{roadCol[0],roadCol[1],roadCol[2],roadCol[3]}},
                {{-s, 0.0f,  s},{0,1,0},{0,1},{roadCol[0],roadCol[1],roadCol[2],roadCol[3]}},
            };
            std::vector<uint32_t> i = {0,1,2, 2,3,0, 2,1,0, 0,3,2};
            app.uploader->UploadMesh(app.roadMesh,
                app.renderer->GetDevice(), app.renderer->GetGraphicsQueue(),
                app.renderer->GetCommandPool(), v, i);
        }

        SDL_Log("DEBUG: Meshes uploaded OK");

        // ---- Minimal debug graphics pipeline (push constants only) ----
        VkPushConstantRange pushRange{};
        pushRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT;
        pushRange.offset     = 0;
        pushRange.size       = sizeof(float) * 16 * 2; // model + viewProjection

        VkPipelineLayoutCreateInfo plInfo{};
        plInfo.sType                  = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plInfo.setLayoutCount         = 0;
        plInfo.pSetLayouts            = nullptr;
        plInfo.pushConstantRangeCount = 1;
        plInfo.pPushConstantRanges    = &pushRange;
        if (vkCreatePipelineLayout(app.renderer->GetDevice(), &plInfo, nullptr,
                                   &app.pipelineLayout) != VK_SUCCESS) {
            return FailInit("vkCreatePipelineLayout failed");
        }

        GraphicsPipelineDesc pso{};
        pso.shaderStages = {
            { "shaders/forward.vert.spv", VK_SHADER_STAGE_VERTEX_BIT },
            { "shaders/forward.frag.spv", VK_SHADER_STAGE_FRAGMENT_BIT }
        };
        pso.topology    = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        pso.polygonMode = VK_POLYGON_MODE_FILL;
        pso.cullMode    = VK_CULL_MODE_NONE;
        pso.depthTest   = true;
        pso.depthWrite  = true;
        pso.vertexBindings  = { GetVertexBindingDescription() };
        auto attrs = GetVertexAttributeDescriptions();
        pso.vertexAttributes = { attrs.begin(), attrs.end() };

        app.pipeline = app.renderer->GetOrCreatePipeline(pso, app.pipelineLayout);
        if (app.pipeline == VK_NULL_HANDLE) {
            return FailInit("GetOrCreatePipeline failed (shader path or PSO)");
        }
        SDL_Log("DEBUG: Pipeline + shaders OK");

        // ---- Camera ----
        // Vulkan reversed-Z + Y-flip handled inside Camera::SetPerspective.
        // Depth compare: VK_COMPARE_OP_GREATER  |  Depth clear: 0.0f
        app.camera.SetPerspective(60.0f, 1280.0f / 720.0f, 0.1f, 2000.0f);
        app.camera.SetLookAt(JPH::Vec3(0, 5.6f, -10), JPH::Vec3(0, 0.6f, 0));
        app.chaseCamera.Teleport(JPH::Vec3(0, 0.6f, 0), JPH::Quat::sIdentity());
        SDL_Log("DEBUG: Camera OK");

        // ---- Physics ----
        app.physicsSystem = std::make_unique<JPH::PhysicsSystem>();
        app.physicsSystem->Init(2048, 0, 2048, 2048,
                                 app.bpIface, app.objVsBP, app.objPair);
        app.physicsSystem->SetGravity(JPH::Vec3(0, -9.81f, 0));
        app.stepper.Init(*app.physicsSystem);
        SDL_Log("DEBUG: PhysicsSystem OK");

        // ---- Static road body (top surface at y=0) ----
        {
            JPH::BoxShapeSettings roadShape(JPH::Vec3(100.0f, 1.0f, 100.0f));
            auto roadRes = roadShape.Create();
            if (roadRes.HasError()) return FailInit("Road shape creation failed");
            JPH::BodyCreationSettings roadBcs(roadRes.Get(), JPH::RVec3(0, -1.0, 0),
                                              JPH::Quat::sIdentity(),
                                              JPH::EMotionType::Static, kObjNonMoving);
            app.roadBodyID = app.physicsSystem->GetBodyInterface()
                                 .CreateAndAddBody(roadBcs, JPH::EActivation::DontActivate);
            if (app.roadBodyID.IsInvalid()) return FailInit("Road body creation failed");
        }
        SDL_Log("DEBUG: Road body OK");

        // ---- Player vehicle (spawns at y=0.6, suspension settles to ~0.54) ----
        app.playerVehicle = std::make_unique<VehicleController>();
        if (!app.playerVehicle->Init(*app.physicsSystem,
                                 JPH::Vec3(0, 0.6f, 0), JPH::Quat::sIdentity())) {
            return FailInit("Player vehicle Init failed");
        }
        app.playerEntity = { app.playerVehicle->GetBodyID(),
                              app.playerVehicle.get(), 0.0f, true };
        app.transformCache.Track(app.playerEntity.bodyID);
        SDL_Log("DEBUG: Player vehicle OK (bodyID=%u)", app.playerEntity.bodyID.GetIndexAndSequenceNumber());

        // ---- Opponent vehicle (AI, 10 units ahead, same ride height) ----
        VehicleConfig opCfg;
        opCfg.driveLayout = DriveLayout::AllWheelDrive;
        app.opponentVehicle = std::make_unique<VehicleController>(opCfg);
        if (!app.opponentVehicle->Init(*app.physicsSystem,
                                   JPH::Vec3(0, 0.6f, 10), JPH::Quat::sIdentity())) {
            return FailInit("Opponent vehicle Init failed");
        }
        app.opponentEntity = { app.opponentVehicle->GetBodyID(),
                                app.opponentVehicle.get(), 0.0f, false };
        app.transformCache.Track(app.opponentEntity.bodyID);
        SDL_Log("DEBUG: Opponent vehicle OK (bodyID=%u)", app.opponentEntity.bodyID.GetIndexAndSequenceNumber());

        // ---- AI ----
        app.opponentAI.behaviour      = AiFollowState::Behaviour::Follow;
        app.opponentAI.targetSpeedKmh = 110.0f;
        SDL_Log("DEBUG: AI config OK");

        // ---- Input ----
        app.inputMgr.Init();
        SDL_Log("DEBUG: InputManager OK");
        app.inputMgr.OnReset([&]() {
            auto& bi = app.physicsSystem->GetBodyInterface();
            bi.SetPositionAndRotation(app.playerEntity.bodyID,
                JPH::Vec3(0, 0.6f, 0), JPH::Quat::sIdentity(), JPH::EActivation::Activate);
            bi.SetLinearAndAngularVelocity(app.playerEntity.bodyID,
                JPH::Vec3::sZero(), JPH::Vec3::sZero());
            app.transformCache.TeleportBody(app.playerEntity.bodyID,
                JPH::Vec3(0, 0.6f, 0), JPH::Quat::sIdentity());
            app.chaseCamera.Teleport(JPH::Vec3(0, 0.6f, 0), JPH::Quat::sIdentity());
            app.timeManager.SetNormal();
        });

        // ---- Takedown config ----
        app.takedown.duration       = 3.2f;
        app.takedown.slowMoScale    = 0.20f;
        app.takedown.shakeIntensity = 0.35f;
        app.takedown.shakeDuration  = 0.60f;
        app.takedown.OnExpired([&]() {
            SDL_Log("[Takedown] Complete — resuming normal play");
            app.opponentAI.behaviour  = AiFollowState::Behaviour::Follow;
            app.takedownAvailable     = true;
            app.chaseCamera.StartShake(0.06f, 0.20f);  // subtle bump on exit
        });

        SDL_Log("[App] All systems ready");
        return true;
    });

    // ============================================================
    //  EVENT CALLBACK
    // ============================================================
    loop.SetEventCallback([&](SDL_Event& event) -> bool {
        app.inputMgr.ProcessEvent(event);

        if (event.type == SDL_EVENT_KEY_DOWN) {
            switch (event.key.scancode) {
                case SDL_SCANCODE_T:
                    // Manual takedown trigger for testing
                    TriggerTakedown(app);
                    break;
                case SDL_SCANCODE_F1:
                    // Toggle physics pause for debugging
                    loop.SetPaused(!loop.IsPaused());
                    SDL_Log("[Debug] Physics %s", loop.IsPaused() ? "PAUSED" : "RESUMED");
                    break;
                default: break;
            }
        }

        if (event.type == SDL_EVENT_WINDOW_RESIZED) {
            int w, h;
            SDL_GetWindowSizeInPixels(loop.GetWindow(), &w, &h);
            app.camera.OnResize(static_cast<uint32_t>(w),
                                  static_cast<uint32_t>(h));
        }

        return true;
    });

    // ============================================================
    //  PHYSICS CALLBACK  (fires at 60 Hz; receives SCALED dt)
    //
    //  scaledDt = PHYSICS_TIMESTEP × timeManager.timeScale
    //
    //  This callback no longer calls timeManager.ScaledDt() itself —
    //  the GameLoop has already done the multiplication and handed us
    //  the correct integration step.  Pass it straight through to Jolt.
    // ============================================================
    loop.SetPhysicsCallback([&](double scaledDt) {
        float fDt = static_cast<float>(scaledDt);

        // 1. Latch previous transforms BEFORE integration
        app.transformCache.PreStep(app.physicsSystem->GetBodyInterface());

        // 2. Build player input from current device state
        app.playerInput = app.inputMgr.BuildVehicleInput();

        // 3. Run AI for the opponent
        {
            auto& bi = app.physicsSystem->GetBodyInterface();

            // Point AI toward the player
            app.opponentAI.waypoint =
                bi.GetPosition(app.playerEntity.bodyID);

            float opSpeed =
                bi.GetLinearVelocity(app.opponentEntity.bodyID).Length() * 3.6f;

            auto aiIn = app.opponentAI.Evaluate(
                bi.GetPosition(app.opponentEntity.bodyID),
                bi.GetRotation(app.opponentEntity.bodyID),
                opSpeed);

            VehicleInput opInput;
            opInput.throttle  = aiIn.throttle;
            opInput.brake     = aiIn.brake;
            opInput.steer     = aiIn.steer;
            opInput.handbrake = aiIn.handbrake;

            // Opponent integrates with the same scaled dt
            app.opponentVehicle->FixedUpdate(*app.physicsSystem, opInput, fDt);
        }

        // 4. Step Jolt + apply player vehicle forces
        //    PhysicsStepController::Step uses collisionSteps=2 internally.
        app.stepper.Step(*app.physicsSystem,
                          *app.playerVehicle,
                          app.playerInput,
                          app.transformCache,
                          fDt);

        // 5. Auto-takedown on proximity
        {
            auto& bi = app.physicsSystem->GetBodyInterface();
            JPH::Vec3 pPos = bi.GetPosition(app.playerEntity.bodyID);
            JPH::Vec3 oPos = bi.GetPosition(app.opponentEntity.bodyID);
            float pSpeedKmh = bi.GetLinearVelocity(app.playerEntity.bodyID).Length() * 3.6f;
            float oSpeedKmh = bi.GetLinearVelocity(app.opponentEntity.bodyID).Length() * 3.6f;
            if ((pPos - oPos).LengthSq() < 16.0f &&   // ~4m
                pSpeedKmh > 40.0f &&
                oSpeedKmh > 20.0f &&
                app.takedownAvailable &&
                !app.takedown.IsActive()) {
                TriggerTakedown(app);
            }
        }

        // 6. Cache per-entity speed for the render thread
        {
            auto& bi = app.physicsSystem->GetBodyInterface();
            app.playerEntity.speedKmh =
                bi.GetLinearVelocity(app.playerEntity.bodyID).Length() * 3.6f;
            app.opponentEntity.speedKmh =
                bi.GetLinearVelocity(app.opponentEntity.bodyID).Length() * 3.6f;
        }
    });

    // ============================================================
    //  POST-PHYSICS CALLBACK  (once per frame, after all steps)
    //
    //  realDt: wall-clock delta — this is the right place to update
    //  TimeManager because:
    //    • All physics steps for this frame have completed.
    //    • The render callback hasn't fired yet, so it will see the
    //      freshly blended timeScale when it reads stats.timeScale.
    //    • We're not inside a physics step, so changing timeScale
    //      here can't cause mid-step inconsistency.
    // ============================================================
    loop.SetPostPhysicsCallback([&](double realDt, int /*stepsRan*/) {
        // Smoothly blend timeManager.timeScale toward its target.
        // This is what the GameLoop's TimeScaleProvider reads on the
        // NEXT frame — giving us a one-frame-latency blend, which is
        // imperceptibly smooth at 60+ fps.
        app.timeManager.Update(static_cast<float>(realDt));

        // Advance the takedown sequence timer (always real time).
        app.takedown.Update(static_cast<float>(realDt),
                             app.chaseCamera,
                             app.timeManager);
    });

    // ============================================================
    //  RENDER CALLBACK  (variable rate; all times are real / unscaled)
    //
    //  stats.realFrameDelta  → camera, UI, VFX, audio
    //  stats.timeScale       → HUD display, debug overlay
    //  stats.scaledPhysicsDt → physics-world queries that need dt
    //  alpha                 → sub-frame interpolation (always real)
    // ============================================================
    loop.SetRenderCallback([&](double alpha, const FrameStats& stats) {
        float a      = static_cast<float>(alpha);
        float realDt = static_cast<float>(stats.realFrameDelta);

        // ---- Interpolated physics transforms ----
        PhysicsTransform playerXform =
            app.transformCache.GetInterpolated(app.playerEntity.bodyID, a);
        PhysicsTransform opponentXform =
            app.transformCache.GetInterpolated(app.opponentEntity.bodyID, a);

        // ---- Camera update (always real dt) ----
        //  Normal spring: always kept warm so the blend-out is live.
        app.chaseCamera.Update(playerXform.position, playerXform.rotation,
                                app.playerEntity.speedKmh, realDt);

        //  Cinematic spring: only meaningful during/after a takedown.
        if (app.takedown.IsActive() || app.chaseCamera.IsInTransition()) {
            app.chaseCamera.UpdateCinematic(opponentXform.position,
                                             opponentXform.rotation, realDt);
        }

        // ---- Push camera results ----
        app.camera.SetFovDegrees(app.chaseCamera.GetFov());
        app.camera.SetLookAt(app.chaseCamera.GetEye(),
                              app.chaseCamera.GetTarget());

        // ---- Vulkan frame ----
        if (!app.renderer->BeginFrame()) return;

        VkCommandBuffer cmd = app.renderer->GetCurrentCommandBuffer();
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app.pipeline);

        struct PushConstants {
            float model[16];
            float viewProjection[16];
        } pc{};
        std::memcpy(pc.viewProjection, app.camera.GetViewProj(), sizeof(pc.viewProjection));

        auto bindAndDraw = [&](const float* model, MeshBuffer& mesh) {
            std::memcpy(pc.model, model, sizeof(pc.model));
            vkCmdPushConstants(cmd,
                               app.pipelineLayout,
                               VK_SHADER_STAGE_VERTEX_BIT,
                               0,
                               sizeof(PushConstants),
                               &pc);
            if (mesh.IsValid()) {
                mesh.Bind(cmd);
                vkCmdDrawIndexed(cmd, mesh.IndexCount(), 1, 0, 0, 0);
            }
        };

        float roadModel[16] = {
            1,0,0,0,
            0,1,0,0,
            0,0,1,0,
            0,0,0,1
        };
        float playerModel[16];
        float opponentModel[16];
        playerXform.ToFloatMatrix(playerModel);
        opponentXform.ToFloatMatrix(opponentModel);

        // Visual-only engine vibration on the player car (does not affect physics)
        {
            app.engineVibPhase += realDt * 40.0f;
            float speedFrac = std::clamp(app.playerEntity.speedKmh / 200.0f, 0.0f, 1.0f);
            float vibAmp = 0.008f + 0.022f * speedFrac;
            playerModel[13] += std::sin(app.engineVibPhase) * vibAmp;
        }

        bindAndDraw(roadModel,     app.roadMesh);
        bindAndDraw(playerModel,   app.playerMesh);
        bindAndDraw(opponentModel, app.opponentMesh);

        app.renderer->EndFrame();

        // ---- Periodic diagnostic log ----
        if (stats.totalFrames % 180 == 0) {
            SDL_Log("[%llu] FPS=%.1f | scale=%.2f→%.2f | physicsDt=%.2fms | "
                    "mode=%s | steps=%d",
                    (unsigned long long)stats.totalFrames,
                    stats.fps,
                    stats.timeScale,
                    app.timeManager.targetScale,
                    stats.scaledPhysicsDt * 1000.0,
                    app.chaseCamera.GetMode() == CameraMode::Normal
                        ? "Normal" : "Takedown",
                    stats.physicsStepsThisFrame);
        }
    });

    // ============================================================
    //  SHUTDOWN
    // ============================================================
    loop.SetShutdownCallback([&]() {
        if (app.renderer) vkDeviceWaitIdle(app.renderer->GetDevice());

        app.playerMesh.Destroy(app.uploader->GetAllocator());
        app.opponentMesh.Destroy(app.uploader->GetAllocator());
        app.roadMesh.Destroy(app.uploader->GetAllocator());
        app.uploader->Destroy();

        if (app.playerVehicle   && app.physicsSystem)
            app.playerVehicle->Shutdown(*app.physicsSystem);
        if (app.opponentVehicle && app.physicsSystem)
            app.opponentVehicle->Shutdown(*app.physicsSystem);

        if (app.pipelineLayout != VK_NULL_HANDLE && app.renderer) {
            vkDestroyPipelineLayout(app.renderer->GetDevice(), app.pipelineLayout, nullptr);
            app.pipelineLayout = VK_NULL_HANDLE;
        }
        if (app.renderer) app.renderer->Shutdown();

        JPH::UnregisterTypes();
        delete JPH::Factory::sInstance;
        JPH::Factory::sInstance = nullptr;

        SDL_Log("[App] Clean shutdown");
    });

    const bool ran = loop.Run();
    if (!ran) {
        if (gLastFatalError.empty()) {
            gLastFatalError = "Engine startup failed. Check log output for details.";
        }
        ShowFatalMessageBox(gLastFatalError);
        return 1;
    }

    return 0;
}