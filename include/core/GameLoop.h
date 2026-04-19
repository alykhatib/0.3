#pragma once

#include <SDL3/SDL.h>
#include <functional>
#include <cstdint>
#include <string>

namespace ArcadeRacer {

// ---------------------------------------------------------------------------
//  Timing constants
// ---------------------------------------------------------------------------
constexpr double PHYSICS_TIMESTEP   = 1.0 / 60.0;  // 60 Hz fixed step
constexpr double MAX_ACCUMULATED_DT = 0.25;          // spiral-of-death guard
constexpr int    MAX_PHYSICS_STEPS  = 15;            // hard cap per frame

// ---------------------------------------------------------------------------
//  FrameStats
//
//  Published to the render callback each frame.  All time values marked
//  "real" are wall-clock and are NEVER scaled by the time-scale.  Values
//  marked "scaled" reflect the physics integration rate.
//
//  Rule of thumb:
//    • Camera, UI, VFX, audio  → use realFrameDelta / realFps
//    • Physics debug display   → use scaledPhysicsDt / timeScale
// ---------------------------------------------------------------------------
struct FrameStats {
    // ---- Wall-clock (always unscaled) ----
    double   realFrameDelta      = 0.0;   // wall-clock seconds this frame
    double   fps                 = 0.0;   // smoothed render FPS (real frames/s)

    // ---- Physics accumulator ----
    double   physicsAccumulator  = 0.0;   // real seconds still pending simulation
    int      physicsStepsThisFrame = 0;   // how many fixed steps ran this frame

    // ---- Time scaling ----
    float    timeScale           = 1.0f;  // scale applied to physics this frame
    double   scaledPhysicsDt    = 0.0;   // PHYSICS_TIMESTEP * timeScale (what
                                          // the physics callback actually received)

    // ---- Interpolation ----
    double   renderAlpha         = 0.0;   // sub-frame lerp factor [0, 1]
                                          // always derived from the REAL accumulator

    // ---- Cumulative counters ----
    uint64_t totalPhysicsTicks   = 0;
    uint64_t totalFrames         = 0;

    // ---- Backward-compat alias ----
    // frameDeltaSeconds was the original name; keep it so existing code
    // that reads stats.frameDeltaSeconds still compiles without changes.
    double   frameDeltaSeconds   = 0.0;   // mirrors realFrameDelta
};

// ---------------------------------------------------------------------------
//  GameLoop
//
//  Fixed-timestep physics, variable-rate rendering, with optional
//  per-frame time scaling for slow-motion effects.
//
//  === Time-scale integration ===
//
//  The loop's accumulator always advances at wall-clock speed so the
//  FREQUENCY of physics callbacks never changes (still 60 Hz).  What
//  changes is the dt value passed INTO the callback:
//
//    scaledDt = PHYSICS_TIMESTEP * timeScale
//
//  At timeScale=1.0  → physics callback receives 1/60 s  (normal)
//  At timeScale=0.2  → physics callback receives 1/300 s (slow-mo)
//
//  The render callback always receives real wall-clock values so cameras,
//  UI transitions, and VFX are completely immune to time scaling.
//
//  renderAlpha is computed from the REAL (unscaled) accumulator so
//  sub-frame interpolation of physics state is always correct.
//
//  === Callback firing order per frame ===
//
//    1. ProcessEvents          ← SDL event queue
//    2. [N times] PhysicsCallback(scaledDt)   ← scaled; drain accumulator
//    3. PostPhysicsCallback(realDt, steps)     ← real dt; once per frame
//    4. RenderCallback(alpha, stats)           ← real dt embedded in stats
//
//  === Usage ===
//
//    GameLoop loop("My Racer", 1280, 720, SDL_WINDOW_VULKAN);
//
//    // Provide the current time scale; queried once at the start of
//    // every Tick so all physics steps in one frame share the same scale.
//    loop.SetTimeScaleProvider([&]() -> float {
//        return app.timeManager.timeScale;
//    });
//
//    loop.SetPhysicsCallback([&](double scaledDt) {
//        // scaledDt is already multiplied by timeScale — pass directly to Jolt
//        stepper.Step(physicsSystem, vehicle, input, cache,
//                     static_cast<float>(scaledDt));
//    });
//
//    loop.SetPostPhysicsCallback([&](double realDt, int steps) {
//        // Runs ONCE per frame after all physics steps.
//        // Ideal place to advance TimeManager so the blend is current
//        // before the render callback reads it.
//        app.timeManager.Update(static_cast<float>(realDt));
//        (void)steps;
//    });
//
//    loop.SetRenderCallback([&](double alpha, const FrameStats& s) {
//        // s.realFrameDelta  → use for camera / UI / VFX
//        // s.timeScale       → display in HUD if desired
//        // s.scaledPhysicsDt → pass to physics-world queries that need dt
//    });
// ---------------------------------------------------------------------------
class GameLoop {
public:
    // ---- Callback signatures ----

    // Receives the SCALED fixed-step dt.  Pass directly to physics.
    using PhysicsCallback     = std::function<void(double scaledDt)>;

    // Fires once per frame after all physics steps.
    // realDt      = wall-clock delta for this frame
    // stepsRan    = how many physics steps executed (0 if paused / spiral guard)
    using PostPhysicsCallback = std::function<void(double realDt, int stepsRan)>;

    // Receives the sub-frame interpolation factor and the full FrameStats.
    using RenderCallback      = std::function<void(double alpha, const FrameStats& stats)>;

    // Returns false to request quit.
    using EventCallback       = std::function<bool(SDL_Event& event)>;

    // Fires before the main loop starts; return false to abort.
    using InitCallback        = std::function<bool()>;

    // Fires after the main loop exits, before SDL is torn down.
    using ShutdownCallback    = std::function<void()>;

    // Queried once per Tick to get the current time scale [0.0, 1.0+].
    // Return 1.0 for normal speed, 0.2 for Burnout-style slow-mo, etc.
    // The result is clamped to [kMinTimeScale, kMaxTimeScale] internally.
    using TimeScaleProvider   = std::function<float()>;

    // Hard limits on time scale to keep physics stable.
    static constexpr float kMinTimeScale = 0.05f;
    static constexpr float kMaxTimeScale = 4.0f;

    // ---- Constructor / Destructor ----
    GameLoop(const std::string& windowTitle, int width, int height,
             SDL_WindowFlags extraFlags = 0);
    ~GameLoop();

    // ---- Callback registration ----
    void SetInitCallback        (InitCallback         cb) { m_initCb        = std::move(cb); }
    void SetPhysicsCallback     (PhysicsCallback      cb) { m_physicsCb     = std::move(cb); }
    void SetPostPhysicsCallback (PostPhysicsCallback  cb) { m_postPhysicsCb = std::move(cb); }
    void SetRenderCallback      (RenderCallback       cb) { m_renderCb      = std::move(cb); }
    void SetEventCallback       (EventCallback        cb) { m_eventCb       = std::move(cb); }
    void SetShutdownCallback    (ShutdownCallback     cb) { m_shutdownCb    = std::move(cb); }

    // Connect the time scale provider.  If not set, time scale defaults to 1.0.
    void SetTimeScaleProvider   (TimeScaleProvider    cb) { m_timeScaleCb   = std::move(cb); }

    // Convenience overload: set a constant scale directly (useful for testing).
    void SetTimeScale(float scale) {
        m_timeScaleCb = [scale]() -> float { return scale; };
    }

    // ---- Loop control ----
    bool Run();                          // blocks; returns false on init failure
    void RequestQuit()  { m_running = false; }

    // ---- Accessors ----
    SDL_Window*        GetWindow() const { return m_window; }
    const FrameStats&  GetStats()  const { return m_stats; }

    // Pause / resume physics accumulation (e.g. during asset loading).
    // The render callback and event polling continue to fire while paused.
    void SetPaused(bool paused) { m_paused = paused; }
    bool IsPaused()        const { return m_paused; }

private:
    bool InitSDL();
    void ShutdownSDL();
    void ProcessEvents();

    // Core per-frame logic.
    // wallDt: real wall-clock delta, already clamped to MAX_ACCUMULATED_DT.
    void Tick(double wallDt);

    // Returns the current time scale from the provider, clamped to safe range.
    float QueryTimeScale() const;

    // ---- Window / SDL ----
    std::string     m_title;
    int             m_width, m_height;
    SDL_WindowFlags m_extraFlags;
    SDL_Window*     m_window  = nullptr;

    // ---- Loop state ----
    bool            m_running = false;
    bool            m_paused  = false;

    // ---- High-resolution timing ----
    uint64_t        m_perfFreq      = 0;
    uint64_t        m_lastPerfCount = 0;

    // ---- Fixed-step accumulator (always advances at wall-clock speed) ----
    double          m_accumulator   = 0.0;

    // ---- FPS smoothing (exponential moving average) ----
    double          m_smoothedFps   = 0.0;
    static constexpr double kFpsSmoothAlpha = 0.05;

    // ---- Published stats ----
    FrameStats      m_stats;

    // ---- Callbacks ----
    InitCallback        m_initCb;
    PhysicsCallback     m_physicsCb;
    PostPhysicsCallback m_postPhysicsCb;
    RenderCallback      m_renderCb;
    EventCallback       m_eventCb;
    ShutdownCallback    m_shutdownCb;
    TimeScaleProvider   m_timeScaleCb;
};

} // namespace ArcadeRacer