#include "core/GameLoop.h"

#include <SDL3/SDL.h>
#include <algorithm>
#include <cmath>

namespace ArcadeRacer {

// ============================================================
//  Constructor / Destructor
// ============================================================
GameLoop::GameLoop(const std::string& windowTitle, int width, int height,
                   SDL_WindowFlags extraFlags)
    : m_title(windowTitle), m_width(width), m_height(height),
      m_extraFlags(extraFlags)
{}

GameLoop::~GameLoop() {
    ShutdownSDL();
}

// ============================================================
//  QueryTimeScale
//
//  Invoked once at the start of every Tick so every physics step
//  within the same rendered frame shares the same scale.  This
//  prevents mid-frame scale changes causing inconsistent forces.
// ============================================================
float GameLoop::QueryTimeScale() const {
    if (!m_timeScaleCb) return 1.0f;
    float s = m_timeScaleCb();
    return std::clamp(s, kMinTimeScale, kMaxTimeScale);
}

// ============================================================
//  Run – public entry point; blocks until quit
// ============================================================
bool GameLoop::Run() {
    if (!InitSDL()) return false;

    if (m_initCb && !m_initCb()) {
        SDL_Log("[GameLoop] Init callback returned false – aborting");
        ShutdownSDL();
        return false;
    }

    // Seed the high-res clock so the very first frame gets dt ≈ 0
    m_perfFreq      = SDL_GetPerformanceFrequency();
    m_lastPerfCount = SDL_GetPerformanceCounter();
    m_running       = true;

    while (m_running) {
        // ---- Wall-clock delta ----------------------------------------
        uint64_t now   = SDL_GetPerformanceCounter();
        uint64_t ticks = now - m_lastPerfCount;
        m_lastPerfCount = now;

        double wallDt = static_cast<double>(ticks)
                      / static_cast<double>(m_perfFreq);

        // Spiral-of-death guard: if the process stalls (debugger, OS
        // scheduler, swap) cap the delta so physics doesn't explode.
        wallDt = std::min(wallDt, MAX_ACCUMULATED_DT);

        // ---- SDL events ----------------------------------------------
        ProcessEvents();

        // ---- Physics + render ----------------------------------------
        if (!m_paused) {
            Tick(wallDt);
        } else {
            // While paused: still fire the render callback so the UI
            // stays responsive (e.g. a "Loading…" spinner), but skip
            // physics accumulation entirely.
            //
            // Stats are kept consistent: frameDelta is real, but physics
            // fields are zeroed so callers don't see stale step counts.
            m_stats.realFrameDelta      = wallDt;
            m_stats.frameDeltaSeconds   = wallDt;   // compat alias
            m_stats.physicsStepsThisFrame = 0;
            m_stats.scaledPhysicsDt     = 0.0;

            // FPS still ticks so the overlay is readable when paused.
            if (wallDt > 1e-9) {
                double inst = 1.0 / wallDt;
                m_smoothedFps += kFpsSmoothAlpha * (inst - m_smoothedFps);
                m_stats.fps = m_smoothedFps;
            }

            double alpha = std::clamp(m_accumulator / PHYSICS_TIMESTEP, 0.0, 1.0);
            m_stats.renderAlpha = alpha;

            if (m_renderCb) m_renderCb(alpha, m_stats);
            ++m_stats.totalFrames;
        }
    }

    if (m_shutdownCb) m_shutdownCb();
    ShutdownSDL();
    return true;
}

// ============================================================
//  Tick – one frame: drain the accumulator, then render
//
//  The central invariant this function maintains:
//
//    ACCUMULATOR advances at wall-clock speed.
//    PHYSICS DT passed to the callback is scaled.
//    RENDER DT and ALPHA are always derived from real time.
//
//  This means:
//    • Physics fires at the same FREQUENCY regardless of scale.
//    • Physics integrates a SMALLER step per tick in slow-mo.
//    • The camera, UI, and render alpha are fully immune to scale.
// ============================================================
void GameLoop::Tick(double wallDt) {
    // ---- Publish real frame delta to stats -----------------------
    //  This is what cameras, VFX, and UI should use.  It is never
    //  touched by the time scale.
    m_stats.realFrameDelta    = wallDt;
    m_stats.frameDeltaSeconds = wallDt;   // backward-compat alias

    // ---- FPS (real frames per second, unscaled) ------------------
    if (wallDt > 1e-9) {
        double instantFps = 1.0 / wallDt;
        if (m_stats.totalFrames == 0)
            m_smoothedFps = instantFps;
        else
            m_smoothedFps += kFpsSmoothAlpha * (instantFps - m_smoothedFps);
        m_stats.fps = m_smoothedFps;
    }

    // ---- Sample time scale once for this frame -------------------
    //  We sample here, not inside the step loop, so that all physics
    //  steps within one rendered frame receive the same scale.
    //  (If TimeManager::Update() changes the scale mid-frame that will
    //  take effect on the NEXT frame — which is correct.)
    float timeScale          = QueryTimeScale();
    m_stats.timeScale        = timeScale;

    // The scaled dt each physics step will integrate over:
    //   1/60 s × 0.2 = 1/300 s   → slow-mo
    //   1/60 s × 1.0 = 1/60  s   → normal
    double scaledPhysicsDt   = PHYSICS_TIMESTEP * static_cast<double>(timeScale);
    m_stats.scaledPhysicsDt  = scaledPhysicsDt;

    // ---- Fixed-step physics accumulation -------------------------
    //
    //  The accumulator drains at the real (wall-clock) rate.
    //  This keeps the physics CALLBACK FREQUENCY constant at 60 Hz
    //  while only the integration STEP SIZE shrinks during slow-mo.
    //
    //  Example at 0.2× scale, 60 fps:
    //    wallDt     ≈ 16.7 ms  → accumulator fills normally
    //    steps      = 1        → physics fires once (still 60 Hz)
    //    scaledDt   ≈  3.3 ms  → Jolt integrates 5× less per tick
    //
    //  This is subtly but importantly different from slowing the
    //  accumulation rate: slowing accumulation would halve the
    //  physics FREQUENCY, causing the spring-arm camera to stutter.
    m_accumulator += wallDt;

    int steps = 0;
    while (m_accumulator >= PHYSICS_TIMESTEP && steps < MAX_PHYSICS_STEPS) {
        if (m_physicsCb) {
            // Pass the SCALED dt.  The callback (and therefore Jolt +
            // VehicleController) integrates at slow-motion speed.
            m_physicsCb(scaledPhysicsDt);
        }
        // Drain the REAL (unscaled) timestep from the accumulator.
        // This is the key: physics fires at real-time rate, but
        // integrates a smaller slice each fire.
        m_accumulator -= PHYSICS_TIMESTEP;
        ++steps;
        ++m_stats.totalPhysicsTicks;
    }

    m_stats.physicsStepsThisFrame = steps;
    m_stats.physicsAccumulator    = m_accumulator;

    // ---- Post-physics callback (once per frame) ------------------
    //  Fires after all physics steps for this frame have completed.
    //  This is the correct place to call TimeManager::Update(realDt)
    //  so the time-scale blend is current when the render callback
    //  reads it, without being called inside a physics step.
    if (m_postPhysicsCb) {
        m_postPhysicsCb(wallDt, steps);
    }

    // ---- Render alpha --------------------------------------------
    //
    //  alpha represents how far between the PREVIOUS physics state
    //  and the CURRENT physics state this rendered frame sits.
    //
    //  Crucially this is computed from the REAL accumulator, NOT
    //  from scaled time.  If we used scaled time, slow-mo would
    //  compress the alpha range and make interpolation visibly wrong.
    //
    //    alpha = 0.0 → render the previous physics snapshot exactly
    //    alpha = 1.0 → render the current physics snapshot exactly
    //    alpha = 0.5 → halfway between (the common case at 60 Hz / 60 Hz)
    double alpha         = m_accumulator / PHYSICS_TIMESTEP;
    alpha                = std::clamp(alpha, 0.0, 1.0);
    m_stats.renderAlpha  = alpha;

    // ---- Render --------------------------------------------------
    if (m_renderCb) {
        m_renderCb(alpha, m_stats);
    }

    ++m_stats.totalFrames;
}

// ============================================================
//  ProcessEvents
// ============================================================
void GameLoop::ProcessEvents() {
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
        // Application-level handler first — let it consume the event.
        if (m_eventCb) {
            if (!m_eventCb(event)) {
                m_running = false;
                return;
            }
        }

        // Built-in quit handling (can still be overridden by returning
        // false from the event callback above).
        switch (event.type) {
            case SDL_EVENT_QUIT:
                m_running = false;
                break;
            case SDL_EVENT_KEY_DOWN:
                if (event.key.scancode == SDL_SCANCODE_ESCAPE)
                    m_running = false;
                break;
            case SDL_EVENT_WINDOW_RESIZED:
                // Surface/swapchain recreation is the renderer's job;
                // we just make sure the stats reflect the new size for
                // any callback that cares (e.g. aspect ratio recalc).
                // Callers can query SDL_GetWindowSizeInPixels directly.
                break;
            default:
                break;
        }
    }
}

// ============================================================
//  SDL lifecycle
// ============================================================
bool GameLoop::InitSDL() {
    if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMEPAD)) {
        SDL_Log("[GameLoop] SDL_Init failed: %s", SDL_GetError());
        return false;
    }

    m_window = SDL_CreateWindow(m_title.c_str(), m_width, m_height, m_extraFlags);
    if (!m_window) {
        SDL_Log("[GameLoop] SDL_CreateWindow failed: %s", SDL_GetError());
        SDL_Quit();
        return false;
    }

    SDL_Log("[GameLoop] Window created (%dx%d)", m_width, m_height);
    return true;
}

void GameLoop::ShutdownSDL() {
    if (m_window) {
        SDL_DestroyWindow(m_window);
        m_window = nullptr;
    }
    SDL_Quit();
}

} // namespace ArcadeRacer