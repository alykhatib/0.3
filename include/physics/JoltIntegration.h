#pragma once
// ============================================================
//  JoltIntegrationNotes.h
//
//  This file documents the correct patterns for applying
//  VehicleController forces back into Jolt's BodyInterface
//  during the fixed physics step, and explains sub-stepping.
//
//  It also contains the concrete PhysicsStepController class
//  that wires everything together correctly.
// ============================================================

#include <Jolt/Jolt.h>
#include <Jolt/Core/Core.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemThreadPool.h>

#include <memory>
#include <thread>
#include <algorithm>

#include "physics/VehicleController.h"
#include "physics/PhysicsInterpolation.h"

namespace ArcadeRacer {

// ============================================================
//  SUB-STEPPING — why and how
// ============================================================
//
//  Problem: raycast suspension applies large impulsive forces
//  at ~60 Hz.  At high speed the car travels many metres per
//  step, making the raycast "jump over" ground features and
//  causing the suspension spring to oscillate or explode.
//
//  Jolt's solution: pass collisionSteps > 1 to Update().
//  Each collision step runs at dt/N, so forces integrate over
//  a shorter interval → stable at higher speeds.
//
//  Rule of thumb for arcade racing:
//    Speed (km/h) | Recommended collisionSteps
//    -------------|----------------------------
//    0 – 120      | 1   (default, fine for most races)
//    120 – 250    | 2   (recommended for our config)
//    250+         | 3   (nitro / top-speed runs)
//
//  In practice: keep collisionSteps = 2 always.
//  The cost is roughly linear: 2× collision detection per frame.
//  At 60 Hz physics this is still well within budget on modern GPUs.
//
//  NOTE: our VehicleController::FixedUpdate() is called ONCE
//  per game loop tick (after the full PhysicsSystem::Update),
//  NOT once per sub-step. The sub-stepping is purely internal
//  to Jolt's collision pipeline. Our raycasts fire at 60 Hz.

// ============================================================
//  FORCE vs IMPULSE — which to use where
// ============================================================
//
//  Jolt provides:
//    AddForce(bodyID, force, point)       → integrated over dt
//    AddImpulse(bodyID, impulse, point)   → instantaneous Δv
//    AddTorque(bodyID, torque)            → angular, integrated
//
//  Suspension spring/damper  → AddForce()
//    These are continuous forces; they should scale with dt.
//    Jolt integrates them internally: Δv = F * dt / mass
//
//  Tyre friction lateral/long → AddForce()
//    Also continuous; correct physics.
//
//  Discrete events (crash impact) → AddImpulse()
//
//  IMPORTANT: Never use AddImpulse() for suspension or tyres.
//  Impulses bypass the sub-step integration, causing jitter.

// ============================================================
//  FORCE CLAMPING for stability at high speed
// ============================================================
//
//  Even with collisionSteps = 2, very large forces can cause
//  instability.  Clamp per-step forces to a safe multiple of
//  vehicle weight:
//
//    const float kMaxForceFactor = 8.0f;  // 8× weight per wheel
//    float maxForce = chassisMass * 9.81f * kMaxForceFactor / 4.0f;
//    suspForce = std::min(suspForce, maxForce);
//
//  This is already embedded in VehicleController::SimulateSuspension
//  via the std::max(0.0f, ...) guard.  Add the upper clamp there.

// ============================================================
//  PhysicsStepController
//
//  Drop-in orchestrator for the full fixed-step pipeline.
//  Owns the Jolt allocator and job system so they stay in scope.
// ============================================================
class PhysicsStepController {
public:
    // Call once at engine startup
    bool Init(JPH::PhysicsSystem& physicsSystem) {
        // 32 MB temp arena – cleared each step automatically
        m_tempAllocator = std::make_unique<JPH::TempAllocatorImpl>(32 * 1024 * 1024);

        // Job system with N-1 worker threads (leave one for the main thread)
        int workers = std::max(1, static_cast<int>(
            std::thread::hardware_concurrency()) - 1);
        m_jobSystem = std::make_unique<JPH::JobSystemThreadPool>(
            JPH::cMaxPhysicsJobs,
            JPH::cMaxPhysicsBarriers,
            workers);

        (void)physicsSystem;
        return true;
    }

    // ============================================================
    //  Step – call this EXACTLY ONCE per 60 Hz game-loop tick.
    //
    //  Correct ordering (ORDER MATTERS):
    //    1. Latch previous transforms for interpolation.
    //    2. Run Jolt internal integration (sub-stepped).
    //    3. Apply vehicle forces AFTER Jolt moves bodies so
    //       forces react to the freshly-updated velocity.
    //    4. (optional) Debug draw.
    // ============================================================
    void Step(JPH::PhysicsSystem& physicsSystem,
              VehicleController&  vehicle,
              const VehicleInput& input,
              TransformCache&     transformCache,
              float               dt = 1.0f / 60.0f)
    {
        JPH::BodyInterface& bi = physicsSystem.GetBodyInterface();

        // ---------------------------------------------------------
        // 1. Latch transforms BEFORE integration.
        //    "previous" = where the body was at the last tick.
        //    This is what the renderer will lerp FROM.
        // ---------------------------------------------------------
        transformCache.PreStep(bi);

        // ---------------------------------------------------------
        // 2. Jolt integration pass.
        //    collisionSteps = 2: runs collision detection twice
        //    per game tick at dt/2 each.  Keeps suspension stable
        //    up to ~250 km/h without additional force clamping.
        // ---------------------------------------------------------
        constexpr int kCollisionSteps = 2;
        physicsSystem.Update(dt, kCollisionSteps,
                              m_tempAllocator.get(),
                              m_jobSystem.get());

        // ---------------------------------------------------------
        // 3. Vehicle forces.
        //    After Jolt Update(), body velocities are up-to-date.
        //    Our raycasts and tyre force calculations read those
        //    velocities, so this order is correct.
        //
        //    VehicleController::FixedUpdate() calls:
        //      bi.AddForce(bodyID, suspensionForceWorld, contactPoint)
        //      bi.AddForce(bodyID, tyreForceWorld, contactPoint)
        //      bi.AddTorque(bodyID, stabilityTorque)
        //    These are queued and applied in the NEXT Jolt Update().
        //    That one-step lag is physically correct for a
        //    semi-implicit integrator (Jolt's default).
        // ---------------------------------------------------------
        vehicle.FixedUpdate(physicsSystem, input, dt);

        // ---------------------------------------------------------
        // 4. Limit angular velocity to prevent flip-stacking.
        //    Jolt's angular damping helps, but at extreme impacts
        //    the body can tumble permanently.  Clamp pitch/roll.
        // ---------------------------------------------------------
        constexpr float kMaxAngularSpeed = 12.0f; // rad/s (~2 full rotations/s)
        JPH::Vec3 av = bi.GetAngularVelocity(vehicle.GetBodyID());
        float avLen  = av.Length();
        if (avLen > kMaxAngularSpeed) {
            bi.SetAngularVelocity(vehicle.GetBodyID(),
                                   av * (kMaxAngularSpeed / avLen));
        }
    }

    JPH::TempAllocatorImpl* GetTempAllocator() const { return m_tempAllocator.get(); }
    JPH::JobSystemThreadPool* GetJobSystem()   const { return m_jobSystem.get(); }

private:
    std::unique_ptr<JPH::TempAllocatorImpl>    m_tempAllocator;
    std::unique_ptr<JPH::JobSystemThreadPool>  m_jobSystem;
};

} // namespace ArcadeRacer
