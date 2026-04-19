#pragma once

// Jolt Physics headers
#include <Jolt/Jolt.h>
#include <Jolt/Core/Core.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Math/Vec3.h>
#include <Jolt/Math/Quat.h>

#include <array>
#include <cstdint>

JPH_SUPPRESS_WARNINGS

namespace ArcadeRacer {

// ============================================================
//  Wheel descriptor – tune per-axle or per-wheel
// ============================================================
struct WheelDesc {
    JPH::Vec3  localOffset;          // position relative to chassis CoM
    float      radius           = 0.35f;   // metres
    float      width            = 0.22f;   // metres
    float      mass             = 18.0f;   // kg (unsprung mass)

    // Suspension
    float      restLength       = 0.35f;   // natural spring length (metres)
    float      travelUp         = 0.10f;   // max compression above rest
    float      travelDown       = 0.22f;   // max extension below rest
    float      springStiffness  = 55000.f; // N/m  ← stiffer = floatier feel
    float      damperRelax      = 4500.f;  // N·s/m  rebound (extension)
    float      damperCompress   = 6000.f;  // N·s/m  bump (compression)

    // Friction
    float      frictionLateral  = 1.6f;   // μ sideways
    float      frictionLong     = 1.5f;   // μ forward/back

    // Steering
    bool       steerable        = false;   // front wheels get steering input
    float      maxSteerAngle    = 0.44f;   // radians (~25°)

    // Drive
    bool       driven           = false;   // connected to drivetrain
};

// ============================================================
//  Drivetrain type
// ============================================================
enum class DriveLayout { FrontWheelDrive, RearWheelDrive, AllWheelDrive };

// ============================================================
//  VehicleConfig – the "feel" knobs
//  Tuned for a Burnout-style heavy-but-snap response
// ============================================================
struct VehicleConfig {
    // Body
    float chassisMass       = 1450.0f;   // kg  (heavier than real life for grip feel)
    JPH::Vec3 chassisHalfExtents = { 1.1f, 0.5f, 2.3f };  // half-extents of box collider
    JPH::Vec3 centerOfMass  = { 0.0f, 0.25f, 0.0f };      // raised CoM for top-heavy arcade feel

    // Wheels: FL, FR, RL, RR
    std::array<WheelDesc, 4> wheels = {{
        // Front Left
        { .localOffset      = { -1.1f, -0.25f,  1.45f },
          .steerable        = true,
          .driven           = false },
        // Front Right
        { .localOffset      = {  1.1f, -0.25f,  1.45f },
          .steerable        = true,
          .driven           = false },
        // Rear Left
        { .localOffset      = { -1.1f, -0.25f, -1.45f },
          .driven           = true },
        // Rear Right
        { .localOffset      = {  1.1f, -0.25f, -1.45f },
          .driven           = true },
    }};

    DriveLayout driveLayout = DriveLayout::RearWheelDrive;

    // Engine
    float maxTorque         = 680.0f;   // N·m at wheels
    float maxRPM            = 7200.0f;
    float idleRPM           = 900.0f;
    float engineBrake       = 120.0f;   // N·m drag when throttle = 0

    // Gearbox (simple automatic)
    std::array<float,6> gearRatios = {{ 3.5f, 2.1f, 1.4f, 1.0f, 0.78f, 0.62f }};
    float finalDrive        = 3.73f;
    float gearShiftUpRPM    = 6200.0f;
    float gearShiftDownRPM  = 2500.0f;

    // Brakes
    float brakeTorqueFront  = 2800.0f;  // N·m per front wheel
    float brakeTorqueRear   = 2200.0f;  // N·m per rear wheel
    float handBrakeTorque   = 8000.0f;  // rear only

    // Stability (auto-counters oversteer to keep it controllable like Burnout)
    float stabilityHelperStrength = 0.35f; // 0 = raw, 1 = full assist
    float angularDampingYaw   = 0.8f;    // reduces spin-out while keeping drift entry

    // Aerodynamics
    float downforceCoeff    = 0.40f;    // multiplied by v² → downforce Newtons
    float dragCoeff         = 0.32f;
    float frontalArea       = 2.1f;     // m²
};

// ============================================================
//  Per-wheel runtime state (readable for VFX / audio)
// ============================================================
struct WheelState {
    JPH::Vec3  contactPoint;       // world-space ground contact
    JPH::Vec3  contactNormal;
    float      suspensionLength  = 0.0f;  // current spring length
    float      suspensionForce   = 0.0f;  // N applied this step
    float      slipAngle         = 0.0f;  // lateral slip (radians) – for tyre squeal
    float      slipRatio         = 0.0f;  // longitudinal slip – for burnout smoke
    float      angularVelocity   = 0.0f;  // rad/s
    bool       isGrounded        = false;
};

// ============================================================
//  Input snapshot fed each fixed physics tick
// ============================================================
struct VehicleInput {
    float throttle   = 0.0f;   // [0, 1]
    float brake      = 0.0f;   // [0, 1]
    float steer      = 0.0f;   // [-1 left, +1 right]
    bool  handbrake  = false;
    bool  nitro      = false;   // future boost system hook
};

// ============================================================
//  VehicleController
//
//  Integrates with Jolt Physics.  Call Init() once, then
//  FixedUpdate() every 60 Hz physics tick.
// ============================================================
class VehicleController {
public:
    explicit VehicleController(const VehicleConfig& config = {});
    ~VehicleController();

    // ---- Lifecycle ----
    // Call after PhysicsSystem is created.
    bool Init(JPH::PhysicsSystem& physicsSystem,
              const JPH::Vec3&    spawnPosition,
              const JPH::Quat&    spawnRotation = JPH::Quat::sIdentity());

    void Shutdown(JPH::PhysicsSystem& physicsSystem);

    // ---- Per-tick update (call at 60 Hz fixed step) ----
    void FixedUpdate(JPH::PhysicsSystem& physicsSystem,
                     const VehicleInput& input,
                     float               dt = 1.0f / 60.0f);

    // ---- State accessors ----
    JPH::Vec3   GetPosition()         const;
    JPH::Quat   GetRotation()         const;
    JPH::Vec3   GetLinearVelocity()   const;
    JPH::Vec3   GetAngularVelocity()  const;
    float       GetSpeedKmh()         const;
    int         GetCurrentGear()      const { return m_currentGear; }
    float       GetEngineRPM()        const { return m_engineRPM; }
    const WheelState& GetWheelState(int wheel) const { return m_wheelStates[wheel]; }
    JPH::BodyID GetBodyID()           const { return m_bodyID; }

    // Reset position (after respawn / race restart)
    void Teleport(const JPH::Vec3& position, const JPH::Quat& rotation);

private:
    // ---- Suspension raycasts ----
    void SimulateSuspension(JPH::PhysicsSystem& physicsSystem,
                            JPH::BodyInterface& bodyInterface,
                            float dt);

    // ---- Tyre forces ----
    JPH::Vec3 CalculateTyreForce(int wheelIndex,
                                  const JPH::Vec3& localVelocity,
                                  float suspensionForce,
                                  const VehicleInput& input,
                                  float dt);

    // ---- Drivetrain ----
    void UpdateDrivetrain(const VehicleInput& input, float dt);
    void UpdateGearbox(float dt);
    float GetCurrentGearRatio() const;
    float GetDriveTorque(float throttle) const;

    // ---- Stability helpers ----
    void ApplyStabilityAssist(JPH::BodyInterface& bodyInterface,
                               const VehicleInput& input, float dt);
    void ApplyAerodynamics (JPH::BodyInterface& bodyInterface, float dt);
    void ApplyAntiRollBar   (JPH::BodyInterface& bodyInterface, int wheelL, int wheelR,
                              float stiffness, float dt);

    // ---- Config ----
    VehicleConfig              m_config;

    // ---- Jolt state ----
    JPH::BodyID                m_bodyID;

    // ---- Wheel runtime ----
    std::array<WheelState, 4>  m_wheelStates;
    std::array<float, 4>       m_wheelAngularVelocity = {};
    std::array<float, 4>       m_prevSuspLength       = {};

    // ---- Drivetrain ----
    float  m_engineRPM      = 900.0f;
    int    m_currentGear    = 1;           // 1-based
    float  m_clutchSlip     = 0.0f;
    float  m_wheelRPM       = 0.0f;       // representative driven-wheel RPM

    // ---- Per-frame accumulator ----
    float  m_steerAngle     = 0.0f;       // smoothed current steer angle (rad)
};

} // namespace ArcadeRacer
