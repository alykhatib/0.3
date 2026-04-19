#pragma once
#include <Jolt/Jolt.h>
#include <Jolt/Core/Core.h>
#include <Jolt/Math/Vec3.h>
#include <Jolt/Math/Quat.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <random>

namespace ArcadeRacer {

// ============================================================
//  Mat4  – column-major 4×4 float matrix (unchanged)
// ============================================================
struct Mat4 {
    float m[16] = { 1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1 };

    float& At(int row, int col)       { return m[col * 4 + row]; }
    float  At(int row, int col) const { return m[col * 4 + row]; }

    static Mat4 Identity() { return {}; }

    static Mat4 Mul(const Mat4& a, const Mat4& b) {
        Mat4 out{};
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c) {
                float v = 0.0f;
                for (int k = 0; k < 4; ++k) v += a.At(r, k) * b.At(k, c);
                out.At(r, c) = v;
            }
        return out;
    }
};

// ============================================================
//  Camera  – unchanged public API; Vulkan reversed-Z + Y-flip
// ============================================================
class Camera {
public:
    Camera() = default;

    void SetPerspective(float fovYDegrees, float aspectRatio,
                        float nearPlane, float farPlane);
    void SetLookAt(const JPH::Vec3& eye,
                   const JPH::Vec3& target,
                   const JPH::Vec3& up = JPH::Vec3(0, 1, 0));
    void OnResize(uint32_t width, uint32_t height);

    void  SetFovDegrees(float fovDeg);
    float GetFovDegrees() const { return m_fovDeg; }

    const float* GetView()       const { return m_view.m;     }
    const float* GetProjection() const { return m_proj.m;     }
    const float* GetViewProj()   const { return m_viewProj.m; }

    JPH::Vec3 GetPosition() const { return m_position; }
    JPH::Vec3 GetForward()  const { return m_forward;  }
    JPH::Vec3 GetRight()    const { return m_right;    }
    JPH::Vec3 GetUp()       const { return m_up;       }

    float GetNearPlane() const { return m_near; }
    float GetFarPlane()  const { return m_far;  }

private:
    void RebuildProjection();
    void RebuildView();

    JPH::Vec3 m_position = JPH::Vec3(0, 5, -10);
    JPH::Vec3 m_target   = JPH::Vec3::sZero();
    JPH::Vec3 m_forward  = JPH::Vec3(0, 0, 1);
    JPH::Vec3 m_right    = JPH::Vec3(1, 0, 0);
    JPH::Vec3 m_up       = JPH::Vec3(0, 1, 0);

    float m_fovDeg = 60.0f;
    float m_aspect = 16.0f / 9.0f;
    float m_near   = 0.1f;
    float m_far    = 2000.0f;

    Mat4 m_view;
    Mat4 m_proj;
    Mat4 m_viewProj;
};

// ============================================================
//  ChaseCameraConfig  – normal follow tuning (unchanged)
// ============================================================
struct ChaseCameraConfig {
    float armLength          = 10.0f;
    float heightOffset       = 5.0f;
    float lookAheadDistance  = 4.0f;
    float positionStiffness  = 8.0f;
    float positionDamping    = 2.6f;
    float rotationSpeed      = 4.5f;
    float baseFov            = 60.0f;
    float maxFov             = 80.0f;
    float fovSpeedKmh        = 200.0f;
    float fovSmoothSpeed     = 3.0f;
    float airborneExtraPitch = 5.0f;

    float speedShakeMax      = 0.045f;  // peak vibration (metres) at max speed
    float speedShakeFullKmh  = 180.0f;  // speed where vibration reaches maximum
};

// ============================================================
//  ShakeState
//
//  Decaying random offset applied to the final eye position.
//  Applied on top of whichever camera mode is active so it
//  never pollutes the spring-damper or cinematic state.
//
//  Decay envelope: intensity * (1 - t)²   (quadratic falloff)
//  This gives a sharp initial hit that fades to zero cleanly.
// ============================================================
struct ShakeState {
    float intensity = 0.0f;
    float duration  = 0.0f;
    float elapsed   = 0.0f;
    bool  active    = false;

    // Strength of shake right now [0, intensity]
    float CurrentMagnitude() const {
        if (!active || duration <= 0.0f) return 0.0f;
        float t = elapsed / duration;       // normalised progress [0, 1]
        float d = 1.0f - t;                 // linear falloff
        return intensity * d * d;           // quadratic envelope
    }

    // Advance the shake timer. Returns false once shake has expired.
    bool Tick(float realDt) {
        if (!active) return false;
        elapsed += realDt;
        if (elapsed >= duration) {
            active  = false;
            elapsed = duration;
            return false;
        }
        return true;
    }
};

// ============================================================
//  CinematicConfig  – tuning for the Takedown orbit camera
// ============================================================
struct CinematicConfig {
    float orbitRadius    = 9.0f;    // metres from target car
    float orbitHeight    = 3.5f;    // metres above target CoM
    float orbitSpeed     = 0.6f;    // rad/s (clockwise sweep)
    float transitionIn   = 0.35f;   // real-seconds to blend IN
    float transitionOut  = 0.55f;   // real-seconds to blend BACK to normal
    float trackStiffness = 4.5f;    // cinematic positional spring (slower = filmier)
    float trackDamping   = 2.0f;
    float cinematicFov   = 52.0f;   // narrowed FOV: "telephoto" crash shot
};

// ============================================================
//  CameraMode
// ============================================================
enum class CameraMode {
    Normal,    // spring-arm follow of the player car
    Takedown,  // cinematic orbit around the crashed opponent
};

// ============================================================
//  ChaseCamera
//
//  Combines Normal spring-arm follow, Takedown cinematic orbit,
//  and camera shake into a single, blended camera controller.
//
//  === Normal mode ===
//    Call Update() each render frame.
//
//  === Takedown mode ===
//    Call EnterTakedownMode() once, then UpdateCinematic() each
//    frame.  Call ExitTakedownMode() to blend back to Normal.
//
//  === Shake ===
//    Call StartShake() at any time.  If already shaking and the
//    new request is stronger/longer, it replaces the current one.
//
//  CRITICAL: Always pass REAL (wall-clock) delta time.
//  The camera must be immune to time-scale changes — a 0.2×
//  physics step should never slow the camera transitions down.
// ============================================================
class ChaseCamera {
public:
    explicit ChaseCamera(const ChaseCameraConfig& cfg    = {},
                         const CinematicConfig&   cinCfg = {});

    // ---- Normal mode ----
    void Update(const JPH::Vec3& playerPos,
                const JPH::Quat& playerRot,
                float            speedKmh,
                float            realDt);

    // Snap both modes instantly — use on respawn or track restart
    void Teleport(const JPH::Vec3& carPos, const JPH::Quat& carRot);

    // ---- Takedown / Cinematic mode ----

    // Begin cinematic orbit around the opponent car.
    // orbitStartAngle: initial orbit angle in radians; pass the angle
    // from camera-eye to target so there is no pop on entry.
    void EnterTakedownMode(const JPH::Vec3& targetPos,
                            const JPH::Quat& targetRot,
                            float            orbitStartAngle = 0.0f);

    // Advance the cinematic camera one render frame.
    // targetPos/Rot: INTERPOLATED physics transform of the opponent car.
    void UpdateCinematic(const JPH::Vec3& targetPos,
                          const JPH::Quat& targetRot,
                          float            realDt);

    // Begin blending back to Normal mode.
    void ExitTakedownMode();

    // ---- Camera shake ----
    // intensity: metres of peak offset (0.05 = subtle, 0.4 = heavy)
    // duration : total shake time in seconds
    // A stronger or longer new shake replaces the current one.
    void StartShake(float intensity, float duration);

    // ---- Output ----
    JPH::Vec3  GetEye()    const { return m_finalEye;    }
    JPH::Vec3  GetTarget() const { return m_finalTarget; }
    float      GetFov()    const { return m_currentFov;  }

    CameraMode GetMode()         const { return m_mode; }
    bool       IsInTransition()  const { return m_blendAlpha > 0.001f && m_blendAlpha < 0.999f; }

    void SetConfig(const ChaseCameraConfig& cfg)     { m_cfg    = cfg; }
    void SetCinematicConfig(const CinematicConfig& c) { m_cinCfg = c; }

    // Expose config for external reads (e.g. TakedownSequence)
    const ChaseCameraConfig& GetConfig()         const { return m_cfg; }
    const CinematicConfig&   GetCinematicConfig() const { return m_cinCfg; }

private:
    // Internal helpers
    void UpdateNormalSpring(const JPH::Vec3& playerPos,
                             const JPH::Quat& playerRot,
                             float            speedKmh,
                             float            realDt);

    void UpdateCinematicSpring(const JPH::Vec3& targetPos,
                                float            realDt);

    void TickBlend(float realDt);

    JPH::Vec3 ComputeShakeOffset();   // samples m_rng; call once per frame
    void ApplySpeedVibration(float realDt);

    // ---- Config ----
    ChaseCameraConfig m_cfg;
    CinematicConfig   m_cinCfg;

    // ---- Normal spring state ----
    JPH::Vec3 m_normalEyePos  = JPH::Vec3(0, 5, -10);
    JPH::Vec3 m_normalEyeVel  = JPH::Vec3::sZero();
    JPH::Vec3 m_normalTarget  = JPH::Vec3::sZero();
    float     m_smoothYaw     = 0.0f;

    // ---- Cinematic orbit state ----
    JPH::Vec3 m_cinEyePos   = JPH::Vec3::sZero();  // spring-tracked eye
    JPH::Vec3 m_cinEyeVel   = JPH::Vec3::sZero();  // spring velocity
    JPH::Vec3 m_cinTarget   = JPH::Vec3::sZero();  // lerped look-at
    float     m_orbitAngle  = 0.0f;                 // current orbit angle (radians)

    // ---- Mode / blend ----
    CameraMode m_mode        = CameraMode::Normal;
    // 0 = fully Normal, 1 = fully Cinematic
    float      m_blendAlpha  = 0.0f;
    bool       m_exitPending = false;

    // ---- Shake ----
    ShakeState m_shake;
    std::mt19937 m_rng { std::random_device{}() };
    std::uniform_real_distribution<float> m_noise { -1.0f, 1.0f };

    // ---- FOV ----
    float m_currentFov  = 60.0f;

    // ---- Speed vibration ----
    float m_speedShakePhase = 0.0f;
    float m_lastSpeedKmh    = 0.0f;

    // ---- Final blended output ----
    JPH::Vec3 m_finalEye    = JPH::Vec3(0, 5, -10);
    JPH::Vec3 m_finalTarget = JPH::Vec3::sZero();

    bool m_initialised = false;
};

// ============================================================
//  TimeManager
//
//  Cleanly separates real time from scaled game time.
//
//  Physics and gameplay:  use ScaledDt(fixedPhysicsDt)
//  Camera and rendering:  use realDt directly (from frame stats)
//
//  The smooth blend prevents jarring time-scale transitions;
//  blendSpeed controls how quickly it ramps (units/second).
// ============================================================
struct TimeManager {
    float timeScale   = 1.0f;
    float targetScale = 1.0f;
    float blendSpeed  = 6.0f;   // scale-units per real second

    // Returns the fixed-step physics dt, scaled by current time scale.
    float ScaledDt(float fixedDt) const { return fixedDt * timeScale; }

    // Call once per render frame with real wall-clock dt.
    void Update(float realDt) {
        float diff    = targetScale - timeScale;
        float maxStep = blendSpeed * realDt;
        if (std::abs(diff) <= maxStep) timeScale = targetScale;
        else                           timeScale += (diff > 0.0f ? maxStep : -maxStep);
    }

    void SetSlowMo(float scale = 0.2f) { targetScale = scale; }
    void SetNormal()                   { targetScale = 1.0f;  }
    bool IsSlowMo() const              { return targetScale < 0.95f; }
};

// ============================================================
//  AiFollowState
//
//  Proportional-heading AI that steers a VehicleController
//  toward a world-space waypoint.
//
//  Produces throttle/steer/brake values; caller feeds them into
//  VehicleInput and hands that to VehicleController::FixedUpdate.
// ============================================================
struct AiFollowState {
    enum class Behaviour { Idle, Follow, Brake };
    Behaviour behaviour    = Behaviour::Idle;

    JPH::Vec3 waypoint        = JPH::Vec3::sZero();
    float     targetSpeedKmh  = 120.0f;
    float     brakingDistM    = 8.0f;
    float     steerGain       = 1.4f;    // heading-error-to-steer gain
    float     steerMaxOutput  = 0.85f;   // clamp steer to ±this

    struct AiInput {
        float throttle  = 0.0f;
        float brake     = 0.0f;
        float steer     = 0.0f;
        bool  handbrake = false;
    };

    AiInput Evaluate(const JPH::Vec3& bodyPos,
                      const JPH::Quat& bodyRot,
                      float            currentSpeedKmh) const
    {
        AiInput out{};
        if (behaviour == Behaviour::Idle) return out;

        JPH::Vec3 toWaypoint = waypoint - bodyPos;
        float dist           = toWaypoint.Length();
        if (dist < 0.5f) return out;

        JPH::Vec3 toDir    = toWaypoint / dist;
        JPH::Vec3 carFwd   = bodyRot.RotateAxisZ().Normalized();

        // Signed heading error in XZ plane (positive = steer left)
        float dot   = carFwd.GetX() * toDir.GetX() + carFwd.GetZ() * toDir.GetZ();
        float cross = carFwd.GetX() * toDir.GetZ() - carFwd.GetZ() * toDir.GetX();
        float headingErr = std::atan2(-cross, dot);

        out.steer = std::clamp(headingErr * steerGain, -steerMaxOutput, steerMaxOutput);

        if (behaviour == Behaviour::Brake || dist < brakingDistM) {
            out.brake = 1.0f;
            return out;
        }

        float speedErr = targetSpeedKmh - currentSpeedKmh;
        out.throttle   = std::clamp(speedErr / 30.0f, 0.0f, 1.0f);
        return out;
    }
};

// ============================================================
//  TakedownSequence
//
//  Self-contained state machine for the full crash cinematic.
//
//  Lifecycle:
//    1. Trigger()  → slows time, enters cinematic camera, fires shake.
//    2. Update()   → advances timer each render frame (real dt).
//    3. Expiry     → restores time, exits cinematic, fires callback.
//
//  Usage:
//    // Setup (once):
//    takedown.OnExpired([&]{ SDL_Log("Takedown complete"); });
//
//    // To fire (e.g. on collision detection):
//    takedown.Trigger(opponentPos, opponentRot, chaseCamera, timeManager);
//
//    // Each render frame:
//    takedown.Update(realDt, chaseCamera, timeManager);
// ============================================================
struct TakedownSequence {
    float duration       = 3.2f;    // seconds of cinematic slow-mo
    float slowMoScale    = 0.20f;   // physics time scale during takedown
    float shakeIntensity = 0.30f;   // metres of camera shake on impact
    float shakeDuration  = 0.55f;   // seconds of shake

    bool  active  = false;
    float elapsed = 0.0f;

    std::function<void()> onExpiredCallback;
    void OnExpired(std::function<void()> cb) { onExpiredCallback = std::move(cb); }

    void Trigger(const JPH::Vec3& targetPos,
                  const JPH::Quat& targetRot,
                  ChaseCamera&     camera,
                  TimeManager&     time)
    {
        if (active) return;   // don't re-trigger mid-sequence

        time.SetSlowMo(slowMoScale);

        // Compute orbit entry angle from current camera-to-target direction
        // so the camera doesn't pop to a new position on entry.
        JPH::Vec3 camToTarget = targetPos - camera.GetEye();
        float startAngle = std::atan2(camToTarget.GetX(), camToTarget.GetZ());

        camera.EnterTakedownMode(targetPos, targetRot, startAngle);
        camera.StartShake(shakeIntensity, shakeDuration);

        active  = true;
        elapsed = 0.0f;
    }

    // Call every render frame with REAL (unscaled) delta time.
    void Update(float realDt, ChaseCamera& camera, TimeManager& time) {
        if (!active) return;
        elapsed += realDt;
        if (elapsed >= duration) {
            active = false;
            time.SetNormal();
            camera.ExitTakedownMode();
            if (onExpiredCallback) onExpiredCallback();
        }
    }

    bool  IsActive()  const { return active; }
    float Progress()  const { return active ? elapsed / duration : 1.0f; }
};

} // namespace ArcadeRacer
