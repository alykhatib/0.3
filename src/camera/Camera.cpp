#include "camera/Camera.h"
#include "physics/PhysicsInterpolation.h"   // Vec3Lerp / QuatSlerp helpers

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ArcadeRacer {

static constexpr float kPi     = std::numbers::pi_v<float>; 
static constexpr float kDegRad = kPi / 180.0f;

// ================================================================
//  Camera – Vulkan reversed-Z projection (UNCHANGED from original)
// ================================================================

void Camera::SetPerspective(float fovYDegrees, float aspectRatio,
                             float nearPlane,   float farPlane) {
    m_fovDeg = fovYDegrees;
    m_aspect = aspectRatio;
    m_near   = nearPlane;
    m_far    = farPlane;
    RebuildProjection();
}

void Camera::RebuildProjection() {
    float fovRad = m_fovDeg * kDegRad;
    float f      = 1.0f / std::tan(fovRad * 0.5f);   // cot(fov/2)

    // Vulkan perspective matrix with:
    //   • Y-flip  : proj[1][1] = -f  (Vulkan NDC +Y is down)
    //   • Reversed-Z : near→1.0, far→0.0  (better depth precision)
    //     → depth compare must be VK_COMPARE_OP_GREATER
    //     → depth clear must be 0.0f
    m_proj = Mat4::Identity();
    m_proj.At(0, 0) =  f / m_aspect;
    m_proj.At(1, 1) = -f;                                          // Y-flip
    m_proj.At(2, 2) =  m_near / (m_far - m_near);                  // reversed-Z
    m_proj.At(2, 3) = (m_far  * m_near) / (m_far - m_near);        // reversed-Z
    m_proj.At(3, 2) = -1.0f;
    m_proj.At(3, 3) =  0.0f;

    m_viewProj = Mat4::Mul(m_proj, m_view);
}

void Camera::SetFovDegrees(float fovDeg) {
    if (std::abs(fovDeg - m_fovDeg) > 0.01f) {
        m_fovDeg = fovDeg;
        RebuildProjection();
    }
}

void Camera::OnResize(uint32_t width, uint32_t height) {
    if (height == 0) return;
    m_aspect = static_cast<float>(width) / static_cast<float>(height);
    RebuildProjection();
}

void Camera::SetLookAt(const JPH::Vec3& eye,
                        const JPH::Vec3& target,
                        const JPH::Vec3& worldUp) {
    m_position = eye;
    m_target   = target;

    // Right-handed look-at:
    //   forward = normalize(target – eye)
    //   right   = normalize(forward × worldUp)
    //   up      = right × forward
    JPH::Vec3 f = (target - eye).Normalized();
    JPH::Vec3 r = f.Cross(worldUp).Normalized();
    JPH::Vec3 u = r.Cross(f);

    m_forward = f;
    m_right   = r;
    m_up      = u;

    // Column-major view matrix [R | -R·eye]:
    //   row 0: right   (X)
    //   row 1: up      (Y)
    //   row 2: -forward (Z, right-handed)
    //   col 3: -dot(basis, eye)
    m_view = Mat4::Identity();
    m_view.At(0, 0) =  r.GetX(); m_view.At(0, 1) =  r.GetY(); m_view.At(0, 2) =  r.GetZ();
    m_view.At(1, 0) =  u.GetX(); m_view.At(1, 1) =  u.GetY(); m_view.At(1, 2) =  u.GetZ();
    m_view.At(2, 0) = -f.GetX(); m_view.At(2, 1) = -f.GetY(); m_view.At(2, 2) = -f.GetZ();
    m_view.At(0, 3) = -r.Dot(eye);
    m_view.At(1, 3) = -u.Dot(eye);
    m_view.At(2, 3) =  f.Dot(eye);

    m_viewProj = Mat4::Mul(m_proj, m_view);
}

void Camera::RebuildView() { SetLookAt(m_position, m_target); }

// ================================================================
//  ChaseCamera – constructor
// ================================================================
ChaseCamera::ChaseCamera(const ChaseCameraConfig& cfg,
                          const CinematicConfig&   cinCfg)
    : m_cfg(cfg), m_cinCfg(cinCfg),
      m_currentFov(cfg.baseFov)
{}

// ================================================================
//  Teleport – snap all state, no lerp artefact
// ================================================================
void ChaseCamera::Teleport(const JPH::Vec3& carPos, const JPH::Quat& carRot) {
    // Extract yaw from car rotation (Jolt: Z = local forward)
    JPH::Vec3 forward = carRot.RotateAxisZ().Normalized();
    m_smoothYaw = std::atan2(forward.GetX(), forward.GetZ());

    float sinY = std::sin(m_smoothYaw);
    float cosY = std::cos(m_smoothYaw);

    // Normal spring state
    m_normalEyePos = carPos + JPH::Vec3(-sinY * m_cfg.armLength,
                                          m_cfg.heightOffset,
                                         -cosY * m_cfg.armLength);
    m_normalEyeVel = JPH::Vec3::sZero();
    m_normalTarget = carPos + JPH::Vec3(sinY * m_cfg.lookAheadDistance, 0.5f,
                                          cosY * m_cfg.lookAheadDistance);

    // Cinematic spring state – snap to same position
    m_cinEyePos = m_normalEyePos;
    m_cinEyeVel = JPH::Vec3::sZero();
    m_cinTarget = m_normalTarget;

    // Output
    m_finalEye    = m_normalEyePos;
    m_finalTarget = m_normalTarget;
    m_currentFov  = m_cfg.baseFov;

    // Mode reset
    m_mode        = CameraMode::Normal;
    m_blendAlpha  = 0.0f;
    m_exitPending = false;

    // Shake reset
    m_shake = {};

    m_initialised = true;
}

// ================================================================
//  StartShake
//  If a shake is already active, keep whichever is more dramatic.
// ================================================================
void ChaseCamera::StartShake(float intensity, float duration) {
    if (m_shake.active) {
        // Replace only if new shake is stronger or will last longer
        float currentRemaining = m_shake.duration - m_shake.elapsed;
        float newStrength      = intensity * duration;
        float curStrength      = m_shake.intensity * currentRemaining;
        if (newStrength <= curStrength) return;
    }
    m_shake.intensity = intensity;
    m_shake.duration  = duration;
    m_shake.elapsed   = 0.0f;
    m_shake.active    = true;
}

// ================================================================
//  ComputeShakeOffset
//  Samples three independent noise axes, scaled by current shake
//  magnitude.  The X/Y axes are in camera space (right/up), so
//  the shake moves the image rather than affecting depth.
// ================================================================
JPH::Vec3 ChaseCamera::ComputeShakeOffset() {
    float mag = m_shake.CurrentMagnitude();
    if (mag < 0.0001f) return JPH::Vec3::sZero();

    // High-frequency noise: sample a new random direction each frame.
    // In practice the camera runs at 60–144 fps, so the offset changes
    // rapidly enough to look like inertial jitter.
    float nx = m_noise(m_rng) * mag;
    float ny = m_noise(m_rng) * mag * 0.6f;   // less vertical than lateral
    float nz = m_noise(m_rng) * mag * 0.2f;   // minimal depth jitter

    // Return in WORLD space by projecting onto the current camera axes.
    // We use the normal eye–target direction for the axes even in cinematic
    // mode, so shake always moves the frame not the orbit.
    JPH::Vec3 eyeToTarget = (m_finalTarget - m_finalEye);
    float len = eyeToTarget.Length();
    if (len < 0.001f) return JPH::Vec3::sZero();

    JPH::Vec3 fwd   = eyeToTarget / len;
    JPH::Vec3 right = fwd.Cross(JPH::Vec3(0, 1, 0)).Normalized();
    JPH::Vec3 up    = right.Cross(fwd);

    return right * nx + up * ny + fwd * nz;
}

// ================================================================
//  TickBlend – advance the Normal↔Cinematic blend alpha
// ================================================================
void ChaseCamera::TickBlend(float realDt) {
    if (m_mode == CameraMode::Takedown && !m_exitPending) {
        // Blending IN to cinematic
        float rate  = (m_cinCfg.transitionIn > 0.0f)
                      ? 1.0f / m_cinCfg.transitionIn : 99.0f;
        m_blendAlpha = std::min(1.0f, m_blendAlpha + rate * realDt);
    }
    else if (m_exitPending) {
        // Blending BACK to normal
        float rate  = (m_cinCfg.transitionOut > 0.0f)
                      ? 1.0f / m_cinCfg.transitionOut : 99.0f;
        m_blendAlpha = std::max(0.0f, m_blendAlpha - rate * realDt);
        if (m_blendAlpha <= 0.0f) {
            m_mode        = CameraMode::Normal;
            m_exitPending = false;
        }
    }
}

// ================================================================
//  UpdateNormalSpring  – spring-arm follow of the player car
//  (logic unchanged from original; just moved to a private method)
// ================================================================
void ChaseCamera::UpdateNormalSpring(const JPH::Vec3& playerPos,
                                      const JPH::Quat& playerRot,
                                      float            speedKmh,
                                      float            realDt) {
    // 1. Smooth yaw (isolates pitch/roll artefacts from hills/crashes)
    JPH::Vec3 carFwd = playerRot.RotateAxisZ().Normalized();
    float carYaw     = std::atan2(carFwd.GetX(), carFwd.GetZ());

    float yawDiff = carYaw - m_smoothYaw;
    while (yawDiff >  kPi) yawDiff -= 2.0f * kPi;
    while (yawDiff < -kPi) yawDiff += 2.0f * kPi;
    m_smoothYaw += yawDiff * std::min(1.0f, m_cfg.rotationSpeed * realDt);

    float sinY = std::sin(m_smoothYaw);
    float cosY = std::cos(m_smoothYaw);

    // 2. Ideal eye position behind and above car
    JPH::Vec3 idealEye = playerPos + JPH::Vec3(
        -sinY * m_cfg.armLength,
         m_cfg.heightOffset,
        -cosY * m_cfg.armLength);

    // 3. Critically-damped spring (no oscillation, no overshoot)
    //    F = -k * (pos – ideal) – c * vel
    JPH::Vec3 disp        = m_normalEyePos - idealEye;
    JPH::Vec3 springForce = disp * (-m_cfg.positionStiffness)
                          - m_normalEyeVel * m_cfg.positionDamping;
    m_normalEyeVel += springForce * realDt;
    m_normalEyePos += m_normalEyeVel * realDt;

    // 4. Look target: ahead of car at ground level
    JPH::Vec3 idealTarget = playerPos + JPH::Vec3(
         sinY * m_cfg.lookAheadDistance,
         0.5f,
         cosY * m_cfg.lookAheadDistance);
    float tAlpha  = std::min(1.0f, m_cfg.rotationSpeed * 1.5f * realDt);
    m_normalTarget = Vec3Lerp(m_normalTarget, idealTarget, tAlpha);

    // 5. Speed-based FOV  (quadratic: gentle at low speed, big push at peak)
    float speedT   = std::clamp(speedKmh / m_cfg.fovSpeedKmh, 0.0f, 1.0f);
    float tgtFov   = m_cfg.baseFov + (m_cfg.maxFov - m_cfg.baseFov) * speedT * speedT;
    float fovAlpha = std::min(1.0f, m_cfg.fovSmoothSpeed * realDt);
    m_currentFov  += (tgtFov - m_currentFov) * fovAlpha;
}

// ================================================================
//  UpdateCinematicSpring – orbit + track the opponent car
// ================================================================
void ChaseCamera::UpdateCinematicSpring(const JPH::Vec3& targetPos,
                                         float            realDt) {
    // Advance orbit angle (always uses real dt — immune to time scale)
    m_orbitAngle += m_cinCfg.orbitSpeed * realDt;

    // Ideal orbit eye position
    JPH::Vec3 idealCinEye = targetPos + JPH::Vec3(
        std::sin(m_orbitAngle) * m_cinCfg.orbitRadius,
        m_cinCfg.orbitHeight,
        std::cos(m_orbitAngle) * m_cinCfg.orbitRadius);

    // Slower, filmier spring for the cinematic eye
    JPH::Vec3 disp        = m_cinEyePos - idealCinEye;
    JPH::Vec3 springForce = disp * (-m_cinCfg.trackStiffness)
                          - m_cinEyeVel * m_cinCfg.trackDamping;
    m_cinEyeVel += springForce * realDt;
    m_cinEyePos += m_cinEyeVel * realDt;

    // Look at the target car's CoM (smoothly)
    float tAlpha  = std::min(1.0f, m_cinCfg.trackStiffness * 0.5f * realDt);
    m_cinTarget   = Vec3Lerp(m_cinTarget, targetPos, tAlpha);
}

// ================================================================
//  EnterTakedownMode
// ================================================================
void ChaseCamera::EnterTakedownMode(const JPH::Vec3& targetPos,
                                     const JPH::Quat& targetRot,
                                     float            orbitStartAngle) {
    (void)targetRot;   // reserved for future use (e.g. orbit behind target facing)

    m_mode        = CameraMode::Takedown;
    m_exitPending = false;
    m_orbitAngle  = orbitStartAngle;

    // Warm-start the cinematic spring from the CURRENT normal eye position
    // so the blend transition starts from where the camera already is.
    m_cinEyePos = m_normalEyePos;
    m_cinEyeVel = m_normalEyeVel;  // inherit velocity for continuity
    m_cinTarget = m_normalTarget;

    // Don't reset blendAlpha to 0 if we're already in a blend-out —
    // instead reverse from wherever the blend currently sits.
    // This handles rapid re-trigger during transition-out.
}

// ================================================================
//  UpdateCinematic  – public; call each frame in Takedown mode
// ================================================================
void ChaseCamera::UpdateCinematic(const JPH::Vec3& targetPos,
                                   const JPH::Quat& targetRot,
                                   float            realDt) {
    if (!m_initialised) return;

    (void)targetRot;

    // Advance cinematic spring even during blend-out so it stays hot
    UpdateCinematicSpring(targetPos, realDt);

    // Advance blend
    TickBlend(realDt);

    // FOV: blend toward cinematic FOV
    float tgtFov   = std::lerp(m_cfg.baseFov, m_cinCfg.cinematicFov, m_blendAlpha);
    float fovAlpha = std::min(1.0f, m_cfg.fovSmoothSpeed * realDt);
    m_currentFov  += (tgtFov - m_currentFov) * fovAlpha;

    // Blend eye and target between Normal and Cinematic
    m_finalEye    = Vec3Lerp(m_normalEyePos, m_cinEyePos, m_blendAlpha);
    m_finalTarget = Vec3Lerp(m_normalTarget,  m_cinTarget,  m_blendAlpha);

    // Shake (always applied in real time on top of final position)
    m_shake.Tick(realDt);
    m_finalEye = m_finalEye + ComputeShakeOffset();
}

// ================================================================
//  ExitTakedownMode – begins the blend back to Normal
// ================================================================
void ChaseCamera::ExitTakedownMode() {
    if (m_mode != CameraMode::Takedown) return;
    m_exitPending = true;
    // TickBlend() will drive blendAlpha → 0 and flip mode back to Normal
}

// ================================================================
//  Update – Normal mode; the original spring-arm logic + shake
// ================================================================
void ChaseCamera::Update(const JPH::Vec3& playerPos,
                          const JPH::Quat& playerRot,
                          float            speedKmh,
                          float            realDt) {
    if (!m_initialised) {
        Teleport(playerPos, playerRot);
        return;
    }

    // Always run the normal spring so it stays warm during Takedown mode.
    // When we exit Takedown the blend-out will be from a live spring state,
    // not a stale snapshot from when the Takedown was triggered.
    UpdateNormalSpring(playerPos, playerRot, speedKmh, realDt);

    if (m_mode == CameraMode::Takedown || m_blendAlpha > 0.001f) {
        // Cinematic blend is active: let UpdateCinematic() own the output.
        // Caller is responsible for also calling UpdateCinematic() each frame.
        // If somehow only Update() is called, we still produce valid output:
        TickBlend(realDt);
        m_finalEye    = Vec3Lerp(m_normalEyePos, m_cinEyePos, m_blendAlpha);
        m_finalTarget = Vec3Lerp(m_normalTarget,  m_cinTarget,  m_blendAlpha);
    } else {
        // Pure Normal mode
        m_finalEye    = m_normalEyePos;
        m_finalTarget = m_normalTarget;
    }

    // Shake is always applied in real time, regardless of mode
    m_shake.Tick(realDt);
    m_finalEye = m_finalEye + ComputeShakeOffset();

    // Speed-based procedural vibration (NFS ProStreet high-speed rattle)
    m_lastSpeedKmh = speedKmh;
    ApplySpeedVibration(realDt);
}

// ================================================================
//  ApplySpeedVibration – continuous sine-based camera rattle
//  scaled by current speed.  Two out-of-phase sine waves
//  on the right/up axes give an organic engine-rumble feel.
// ================================================================
void ChaseCamera::ApplySpeedVibration(float realDt) {
    float speedT = std::clamp(m_lastSpeedKmh / m_cfg.speedShakeFullKmh, 0.0f, 1.0f);
    float mag = speedT * speedT * m_cfg.speedShakeMax;
    if (mag < 0.0005f) return;

    m_speedShakePhase += realDt * 47.0f;

    float sx = std::sin(m_speedShakePhase)        * mag;
    float sy = std::sin(m_speedShakePhase * 1.73f) * mag * 0.6f;

    JPH::Vec3 toTarget = m_finalTarget - m_finalEye;
    float len = toTarget.Length();
    if (len < 0.001f) return;

    JPH::Vec3 fwd   = toTarget / len;
    JPH::Vec3 right = fwd.Cross(JPH::Vec3(0, 1, 0)).Normalized();
    JPH::Vec3 up    = right.Cross(fwd);
    m_finalEye = m_finalEye + right * sx + up * sy;
}

} // namespace ArcadeRacer