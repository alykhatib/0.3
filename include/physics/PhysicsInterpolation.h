#pragma once

#include <Jolt/Jolt.h>
#include <Jolt/Math/Vec3.h>
#include <Jolt/Math/Quat.h>
#include <Jolt/Math/Mat44.h>
#include <Jolt/Physics/Body/BodyInterface.h>

#include <cstdint>
#include <vector>
#include <unordered_map>

namespace ArcadeRacer {

// ============================================================
//  Jolt v5.5 math helpers
//
//  JPH::Vec3 has no sLerp() static in v5.5.
//  JPH::Quat has no sSlerp() static  — use the instance method
//    q1.SLERP(q2, t)   (defined in Quat.h as SLERP member)
//    q1.LERP(q2, t)    (defined in Quat.h as LERP member)
//
//  These free functions provide a consistent call-site style
//  that mirrors what the old code expected, while mapping to
//  the real v5.5 API underneath.
// ============================================================
inline JPH::Vec3 Vec3Lerp(JPH::Vec3Arg inA, JPH::Vec3Arg inB, float inT) {
    // Vec3 has +, -, and scalar * operators — standard linear interp
    return inA + (inB - inA) * inT;
}

inline JPH::Quat QuatSlerp(const JPH::Quat& inA, const JPH::Quat& inB, float inT) {
    // SLERP is an instance method on Quat in Jolt v5.x:
    //   Quat::SLERP(QuatArg inDestination, float inFraction) const
    return inA.SLERP(inB, inT);
}

// ============================================================
//  PhysicsTransform
//
//  Snapshot of a single body's world transform at one tick.
// ============================================================
struct PhysicsTransform {
    JPH::Vec3  position    = JPH::Vec3::sZero();
    JPH::Quat  rotation    = JPH::Quat::sIdentity();

    // Convenience: build a column-major 4×4 float matrix for upload
    // to the Vulkan push-constant / UBO directly.
    void ToFloatMatrix(float out[16]) const {
        JPH::Mat44 m = JPH::Mat44::sRotationTranslation(rotation, position);
        // Jolt is column-major; copy straight into float[16]
        for (int col = 0; col < 4; ++col)
            for (int row = 0; row < 4; ++row)
                out[col * 4 + row] = m.GetColumn4(col)[row];
    }
};

// ============================================================
//  InterpolatedTransform
//
//  Holds previous + current snapshots and computes the
//  alpha-blended transform for the renderer.
//
//  Lifecycle per entity:
//    1. Each physics tick: call Advance(newPos, newRot)
//       before JPH::PhysicsSystem::Update() so "previous"
//       always reflects the last committed simulation state.
//    2. Each render frame: call Interpolate(alpha) to get
//       the smooth in-between transform.
// ============================================================
struct InterpolatedTransform {
    PhysicsTransform previous;
    PhysicsTransform current;

    // Called BEFORE the physics tick to latch the current state as previous
    void Advance(const JPH::Vec3& newPos, const JPH::Quat& newRot) {
        previous = current;
        current.position = newPos;
        current.rotation = newRot;
    }

    // Called FROM the render callback to get the sub-frame blended transform.
    // alpha = 0 → pure previous;  alpha = 1 → pure current
    //
    // Uses Vec3Lerp / QuatSlerp helpers defined above that map to the
    // correct Jolt v5.5 instance-method API (there is no static sLerp
    // or sSlerp on Vec3/Quat in this version of Jolt).
    PhysicsTransform Interpolate(float alpha) const {
        PhysicsTransform out;
        out.position = Vec3Lerp(previous.position, current.position, alpha);
        // SLERP handles gimbal lock correctly and is the right choice for
        // rotation blending between two nearby physics snapshots.
        out.rotation = QuatSlerp(previous.rotation, current.rotation, alpha);
        return out;
    }

    // Teleport: snap both states so there's no lerp artefact on respawn
    void Teleport(const JPH::Vec3& pos, const JPH::Quat& rot) {
        previous = current = { pos, rot };
    }
};

// ============================================================
//  TransformCache
//
//  Manages InterpolatedTransforms for every tracked body.
//  Store one per game entity (car, dynamic prop, etc.).
//
//  Pattern:
//    // Fixed physics step (60 Hz):
//    cache.PreStep(bodyInterface);      // latch previous, read new current
//
//    // Variable render step:
//    auto t = cache.Get(bodyID).Interpolate(alpha);
//    t.ToFloatMatrix(pushConstants.model);
// ============================================================
class TransformCache {
public:
    // Register a body to be tracked
    void Track(JPH::BodyID id) {
        m_transforms[id.GetIndexAndSequenceNumber()] = InterpolatedTransform{};
    }

    void Untrack(JPH::BodyID id) {
        m_transforms.erase(id.GetIndexAndSequenceNumber());
    }

    // Call this at the START of every fixed physics tick,
    // BEFORE JPH::PhysicsSystem::Update().
    // This latches "current" → "previous" and reads the new body positions.
    void PreStep(const JPH::BodyInterface& bi) {
        for (auto& [key, xform] : m_transforms) {
            JPH::BodyID id = JPH::BodyID(key);
            if (!bi.IsAdded(id)) continue;
            xform.Advance(bi.GetPosition(id), bi.GetRotation(id));
        }
    }

    // Retrieve the interpolatable transform for a body.
    // Returns a default (identity) transform if the body isn't tracked.
    const InterpolatedTransform& Get(JPH::BodyID id) const {
        auto it = m_transforms.find(id.GetIndexAndSequenceNumber());
        if (it == m_transforms.end()) return m_identity;
        return it->second;
    }

    // Convenience overload that immediately interpolates
    PhysicsTransform GetInterpolated(JPH::BodyID id, float alpha) const {
        return Get(id).Interpolate(alpha);
    }

    void TeleportBody(JPH::BodyID id, const JPH::Vec3& pos, const JPH::Quat& rot) {
        auto it = m_transforms.find(id.GetIndexAndSequenceNumber());
        if (it != m_transforms.end()) it->second.Teleport(pos, rot);
    }

private:
    // uint32_t key = BodyID::GetIndexAndSequenceNumber() (stable unique integer)
    std::unordered_map<uint32_t, InterpolatedTransform> m_transforms;
    static inline InterpolatedTransform m_identity{};
};

// ============================================================
//  Usage example (inside your main loop):
//
//  // ---- Fixed physics step ----------------------------------------
//  loop.SetPhysicsCallback([&](double dt) {
//      // 1. Latch previous transforms BEFORE stepping
//      transformCache.PreStep(physicsSystem.GetBodyInterface());
//
//      // 2. Step physics (updates body positions/rotations)
//      physicsSystem.Update(dt, collisionSteps, tempAllocator, jobSystem);
//
//      // 3. Update vehicle forces (suspension, tyres, etc.)
//      vehicle.FixedUpdate(physicsSystem, input, dt);
//  });
//
//  // ---- Variable render step --------------------------------------
//  loop.SetRenderCallback([&](double alpha, const FrameStats&) {
//      float a = static_cast<float>(alpha);
//
//      // Interpolate and build model matrix for the car chassis
//      PhysicsTransform carXform =
//          transformCache.GetInterpolated(vehicle.GetBodyID(), a);
//
//      float modelMatrix[16];
//      carXform.ToFloatMatrix(modelMatrix);
//
//      // Upload to push constants, draw mesh...
//  });
// ============================================================

} // namespace ArcadeRacer