#include "physics/VehicleController.h"
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <algorithm>
#include <cmath>

namespace ArcadeRacer {

VehicleController::VehicleController(const VehicleConfig& config)
    : m_config(config), m_bodyID(JPH::BodyID()) {}

VehicleController::~VehicleController() {}

bool VehicleController::Init(JPH::PhysicsSystem& physicsSystem, const JPH::Vec3& position, const JPH::Quat& rotation) {
    auto& bi = physicsSystem.GetBodyInterface();

    JPH::BoxShapeSettings boxSettings(m_config.chassisHalfExtents);
    auto boxResult = boxSettings.Create();
    if (boxResult.HasError()) return false;

    JPH::RefConst<JPH::Shape> boxShape = boxResult.Get();
    JPH::OffsetCenterOfMassShapeSettings comSettings(m_config.centerOfMass, boxShape.GetPtr());
    auto comResult = comSettings.Create();
    if (comResult.HasError()) return false;

    JPH::BodyCreationSettings bcs(comResult.Get(), position, rotation,
                                  JPH::EMotionType::Dynamic, JPH::ObjectLayer(1));
    bcs.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
    bcs.mMassPropertiesOverride.mMass = m_config.chassisMass;
    bcs.mLinearDamping  = 0.05f;
    bcs.mAngularDamping = 0.15f;

    m_bodyID = bi.CreateAndAddBody(bcs, JPH::EActivation::Activate);
    return !m_bodyID.IsInvalid();
}

void VehicleController::FixedUpdate(JPH::PhysicsSystem& physicsSystem, const VehicleInput& input, float deltaTime) {
    if (m_bodyID.IsInvalid()) return;
    auto& bi = physicsSystem.GetBodyInterface();
    JPH::Quat rot = bi.GetRotation(m_bodyID);
    JPH::Vec3 forward = rot.RotateAxisZ().Normalized();
    JPH::Vec3 pos = bi.GetPosition(m_bodyID);
    JPH::Vec3 vel = bi.GetLinearVelocity(m_bodyID);

    const float throttleForce = 14000.0f * input.throttle;
    const float brakeForce    = 12000.0f * input.brake;
    bi.AddForce(m_bodyID, forward * (throttleForce - brakeForce));

    const float steerTorque = -4500.0f * input.steer;
    bi.AddTorque(m_bodyID, JPH::Vec3(0.0f, steerTorque, 0.0f));

    if (input.handbrake) {
        bi.SetLinearVelocity(m_bodyID,
            JPH::Vec3(vel.GetX() * 0.97f, vel.GetY(), vel.GetZ() * 0.97f));
    }

    for (int w = 0; w < 4; ++w) {
        const auto& wd = m_config.wheels[w];
        JPH::Vec3 wWorld = pos + rot * wd.localOffset;
        float contactY = wWorld.GetY() - wd.radius;
        if (contactY < 0.0f) {
            float penetration = -contactY;
            float springF = penetration * wd.springStiffness;
            float dampF   = (vel.GetY() < 0.0f)
                          ? -vel.GetY() * wd.damperCompress
                          : -vel.GetY() * wd.damperRelax;
            float total = std::max(0.0f, springF + dampF);
            bi.AddForce(m_bodyID, JPH::Vec3(0.0f, total, 0.0f),
                        JPH::RVec3(wWorld.GetX(), wWorld.GetY(), wWorld.GetZ()));
        }
    }

    (void)deltaTime;
}

void VehicleController::Shutdown(JPH::PhysicsSystem& physicsSystem) {
    if (m_bodyID.IsInvalid()) return;
    auto& bi = physicsSystem.GetBodyInterface();
    bi.RemoveBody(m_bodyID);
    bi.DestroyBody(m_bodyID);
    m_bodyID = JPH::BodyID();
}

} // namespace ArcadeRacer