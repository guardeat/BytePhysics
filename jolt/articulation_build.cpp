#include "articulation_build.hpp"

#include "layer_filters.hpp"
#include "shapes.hpp"

#include <bytee/math/vec.hpp>

#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Skeleton/Skeleton.h>
#include <string>

namespace bytee::physics::detail {

namespace {

using SixDofAxis = JPH::SixDOFConstraintSettings::EAxis;

JPH::Ref<JPH::Shape> part_shape(const JoltCore& core, const PartDesc& part) {
    JPH::Ref<JPH::Shape> shape = make_shape(core, part.shape);
    if (part.shape_offset == math::Transform{}) {
        return shape;
    }
    return new JPH::RotatedTranslatedShape(to_jolt(part.shape_offset.translation), to_jolt(part.shape_offset.rotation),
                                           shape);
}

// The part's joint at its origin, axes from its frame, in world space.
struct MakeJoint {
    const math::Transform& frame;

    JPH::Ref<JPH::TwoBodyConstraintSettings> operator()(const SwingTwistLimits& limits) const {
        const math::Vec3 twist = math::normalize(frame.rotation * limits.twist_axis);
        auto settings = new JPH::SwingTwistConstraintSettings();
        settings->mSpace = JPH::EConstraintSpace::WorldSpace;
        settings->mPosition1 = settings->mPosition2 = to_jolt(frame.translation);
        settings->mTwistAxis1 = settings->mTwistAxis2 = to_jolt(twist);
        settings->mPlaneAxis1 = settings->mPlaneAxis2 = to_jolt(math::perpendicular(twist));
        settings->mNormalHalfConeAngle = limits.swing;
        settings->mPlaneHalfConeAngle = limits.swing;
        settings->mTwistMinAngle = limits.twist.min;
        settings->mTwistMaxAngle = limits.twist.max;
        return settings;
    }
    JPH::Ref<JPH::TwoBodyConstraintSettings> operator()(const HingeLimits& limits) const {
        const math::Vec3 axis = math::normalize(frame.rotation * limits.axis);
        auto settings = new JPH::HingeConstraintSettings();
        settings->mSpace = JPH::EConstraintSpace::WorldSpace;
        settings->mPoint1 = settings->mPoint2 = to_jolt(frame.translation);
        settings->mHingeAxis1 = settings->mHingeAxis2 = to_jolt(axis);
        settings->mNormalAxis1 = settings->mNormalAxis2 = to_jolt(math::perpendicular(axis));
        settings->mLimitsMin = limits.limits.min;
        settings->mLimitsMax = limits.limits.max;
        return settings;
    }
};

// A motor's spring for `strength`: the articulation's frequency × strength (mass-independent), or off at 0.
JPH::EMotorState configure(JPH::MotorSettings& motor, float strength, const PartSprings& springs) noexcept {
    if (strength <= 0.0f) {
        return JPH::EMotorState::Off;
    }
    motor.mSpringSettings =
        JPH::SpringSettings{JPH::ESpringMode::FrequencyAndDamping, strength * springs.frequency, springs.damping};
    return JPH::EMotorState::Position;
}

} // namespace

JPH::Ref<JPH::RagdollSettings> make_ragdoll_settings(const JoltCore& core, const ArticulationDesc& desc) {
    auto skeleton = new JPH::Skeleton();
    JPH::Ref<JPH::RagdollSettings> settings = new JPH::RagdollSettings();
    settings->mSkeleton = skeleton;
    settings->mParts.resize(desc.parts.size());
    for (std::size_t i = 0; i < desc.parts.size(); ++i) {
        const PartDesc& part = desc.parts[i];
        skeleton->AddJoint("part_" + std::to_string(i), part.parent ? static_cast<int>(*part.parent) : -1);
        JPH::RagdollSettings::Part& jolt = settings->mParts[i];
        jolt.SetShape(part_shape(core, part));
        jolt.mPosition = to_jolt(part.transform.translation);
        jolt.mRotation = to_jolt(part.transform.rotation);
        jolt.mMotionType = JPH::EMotionType::Dynamic;
        jolt.mObjectLayer = object_layer(desc.layer, true);
        jolt.mFriction = desc.material.friction;
        jolt.mRestitution = desc.material.restitution;
        jolt.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        jolt.mMassPropertiesOverride.mMass = part.mass;
        if (part.parent) {
            jolt.mToParent = std::visit(MakeJoint{part.transform}, part.joint);
        }
    }
    skeleton->CalculateParentJointIndices();
    settings->Stabilize();
    settings->DisableParentChildCollisions();
    settings->CalculateBodyIndexToConstraintIndex();
    settings->CalculateConstraintIndexToBodyIdxPair();
    return settings;
}

JPH::Ref<JPH::SixDOFConstraint> anchor_root(JPH::PhysicsSystem& system, JPH::BodyID root,
                                            const math::Transform& frame) {
    JPH::SixDOFConstraintSettings settings;
    settings.mSpace = JPH::EConstraintSpace::WorldSpace;
    settings.mPosition1 = settings.mPosition2 = to_jolt(frame.translation);
    for (int axis = 0; axis < SixDofAxis::Num; ++axis) {
        settings.MakeFreeAxis(static_cast<SixDofAxis>(axis));
    }
    const JPH::BodyLockWrite lock{system.GetBodyLockInterfaceNoLock(), root};
    JPH::Ref<JPH::SixDOFConstraint> constraint =
        static_cast<JPH::SixDOFConstraint*>(settings.Create(JPH::Body::sFixedToWorld, lock.GetBody()));
    system.AddConstraint(constraint);
    return constraint;
}

void drive_root(const JoltArticulation& articulation, const PartDrive& drive) noexcept {
    JPH::SixDOFConstraint& anchor = *articulation.anchor;
    for (int axis = 0; axis < SixDofAxis::Num; ++axis) {
        const auto each = static_cast<SixDofAxis>(axis);
        anchor.SetMotorState(each, configure(anchor.GetMotorSettings(each), drive.strength, articulation.springs));
    }
    const math::Transform& frame = articulation.anchor_frame;
    anchor.SetTargetPositionCS(to_jolt(drive.target.translation - frame.translation));
    anchor.SetTargetOrientationCS(to_jolt(math::normalize(drive.target.rotation * math::conjugate(frame.rotation))));
}

void drive_joint(JPH::TwoBodyConstraint& joint, const PartDrive& drive, const PartSprings& springs) noexcept {
    if (joint.GetSubType() == JPH::EConstraintSubType::Hinge) {
        auto& hinge = static_cast<JPH::HingeConstraint&>(joint);
        hinge.SetMotorState(configure(hinge.GetMotorSettings(), drive.strength, springs));
        hinge.SetTargetOrientationBS(to_jolt(drive.target.rotation));
        return;
    }
    auto& swing_twist = static_cast<JPH::SwingTwistConstraint&>(joint);
    const JPH::EMotorState state = configure(swing_twist.GetSwingMotorSettings(), drive.strength, springs);
    configure(swing_twist.GetTwistMotorSettings(), drive.strength, springs);
    swing_twist.SetSwingMotorState(state);
    swing_twist.SetTwistMotorState(state);
    swing_twist.SetTargetOrientationBS(to_jolt(drive.target.rotation));
}

} // namespace bytee::physics::detail
