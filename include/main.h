#pragma once

#include <optional>
#include <mutex>

#include "skse64/GameReferences.h"

#include "blender.h"
#include "RE/offsets.h"


enum class RagdollState : UInt8
{
    Idle,
    BlendIn,
    BlendOut,
};

struct CoreNodes
{
    std::vector<hkpRigidBody *> toTorso{};
    std::vector<hkpRigidBody *> toHead{};
};

// Some skeleton nifs (e.g. skeever) have an extra, transformed node between the skeleton root and the first animated bone.
// Havok doesn't know about that node, so without accounting for it the ragdoll ends up displaced from the actual nodes.
struct NifSkeletonShift
{
    NiTransform transform; // from havok model space to the space that the nif's nodes are really in
    NiTransform inverse;
    NiPoint3 rootMapperOffset{}; // Undoes the root bone's skeleton mapper translation. Only non-zero if that translation already contains the shift.
};

struct ActiveRagdoll
{
    Blender blender{};
    std::vector<hkQsTransform> animPose{};
    std::vector<hkQsTransform> ragdollPose{};
    std::mutex animPosePreLookAtLock{};
    std::vector<hkQsTransform> animPosePreLookAt{};
    std::mutex lowResAnimPoseLock{};
    std::vector<hkQsTransform> lowResAnimPoseWS{};
    std::mutex lowResAnimPosePreLookAtWSLock{};
    std::vector<hkQsTransform> lowResAnimPosePreLookAtWSnoRigidBodyT{};
    std::vector<float> stress{};
    std::optional<hkQsTransform> rootBoneTransform{};
    std::vector<std::optional<NiQuaternion>> prevKeyframeBoneRots{};
    CoreNodes coreNodes{};
    std::optional<NifSkeletonShift> nifSkeletonShift{};
    hkQsTransform worldFromModel{};
    hkQsTransform worldFromModelPostPhysics{};
    hkQsTransform stickyWorldFromModel{};
    NiPoint3 rootOffset{}; // meters
    float avgStress = 0.f;
    float deltaTime = 0.f;
    RE::hkRefPtr<hkpEaseConstraintsAction> easeConstraintsAction = nullptr;
    RE::hkRefPtr<hkaRagdollInstance> easedRagdoll = nullptr;
    std::unordered_map<hkpConstraintInstance *, std::pair<hkVector4, hkVector4>> originalConstraintPivots{};
    double stateChangedTime = 0.0;
    RagdollState state = RagdollState::Idle;
    KnockState knockState = KnockState::Normal;
    bool wasRigidBodyOn = true;
    bool wasComputingWorldFromModel = false;
    bool fadeInWorldFromModel = false;
    bool fadeOutWorldFromModel = false;
    double worldFromModelFadeInTime = 0.0;
    double worldFromModelFadeOutTime = 0.0;
    double loosenConstraintsStartTime = 0.0;
    bool isOn = false;
    bool disableConstraintMotorsForOneFrame = false;
    bool isInRagdollState = false;
    bool warpAllBones = true; // Initialize to true for the first driveToPose after adding
};

struct DebugTransform
{
    NiTransform transform;
    NiColorA color;
};
void RegisterDebugTransform(const std::string_view &name, const DebugTransform &transform);
void UnregisterDebugTransform(const std::string_view &name);
void DebugDraw();

extern bool g_isVrikPresent;
