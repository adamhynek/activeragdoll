#include <chrono>
#include <filesystem>

#include "config.h"
#include "math_utils.h"
#include "utils.h"


static inline double vlibGetSetting(const char *name) {
    Setting *setting = GetINISetting(name);
    double value;
    if (!setting)
        return -1;
    if (setting->GetDouble(&value))
        return value;
    return -1;
}


namespace Config {
    // Define extern options
    Options options;
    std::map<std::string, float *, std::less<>> floatMap{};
    std::map<std::string, double *, std::less<>> doubleMap{};
    std::map<std::string, int *, std::less<>> intMap{};
    std::map<std::string, bool *, std::less<>> boolMap{};
    bool g_registrationComplete = false;

    bool ReadFloat(const std::string &name, float &val, bool isImportant=true)
    {
        if (!GetConfigOptionFloat("Settings", name.c_str(), &val)) {
            if (isImportant) {
                _WARNING("Failed to read float config option: %s", name.c_str());
            }
            return false;
        }

        return true;
    }

    bool ReadDouble(const std::string &name, double &val)
    {
        if (!GetConfigOptionDouble("Settings", name.c_str(), &val)) {
            _WARNING("Failed to read double config option: %s", name.c_str());
            return false;
        }

        return true;
    }

    bool ReadBool(const std::string &name, bool &val)
    {
        if (!GetConfigOptionBool("Settings", name.c_str(), &val)) {
            _WARNING("Failed to read bool config option: %s", name.c_str());
            return false;
        }

        return true;
    }

    bool ReadInt(const std::string &name, int &val, bool isImportant=true)
    {
        if (!GetConfigOptionInt("Settings", name.c_str(), &val)) {
            if (isImportant) {
                _WARNING("Failed to read int config option: %s", name.c_str());
            }
            return false;
        }

        return true;
    }

    bool ReadString(const std::string &name, std::string &val)
    {
        std::string	data = GetConfigOption("Settings", name.c_str());
        if (data.empty()) {
            _WARNING("Failed to read str config option: %s", name.c_str());
            return false;
        }

        val = std::move(data);
        return true;
    }

    bool ReadVector(const std::string &name, NiPoint3 &vec)
    {
        if (!ReadFloat(name + "X", vec.x)) return false;
        if (!ReadFloat(name + "Y", vec.y)) return false;
        if (!ReadFloat(name + "Z", vec.z)) return false;

        return true;
    }

    bool ReadStringSet(const std::string &name, std::set<std::string, std::less<>> &val)
    {
        std::string	data = GetConfigOption("Settings", name.c_str());
        if (data.empty()) {
            _WARNING("Failed to read StringSet config option: %s", name.c_str());
            return false;
        }

        val = SplitStringToSet(data, ',');
        return true;
    }

    bool ReadFormArray(const std::string &name, std::vector<UInt32> &val)
    {
        std::string	data = GetConfigOption("Settings", name.c_str());
        if (data.empty()) {
            _WARNING("Failed to read StringSet config option: %s", name.c_str());
            return false;
        }

        val.clear(); // first empty the set, since we will be reading into it

        std::set<std::string, std::less<>> stringSet = SplitStringToSet(data, ',');
        for (const std::string &str : stringSet) {
            val.push_back(std::stoul(str, nullptr, 16));
        }
        return true;
    }

    bool RegisterFloat(const std::string &name, float &val, bool isImportant=true)
    {
        if (!g_registrationComplete) floatMap[name] = &val;
        return ReadFloat(name, val, isImportant);
    }

    bool RegisterDouble(const std::string &name, double &val)
    {
        if (!g_registrationComplete) doubleMap[name] = &val;
        return ReadDouble(name, val);
    }

    bool RegisterInt(const std::string &name, int &val, bool isImportant=true)
    {
        if (!g_registrationComplete) intMap[name] = &val;
        return ReadInt(name, val, isImportant);
    }

    bool RegisterBool(const std::string &name, bool &val)
    {
        if (!g_registrationComplete) boolMap[name] = &val;
        return ReadBool(name, val);
    }

    bool SetSettingDouble(const std::string_view &name, double val)
    {
        if (auto it = doubleMap.find(name); it != doubleMap.end()) {
            *it->second = val;
            return true;
        }
        if (auto it = floatMap.find(name); it != floatMap.end()) {
            *it->second = float(val);
            return true;
        }
        if (auto it = intMap.find(name); it != intMap.end()) {
            *it->second = int(val);
            return true;
        }
        if (auto it = boolMap.find(name); it != boolMap.end()) {
            *it->second = bool(val);
            return true;
        }
        return false;
    }

    bool GetSettingDouble(const std::string_view &name, double &out)
    {
        if (auto it = doubleMap.find(name); it != doubleMap.end()) {
            out = *it->second;
            return true;
        }
        if (auto it = floatMap.find(name); it != floatMap.end()) {
            out = double(*it->second);
            return true;
        }
        if (auto it = intMap.find(name); it != intMap.end()) {
            out = double(*it->second);
            return true;
        }
        if (auto it = boolMap.find(name); it != boolMap.end()) {
            out = double(*it->second);
            return true;
        }
        return false;
    }

    bool ReadConfigOptions()
    {
        bool success = true;

        if (!ReadInt("LogLevel", options.logLevel)) success = false;

        if (!RegisterFloat("activeRagdollStartDistance", options.activeRagdollStartDistance)) success = false;
        if (!RegisterFloat("activeRagdollEndDistance", options.activeRagdollEndDistance)) success = false;

        if (!RegisterBool("requireFullPowerAttackStamina", options.requireFullPowerAttackStamina)) success = false;
        if (!RegisterBool("requireFullBashStamina", options.requireFullBashStamina)) success = false;

        if (!RegisterBool("skipRootCalculations", options.skipRootCalculations)) success = false;

        if (!RegisterDouble("blendInTime", options.blendInTime)) success = false;

        if (!RegisterBool("blendWhenGettingUp", options.blendWhenGettingUp)) success = false;
        if (!RegisterDouble("getUpBlendInTime", options.getUpBlendInTime)) success = false;

        if (!RegisterBool("blendInWhenAddingToWorld", options.blendInWhenAddingToWorld)) success = false;
        if (!RegisterDouble("addToWorldSnapTime", options.addToWorldSnapTime)) success = false;

        if (!RegisterBool("knockDownAfterBuggedGetUp", options.knockDownAfterBuggedGetUp)) success = false;
        if (!RegisterBool("enableForcedOrientationUpdate", options.enableForcedOrientationUpdate)) success = false;

        if (!RegisterBool("fadeInComputedWorldFromModel", options.fadeInComputedWorldFromModel)) success = false;
        if (!RegisterBool("fadeOutComputedWorldFromModel", options.fadeOutComputedWorldFromModel)) success = false;
        if (!RegisterDouble("computeWorldFromModelFadeInTime", options.computeWorldFromModelFadeInTime)) success = false;
        if (!RegisterDouble("computeWorldFromModelFadeOutTime", options.computeWorldFromModelFadeOutTime)) success = false;

        if (!RegisterDouble("hitCooldownTimeStoppedColliding", options.hitCooldownTimeStoppedColliding)) success = false;
        if (!RegisterDouble("hitCooldownTimeFallback", options.hitCooldownTimeFallback)) success = false;
        if (!RegisterDouble("hitCooldownTimeUntilWeaponFade", options.hitCooldownTimeUntilWeaponFade)) success = false;
        if (!RegisterDouble("physicsHitRecoveryTime", options.physicsHitRecoveryTime)) success = false;

        if (!RegisterDouble("thrownObjectLingerTime", options.thrownObjectLingerTime)) success = false;
        if (!RegisterDouble("thrownObjectIgnoreHitTime", options.thrownObjectIgnoreHitTime)) success = false;
        if (!RegisterDouble("droppedActorIgnoreCollisionTime", options.droppedActorIgnoreCollisionTime)) success = false;

        if (!RegisterDouble("worldChangedWaitTime", options.worldChangedWaitTime)) success = false;
        if (!RegisterInt("minFramesBetweenActorAdds", options.minFramesBetweenActorAdds)) success = false;

        if (!RegisterBool("disablePlayerFollowerCollision", options.disablePlayerFollowerCollision)) success = false;
        if (!RegisterBool("disablePlayerSummonCollision", options.disablePlayerSummonCollision)) success = false;

        if (!RegisterBool("enableActorShove", options.enableActorShove)) success = false;
        if (!RegisterBool("disableShoveWhileWeaponsDrawn", options.disableShoveWhileWeaponsDrawn)) success = false;
        if (!RegisterBool("enableShoveFromFurniture", options.enableShoveFromFurniture)) success = false;
        if (!RegisterFloat("shoveStaggerMagnitude", options.shoveStaggerMagnitude)) success = false;
        if (!RegisterFloat("shoveStaminaCost", options.shoveStaminaCost)) success = false;
        if (!RegisterFloat("shoveSpeedThreshold", options.shoveSpeedThreshold)) success = false;
        if (!RegisterFloat("shoveRumbleIntensity", options.shoveRumbleIntensity)) success = false;
        if (!RegisterFloat("shoveRumbleDuration", options.shoveRumbleDuration)) success = false;
        if (!RegisterFloat("shoveAggressionImpact", options.shoveAggressionImpact)) success = false;
        if (!RegisterDouble("shoveCooldown", options.shoveCooldown)) success = false;
        if (!RegisterDouble("shoveCollisionCooldownTime", options.shoveCollisionCooldownTime)) success = false;
        if (!RegisterDouble("shoveWaitForBumpTimeBeforeStagger", options.shoveWaitForBumpTimeBeforeStagger)) success = false;
        if (!ReadFormArray("shoveTopicInfos", options.shoveTopicInfos)) success = false;


        if (!RegisterBool("enableBump", options.enableBump)) success = false;
        if (!RegisterBool("doAggression", options.doAggression)) success = false;
        if (!RegisterBool("followersSkipAggression", options.followersSkipAggression)) success = false;
        if (!RegisterBool("summonsSkipAggression", options.summonsSkipAggression)) success = false;

        if (!RegisterBool("stopUsingFurnitureOnHighAggression", options.stopUsingFurnitureOnHighAggression)) success = false;
        if (!RegisterBool("dontDoAggressionWhileMenusAreOpen", options.dontDoAggressionWhileMenusAreOpen)) success = false;
        if (!RegisterBool("calmedActorsDontAccumulateAggression", options.calmedActorsDontAccumulateAggression)) success = false;
        if (!RegisterDouble("aggressionBumpCooldownTime", options.aggressionBumpCooldownTime)) success = false;
        if (!RegisterDouble("aggressionStopDelay", options.aggressionStopDelay)) success = false;
        if (!RegisterDouble("aggressionDialogueInitMaxTime", options.aggressionDialogueInitMaxTime)) success = false;
        if (!RegisterDouble("aggressionDialogueCooldownFallback", options.aggressionDialogueCooldownFallback)) success = false;
        if (!RegisterDouble("aggressionDialogueCooldown", options.aggressionDialogueCooldown)) success = false;
        if (!RegisterFloat("aggressionRequiredGrabTimeLow", options.aggressionRequiredGrabTimeLow)) success = false;
        if (!RegisterFloat("aggressionRequiredGrabTimeHigh", options.aggressionRequiredGrabTimeHigh)) success = false;
        if (!RegisterFloat("aggressionRequiredGrabTimeAssault", options.aggressionRequiredGrabTimeAssault)) success = false;
        if (!RegisterFloat("aggressionMaxAccumulatedGrabTime", options.aggressionMaxAccumulatedGrabTime)) success = false;
        if (!RegisterFloat("aggressionStopCombatAlarmDistance", options.aggressionStopCombatAlarmDistance)) success = false;
        if (!RegisterFloat("aggressionRequiredHandWithinHmdConeHalfAngle", options.aggressionRequiredHandWithinHmdConeHalfAngle)) success = false;
        if (!RegisterInt("aggressionMaxRelationshipRank", options.aggressionMaxRelationshipRank)) success = false;
        if (!ReadFormArray("aggressionLowTopicInfos", options.aggressionLowTopicInfos)) success = false;
        if (!ReadFormArray("aggressionHighTopicInfos", options.aggressionHighTopicInfos)) success = false;

        if (!RegisterBool("doSpeedReduction", options.doSpeedReduction)) success = false;
        if (!RegisterFloat("smallRaceSpeedReduction", options.smallRaceSpeedReduction)) success = false;
        if (!RegisterFloat("mediumRaceSpeedReduction", options.mediumRaceSpeedReduction)) success = false;
        if (!RegisterFloat("largeRaceSpeedReduction", options.largeRaceSpeedReduction)) success = false;
        if (!RegisterFloat("extraLargeRaceSpeedReduction", options.extraLargeRaceSpeedReduction)) success = false;
        if (!RegisterFloat("maxSpeedReduction", options.maxSpeedReduction)) success = false;
        if (!RegisterFloat("speedReductionHealthInfluence", options.speedReductionHealthInfluence)) success = false;
        if (!RegisterFloat("followerSpeedReductionMultiplier", options.followerSpeedReductionMultiplier)) success = false;
        if (!RegisterDouble("slowMovementFadeOutTime", options.slowMovementFadeOutTime)) success = false;

        if (!RegisterBool("followersSkipStaminaCost", options.followersSkipStaminaCost)) success = false;
        if (!RegisterBool("playSoundOnGrabStaminaDepletion", options.playSoundOnGrabStaminaDepletion)) success = false;
        if (!RegisterFloat("grabbedActorStaminaCost", options.grabbedActorStaminaCost)) success = false;
        if (!RegisterFloat("grabbedActorHostileStaminaCost", options.grabbedActorHostileStaminaCost)) success = false;
        if (!RegisterFloat("grabbedActorStaminaCostHealthInfluence", options.grabbedActorStaminaCostHealthInfluence)) success = false;
        if (!RegisterInt("grabbedstaminaDrainMaxRelationshipRank", options.grabbedstaminaDrainMaxRelationshipRank)) success = false;

        if (!RegisterFloat("maxHealthToConsiderActorAsSmall", options.maxHealthToConsiderActorAsSmall)) success = false;
        if (!ReadStringSet("smallIgnoreRaces", options.smallIgnoreRaces)) success = false;

        if (!RegisterBool("ragdollOnGrab", options.ragdollOnGrab)) success = false;
        if (!RegisterBool("ragdollSmallRacesOnGrab", options.ragdollSmallRacesOnGrab)) success = false;
        if (!RegisterFloat("ragdollHealthThreshold", options.ragdollHealthThreshold)) success = false;
        if (!RegisterBool("ragdollOnYank", options.ragdollOnYank)) success = false;
        if (!RegisterBool("requireTwoHandsToYank", options.requireTwoHandsToYank)) success = false;
        if (!RegisterFloat("ragdollAggressionImpact", options.ragdollAggressionImpact)) success = false;
        if (!RegisterFloat("yankRequiredHandSpeedRoomspace", options.yankRequiredHandSpeedRoomspace)) success = false;
        if (!RegisterBool("playRagdollSound", options.playRagdollSound)) success = false;
        if (!RegisterBool("ragdollOnFootYank", options.ragdollOnFootYank)) success = false;
        if (!RegisterFloat("yankStaminaCost", options.yankStaminaCost)) success = false;
        if (!RegisterFloat("yankHostileStaminaCost", options.yankHostileStaminaCost)) success = false;
        if (!RegisterFloat("footYankStaminaCost", options.footYankStaminaCost)) success = false;
        if (!RegisterDouble("yankTwoHandedTimeWindow", options.yankTwoHandedTimeWindow)) success = false;
        if (!RegisterBool("disableGrabbedActorMovementWhenFootHeld", options.disableGrabbedActorMovementWhenFootHeld)) success = false;
        if (!RegisterDouble("footYankCooldown", options.footYankCooldown)) success = false;
        if (!RegisterFloat("footYankRequiredStressAmount", options.footYankRequiredStressAmount)) success = false;
        if (!RegisterFloat("yankImpulseDecayExponent", options.yankImpulseDecayExponent)) success = false;
        if (!RegisterInt("yankImpulseBoneRadius", options.yankImpulseBoneRadius)) success = false;
        if (!RegisterInt("ragdollSoundFallbackDialogueSubtype", options.ragdollSoundFallbackDialogueSubtype)) success = false;
        if (!ReadFormArray("ragdollTopicInfos", options.ragdollTopicInfos)) success = false;

        if (!RegisterFloat("yankImpulseHorizontalMultiplier", options.yankImpulseHorizontalMultiplier)) success = false;
        if (!RegisterFloat("yankImpulseUpwardsMultiplier", options.yankImpulseUpwardsMultiplier)) success = false;
        if (!RegisterFloat("yankImpulseDownwardsMultiplier", options.yankImpulseDownwardsMultiplier)) success = false;

        if (!RegisterBool("doGrabbedActorMovement", options.doGrabbedActorMovement)) success = false;
        if (!RegisterBool("allowMotionDrivenDuringTransitionToMoveableState", options.allowMotionDrivenDuringTransitionToMoveableState)) success = false;
        if (!RegisterBool("doForcefulBumpWhenMotionDrivenNotPossible", options.doForcefulBumpWhenMotionDrivenNotPossible)) success = false;
        if (!RegisterFloat("grabbedActorMovementAngleStartThreshold", options.grabbedActorMovementAngleStartThreshold)) success = false;
        if (!RegisterFloat("grabbedActorMovementAngleStopThreshold", options.grabbedActorMovementAngleStopThreshold)) success = false;
        if (!RegisterFloat("grabbedActorMovementTwoHandedRotationSpeed", options.grabbedActorMovementTwoHandedRotationSpeed)) success = false;
        if (!RegisterFloat("grabbedActorMovementNoStrafeLateralStartAngle", options.grabbedActorMovementNoStrafeLateralStartAngle)) success = false;
        if (!RegisterFloat("grabbedActorMovementNoStrafeLateralStopAngle", options.grabbedActorMovementNoStrafeLateralStopAngle)) success = false;
        if (!RegisterFloat("grabbedActorMovementNoStrafeStartOffset", options.grabbedActorMovementNoStrafeStartOffset)) success = false;
        if (!RegisterFloat("grabbedActorMovementNoStrafeStopOffset", options.grabbedActorMovementNoStrafeStopOffset)) success = false;
        if (!RegisterFloat("grabbedActorMovementNoStrafeMinAngleForAnim", options.grabbedActorMovementNoStrafeMinAngleForAnim)) success = false;
        if (!RegisterFloat("grabbedActorMovementNoStrafeHeadingSpeedNoAnim", options.grabbedActorMovementNoStrafeHeadingSpeedNoAnim)) success = false;
        if (!RegisterFloat("grabbedActorMovementNoStrafeHeadingSpeed", options.grabbedActorMovementNoStrafeHeadingSpeed)) success = false;
        if (!RegisterFloat("grabbedActorMovementNoStrafeMoveSpeed", options.grabbedActorMovementNoStrafeMoveSpeed)) success = false;
        if (!RegisterFloat("grabbedActorMovementNoStrafeTargetHandPosUpdateSpeed", options.grabbedActorMovementNoStrafeTargetHandPosUpdateSpeed)) success = false;
        if (!RegisterFloat("grabbedActorMovementPlayerDirectionHeadingSpeed", options.grabbedActorMovementPlayerDirectionHeadingSpeed)) success = false;
        if (!RegisterFloat("grabbedActorMovementRagdollOffsetInfluence", options.grabbedActorMovementRagdollOffsetInfluence)) success = false;
        if (!RegisterFloat("grabbedActorMovementPlayerMovementInfluence", options.grabbedActorMovementPlayerMovementInfluence)) success = false;
        if (!RegisterFloat("grabbedActorMovementPlayerSmoothingTime", options.grabbedActorMovementPlayerSmoothingTime)) success = false;
        if (!RegisterFloat("grabbedActorMovementActorSmoothingTime", options.grabbedActorMovementActorSmoothingTime)) success = false;
        if (!RegisterFloat("grabbedActorMovementStartThreshold", options.grabbedActorMovementStartThreshold)) success = false;
        if (!RegisterFloat("grabbedActorMovementStopThreshold", options.grabbedActorMovementStopThreshold)) success = false;
        if (!RegisterFloat("grabbedActorMovementStartThresholdTwoHanded", options.grabbedActorMovementStartThresholdTwoHanded)) success = false;
        if (!RegisterFloat("grabbedActorMovementStopThresholdTwoHanded", options.grabbedActorMovementStopThresholdTwoHanded)) success = false;
        if (!RegisterFloat("grabbedActorMovementMinPlayerMoveAmtToForceTranslation", options.grabbedActorMovementMinPlayerMoveAmtToForceTranslation)) success = false;
        if (!RegisterFloat("grabbedActorMovementSpeedDirectionCutoff", options.grabbedActorMovementSpeedDirectionCutoff)) success = false;
        if (!RegisterFloat("grabbedActorMovementMinPlayerMoveAmtForHeading", options.grabbedActorMovementMinPlayerMoveAmtForHeading)) success = false;
        if (!RegisterFloat("grabbedActorMovementPlayerDirectionHeadingForwardThreshold", options.grabbedActorMovementPlayerDirectionHeadingForwardThreshold)) success = false;

        if (!RegisterBool("grabbedActorMovementOverwriteParams", options.grabbedActorMovementOverwriteParams)) success = false;
        if (!RegisterFloat("grabbedActorMovementOverwriteParamAcceleration", options.grabbedActorMovementOverwriteParamAcceleration)) success = false;
        if (!RegisterFloat("grabbedActorMovementOverwriteParamDeceleration", options.grabbedActorMovementOverwriteParamDeceleration)) success = false;
        if (!RegisterFloat("grabbedActorMovementOverwriteParamRotationPercent", options.grabbedActorMovementOverwriteParamRotationPercent)) success = false;
        if (!RegisterFloat("grabbedActorMovementOverwriteParamAngleAcceleration", options.grabbedActorMovementOverwriteParamAngleAcceleration)) success = false;

        if (!RegisterFloat("grabbedActorMovementZeroSpeedThreshold", options.grabbedActorMovementZeroSpeedThreshold)) success = false;
        if (!RegisterDouble("grabbedActorMovementHoldZeroSpeedTime", options.grabbedActorMovementHoldZeroSpeedTime)) success = false;

        if (!RegisterBool("zeroOutRootTranslationDuringGrabbedActorMovement", options.zeroOutRootTranslationDuringGrabbedActorMovement)) success = false;

        if (!RegisterBool("doContinuousSlerp", options.doContinuousSlerp)) success = false;

        if (!RegisterFloat("collisionDamageMinSpeedPlayerInflicted", options.collisionDamageMinSpeedPlayerInflicted)) success = false;
        if (!RegisterFloat("collisionDamageMinMassPlayerInflicted", options.collisionDamageMinMassPlayerInflicted)) success = false;
        if (!RegisterBool("damageHittingObjectOnPhysicalHit", options.damageHittingObjectOnPhysicalHit)) success = false;
        if (!RegisterFloat("hittingObjectSelfDamage", options.hittingObjectSelfDamage)) success = false;

        if (!RegisterBool("doWarp", options.doWarp)) success = false;
        if (!RegisterBool("disableWarpWhenGettingUp", options.disableWarpWhenGettingUp)) success = false;
        if (!RegisterFloat("maxAllowedDistBeforeWarp", options.maxAllowedDistBeforeWarp)) success = false;
        if (!RegisterDouble("warpDisableActorTime", options.warpDisableActorTime)) success = false;

        if (!RegisterDouble("disableActorOnSetPositionTime", options.disableActorOnSetPositionTime)) success = false;
        if (!RegisterDouble("disableActorOnSetPositionTimeJitter", options.disableActorOnSetPositionTimeJitter)) success = false;

        if (!RegisterFloat("hierarchyGain", options.hierarchyGain)) success = false;
        if (!RegisterFloat("velocityGain", options.velocityGain)) success = false;
        if (!RegisterFloat("positionGain", options.positionGain)) success = false;

        if (!RegisterFloat("poweredControllerOnFraction", options.poweredControllerOnFraction)) success = false;

        if (!RegisterFloat("poweredMaxForce", options.poweredMaxForce)) success = false;
        if (!RegisterFloat("poweredTau", options.poweredTau)) success = false;
        if (!RegisterFloat("poweredDaming", options.poweredDaming)) success = false;
        if (!RegisterFloat("poweredProportionalRecoveryVelocity", options.poweredProportionalRecoveryVelocity)) success = false;
        if (!RegisterFloat("poweredConstantRecoveryVelocity", options.poweredConstantRecoveryVelocity)) success = false;

        if (!RegisterFloat("getUpMaxForce", options.getUpMaxForce)) success = false;
        if (!RegisterFloat("getUpTau", options.getUpTau)) success = false;
        if (!RegisterFloat("getUpDaming", options.getUpDaming)) success = false;
        if (!RegisterFloat("getUpProportionalRecoveryVelocity", options.getUpProportionalRecoveryVelocity)) success = false;
        if (!RegisterFloat("getUpConstantRecoveryVelocity", options.getUpConstantRecoveryVelocity)) success = false;

        if (!RegisterFloat("ragdollBoneMaxLinearVelocity", options.ragdollBoneMaxLinearVelocity)) success = false;
        if (!RegisterFloat("ragdollBoneMaxAngularVelocity", options.ragdollBoneMaxAngularVelocity)) success = false;

        if (!RegisterBool("disableCollisionSoundsWhenGettingUp", options.disableCollisionSoundsWhenGettingUp)) success = false;
        if (!RegisterDouble("getUpDisableCollisionSoundsTime", options.getUpDisableCollisionSoundsTime)) success = false;

        if (!RegisterBool("overrideSoundVelForRagdollCollisions", options.overrideSoundVelForRagdollCollisions)) success = false;
        if (!RegisterFloat("ragdollSoundVel", options.ragdollSoundVel)) success = false;

        if (!RegisterFloat("playerVsBipedInteractionImpulseMultiplier", options.playerVsBipedInteractionImpulseMultiplier)) success = false;
        if (!RegisterBool("dontCollidePlayerWithSmallRaces", options.dontCollidePlayerWithSmallRaces)) success = false;
        if (!RegisterInt("dontPushPlayerMaxRaceSize", options.dontPushPlayerMaxRaceSize)) success = false;

        if (!RegisterBool("stopRagdollNonSelfCollisionForCloseActors", options.stopRagdollNonSelfCollisionForCloseActors)) success = false;
        if (!RegisterFloat("closeActorMinDistance", options.closeActorMinDistance)) success = false;

        if (!RegisterBool("stopRagdollNonSelfCollisionForActorsWithVehicle", options.stopRagdollNonSelfCollisionForActorsWithVehicle)) success = false;

        if (!RegisterBool("stopAggressionForCloseActors", options.stopAggressionForCloseActors)) success = false;
        if (!RegisterBool("stopAggressionForActorsWithVehicle", options.stopAggressionForActorsWithVehicle)) success = false;

        if (!RegisterBool("enableBipedBipedCollision", options.enableBipedBipedCollision)) success = false;
        if (!RegisterBool("enableBipedBipedCollisionNoCC", options.enableBipedBipedCollisionNoCC)) success = false;
        if (!RegisterBool("doBipedSelfCollision", options.doBipedSelfCollision)) success = false;
        if (!RegisterBool("doBipedSelfCollisionForNPCs", options.doBipedSelfCollisionForNPCs)) success = false;
        if (!RegisterBool("doBipedNonSelfCollision", options.doBipedNonSelfCollision)) success = false;
        if (!RegisterBool("enableBipedDeadBipCollision", options.enableBipedDeadBipCollision)) success = false;
        if (!RegisterBool("enablePlayerBipedCollision", options.enablePlayerBipedCollision)) success = false;
        if (!RegisterBool("disableBipedCollisionWithWorld", options.disableBipedCollisionWithWorld)) success = false;
        if (!RegisterBool("enableBipedClutterCollision", options.enableBipedClutterCollision)) success = false;
        if (!RegisterBool("enableBipedWeaponCollision", options.enableBipedWeaponCollision)) success = false;
        if (!RegisterBool("enableBipedPropsCollision", options.enableBipedPropsCollision)) success = false;
        if (!RegisterBool("enableBipedTrapCollision", options.enableBipedTrapCollision)) success = false;
        if (!RegisterBool("enableBipedSpellCollision", options.enableBipedSpellCollision)) success = false;
        if (!RegisterBool("enableBipedProjectileCollision", options.enableBipedProjectileCollision)) success = false;
        if (!RegisterBool("disableBipedClutterCollisionWithNonMoveableObjects", options.disableBipedClutterCollisionWithNonMoveableObjects)) success = false;
        if (!RegisterBool("disableGravityForActiveRagdolls", options.disableGravityForActiveRagdolls)) success = false;
        if (!RegisterBool("loosenRagdollContraintsToMatchPose", options.loosenRagdollContraintsToMatchPose)) success = false;
        if (!RegisterBool("loosenRagdollConstraintPivots", options.loosenRagdollConstraintPivots)) success = false;
        if (!RegisterBool("convertHingeConstraintsToRagdollConstraints", options.convertHingeConstraintsToRagdollConstraints)) success = false;
        if (!RegisterBool("copyFootIkToPoseTrack", options.copyFootIkToPoseTrack)) success = false;
        if (!RegisterBool("disableCullingForActiveRagdolls", options.disableCullingForActiveRagdolls)) success = false;
        if (!RegisterBool("forceGenerateForActiveRagdolls", options.forceGenerateForActiveRagdolls)) success = false;
        if (!RegisterBool("forceAnimationUpdateForActiveActors", options.forceAnimationUpdateForActiveActors)) success = false;
        if (!RegisterBool("disableClutterVsCharacterControllerCollisionForActiveActors", options.disableClutterVsCharacterControllerCollisionForActiveActors)) success = false;
        if (!RegisterBool("doClutterVsBipedCollisionDamage", options.doClutterVsBipedCollisionDamage)) success = false;
        if (!RegisterBool("showCollisionDamageHitFx", options.showCollisionDamageHitFx)) success = false;
        if (!RegisterBool("forceAnimPose", options.forceAnimPose)) success = false;
        if (!RegisterBool("forceAnimPoseNoLookAt", options.forceAnimPoseNoLookAt)) success = false;
        if (!RegisterBool("forceRagdollPose", options.forceRagdollPose)) success = false;
        if (!RegisterBool("doBlending", options.doBlending)) success = false;
        if (!RegisterBool("applyImpulseOnHit", options.applyImpulseOnHit)) success = false;
        if (!RegisterBool("useHandVelocityForStabHitDirection", options.useHandVelocityForStabHitDirection)) success = false;
        if (!RegisterBool("disableHitIfSheathed", options.disableHitIfSheathed)) success = false;
        if (!RegisterBool("seamlessFurnitureTransition", options.seamlessFurnitureTransition)) success = false;
        if (!RegisterBool("disableConstraintMotorsOnFurnitureExit", options.disableConstraintMotorsOnFurnitureExit)) success = false;
        if (!RegisterBool("disableConstraints", options.disableConstraints)) success = false;

        if (!RegisterBool("applyRigidBodyTWhenReadingRigidBodies", options.applyRigidBodyTWhenReadingRigidBodies)) success = false;
        if (!RegisterBool("applyRigidBodyTWhenWritingRigidBodies", options.applyRigidBodyTWhenWritingRigidBodies)) success = false;
        if (!RegisterBool("dontRestrictBoneLengthsWhenMappingFromRagdollToAnim", options.dontRestrictBoneLengthsWhenMappingFromRagdollToAnim)) success = false;
        if (!RegisterBool("dontRestrictBoneLengthsWhenMappingFromAnimToRagdoll", options.dontRestrictBoneLengthsWhenMappingFromAnimToRagdoll)) success = false;
        if (!RegisterBool("processRagdolledActors", options.processRagdolledActors)) success = false;
        if (!RegisterBool("activateActorsOnAdd", options.activateActorsOnAdd)) success = false;
        if (!RegisterBool("graduallyLoosenConstraintsWhileRagdolled", options.graduallyLoosenConstraintsWhileRagdolled)) success = false;

        if (!RegisterFloat("loosenConstraintsSpeedLinearStart", options.loosenConstraintsSpeedLinearStart)) success = false;
        if (!RegisterFloat("loosenConstraintsSpeedLinearEnd", options.loosenConstraintsSpeedLinearEnd)) success = false;
        if (!RegisterFloat("loosenConstraintsSpeedAngularStart", options.loosenConstraintsSpeedAngularStart)) success = false;
        if (!RegisterFloat("loosenConstraintsSpeedAngularEnd", options.loosenConstraintsSpeedAngularEnd)) success = false;
        if (!RegisterDouble("loosenConstraintsRampUpTime", options.loosenConstraintsRampUpTime)) success = false;
        if (!RegisterFloat("loosenConstraintsActivateDeltaThreshold", options.loosenConstraintsActivateDeltaThreshold)) success = false;

        if (!RegisterBool("fixupSkeletonMappings", options.fixupSkeletonMappings)) success = false;
        if (!RegisterBool("applyNifSkeletonShift", options.applyNifSkeletonShift)) success = false;

        if (!RegisterBool("dontResetPitchRollWhenGettingUp", options.dontResetPitchRollWhenGettingUp)) success = false;
        if (!RegisterBool("preventGetUpWhenRagdollIsGrabbed", options.preventGetUpWhenRagdollIsGrabbed)) success = false;
        if (!RegisterBool("resetKnockedDownTimerWhenRagdollIsGrabbed", options.resetKnockedDownTimerWhenRagdollIsGrabbed)) success = false;
        if (!RegisterBool("resetFallStateWhenRagdollIsGrabbed", options.resetFallStateWhenRagdollIsGrabbed)) success = false;
        if (!RegisterBool("dontRemoveRagdollWhenDoneGettingUp", options.dontRemoveRagdollWhenDoneGettingUp)) success = false;
        if (!RegisterFloat("getUpMinTimeRagdolled", options.getUpMinTimeRagdolled)) success = false;

        if (!RegisterFloat("hitImpulseBaseStrength", options.hitImpulseBaseStrength)) success = false;
        if (!RegisterFloat("hitImpulseProportionalStrength", options.hitImpulseProportionalStrength)) success = false;
        if (!RegisterFloat("hitImpulseMassExponent", options.hitImpulseMassExponent)) success = false;

        if (!RegisterFloat("powerAttackImpulseMultiplier", options.powerAttackImpulseMultiplier)) success = false;
        if (!RegisterFloat("fatalHitImpulseMultiplier", options.fatalHitImpulseMultiplier)) success = false;
        if (!RegisterFloat("ragdolledHitImpulseMultiplier", options.ragdolledHitImpulseMultiplier)) success = false;

        if (!RegisterFloat("hitImpulseMinStrength", options.hitImpulseMinStrength)) success = false;
        if (!RegisterFloat("hitImpulseMaxStrength", options.hitImpulseMaxStrength)) success = false;
        if (!RegisterFloat("hitImpulseMaxVelocity", options.hitImpulseMaxVelocity)) success = false;

        if (!RegisterFloat("hitImpulseDownwardsMultiplier", options.hitImpulseDownwardsMultiplier)) success = false;

        if (!RegisterFloat("hitSwingSpeedThreshold", options.hitSwingSpeedThreshold)) success = false;
        if (!RegisterFloat("hitSwingImpulseMult", options.hitSwingImpulseMult)) success = false;

        if (!RegisterFloat("hitStabDirectionThreshold", options.hitStabDirectionThreshold)) success = false;
        if (!RegisterFloat("hitStabSpeedThreshold", options.hitStabSpeedThreshold)) success = false;
        if (!RegisterFloat("hitStabImpulseMult", options.hitStabImpulseMult)) success = false;

        if (!RegisterFloat("hitPunchDirectionThreshold", options.hitPunchDirectionThreshold)) success = false;
        if (!RegisterFloat("hitPunchSpeedThreshold", options.hitPunchSpeedThreshold)) success = false;
        if (!RegisterFloat("hitPunchImpulseMult", options.hitPunchImpulseMult)) success = false;

        if (!RegisterFloat("hitRequiredHandSpeedRoomspace", options.hitRequiredHandSpeedRoomspace)) success = false;

        if (!RegisterFloat("hitImpulseDecayMult1", options.hitImpulseDecayMult1)) success = false;
        if (!RegisterFloat("hitImpulseDecayMult2", options.hitImpulseDecayMult2)) success = false;
        if (!RegisterFloat("hitImpulseDecayMult3", options.hitImpulseDecayMult3)) success = false;

        if (!RegisterBool("playMeleeWorldImpactSounds", options.playMeleeWorldImpactSounds)) success = false;
        if (!RegisterBool("playMeleeImpactEffects", options.playMeleeImpactEffects)) success = false;

        if (!RegisterBool("preventActorSelfHits", options.preventActorSelfHits)) success = false;

        if (!RegisterFloat("controllerVelocitySmoothingTime", options.controllerVelocitySmoothingTime)) success = false;
        if (!RegisterFloat("controllerAngularVelocityTrackingTime", options.controllerAngularVelocityTrackingTime)) success = false;

        if (!RegisterBool("enableWeaponBash", options.enableWeaponBash)) success = false;
        if (!RegisterBool("failBashWhenOutOfStamina", options.failBashWhenOutOfStamina)) success = false;
        if (!RegisterFloat("weaponBashMaxHandToHitDistance", options.weaponBashMaxHandToHitDistance)) success = false;
        if (!RegisterFloat("weaponBashWeaponInHmdDirectionThreshold", options.weaponBashWeaponInHmdDirectionThreshold)) success = false;

        if (!RegisterFloat("swingFailedRumbleIntensity", options.swingFailedRumbleIntensity)) success = false;
        if (!RegisterFloat("swingFailedRumbleDuration", options.swingFailedRumbleDuration)) success = false;

        if (!RegisterFloat("swingLinearVelocityThreshold", options.swingLinearVelocityThreshold)) success = false;
        if (!RegisterFloat("swingDownwardsSpeedMultipler", options.swingDownwardsSpeedMultipler)) success = false;
        if (!RegisterFloat("forwardsPowerAttackStickForwardThreshold", options.forwardsPowerAttackStickForwardThreshold)) success = false;
        if (!RegisterFloat("swingRequiredHandHmdDirection", options.swingRequiredHandHmdDirection)) success = false;
        if (!RegisterFloat("swingCooldown", options.swingCooldown)) success = false;
        if (!RegisterFloat("swingDuration", options.swingDuration)) success = false;

        if (!RegisterInt("swingSkipAnimFrames", options.swingSkipAnimFrames)) success = false;
        if (!RegisterInt("swingSkipAnimFramesBash", options.swingSkipAnimFramesBash)) success = false;
        if (!RegisterFloat("skipAnimationDeltaTime", options.skipAnimationDeltaTime)) success = false;

        if (!RegisterBool("spoofbAllowRotationDuringSwing", options.spoofbAllowRotationDuringSwing)) success = false;
        if (!RegisterBool("spoofIsBashingDuringSwing", options.spoofIsBashingDuringSwing)) success = false;

        if (!RegisterBool("resizePlayerCharController", options.resizePlayerCharController)) success = false;
        if (!RegisterBool("adjustPlayerCharControllerBottomRingHeightToMaintainSlope", options.adjustPlayerCharControllerBottomRingHeightToMaintainSlope)) success = false;
        if (!RegisterFloat("playerCharControllerBottomRingMaxHeightAdjustment", options.playerCharControllerBottomRingMaxHeightAdjustment)) success = false;
        if (!RegisterBool("resizePlayerCapsule", options.resizePlayerCapsule)) success = false;
        if (!RegisterBool("centerPlayerCapsule", options.centerPlayerCapsule)) success = false;
        if (!RegisterFloat("playerCharControllerRadius", options.playerCharControllerRadius)) success = false;
        if (!RegisterFloat("playerCapsuleRadius", options.playerCapsuleRadius)) success = false;

        if (!RegisterFloat("playerActorCollisionPushVelocityMin", options.playerActorCollisionPushVelocityMin)) success = false;
        if (!RegisterFloat("playerActorCollisionPushVelocityMax", options.playerActorCollisionPushVelocityMax)) success = false;
        if (!RegisterFloat("playerActorCollisionPushDuration", options.playerActorCollisionPushDuration)) success = false;
        if (!RegisterFloat("playerActorCollisionMoveRestrictionDuration", options.playerActorCollisionMoveRestrictionDuration)) success = false;
        if (!RegisterFloat("playerActorCollisionPushMinIntersectDistance", options.playerActorCollisionPushMinIntersectDistance)) success = false;
        if (!RegisterFloat("playerActorCollisionPushMaxIntersectDistance", options.playerActorCollisionPushMaxIntersectDistance)) success = false;
        if (!RegisterBool("playerActorCollisionAlwaysPush", options.playerActorCollisionAlwaysPush)) success = false;
        if (!RegisterFloat("playerActorCollisionPhaseThroughMinIntersectDistance", options.playerActorCollisionPhaseThroughMinIntersectDistance)) success = false;
        if (!RegisterFloat("playerActorCollisionPhaseThroughMinIntersectDistanceInCombat", options.playerActorCollisionPhaseThroughMinIntersectDistanceInCombat)) success = false;
        if (!RegisterBool("playerActorCollisionDisableLookAt", options.playerActorCollisionDisableLookAt)) success = false;
        if (!RegisterFloat("playerActorCollisionDisableLookAtDuration", options.playerActorCollisionDisableLookAtDuration)) success = false;
        if (!RegisterFloat("playerActorCollisionPhaseThroughAlphaMult", options.playerActorCollisionPhaseThroughAlphaMult)) success = false;

        if (!RegisterBool("convertThirdPersonWeaponToFadeNodes", options.convertThirdPersonWeaponToFadeNodes)) success = false;
        if (!RegisterFloat("playerMeleeCollisionDisabledWeaponAlpha", options.playerMeleeCollisionDisabledWeaponAlpha)) success = false;

        if (!RegisterBool("convertNonRagdollBipedObjectsToDeadBip", options.convertNonRagdollBipedObjectsToDeadBip)) success = false;

        if (!RegisterBool("removeActiveActorsOnLoad", options.removeActiveActorsOnLoad)) success = false;

        if (!RegisterBool("hitAnyMoveableObjects", options.hitAnyMoveableObjects)) success = false;
        if (!RegisterBool("hitAnyStaticObjects", options.hitAnyStaticObjects)) success = false;

        if (!RegisterBool("forceDontIgnoreCyclicBlendTransitionEvents", options.forceDontIgnoreCyclicBlendTransitionEvents)) success = false;
        if (!RegisterBool("allowCyclicFreezeFromCrossBlend", options.allowCyclicFreezeFromCrossBlend)) success = false;
        if (!RegisterBool("forceContinueSelfTransitionForCyclicBlends", options.forceContinueSelfTransitionForCyclicBlends)) success = false;

        if (!ReadStringSet("additionalSelfCollisionRaces", Config::options.additionalSelfCollisionRaces)) success = false;
        if (!ReadStringSet("excludeRaces", Config::options.excludeRaces)) success = false;
        if (!ReadStringSet("aggressionExcludeRaces", Config::options.aggressionExcludeRaces)) success = false;
        if (!ReadStringSet("disableConstraintsRaces", Config::options.disableConstraintsRaces)) success = false;
        if (!ReadStringSet("footNodeNames", Config::options.footNodeNames)) success = false;

        RegisterFloat("dummyFloat0", options.dummyFloat0, false);
        RegisterFloat("dummyFloat1", options.dummyFloat1, false);
        RegisterFloat("dummyFloat2", options.dummyFloat2, false);
        RegisterFloat("dummyFloat3", options.dummyFloat3, false);
        RegisterFloat("dummyFloat4", options.dummyFloat4, false);

        RegisterInt("dummyInt0", options.dummyInt0, false);
        RegisterInt("dummyInt1", options.dummyInt1, false);
        RegisterInt("dummyInt2", options.dummyInt2, false);
        RegisterInt("dummyInt3", options.dummyInt3, false);
        RegisterInt("dummyInt4", options.dummyInt4, false);

        g_registrationComplete = true;

        return success;
    }

    bool ReloadIfModified()
    {
        namespace fs = std::filesystem;

        static long long lastModifiedConfigTime = 0;

        const std::string &path = GetConfigPath();
        auto ftime = fs::last_write_time(path);
        auto time = ftime.time_since_epoch().count();
        if (time > lastModifiedConfigTime) {
            lastModifiedConfigTime = time;

            // Reload config if file has been modified since we last read it
            if (Config::ReadConfigOptions()) {
                _MESSAGE("Successfully reloaded config parameters");
            }
            else {
                _WARNING("[WARNING] Failed to reload config options");
            }

            return true;
        }

        return false;
    }

    const std::string &GetConfigPath()
    {
        static std::string s_configPath;

        if (s_configPath.empty()) {
            std::string	runtimePath = GetRuntimeDirectory();
            if (!runtimePath.empty()) {
                s_configPath = runtimePath + "Data\\SKSE\\Plugins\\activeragdoll.ini";

                _MESSAGE("config path = %s", s_configPath.c_str());
            }
        }

        return s_configPath;
    }

    std::string GetConfigOption(const char *section, const char *key)
    {
        std::string	result;

        const std::string &configPath = GetConfigPath();
        if (!configPath.empty()) {
            static char resultBuf[4096];
            resultBuf[0] = 0;

            UInt32	resultLen = GetPrivateProfileString(section, key, NULL, resultBuf, sizeof(resultBuf), configPath.c_str());

            result = resultBuf;
        }

        return result;
    }

    bool GetConfigOptionDouble(const char *section, const char *key, double *out)
    {
        std::string	data = GetConfigOption(section, key);
        if (data.empty())
            return false;

        *out = std::stod(data);
        return true;
    }

    bool GetConfigOptionFloat(const char *section, const char *key, float *out)
    {
        std::string	data = GetConfigOption(section, key);
        if (data.empty())
            return false;

        *out = std::stof(data);
        return true;
    }

    bool GetConfigOptionInt(const char *section, const char *key, int *out)
    {
        std::string	data = GetConfigOption(section, key);
        if (data.empty())
            return false;

        *out = std::stoi(data);
        return true;
    }

    bool GetConfigOptionBool(const char *section, const char *key, bool *out)
    {
        std::string	data = GetConfigOption(section, key);
        if (data.empty())
            return false;

        int val = std::stoi(data);
        if (val == 1) {
            *out = true;
            return true;
        }
        else if (val == 0) {
            *out = false;
            return true;
        }
        else {
            return false;
        }
    }
}
