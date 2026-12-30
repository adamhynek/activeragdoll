#pragma once

#include <set>

#include "skse64/NiNodes.h"
#include "skse64/GameData.h"


namespace Config {
    struct Options {
        int logLevel = IDebugLog::kLevel_Message;

        float activeRagdollStartDistance = 50.f;
        float activeRagdollEndDistance = 60.f;

        bool requireFullPowerAttackStamina = false;
        bool requireFullBashStamina = false;

        bool skipRootCalculations = false;

        bool blendWhenGettingUp = false;
        double getUpBlendInTime = 0.3;

        bool blendInWhenAddingToWorld = true;
        double blendInTime = 0.075;
        double addToWorldSnapTime = 0.1;

        bool knockDownAfterBuggedGetUp = true;
        bool enableForcedOrientationUpdate = true;

        bool fadeInComputedWorldFromModel = true;
        bool fadeOutComputedWorldFromModel = true;
        double computeWorldFromModelFadeInTime = 0.5;
        double computeWorldFromModelFadeOutTime = 0.3;

        double hitCooldownTimeStoppedColliding = 0.25;
        double hitCooldownTimeFallback = 1.5;
        double hitCooldownTimeUntilWeaponFade = 0.35;
        double physicsHitRecoveryTime = 0.01;

        double thrownObjectLingerTime = 5.0;
        double thrownObjectIgnoreHitTime = 0.4;
        double droppedActorIgnoreCollisionTime = 0.2;

        double worldChangedWaitTime = 4.0;
        int minFramesBetweenActorAdds = 3;

        bool disablePlayerFollowerCollision = false;
        bool disablePlayerSummonCollision = false;

        bool enableActorShove = true;
        bool disableShoveWhileWeaponsDrawn = true;
        bool enableShoveFromFurniture = true;
        float shoveStaggerMagnitude = 0.35f;
        float shoveStaminaCost = 40.f;
        float shoveSpeedThreshold = 2.5f;
        float shoveRumbleIntensity = 0.2f;
        float shoveRumbleDuration = 0.15f;
        float shoveAggressionImpact = 2.5f;
        double shoveCooldown = 2.0;
        double shoveCollisionCooldownTime = 0.7;
        double shoveWaitForBumpTimeBeforeStagger = 0.05;
        std::vector<UInt32> shoveTopicInfos = {
            0x0006CB2C, // Be careful!
            0x0006CB2D, // Hey, watch it!
            0x0006AE39, // What are you doing that for?
            0x0002A460, // Hey! Hands off!
            0x000142BA, // Watch what you're doing
            0x00023C19, // Watch it!
            0x00023C1A, // Hey, be careful!
        };

        bool enableBump = true;
        bool doAggression = true;
        bool followersSkipAggression = true;
        bool summonsSkipAggression = true;
        bool calmedActorsDontAccumulateAggression = true;
        bool stopUsingFurnitureOnHighAggression = true;
        bool dontDoAggressionWhileMenusAreOpen = true;
        double aggressionBumpCooldownTime = 2.0;
        double aggressionStopDelay = 10.0;
        double aggressionDialogueInitMaxTime = 0.2f;
        double aggressionDialogueCooldownFallback = 1.8;
        double aggressionDialogueCooldown = 0.25f;
        float aggressionRequiredGrabTimeLow = 0.5f;
        float aggressionRequiredGrabTimeHigh = 4.5f;
        float aggressionRequiredGrabTimeAssault = 9.f;
        float aggressionMaxAccumulatedGrabTime = 20.f;
        float aggressionStopCombatAlarmDistance = 1600.f;
        float aggressionRequiredHandWithinHmdConeHalfAngle = 65.f;
        int aggressionMaxRelationshipRank = 0; // Acquantaince
        std::vector<UInt32> aggressionLowTopicInfos = {
            0x0006CB2D, // Hey, watch it!
            0x0006CB2E, // Don't do that
            0x0006AE39, // What are you doing that for?
            0x0006CB30, // Keep your hands to yourself
            0x000142B7, // Hands off
            0x0002A460, // Hey! Hands off!
            0x000142BA, // Watch what you're doing
            0x000880DE, // Watch it there, brother - The Companions members only
            0x000880DF, // Watch it there, sister - The Companions members only
            0x00023C1C, // What are you doing?
            0x00023C19, // Watch it!
        };
        std::vector<UInt32> aggressionHighTopicInfos = {
            0x000BABE1, // I'm warning you, back off!
            0x000D3E92, // Get away from me
            0x000BABE0, // That's close enough
            0x0007038E, // What do you think you're doing?
            0x00023C18, // Stop that!
            0x000B9BF5, // Are you looking for a fight? - Civil War Soldiers only
            0x000D361B, // How dare you! - Female only
            0x00023C17, // What's the matter with you?
        };

        bool doSpeedReduction = true;
        float smallRaceSpeedReduction = 35.f;
        float mediumRaceSpeedReduction = 65.f;
        float largeRaceSpeedReduction = 75.f;
        float extraLargeRaceSpeedReduction = 85.f;
        float maxSpeedReduction = 85.f;
        float speedReductionHealthInfluence = 0.5f;
        float followerSpeedReductionMultiplier = 0.4f;
        double slowMovementFadeOutTime = 5.0;

        bool followersSkipStaminaCost = true;
        bool playSoundOnGrabStaminaDepletion = true;
        float grabbedActorStaminaCost = 3.f;
        float grabbedActorHostileStaminaCost = 10.f;
        float grabbedActorStaminaCostHealthInfluence = 0.8f;
        int grabbedstaminaDrainMaxRelationshipRank = 2; // Confidant

        float maxHealthToConsiderActorAsSmall = 6.f;
        std::set<std::string, std::less<>> smallIgnoreRaces = {
            "ElderRaceVampire",
        };

        bool ragdollOnGrab = true;
        bool ragdollSmallRacesOnGrab = true;
        float ragdollHealthThreshold = 0.f;
        float ragdollAggressionImpact = 10.f;
        bool ragdollOnYank = true;
        bool requireTwoHandsToYank = false;
        float yankRequiredHandSpeedRoomspace = 4.f;
        bool ragdollOnFootYank = true;
        float yankStaminaCost = 30.f;
        float yankHostileStaminaCost = 50.f;
        float footYankStaminaCost = 30.f;
        double yankTwoHandedTimeWindow = 0.25;
        bool disableGrabbedActorMovementWhenFootHeld = true;
        double footYankCooldown = 2.0;
        float footYankRequiredStressAmount = 22.f;
        float yankImpulseDecayExponent = 0.9f;
        int yankImpulseBoneRadius = 8;
        bool playRagdollSound = true;
        int ragdollSoundFallbackDialogueSubtype = 29;
        std::vector<UInt32> ragdollTopicInfos = {
            0x0006F41E, // Agh!
            0x00042ED2, // Oof!
            0x00042ED3, // Nargh!
            0x00042ED4, // Argh!
            0x00042ED5, // Weergh!
            0x00013EF7, // Yeagh!
            0x0003E249, // Gah!
            0x0003E24A, // Nargh!
            0x0003E24B, // Unf!
            0x0003E9A1, // Grrh!
            0x0003E9A2, // Nnh!
        };

        float yankImpulseHorizontalMultiplier = 0.45f;
        float yankImpulseUpwardsMultiplier = 0.35f;
        float yankImpulseDownwardsMultiplier = 0.35f;

        bool doGrabbedActorMovement = true;
        bool allowMotionDrivenDuringTransitionToMoveableState = true;
        bool doForcefulBumpWhenMotionDrivenNotPossible = true;
        float grabbedActorMovementAngleStartThreshold = 0.7f;
        float grabbedActorMovementAngleStopThreshold = 0.1f;
        float grabbedActorMovementTwoHandedRotationSpeed = 2.f;
        float grabbedActorMovementNoStrafeLateralStartAngle = 0.02f;
        float grabbedActorMovementNoStrafeLateralStopAngle= 0.005f;
        float grabbedActorMovementNoStrafeStartOffset= 15.f;
        float grabbedActorMovementNoStrafeStopOffset = 1.f;
        float grabbedActorMovementNoStrafeMinAngleForAnim = 0.14f;
        float grabbedActorMovementNoStrafeHeadingSpeedNoAnim = 0.075f;
        float grabbedActorMovementNoStrafeHeadingSpeed = 0.9f;
        float grabbedActorMovementNoStrafeMoveSpeed = 50.f;
        float grabbedActorMovementNoStrafeTargetHandPosUpdateSpeed = 3.f;
        float grabbedActorMovementPlayerDirectionHeadingSpeed = 2.f;
        float grabbedActorMovementRagdollOffsetInfluence = 8.0f;
        float grabbedActorMovementPlayerMovementInfluence = 0.8f;
        float grabbedActorMovementPlayerSmoothingTime = 0.15f;
        float grabbedActorMovementActorSmoothingTime = 0.3f;
        float grabbedActorMovementStartThreshold = 3.f;
        float grabbedActorMovementStopThreshold = 2.f;
        float grabbedActorMovementStartThresholdTwoHanded = 6.5f;
        float grabbedActorMovementStopThresholdTwoHanded = 3.5f;
        float grabbedActorMovementMinPlayerMoveAmtToForceTranslation = 0.001f;
        float grabbedActorMovementSpeedDirectionCutoff = 0.01f;
        float grabbedActorMovementMinPlayerMoveAmtForHeading = 0.1;
        float grabbedActorMovementPlayerDirectionHeadingForwardThreshold = 2.f;
        bool grabbedActorMovementOverwriteParams = true;
        float grabbedActorMovementOverwriteParamAcceleration = 10.f;
        float grabbedActorMovementOverwriteParamDeceleration = 10.f;
        float grabbedActorMovementOverwriteParamRotationPercent = 2.5f;
        float grabbedActorMovementOverwriteParamAngleAcceleration = 10.f;
        float grabbedActorMovementZeroSpeedThreshold = 45.f;
        double grabbedActorMovementHoldZeroSpeedTime = 0.35;

        bool zeroOutRootTranslationDuringGrabbedActorMovement = true;

        bool doContinuousSlerp = false;

        float collisionDamageMinSpeedPlayerInflicted = 400.f; // skyrim units
        float collisionDamageMinMassPlayerInflicted = 0.1f;
        bool damageHittingObjectOnPhysicalHit = true;
        float hittingObjectSelfDamage = 1.f;

        bool doWarp = true;
        bool disableWarpWhenGettingUp = true;
        float maxAllowedDistBeforeWarp = 3.f;
        double warpDisableActorTime = 3.0;

        double disableActorOnSetPositionTime = 2.5;
        double disableActorOnSetPositionTimeJitter = 2.5;

        float hierarchyGain = 0.6f;
        float velocityGain = 0.6f;
        float positionGain = 0.05f;

        float poweredControllerOnFraction = 0.05f;

        float poweredMaxForce = 500.f;
        float poweredTau = 0.8f;
        float poweredDaming = 1.0f;
        float poweredProportionalRecoveryVelocity = 5.f;
        float poweredConstantRecoveryVelocity = 0.2f;

        float getUpMaxForce = 0.f; // TODO: Make it non-zero for non-humans like skeevers...
        float getUpTau = 0.8f;
        float getUpDaming = 1.0f;
        float getUpProportionalRecoveryVelocity = 5.f;
        float getUpConstantRecoveryVelocity = 0.2f;

        float ragdollBoneMaxLinearVelocity = 500.f;
        float ragdollBoneMaxAngularVelocity = 500.f;

        bool disableCollisionSoundsWhenGettingUp = true;
        double getUpDisableCollisionSoundsTime = 0.5;

        bool overrideSoundVelForRagdollCollisions = true;
        float ragdollSoundVel = 1000000.f;

        float playerVsBipedInteractionImpulseMultiplier = 0.f;
        bool dontCollidePlayerWithSmallRaces = true;
        int dontPushPlayerMaxRaceSize = 1;

        bool stopRagdollNonSelfCollisionForCloseActors = true;
        float closeActorMinDistance = 2.f;
        bool stopRagdollNonSelfCollisionForActorsWithVehicle = true;

        bool stopAggressionForCloseActors = true;
        bool stopAggressionForActorsWithVehicle = true;

        bool enableBipedBipedCollision = true;
        bool enableBipedBipedCollisionNoCC = true;
        bool doBipedSelfCollision = true;
        bool doBipedSelfCollisionForNPCs = true;
        bool doBipedNonSelfCollision = true;
        bool enableBipedDeadBipCollision = false;
        bool enablePlayerBipedCollision = true;
        bool disableBipedCollisionWithWorld = true;
        bool enableBipedClutterCollision = true;
        bool enableBipedWeaponCollision = true;
        bool enableBipedPropsCollision = true;
        bool enableBipedTrapCollision = true;
        bool enableBipedSpellCollision = true;
        bool enableBipedProjectileCollision = true;
        bool disableBipedClutterCollisionWithNonMoveableObjects = true;
        bool disableGravityForActiveRagdolls = true;
        bool loosenRagdollContraintsToMatchPose = true;
        bool loosenRagdollConstraintPivots = true;
        bool convertHingeConstraintsToRagdollConstraints = true;
        bool copyFootIkToPoseTrack = true;
        bool disableCullingForActiveRagdolls = true;
        bool forceGenerateForActiveRagdolls = true;
        bool forceAnimationUpdateForActiveActors = true;
        bool disableClutterVsCharacterControllerCollisionForActiveActors = true;
        bool doClutterVsBipedCollisionDamage = true;
        bool showCollisionDamageHitFx = false;
        bool forceAnimPose = false;
        bool forceAnimPoseNoLookAt = false;
        bool forceRagdollPose = false;
        bool doBlending = true;
        bool applyImpulseOnHit = true;
        bool useHandVelocityForStabHitDirection = true;
        bool disableHitIfSheathed = true;
        bool seamlessFurnitureTransition = true;
        bool disableConstraintMotorsOnFurnitureExit = true;
        bool disableConstraints = false;

        bool applyRigidBodyTWhenReadingRigidBodies = true;
        bool applyRigidBodyTWhenWritingRigidBodies = true;
        bool dontRestrictBoneLengthsWhenMappingFromRagdollToAnim = false;
        bool dontRestrictBoneLengthsWhenMappingFromAnimToRagdoll = true;
        bool processRagdolledActors = true;
        bool activateActorsOnAdd = true;
        bool graduallyLoosenConstraintsWhileRagdolled = true;

        float loosenConstraintsSpeedLinearStart = 0.15f;
        float loosenConstraintsSpeedLinearEnd = 1.f;
        float loosenConstraintsSpeedAngularStart = 0.5f;
        float loosenConstraintsSpeedAngularEnd = 6.f;
        double loosenConstraintsRampUpTime = 0.7;
        float loosenConstraintsActivateDeltaThreshold = 0.001f;

        bool fixupSkeletonMappings = true;
        bool applyNifSkeletonShift = false;

        bool dontResetPitchRollWhenGettingUp = true;
        bool preventGetUpWhenRagdollIsGrabbed = true;
        bool resetKnockedDownTimerWhenRagdollIsGrabbed = true;
        bool resetFallStateWhenRagdollIsGrabbed = true;
        bool dontRemoveRagdollWhenDoneGettingUp = true;
        float getUpMinTimeRagdolled = 0.1f;

        float hitImpulseBaseStrength = 1.75f;
        float hitImpulseProportionalStrength = -0.22f;
        float hitImpulseMassExponent = 0.5f;

        float powerAttackImpulseMultiplier = 1.75f;
        float fatalHitImpulseMultiplier = 0.3f;
        float ragdolledHitImpulseMultiplier = 0.3f;

        float hitImpulseMinStrength = 0.25f;
        float hitImpulseMaxStrength = 1.75f;
        float hitImpulseMaxVelocity = 1500.f; // skyrim units

        float hitImpulseDownwardsMultiplier = 0.6f;

        float hitSwingSpeedThreshold = 5.f;
        float hitSwingImpulseMult = 1.f;

        float hitStabDirectionThreshold = 0.8f;
        float hitStabSpeedThreshold = 2.f;
        float hitStabImpulseMult = 5.0f;

        float hitPunchDirectionThreshold = 0.7f;
        float hitPunchSpeedThreshold = 2.5f;
        float hitPunchImpulseMult = 2.25f;

        float hitRequiredHandSpeedRoomspace = 1.f;

        float hitImpulseDecayMult1 = 0.35f;
        float hitImpulseDecayMult2 = 0.25f;
        float hitImpulseDecayMult3 = 0.15f;

        bool playMeleeWorldImpactSounds = true;
        bool playMeleeImpactEffects = true;

        bool preventActorSelfHits = true;

        float controllerVelocitySmoothingTime = 0.05555f;
        float controllerAngularVelocityTrackingTime = 0.1111f;

        bool enableWeaponBash = true;
        bool failBashWhenOutOfStamina = true;
        float weaponBashMaxHandToHitDistance = 10.f;
        float weaponBashWeaponInHmdDirectionThreshold = 0.2f;

        float swingFailedRumbleIntensity = 0.5f;
        float swingFailedRumbleDuration = 0.6f;

        float swingLinearVelocityThreshold = 4.5f;
        float swingDownwardsSpeedMultipler = 4.5f;
        float forwardsPowerAttackStickForwardThreshold = 0.5f;
        float swingRequiredHandHmdDirection = -0.8f;
        float swingCooldown = 0.55f;
        float swingDuration = 0.2f;

        int swingSkipAnimFrames = 3;
        int swingSkipAnimFramesBash = 3;
        float skipAnimationDeltaTime = 10000.f;

        bool spoofbAllowRotationDuringSwing = true;
        bool spoofIsBashingDuringSwing = true;

        bool resizePlayerCharController = true;
        bool adjustPlayerCharControllerBottomRingHeightToMaintainSlope = true;
        float playerCharControllerBottomRingMaxHeightAdjustment = 0.25f; // 0.05f is the max to not clip through Markarth's doors
        bool resizePlayerCapsule = true;
        bool centerPlayerCapsule = true;
        float playerCharControllerRadius = 0.15f;
        float playerCapsuleRadius = 0.15f;

        float playerActorCollisionPushVelocityMin = 10.f;
        float playerActorCollisionPushVelocityMax = 400.f;
        float playerActorCollisionPushDuration = 0.3f;
        float playerActorCollisionMoveRestrictionDuration = 1.f;
        float playerActorCollisionPushMinIntersectDistance = -0.15f;
        float playerActorCollisionPushMaxIntersectDistance = 0.3f;
        bool playerActorCollisionDisableLookAt = false;
        float playerActorCollisionDisableLookAtDuration = 1.0f;
        bool playerActorCollisionAlwaysPush = false;
        float playerActorCollisionPhaseThroughMinIntersectDistance = 0.1f;
        float playerActorCollisionPhaseThroughMinIntersectDistanceInCombat = 0.2f;
        float playerActorCollisionPhaseThroughAlphaMult = 0.5f;

        bool convertThirdPersonWeaponToFadeNodes = true;
        float playerMeleeCollisionDisabledWeaponAlpha = 0.25f;

        bool convertNonRagdollBipedObjectsToDeadBip = true;

        bool removeActiveActorsOnLoad = true;

        bool hitAnyMoveableObjects = true;
        bool hitAnyStaticObjects = false;

        bool forceDontIgnoreCyclicBlendTransitionEvents = true;
        bool allowCyclicFreezeFromCrossBlend = true;
        bool forceContinueSelfTransitionForCyclicBlends = true;

        std::set<std::string, std::less<>> additionalSelfCollisionRaces = {
            "DraugrRace",
            "FalmerRace",
            "DwarvenCenturionRace",
            "HagravenRace",
            "TrollRace",
            "TrollFrostRace",
            "SkeletonRace",
            "skeletonRace",
            "RigidSkeletonRace",
            "SkeletonArmorRace",
            "SkeletonNecroRace",
            "SkeletonNecroPriestRace",
            "DraugrMagicRace",
            "DLC1SoulCairnSkeletonNecroRace",
            "DLC1SoulCairnKeeperRace",
            "DLC1SoulCairnSkeletonArmorRace",
            "DLC1TrollFrostRaceArmored",
            "DLC1TrollRaceArmored",
            "DLC1LD_ForgemasterRace",
            "DLC2AshSpawnRace",
            "DLC2HulkingDraugrRace",
            "DLC2RigidSkeletonRace",
            "DLC2MiraakRace",
            "DLC2RieklingRace",
            "DLC2ThirskRieklingRace",
        };
        std::set<std::string, std::less<>> excludeRaces = {
            "ManakinRace",
        };
        std::set<std::string, std::less<>> aggressionExcludeRaces = {
            "ManakinRace",
        };
        std::set<std::string, std::less<>> disableConstraintsRaces = {
            "AtronachStormRace",
        };
        std::set<std::string, std::less<>> footNodeNames = {
            "NPC R Foot [Rft ]",
            "NPC L Foot [Lft ]",
            "NPC R Calf [RClf]",
            "NPC L Calf [LClf]",
            "NPC R Foot",
            "NPC R Calf",
            "NPC L Foot",
            "NPC L Calf",
        };

        float dummyFloat0 = 0.f;
        float dummyFloat1 = 0.f;
        float dummyFloat2 = 0.f;
        float dummyFloat3 = 0.f;
        float dummyFloat4 = 0.f;

        int dummyInt0 = 0;
        int dummyInt1 = 0;
        int dummyInt2 = 0;
        int dummyInt3 = 0;
        int dummyInt4 = 0;
    };
    extern Options options; // global object containing options

    extern std::map<std::string, float *, std::less<>> floatMap;
    extern std::map<std::string, double *, std::less<>> doubleMap;
    extern std::map<std::string, int *, std::less<>> intMap;
    extern std::map<std::string, bool *, std::less<>> boolMap;


    // Fills Options struct from INI file
    bool ReadConfigOptions();

    bool SetSettingDouble(const std::string_view &name, double val);
    bool GetSettingDouble(const std::string_view &name, double &out);

    bool ReloadIfModified();

    const std::string &GetConfigPath();

    std::string GetConfigOption(const char *section, const char *key);

    bool GetConfigOptionDouble(const char *section, const char *key, double *out);
    bool GetConfigOptionFloat(const char *section, const char *key, float *out);
    bool GetConfigOptionInt(const char *section, const char *key, int *out);
    bool GetConfigOptionBool(const char *section, const char *key, bool *out);
}
