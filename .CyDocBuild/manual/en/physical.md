---
id: physical
title: Physical animation
description: Connect a physics rig and control active ragdolls, reflexes and get-up.
section: CyKine
order: 50
parent: overview
revision: 1
---
## Bridge and profiles {#bridge}

Implement `IPhysicsRigBridge` for body reads, kinematic targets and drives, or enable `CyKine::CyphysBridge` against Cyphys 0.3.1. CyKine does not step an arbitrary physics world automatically.

`PhysicalProfile` sets per-bone stiffness, damping, torque limits and physical weights. Begin with `makeAnimated`, `makeActive` or `makeLimp`; blend profiles for transitions. `computePdTorque` limits the proportional/derivative response by `maxTorque`. Keep angular gains in the [Cyngine units](doc:overview#coordinates).

## Balance, reflexes and recovery {#recovery}

`BalanceController` computes centre of mass, support polygon and capture point, predicts recovery steps and waits for real contact. `ReflexBehaviors` supplies localized hit reactions, catch-fall hands and head protection. `PhysicalAnimationController` combines these with profiles, IK and `RagdollTransition`.

The transition path is Animated ↔ ActiveRagdoll ↔ FullRagdoll → Resting → GettingUp → Animated. Rest velocity/time thresholds determine readiness to get up. Torso orientation chooses FaceUp/FaceDown, the root realigns under the pelvis, and the physical pose initializes inertialization. Supply suitable get-up clips.

## Step Cyphys {#cyphys}

Create the bridge with the skeleton, simulated bone list, initial pose and character transform. Capsules follow local Z; ConeTwist twist uses local X. The adapter excludes connected bodies and initially overlapping capsules from self collision; `disableSelfCollision` disables all internal contacts.

Call controller `update()`, then `CyphysRigBridge::step(world, dt, 4)` for four drive/physics substeps. If your engine advances the world elsewhere, call `applyDrives(h)` before every physics `step(h)` instead. Keep a single owner of world stepping. Destroy the bridge to remove its collision exclusions. See `examples/PhysicalAnimationBalanceDemo.cpp` for the controller workflow.
