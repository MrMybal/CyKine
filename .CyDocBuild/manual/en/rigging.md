---
id: rigging
title: Procedural rigging
description: Use IK, terrain contact, retargeting, secondary motion and facial morphs.
section: CyKine
order: 40
parent: overview
revision: 1
---
## Choose an IK solver {#ik}

| Solver | Use |
| --- | --- |
| Two-Bone | Arms and legs; pole, soft reach, angle limits and effector alignment |
| Aim / Look-At | Distributed gaze along a chain with a cone limit |
| FABRIK | Iterative chains with joint cones and unreachable-target handling |
| Full-Body IK | Multiple effectors, pelvis adjustment and upper-body response |

Solvers operate on local/model pose pairs in character space and update the affected subtree. `IkResult::distanceError` is in cm; `angleError` is in radians. Check the relevant result instead of the removed 0.1 `error` field.

## Lock feet to terrain {#feet}

Provide `ITerrainRaycastProvider`. FootLock casts along the negative character-up direction, supports stairs and rotated surfaces, locks planted feet and releases them beyond `unlockDistance`. Set ankle height and all distance thresholds in cm. Supply the actual character orientation for walls or ceilings. The pelvis follows the lowest support; swinging feet preserve their animated clearance.

## Retarget and add motion {#retarget}

Retargeting transfers model-space rotations with bind-pose compensation, scales hip translation and root motion by the hip-height ratio, and can correct foot effectors with IK. `alignBindDirections` handles differing bind directions such as T/A poses.

SecondaryMotion uses damped Verlet chains with fixed substeps, length constraints and angular limits. Initialize chains from the animated pose; use stable substeps for capes, tails or antennae.

## Facial animation {#facial}

FacialRig maps 52 ARKit channels to sparse morph targets, corrective pairs and bone drivers. Bind clip curves with `bindClip`, then add procedural overrides such as blinks or visemes using `setOverride`. `MorphTargetSet` stores sparse position/normal deltas. See `examples/RetargetingAndFacialDemo.cpp`.
