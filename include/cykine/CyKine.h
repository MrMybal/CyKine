// CyKine — Umbrella header (CyKine::Core public API).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Optional targets have their own headers: cykine/cook/* (CyKine::Cook),
// cykine/io/GltfAnimImporter.h (CyKine::Gltf), cykine/bridge/CyphysBridge.h
// (CyKine::CyphysBridge).
#pragma once

#include "cykine/core/Cpu.h"
#include "cykine/core/FrameAllocator.h"
#include "cykine/core/Hash.h"
#include "cykine/core/JobSystem.h"
#include "cykine/core/Memory.h"
#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/core/Version.h"

#include "cykine/shared/GpuAnimDriver.h"
#include "cykine/shared/GpuCommon.h"
#include "cykine/shared/GpuSkinPalette.h"

#include "cykine/skeleton/Pose.h"
#include "cykine/skeleton/Retargeting.h"
#include "cykine/skeleton/Skeleton.h"

#include "cykine/clip/AnimClip.h"
#include "cykine/clip/AnimNotifies.h"
#include "cykine/clip/ClipSampler.h"

#include "cykine/graph/AnimGraph.h"
#include "cykine/graph/BlendSpace.h"
#include "cykine/graph/Blending.h"
#include "cykine/graph/Inertializer.h"
#include "cykine/graph/StateMachine.h"

#include "cykine/locomotion/MotionDatabase.h"
#include "cykine/locomotion/MotionMatcher.h"

#include "cykine/rigging/FacialRig.h"
#include "cykine/rigging/FootLock.h"
#include "cykine/rigging/IkSolvers.h"
#include "cykine/rigging/SecondaryMotion.h"

#include "cykine/physical/BalanceController.h"
#include "cykine/physical/PhysicalProfile.h"
#include "cykine/physical/PhysicsRigBridge.h"
#include "cykine/physical/RagdollTransition.h"
#include "cykine/physical/ReflexBehaviors.h"

#include "cykine/tiers/AnimTierManager.h"
#include "cykine/tiers/BatAtlas.h"
#include "cykine/tiers/OnDemandPromoter.h"
#include "cykine/tiers/Skinning.h"
#include "cykine/tiers/VatAtlas.h"

#include "cykine/cook/BinaryCodec.h"
