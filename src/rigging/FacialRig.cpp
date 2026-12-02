// CyKine — Morph targets and FACS facial rig.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/rigging/FacialRig.h"
#include "core/Trace.h"

#include <algorithm>
#include <cstring>

#include "cykine/cook/BinaryCodec.h"

namespace cykine {
namespace {

constexpr const char* kArkitNames[kArkitBlendshapeCount] = {
    "eyeBlinkLeft",     "eyeLookDownLeft",   "eyeLookInLeft",      "eyeLookOutLeft",    "eyeLookUpLeft",
    "eyeSquintLeft",    "eyeWideLeft",       "eyeBlinkRight",      "eyeLookDownRight",  "eyeLookInRight",
    "eyeLookOutRight",  "eyeLookUpRight",    "eyeSquintRight",     "eyeWideRight",      "jawForward",
    "jawLeft",          "jawRight",          "jawOpen",            "mouthClose",        "mouthFunnel",
    "mouthPucker",      "mouthLeft",         "mouthRight",         "mouthSmileLeft",    "mouthSmileRight",
    "mouthFrownLeft",   "mouthFrownRight",   "mouthDimpleLeft",    "mouthDimpleRight",  "mouthStretchLeft",
    "mouthStretchRight", "mouthRollLower",   "mouthRollUpper",     "mouthShrugLower",   "mouthShrugUpper",
    "mouthPressLeft",   "mouthPressRight",   "mouthLowerDownLeft", "mouthLowerDownRight", "mouthUpperUpLeft",
    "mouthUpperUpRight", "browDownLeft",     "browDownRight",      "browInnerUp",       "browOuterUpLeft",
    "browOuterUpRight", "cheekPuff",         "cheekSquintLeft",    "cheekSquintRight",  "noseSneerLeft",
    "noseSneerRight",   "tongueOut"};

}  // namespace

const char* arkitBlendshapeName(cysokl::u32 index) {
    return index < kArkitBlendshapeCount ? kArkitNames[index] : "";
}

// --- MorphTargetSet -------------------------------------------------------------------
Status MorphTargetSet::add(MorphTarget target, cysokl::u32 vertexCount) {
    if (target.vertices.size() != target.positionDeltas.size() ||
        (!target.normalDeltas.empty() && target.normalDeltas.size() != target.vertices.size())) {
        return Status::InvalidArgument;
    }
    if (!targets_.empty() && vertexCount != vertexCount_) {
        return Status::InvalidArgument;
    }
    for (const cysokl::u32 v : target.vertices) {
        if (v >= vertexCount) {
            return Status::InvalidArgument;
        }
    }
    vertexCount_ = vertexCount;
    if (!target.id.valid()) {
        target.id = CurveId(std::string_view(target.name));
    }
    targets_.push_back(std::move(target));
    return Status::Ok;
}

cysokl::i32 MorphTargetSet::find(CurveId id) const {
    for (cysokl::usize i = 0; i < targets_.size(); ++i) {
        if (targets_[i].id == id) {
            return static_cast<cysokl::i32>(i);
        }
    }
    return -1;
}

void MorphTargetSet::apply(std::span<const cyskalyr::Vec3> base, const float* weights, std::span<cyskalyr::Vec3> out, float minWeight) const {
    CYKINE_TRACE_SCOPE("CyKine.MorphTargetSet::apply");
    const cysokl::usize n = std::min(base.size(), out.size());
    if (out.data() != base.data()) {
        std::memcpy(out.data(), base.data(), n * sizeof(cyskalyr::Vec3));
    }
    for (cysokl::usize t = 0; t < targets_.size(); ++t) {
        const float w = weights[t];
        if (w < minWeight && w > -minWeight) {
            continue;
        }
        const MorphTarget& m = targets_[t];
        for (cysokl::usize k = 0; k < m.vertices.size(); ++k) {
            if (m.vertices[k] < n) {
                out[m.vertices[k]] += m.positionDeltas[k] * w;
            }
        }
    }
}

Status MorphTargetSet::encode(std::vector<cysokl::u8>& out) const {
    BinaryWriter w;
    w.u32(vertexCount_);
    w.u32(static_cast<cysokl::u32>(targets_.size()));
    for (const MorphTarget& t : targets_) {
        w.str(t.name);
        w.u64(t.id.value);
        w.u32Array(t.vertices);
        w.vec3Array(t.positionDeltas);
        w.vec3Array(t.normalDeltas);
    }
    out = std::move(w.bytes());
    return Status::Ok;
}

Status MorphTargetSet::decode(std::span<const cysokl::u8> bytes) {
    BinaryReader r(bytes);
    const cysokl::u32 vc = r.u32();
    const cysokl::u32 n = r.u32();
    MorphTargetSet set;
    for (cysokl::u32 i = 0; i < n && r.ok(); ++i) {
        MorphTarget t;
        t.name = r.str();
        t.id = CurveId(r.u64());
        r.u32Array(t.vertices);
        r.vec3Array(t.positionDeltas);
        r.vec3Array(t.normalDeltas);
        if (!r.ok() || failed(set.add(std::move(t), vc))) {
            return Status::CorruptData;
        }
    }
    if (!r.ok()) {
        return Status::CorruptData;
    }
    set.vertexCount_ = vc;
    *this = std::move(set);
    return Status::Ok;
}

// --- FacialRig -------------------------------------------------------------------------
Status FacialRig::create(const FacialRigDesc& desc, const MorphTargetSet& targets) {
    std::vector<std::string> names = desc.channels;
    if (names.empty()) {
        for (cysokl::u32 i = 0; i < kArkitBlendshapeCount; ++i) {
            names.emplace_back(kArkitNames[i]);
        }
    }
    channelIds_.clear();
    for (const std::string& n : names) {
        channelIds_.push_back(CurveId(std::string_view(n)));
    }
    const cysokl::u32 cc = channelCount();
    channels_.assign(cc, 0.0f);
    overrideValue_.assign(cc, 0.0f);
    overrideWeight_.assign(cc, 0.0f);
    targetCount_ = targets.count();
    mappings_ = desc.mappings;
    if (mappings_.empty()) {
        for (cysokl::u32 c = 0; c < cc; ++c) {
            const cysokl::i32 t = targets.find(channelIds_[c]);
            if (t >= 0) {
                mappings_.push_back({c, static_cast<cysokl::u32>(t), 1.0f});
            }
        }
    }
    for (const FacsMapping& m : mappings_) {
        if (m.channel >= cc || m.target >= targetCount_) {
            return Status::InvalidArgument;
        }
    }
    correctives_ = desc.correctives;
    for (const FacsCorrective& c : correctives_) {
        if (c.channelA >= cc || c.channelB >= cc || c.target >= targetCount_) {
            return Status::InvalidArgument;
        }
    }
    drivers_ = desc.boneDrivers;
    for (const FacialBoneDriver& d : drivers_) {
        if (d.channel >= cc) {
            return Status::InvalidArgument;
        }
    }
    return Status::Ok;
}

cysokl::i32 FacialRig::findChannel(CurveId id) const {
    for (cysokl::usize i = 0; i < channelIds_.size(); ++i) {
        if (channelIds_[i] == id) {
            return static_cast<cysokl::i32>(i);
        }
    }
    return -1;
}

Status FacialRig::bindClip(const AnimClip& clip, std::vector<cysokl::i32>& binding) const {
    binding.assign(clip.curveCount(), -1);
    for (cysokl::u32 c = 0; c < clip.curveCount(); ++c) {
        binding[c] = findChannel(clip.curveId(c));
    }
    return Status::Ok;
}

void FacialRig::setOverride(cysokl::u32 channel, float value, float weight) {
    if (channel < channelCount()) {
        overrideValue_[channel] = value;
        overrideWeight_[channel] = cyskalyr::saturate(weight);
    }
}

void FacialRig::clearOverrides() {
    for (float& w : overrideWeight_) {
        w = 0.0f;
    }
}

void FacialRig::evaluate(std::span<const float> curveValues, std::span<const cysokl::i32> binding, MorphWeights& out) {
    CYKINE_TRACE_SCOPE("CyKine.FacialRig::evaluate");
    for (float& c : channels_) {
        c = 0.0f;
    }
    const cysokl::usize n = std::min(curveValues.size(), binding.size());
    for (cysokl::usize i = 0; i < n; ++i) {
        if (binding[i] >= 0) {
            channels_[static_cast<cysokl::u32>(binding[i])] = curveValues[i];
        }
    }
    for (cysokl::u32 c = 0; c < channelCount(); ++c) {
        channels_[c] = cyskalyr::saturate(cyskalyr::lerp(channels_[c], overrideValue_[c], overrideWeight_[c]));
    }
    for (cysokl::u32 t = 0; t < out.count(); ++t) {
        out[t] = 0.0f;
    }
    for (const FacsMapping& m : mappings_) {
        if (m.target < out.count()) {
            out[m.target] += channels_[m.channel] * m.weight;
        }
    }
    for (const FacsCorrective& c : correctives_) {
        if (c.target < out.count()) {
            out[c.target] += channels_[c.channelA] * channels_[c.channelB] * c.weight;
        }
    }
}

void FacialRig::applyBoneDrivers(LocalPose& local) const {
    for (const FacialBoneDriver& d : drivers_) {
        if (d.bone >= local.boneCount()) {
            continue;
        }
        const cyskalyr::Quat q = cyskalyr::Quat::fromAxisAngle(cyskalyr::normalizeOr(d.axis, kNormalizeFallback, kUnitEpsilon), channels_[d.channel] * d.angleAtOne);
        local.setRotation(d.bone, cyskalyr::normalizeOr(local.rotation(d.bone) * q, cyskalyr::Quat::identity(), kUnitEpsilon));
    }
}

}  // namespace cykine
