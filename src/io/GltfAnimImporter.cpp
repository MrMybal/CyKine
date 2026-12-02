// CyKine — glTF 2.0 importer (cgltf).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/io/GltfAnimImporter.h"
#include "core/Trace.h"

#include <algorithm>
#include <cyskalyr/conventions/CoordinateSystems.h>
#include <cyskalyr/core/Math.h>
#include <cyskalyr/linear/Mat4.h>
#include <cstring>
#include <map>

#if defined(_MSC_VER)
#pragma warning(push, 0)
#elif defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wall"
#pragma GCC diagnostic ignored "-Wextra"
#endif
#include "cgltf.h"
#if defined(_MSC_VER)
#pragma warning(pop)
#elif defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

namespace cykine {
namespace {

// Every value read from the file goes through cyskalyr::kGltfFrame (glTF: +Y up, +Z forward, right-
// handed, metres) into the Cyngine frame (+X forward, +Y right, +Z up, left-handed, centimetres).
// `metresPerUnit` (GltfImportSettings::unitScale) first brings a file that is not in metres to
// metres. No hand-written axis remapping.

/// A position or a translation of the file.
cyskalyr::Vec3 pointFromGltf(const float v[3], float metresPerUnit) {
    return cyskalyr::pointFromFrame(cyskalyr::kGltfFrame, cyskalyr::Vec3{v[0], v[1], v[2]} * metresPerUnit);
}

/// A rotation of the file (x, y, z, w).
cyskalyr::Quat rotationFromGltf(const float q[4]) {
    return cyskalyr::rotationFromFrame(
        cyskalyr::kGltfFrame,
        cyskalyr::normalizeOr(cyskalyr::Quat{q[0], q[1], q[2], q[3]}, cyskalyr::Quat::identity(), kUnitEpsilon));
}

/// A scale of the file (its components follow the axes, without sign or unit).
cyskalyr::Vec3 scaleFromGltf(const float s[3]) {
    return cyskalyr::scaleFromFrame(cyskalyr::kGltfFrame, cyskalyr::Vec3{s[0], s[1], s[2]});
}

/// An affine matrix of the file (column-major, glTF's storage), as a Cyngine Mat3x4.
cyskalyr::Mat3x4 fromGltfMatrix(const float m[16], float metresPerUnit) {
    using Column = cyskalyr::Mat4::Column;
    const cyskalyr::Mat4 file = cyskalyr::Mat4::fromColumns(
        Column{m[0], m[1], m[2], m[3]}, Column{m[4], m[5], m[6], m[7]}, Column{m[8], m[9], m[10], m[11]},
        Column{m[12] * metresPerUnit, m[13] * metresPerUnit, m[14] * metresPerUnit, m[15]});
    return cyskalyr::Mat3x4(cyskalyr::matrixFromFrame(cyskalyr::kGltfFrame, file));
}

cyskalyr::Mat3x4 nodeWorld(const cgltf_node* n, float metresPerUnit) {
    float m[16];
    cgltf_node_transform_world(n, m);
    return fromGltfMatrix(m, metresPerUnit);
}

cyskalyr::Transform nodeLocalRest(const cgltf_node* n, float metresPerUnit) {
    if (n->has_matrix) {
        return cyskalyr::decompose(fromGltfMatrix(n->matrix, metresPerUnit)).transform;
    }
    cyskalyr::Transform t;
    if (n->has_translation) {
        t.translation = pointFromGltf(n->translation, metresPerUnit);
    }
    if (n->has_rotation) {
        t.rotation = rotationFromGltf(n->rotation);
    }
    if (n->has_scale) {
        t.scale = scaleFromGltf(n->scale);
    }
    return t;
}

cysokl::u32 componentCount(const cgltf_accessor* a) { return static_cast<cysokl::u32>(cgltf_num_components(a->type)); }

/// Samples an animation sampler at time t (component count = `width`).
void sampleChannel(const cgltf_animation_sampler* s, float t, cysokl::u32 width, bool rotation, float* out) {
    const cgltf_accessor* in = s->input;
    const cgltf_accessor* o = s->output;
    const cysokl::usize keys = in->count;
    float t0 = 0.0f;
    float t1 = 0.0f;
    cysokl::usize k = 0;
    const bool cubic = s->interpolation == cgltf_interpolation_type_cubic_spline;
    auto value = [&](cysokl::usize key, cysokl::u32 slot, float* dst) {
        // Cubic: [inTangent, value, outTangent] per key.
        const cysokl::usize elem = cubic ? key * 3 + slot : key;
        if (width == componentCount(o)) {
            cgltf_accessor_read_float(o, elem, dst, width);
        } else {
            // Morph weights: `width` scalars per key stored consecutively.
            for (cysokl::u32 c = 0; c < width; ++c) {
                cgltf_accessor_read_float(o, (cubic ? (key * 3 + slot) * width : key * width) + c, dst + c, 1);
            }
        }
    };
    if (keys == 0) {
        std::fill(out, out + width, 0.0f);
        return;
    }
    cgltf_accessor_read_float(in, 0, &t0, 1);
    float last = 0.0f;
    cgltf_accessor_read_float(in, keys - 1, &last, 1);
    if (keys == 1 || t <= t0) {
        value(0, 1, out);
        return;
    }
    if (t >= last) {
        value(keys - 1, 1, out);
        return;
    }
    cysokl::usize lo = 0, hi = keys - 1;
    while (hi - lo > 1) {
        const cysokl::usize mid = (lo + hi) / 2;
        float tm = 0.0f;
        cgltf_accessor_read_float(in, mid, &tm, 1);
        if (tm <= t) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    k = lo;
    cgltf_accessor_read_float(in, k, &t0, 1);
    cgltf_accessor_read_float(in, k + 1, &t1, 1);
    const float dt = t1 - t0;
    const float u = dt > 0.0f ? (t - t0) / dt : 0.0f;
    float a[16], b[16];
    value(k, 1, a);
    if (s->interpolation == cgltf_interpolation_type_step) {
        std::memcpy(out, a, width * sizeof(float));
        return;
    }
    value(k + 1, 1, b);
    if (cubic) {
        float m0[16], m1[16];
        value(k, 2, m0);
        value(k + 1, 0, m1);
        const float u2 = u * u, u3 = u2 * u;
        for (cysokl::u32 c = 0; c < width; ++c) {
            out[c] = (2 * u3 - 3 * u2 + 1) * a[c] + (u3 - 2 * u2 + u) * dt * m0[c] + (-2 * u3 + 3 * u2) * b[c] +
                     (u3 - u2) * dt * m1[c];
        }
        if (rotation) {
            const cyskalyr::Quat q = cyskalyr::normalizeOr(cyskalyr::Quat{out[0], out[1], out[2], out[3]}, cyskalyr::Quat::identity(), kUnitEpsilon);
            out[0] = q.x;
            out[1] = q.y;
            out[2] = q.z;
            out[3] = q.w;
        }
        return;
    }
    if (rotation) {
        const cyskalyr::Quat q = slerp(cyskalyr::Quat{a[0], a[1], a[2], a[3]}, cyskalyr::Quat{b[0], b[1], b[2], b[3]}, u);
        out[0] = q.x;
        out[1] = q.y;
        out[2] = q.z;
        out[3] = q.w;
        return;
    }
    for (cysokl::u32 c = 0; c < width; ++c) {
        out[c] = a[c] + (b[c] - a[c]) * u;
    }
}

Status convert(cgltf_data* data, const GltfImportSettings& settings, GltfImportResult& out) {
    if (data->skins_count == 0 || settings.skinIndex >= data->skins_count) {
        return Status::NotFound;
    }
    const cgltf_skin& skin = data->skins[settings.skinIndex];
    const cysokl::usize jointCount = skin.joints_count;
    if (jointCount == 0 || jointCount > kMaxBones) {
        return Status::InvalidArgument;
    }
    const float scale = settings.unitScale;
    std::map<const cgltf_node*, cysokl::i32> jointOf;
    for (cysokl::usize j = 0; j < jointCount; ++j) {
        jointOf[skin.joints[j]] = static_cast<cysokl::i32>(j);
    }
    // Bones: parent = nearest joint ancestor; preTransform covers non-joint nodes in between.
    std::vector<BoneDesc> descs(jointCount);
    std::vector<cyskalyr::Transform> pre(jointCount);
    for (cysokl::usize j = 0; j < jointCount; ++j) {
        const cgltf_node* n = skin.joints[j];
        descs[j].name = n->name != nullptr ? n->name : ("joint_" + std::to_string(j));
        cysokl::i32 parent = -1;
        const cgltf_node* jp = nullptr;
        for (const cgltf_node* a = n->parent; a != nullptr; a = a->parent) {
            const auto it = jointOf.find(a);
            if (it != jointOf.end()) {
                parent = it->second;
                jp = a;
                break;
            }
        }
        descs[j].parent = parent;
        const cyskalyr::Mat3x4 parentNodeWorld = n->parent != nullptr ? nodeWorld(n->parent, scale) : cyskalyr::Mat3x4{};
        const cyskalyr::Mat3x4 jointParentWorld = jp != nullptr ? nodeWorld(jp, scale) : cyskalyr::Mat3x4{};
        pre[j] = cyskalyr::decompose((affineInverseOrZero(jointParentWorld) * parentNodeWorld)).transform;
        descs[j].bindLocal = (pre[j] * (nodeLocalRest(n, scale)));
    }
    std::vector<cysokl::u16> remap;
    Status s = Skeleton::build(descs, out.skeleton, &remap);
    if (failed(s)) {
        return s;
    }
    const cysokl::u32 bones = out.skeleton.boneCount();
    if (skin.inverse_bind_matrices != nullptr && skin.inverse_bind_matrices->count >= jointCount) {
        std::vector<cyskalyr::Mat3x4> ibm(bones);
        for (cysokl::usize j = 0; j < jointCount; ++j) {
            float m[16];
            cgltf_accessor_read_float(skin.inverse_bind_matrices, j, m, 16);
            ibm[remap[j]] = fromGltfMatrix(m, scale);
        }
        (void)out.skeleton.setInverseBindModels(ibm);
    }

    // Mesh skinned by this skin (first primitive with JOINTS_0 / WEIGHTS_0).
    const cgltf_mesh* skinnedMesh = nullptr;
    for (cysokl::usize i = 0; i < data->nodes_count; ++i) {
        if (data->nodes[i].skin == &skin && data->nodes[i].mesh != nullptr) {
            skinnedMesh = data->nodes[i].mesh;
            break;
        }
    }
    if (settings.importMesh && skinnedMesh != nullptr && skinnedMesh->primitives_count > 0) {
        const cgltf_primitive& prim = skinnedMesh->primitives[0];
        const cgltf_accessor *pos = nullptr, *nrm = nullptr, *jnt = nullptr, *wgt = nullptr;
        for (cysokl::usize a = 0; a < prim.attributes_count; ++a) {
            const cgltf_attribute& at = prim.attributes[a];
            if (at.type == cgltf_attribute_type_position) pos = at.data;
            if (at.type == cgltf_attribute_type_normal) nrm = at.data;
            if (at.type == cgltf_attribute_type_joints && at.index == 0) jnt = at.data;
            if (at.type == cgltf_attribute_type_weights && at.index == 0) wgt = at.data;
        }
        if (pos != nullptr && jnt != nullptr && wgt != nullptr) {
            const cysokl::usize vc = pos->count;
            out.mesh.positions.resize(vc);
            out.mesh.normals.resize(vc);
            out.mesh.joints.resize(vc);
            out.mesh.weights.resize(vc);
            for (cysokl::usize v = 0; v < vc; ++v) {
                float p[3] = {0, 0, 0}, nn[3] = {0, 1, 0}, w[4] = {1, 0, 0, 0};
                cgltf_uint j[4] = {0, 0, 0, 0};
                cgltf_accessor_read_float(pos, v, p, 3);
                if (nrm != nullptr) {
                    cgltf_accessor_read_float(nrm, v, nn, 3);
                }
                cgltf_accessor_read_uint(jnt, v, j, 4);
                cgltf_accessor_read_float(wgt, v, w, 4);
                const float sum = w[0] + w[1] + w[2] + w[3];
                out.mesh.positions[v] = pointFromGltf(p, scale);
                out.mesh.normals[v] = cyskalyr::normalizeOr(cyskalyr::directionFromFrame(cyskalyr::kGltfFrame, cyskalyr::Vec3{nn[0], nn[1], nn[2]}),
                                                          kNormalizeFallback, kUnitEpsilon);
                for (int k = 0; k < 4; ++k) {
                    out.mesh.joints[v][k] = j[k] < jointCount ? remap[j[k]] : 0;
                    out.mesh.weights[v][k] = sum > 0.0f ? w[k] / sum : (k == 0 ? 1.0f : 0.0f);
                }
            }
            if (settings.importMorphTargets) {
                for (cysokl::usize t = 0; t < prim.targets_count; ++t) {
                    MorphTarget mt;
                    mt.name = (skinnedMesh->target_names != nullptr && t < skinnedMesh->target_names_count)
                                  ? skinnedMesh->target_names[t]
                                  : ("morph_" + std::to_string(t));
                    for (cysokl::usize a = 0; a < prim.targets[t].attributes_count; ++a) {
                        const cgltf_attribute& at = prim.targets[t].attributes[a];
                        if (at.type != cgltf_attribute_type_position) {
                            continue;
                        }
                        for (cysokl::usize v = 0; v < at.data->count && v < vc; ++v) {
                            float d[3] = {0, 0, 0};
                            cgltf_accessor_read_float(at.data, v, d, 3);
                            const cyskalyr::Vec3 dv = pointFromGltf(d, scale);  // a displacement: same conversion
                            if (cyskalyr::lengthSquared(dv) > 1.0e-10f) {  // cm^2 (1e-14 m^2)
                                mt.vertices.push_back(static_cast<cysokl::u32>(v));
                                mt.positionDeltas.push_back(dv);
                            }
                        }
                    }
                    out.morphTargetNames.push_back(mt.name);
                    if (failed(out.morphTargets.add(std::move(mt), static_cast<cysokl::u32>(vc)))) {
                        out.warnings.push_back("invalid morph target skipped");
                    }
                }
            }
        } else {
            out.warnings.push_back("skinned mesh without POSITION/JOINTS_0/WEIGHTS_0: mesh skipped");
        }
    }

    // Animations.
    for (cysokl::usize ai = 0; ai < data->animations_count; ++ai) {
        const cgltf_animation& anim = data->animations[ai];
        float duration = 0.0f;
        for (cysokl::usize si = 0; si < anim.samplers_count; ++si) {
            const cgltf_accessor* in = anim.samplers[si].input;
            if (in != nullptr && in->count > 0) {
                float last = 0.0f;
                cgltf_accessor_read_float(in, in->count - 1, &last, 1);
                duration = std::max(duration, last);
            }
        }
        RawAnimClip clip;
        clip.name = anim.name != nullptr ? anim.name : ("animation_" + std::to_string(ai));
        clip.sampleRate = settings.sampleRate;
        clip.frameCount = std::max<cysokl::u32>(2u, static_cast<cysokl::u32>(cyskalyr::ceil(duration * settings.sampleRate - 1.0e-4f)) + 1u);
        clip.loop = settings.loopClips;
        clip.rootMotion = settings.rootMotion;
        clip.tracks.resize(bones);
        const float effectiveRate = duration > 0.0f ? static_cast<float>(clip.frameCount - 1) / duration : settings.sampleRate;
        clip.sampleRate = effectiveRate;
        for (cysokl::usize ci = 0; ci < anim.channels_count; ++ci) {
            const cgltf_animation_channel& ch = anim.channels[ci];
            if (ch.target_node == nullptr || ch.sampler == nullptr) {
                continue;
            }
            if (ch.target_path == cgltf_animation_path_type_weights) {
                const cgltf_mesh* m = ch.target_node->mesh;
                const cysokl::u32 width = m != nullptr ? static_cast<cysokl::u32>(m->primitives_count > 0 ? m->primitives[0].targets_count : 0) : 0u;
                if (width == 0 || width > 16) {
                    continue;
                }
                std::vector<RawCurveTrack> curves(width);
                for (cysokl::u32 w = 0; w < width; ++w) {
                    curves[w].name = (m->target_names != nullptr && w < m->target_names_count) ? m->target_names[w]
                                                                                              : ("morph_" + std::to_string(w));
                    curves[w].id = CurveId(std::string_view(curves[w].name));
                    curves[w].values.resize(clip.frameCount);
                }
                float tmp[16];
                for (cysokl::u32 f = 0; f < clip.frameCount; ++f) {
                    sampleChannel(ch.sampler, static_cast<float>(f) / effectiveRate, width, false, tmp);
                    for (cysokl::u32 w = 0; w < width; ++w) {
                        curves[w].values[f] = tmp[w];
                    }
                }
                clip.curves.insert(clip.curves.end(), curves.begin(), curves.end());
                continue;
            }
            const auto it = jointOf.find(ch.target_node);
            if (it == jointOf.end()) {
                out.warnings.push_back("channel on a non-joint node ignored");
                continue;
            }
            const cysokl::u32 j = static_cast<cysokl::u32>(it->second);
            RawBoneTrack& track = clip.tracks[remap[j]];
            const cyskalyr::Transform rest = nodeLocalRest(ch.target_node, scale);
            for (cysokl::u32 f = 0; f < clip.frameCount; ++f) {
                const float t = static_cast<float>(f) / effectiveRate;
                float v[4] = {0, 0, 0, 1};
                switch (ch.target_path) {
                    case cgltf_animation_path_type_translation: {
                        sampleChannel(ch.sampler, t, 3, false, v);
                        cyskalyr::Transform local = rest;
                        local.translation = pointFromGltf(v, scale);
                        track.translations.push_back((pre[j] * local).translation);
                        break;
                    }
                    case cgltf_animation_path_type_rotation: {
                        sampleChannel(ch.sampler, t, 4, true, v);
                        track.rotations.push_back(cyskalyr::normalizeOr(pre[j].rotation * rotationFromGltf(v), cyskalyr::Quat::identity(), kUnitEpsilon));
                        break;
                    }
                    case cgltf_animation_path_type_scale:
                        sampleChannel(ch.sampler, t, 3, false, v);
                        track.scales.push_back(scaleFromGltf(v));
                        break;
                    default: break;
                }
            }
        }
        out.clips.push_back(std::move(clip));
    }
    return Status::Ok;
}

}  // namespace

Status importGltfFile(const std::string& path, const GltfImportSettings& settings, GltfImportResult& out) {
    CYKINE_TRACE_SCOPE("CyKine.importGltfFile");
    cgltf_options options{};
    cgltf_data* data = nullptr;
    if (cgltf_parse_file(&options, path.c_str(), &data) != cgltf_result_success) {
        CYKINE_TRACE_LOG(Warning, "glTF file or external buffer could not be read");
        return Status::IoError;
    }
    if (cgltf_load_buffers(&options, data, path.c_str()) != cgltf_result_success) {
        cgltf_free(data);
        CYKINE_TRACE_LOG(Warning, "glTF file or external buffer could not be read");
        return Status::IoError;
    }
    GltfImportResult result;
    const Status s = convert(data, settings, result);
    cgltf_free(data);
    if (succeeded(s)) {
        out = std::move(result);
    }
    return s;
}

Status importGltfMemory(std::span<const cysokl::u8> bytes, const GltfImportSettings& settings, GltfImportResult& out) {
    CYKINE_TRACE_SCOPE("CyKine.importGltfMemory");
    cgltf_options options{};
    cgltf_data* data = nullptr;
    if (cgltf_parse(&options, bytes.data(), bytes.size(), &data) != cgltf_result_success) {
        CYKINE_TRACE_LOG(Warning, "Invalid or incomplete glTF data");
        return Status::CorruptData;
    }
    if (cgltf_load_buffers(&options, data, nullptr) != cgltf_result_success) {
        cgltf_free(data);
        CYKINE_TRACE_LOG(Warning, "Invalid or incomplete glTF data");
        return Status::CorruptData;
    }
    GltfImportResult result;
    const Status s = convert(data, settings, result);
    cgltf_free(data);
    if (succeeded(s)) {
        out = std::move(result);
    }
    return s;
}

}  // namespace cykine
