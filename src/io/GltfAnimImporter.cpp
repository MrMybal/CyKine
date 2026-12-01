// CyKine — glTF 2.0 importer (cgltf).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/io/GltfAnimImporter.h"

#include <algorithm>
#include <cmath>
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

Mat3x4 fromGltfMatrix(const float m[16], float scale) {
    Mat3x4 r;
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 4; ++col) {
            r.m[row][col] = m[col * 4 + row];
        }
        r.m[row][3] *= scale;
    }
    return r;
}

Mat3x4 nodeWorld(const cgltf_node* n, float scale) {
    float m[16];
    cgltf_node_transform_world(n, m);
    return fromGltfMatrix(m, scale);
}

Transform nodeLocalRest(const cgltf_node* n, float scale) {
    if (n->has_matrix) {
        return toTransform(fromGltfMatrix(n->matrix, scale));
    }
    Transform t;
    if (n->has_translation) {
        t.translation = Vec3{n->translation[0], n->translation[1], n->translation[2]} * scale;
    }
    if (n->has_rotation) {
        t.rotation = normalize(Quat{n->rotation[0], n->rotation[1], n->rotation[2], n->rotation[3]});
    }
    if (n->has_scale) {
        t.scale = Vec3{n->scale[0], n->scale[1], n->scale[2]};
    }
    return t;
}

uint32_t componentCount(const cgltf_accessor* a) { return static_cast<uint32_t>(cgltf_num_components(a->type)); }

/// Samples an animation sampler at time t (component count = `width`).
void sampleChannel(const cgltf_animation_sampler* s, float t, uint32_t width, bool rotation, float* out) {
    const cgltf_accessor* in = s->input;
    const cgltf_accessor* o = s->output;
    const size_t keys = in->count;
    float t0 = 0.0f;
    float t1 = 0.0f;
    size_t k = 0;
    const bool cubic = s->interpolation == cgltf_interpolation_type_cubic_spline;
    auto value = [&](size_t key, uint32_t slot, float* dst) {
        // Cubic: [inTangent, value, outTangent] per key.
        const size_t elem = cubic ? key * 3 + slot : key;
        if (width == componentCount(o)) {
            cgltf_accessor_read_float(o, elem, dst, width);
        } else {
            // Morph weights: `width` scalars per key stored consecutively.
            for (uint32_t c = 0; c < width; ++c) {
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
    size_t lo = 0, hi = keys - 1;
    while (hi - lo > 1) {
        const size_t mid = (lo + hi) / 2;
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
        for (uint32_t c = 0; c < width; ++c) {
            out[c] = (2 * u3 - 3 * u2 + 1) * a[c] + (u3 - 2 * u2 + u) * dt * m0[c] + (-2 * u3 + 3 * u2) * b[c] +
                     (u3 - u2) * dt * m1[c];
        }
        if (rotation) {
            const Quat q = normalize(Quat{out[0], out[1], out[2], out[3]});
            out[0] = q.x;
            out[1] = q.y;
            out[2] = q.z;
            out[3] = q.w;
        }
        return;
    }
    if (rotation) {
        const Quat q = slerp(Quat{a[0], a[1], a[2], a[3]}, Quat{b[0], b[1], b[2], b[3]}, u);
        out[0] = q.x;
        out[1] = q.y;
        out[2] = q.z;
        out[3] = q.w;
        return;
    }
    for (uint32_t c = 0; c < width; ++c) {
        out[c] = a[c] + (b[c] - a[c]) * u;
    }
}

Status convert(cgltf_data* data, const GltfImportSettings& settings, GltfImportResult& out) {
    if (data->skins_count == 0 || settings.skinIndex >= data->skins_count) {
        return Status::NotFound;
    }
    const cgltf_skin& skin = data->skins[settings.skinIndex];
    const size_t jointCount = skin.joints_count;
    if (jointCount == 0 || jointCount > kMaxBones) {
        return Status::InvalidArgument;
    }
    const float scale = settings.unitScale;
    std::map<const cgltf_node*, int32_t> jointOf;
    for (size_t j = 0; j < jointCount; ++j) {
        jointOf[skin.joints[j]] = static_cast<int32_t>(j);
    }
    // Bones: parent = nearest joint ancestor; preTransform covers non-joint nodes in between.
    std::vector<BoneDesc> descs(jointCount);
    std::vector<Transform> pre(jointCount);
    for (size_t j = 0; j < jointCount; ++j) {
        const cgltf_node* n = skin.joints[j];
        descs[j].name = n->name != nullptr ? n->name : ("joint_" + std::to_string(j));
        int32_t parent = -1;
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
        const Mat3x4 parentNodeWorld = n->parent != nullptr ? nodeWorld(n->parent, scale) : Mat3x4{};
        const Mat3x4 jointParentWorld = jp != nullptr ? nodeWorld(jp, scale) : Mat3x4{};
        pre[j] = toTransform(mul(inverseAffine(jointParentWorld), parentNodeWorld));
        descs[j].bindLocal = compose(pre[j], nodeLocalRest(n, scale));
    }
    std::vector<uint16_t> remap;
    Status s = Skeleton::build(descs, out.skeleton, &remap);
    if (failed(s)) {
        return s;
    }
    const uint32_t bones = out.skeleton.boneCount();
    if (skin.inverse_bind_matrices != nullptr && skin.inverse_bind_matrices->count >= jointCount) {
        std::vector<Mat3x4> ibm(bones);
        for (size_t j = 0; j < jointCount; ++j) {
            float m[16];
            cgltf_accessor_read_float(skin.inverse_bind_matrices, j, m, 16);
            ibm[remap[j]] = fromGltfMatrix(m, scale);
        }
        (void)out.skeleton.setInverseBindModels(ibm);
    }

    // Mesh skinned by this skin (first primitive with JOINTS_0 / WEIGHTS_0).
    const cgltf_mesh* skinnedMesh = nullptr;
    for (size_t i = 0; i < data->nodes_count; ++i) {
        if (data->nodes[i].skin == &skin && data->nodes[i].mesh != nullptr) {
            skinnedMesh = data->nodes[i].mesh;
            break;
        }
    }
    if (settings.importMesh && skinnedMesh != nullptr && skinnedMesh->primitives_count > 0) {
        const cgltf_primitive& prim = skinnedMesh->primitives[0];
        const cgltf_accessor *pos = nullptr, *nrm = nullptr, *jnt = nullptr, *wgt = nullptr;
        for (size_t a = 0; a < prim.attributes_count; ++a) {
            const cgltf_attribute& at = prim.attributes[a];
            if (at.type == cgltf_attribute_type_position) pos = at.data;
            if (at.type == cgltf_attribute_type_normal) nrm = at.data;
            if (at.type == cgltf_attribute_type_joints && at.index == 0) jnt = at.data;
            if (at.type == cgltf_attribute_type_weights && at.index == 0) wgt = at.data;
        }
        if (pos != nullptr && jnt != nullptr && wgt != nullptr) {
            const size_t vc = pos->count;
            out.mesh.positions.resize(vc);
            out.mesh.normals.resize(vc);
            out.mesh.joints.resize(vc);
            out.mesh.weights.resize(vc);
            for (size_t v = 0; v < vc; ++v) {
                float p[3] = {0, 0, 0}, nn[3] = {0, 1, 0}, w[4] = {1, 0, 0, 0};
                cgltf_uint j[4] = {0, 0, 0, 0};
                cgltf_accessor_read_float(pos, v, p, 3);
                if (nrm != nullptr) {
                    cgltf_accessor_read_float(nrm, v, nn, 3);
                }
                cgltf_accessor_read_uint(jnt, v, j, 4);
                cgltf_accessor_read_float(wgt, v, w, 4);
                const float sum = w[0] + w[1] + w[2] + w[3];
                out.mesh.positions[v] = Vec3{p[0], p[1], p[2]} * scale;
                out.mesh.normals[v] = normalize(Vec3{nn[0], nn[1], nn[2]});
                for (int k = 0; k < 4; ++k) {
                    out.mesh.joints[v][k] = j[k] < jointCount ? remap[j[k]] : 0;
                    out.mesh.weights[v][k] = sum > 0.0f ? w[k] / sum : (k == 0 ? 1.0f : 0.0f);
                }
            }
            if (settings.importMorphTargets) {
                for (size_t t = 0; t < prim.targets_count; ++t) {
                    MorphTarget mt;
                    mt.name = (skinnedMesh->target_names != nullptr && t < skinnedMesh->target_names_count)
                                  ? skinnedMesh->target_names[t]
                                  : ("morph_" + std::to_string(t));
                    for (size_t a = 0; a < prim.targets[t].attributes_count; ++a) {
                        const cgltf_attribute& at = prim.targets[t].attributes[a];
                        if (at.type != cgltf_attribute_type_position) {
                            continue;
                        }
                        for (size_t v = 0; v < at.data->count && v < vc; ++v) {
                            float d[3] = {0, 0, 0};
                            cgltf_accessor_read_float(at.data, v, d, 3);
                            const Vec3 dv = Vec3{d[0], d[1], d[2]} * scale;
                            if (lengthSq(dv) > 1.0e-14f) {
                                mt.vertices.push_back(static_cast<uint32_t>(v));
                                mt.positionDeltas.push_back(dv);
                            }
                        }
                    }
                    out.morphTargetNames.push_back(mt.name);
                    if (failed(out.morphTargets.add(std::move(mt), static_cast<uint32_t>(vc)))) {
                        out.warnings.push_back("invalid morph target skipped");
                    }
                }
            }
        } else {
            out.warnings.push_back("skinned mesh without POSITION/JOINTS_0/WEIGHTS_0: mesh skipped");
        }
    }

    // Animations.
    for (size_t ai = 0; ai < data->animations_count; ++ai) {
        const cgltf_animation& anim = data->animations[ai];
        float duration = 0.0f;
        for (size_t si = 0; si < anim.samplers_count; ++si) {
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
        clip.frameCount = std::max<uint32_t>(2u, static_cast<uint32_t>(std::ceil(duration * settings.sampleRate - 1.0e-4f)) + 1u);
        clip.loop = settings.loopClips;
        clip.rootMotion = settings.rootMotion;
        clip.tracks.resize(bones);
        const float effectiveRate = duration > 0.0f ? static_cast<float>(clip.frameCount - 1) / duration : settings.sampleRate;
        clip.sampleRate = effectiveRate;
        for (size_t ci = 0; ci < anim.channels_count; ++ci) {
            const cgltf_animation_channel& ch = anim.channels[ci];
            if (ch.target_node == nullptr || ch.sampler == nullptr) {
                continue;
            }
            if (ch.target_path == cgltf_animation_path_type_weights) {
                const cgltf_mesh* m = ch.target_node->mesh;
                const uint32_t width = m != nullptr ? static_cast<uint32_t>(m->primitives_count > 0 ? m->primitives[0].targets_count : 0) : 0u;
                if (width == 0 || width > 16) {
                    continue;
                }
                std::vector<RawCurveTrack> curves(width);
                for (uint32_t w = 0; w < width; ++w) {
                    curves[w].name = (m->target_names != nullptr && w < m->target_names_count) ? m->target_names[w]
                                                                                              : ("morph_" + std::to_string(w));
                    curves[w].id = CurveId(std::string_view(curves[w].name));
                    curves[w].values.resize(clip.frameCount);
                }
                float tmp[16];
                for (uint32_t f = 0; f < clip.frameCount; ++f) {
                    sampleChannel(ch.sampler, static_cast<float>(f) / effectiveRate, width, false, tmp);
                    for (uint32_t w = 0; w < width; ++w) {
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
            const uint32_t j = static_cast<uint32_t>(it->second);
            RawBoneTrack& track = clip.tracks[remap[j]];
            const Transform rest = nodeLocalRest(ch.target_node, scale);
            for (uint32_t f = 0; f < clip.frameCount; ++f) {
                const float t = static_cast<float>(f) / effectiveRate;
                float v[4] = {0, 0, 0, 1};
                switch (ch.target_path) {
                    case cgltf_animation_path_type_translation: {
                        sampleChannel(ch.sampler, t, 3, false, v);
                        Transform local = rest;
                        local.translation = Vec3{v[0], v[1], v[2]} * scale;
                        track.translations.push_back(compose(pre[j], local).translation);
                        break;
                    }
                    case cgltf_animation_path_type_rotation: {
                        sampleChannel(ch.sampler, t, 4, true, v);
                        track.rotations.push_back(normalize(pre[j].rotation * normalize(Quat{v[0], v[1], v[2], v[3]})));
                        break;
                    }
                    case cgltf_animation_path_type_scale:
                        sampleChannel(ch.sampler, t, 3, false, v);
                        track.scales.push_back(Vec3{v[0], v[1], v[2]});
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
    cgltf_options options{};
    cgltf_data* data = nullptr;
    if (cgltf_parse_file(&options, path.c_str(), &data) != cgltf_result_success) {
        return Status::IoError;
    }
    if (cgltf_load_buffers(&options, data, path.c_str()) != cgltf_result_success) {
        cgltf_free(data);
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

Status importGltfMemory(std::span<const uint8_t> bytes, const GltfImportSettings& settings, GltfImportResult& out) {
    cgltf_options options{};
    cgltf_data* data = nullptr;
    if (cgltf_parse(&options, bytes.data(), bytes.size(), &data) != cgltf_result_success) {
        return Status::CorruptData;
    }
    if (cgltf_load_buffers(&options, data, nullptr) != cgltf_result_success) {
        cgltf_free(data);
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
