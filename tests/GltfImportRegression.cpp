// CyKine — Jalon 5 regression: glTF 2.0 / GLB import (CyKine::Gltf, cgltf vendored).
// A small asset is generated in memory (3-joint chain, inverse bind matrices,
// LINEAR rotation + STEP translation + morph weight animation, skinned mesh and a
// morph target) and imported from memory (.gltf with data URI), from a file and
// from a GLB container.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cysokl/types/Primitives.h>
#include <cyskalyr/conventions/CoordinateSystems.h>
#include <cyskalyr/core/Math.h>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "TestCommon.h"
#include "cykine/CyKine.h"
#include "cykine/cook/ClipCompressor.h"
#include "cykine/io/GltfAnimImporter.h"
#include "cykine/tiers/Skinning.h"

namespace {
/// Values of the test file (glTF frame, metres) as the importer must return them (Cyngine frame, cm).
cyskalyr::Vec3 fromFile(float x, float y, float z) { return cyskalyr::pointFromFrame(cyskalyr::kGltfFrame, cyskalyr::Vec3{x, y, z}); }
cyskalyr::Quat fromFile(const cyskalyr::Vec3& axis, float angle) {
    return cyskalyr::rotationFromFrame(cyskalyr::kGltfFrame, cyskalyr::Quat::fromAxisAngle(axis, angle));
}
}  // namespace

using namespace cykine;

namespace {

std::string base64(const std::vector<cysokl::u8>& in) {
    static const char* tbl = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    cysokl::usize i = 0;
    for (; i + 2 < in.size(); i += 3) {
        const cysokl::u32 v = (static_cast<cysokl::u32>(in[i]) << 16) | (static_cast<cysokl::u32>(in[i + 1]) << 8) | in[i + 2];
        out += tbl[(v >> 18) & 63];
        out += tbl[(v >> 12) & 63];
        out += tbl[(v >> 6) & 63];
        out += tbl[v & 63];
    }
    if (i < in.size()) {
        cysokl::u32 v = static_cast<cysokl::u32>(in[i]) << 16;
        if (i + 1 < in.size()) {
            v |= static_cast<cysokl::u32>(in[i + 1]) << 8;
        }
        out += tbl[(v >> 18) & 63];
        out += tbl[(v >> 12) & 63];
        out += i + 1 < in.size() ? tbl[(v >> 6) & 63] : '=';
        out += '=';
    }
    return out;
}

struct Asset {
    std::vector<cysokl::u8> bin;
    std::string json;
};

void putFloats(std::vector<cysokl::u8>& b, std::initializer_list<float> v) {
    for (const float f : v) {
        cysokl::u8 raw[4];
        std::memcpy(raw, &f, 4);
        b.insert(b.end(), raw, raw + 4);
    }
}

void putU16(std::vector<cysokl::u8>& b, std::initializer_list<cysokl::u16> v) {
    for (const cysokl::u16 x : v) {
        b.push_back(static_cast<cysokl::u8>(x & 0xFF));
        b.push_back(static_cast<cysokl::u8>(x >> 8));
    }
}

Asset makeAsset(bool embedded) {
    Asset a;
    auto& b = a.bin;
    // 0: inverse bind matrices (column-major), joints at y = 0, 1, 2.
    for (int j = 0; j < 3; ++j) {
        putFloats(b, {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, -static_cast<float>(j), 0, 1});
    }
    putFloats(b, {0.0f, 0.5f, 1.0f});  // 192: times
    const float s05 = cyskalyr::sin(0.25f), c05 = cyskalyr::cos(0.25f), s1 = cyskalyr::sin(0.5f), c1 = cyskalyr::cos(0.5f);
    putFloats(b, {0, 0, 0, 1, 0, 0, s05, c05, 0, 0, s1, c1});           // 204: mid rotations (Z)
    putFloats(b, {0, 0, 0, 0, 0, 0.5f, 0, 0, 1.0f});                       // 252: root translations (STEP)
    putFloats(b, {0.1f, 0.5f, 0.0f, 0.1f, 1.5f, 0.0f, 0.1f, 2.0f, 0.0f});  // 288: positions
    putU16(b, {0, 0, 0, 0, 1, 0, 0, 0, 1, 2, 0, 0});                       // 324: joints
    putFloats(b, {1, 0, 0, 0, 1, 0, 0, 0, 0.5f, 0.5f, 0, 0});              // 348: weights
    putFloats(b, {0, 0, 0, 0, 0, 0.1f, 0, 0, 0});                          // 396: morph deltas
    putFloats(b, {0.0f, 0.5f, 1.0f});                                      // 432: morph weights
    const std::string uri = embedded ? ",\"uri\":\"data:application/octet-stream;base64," + base64(b) + "\"" : "";
    a.json = std::string("{\"asset\":{\"version\":\"2.0\"},\"scene\":0,\"scenes\":[{\"nodes\":[0,3]}],") +
             "\"nodes\":[{\"name\":\"root\",\"children\":[1]},{\"name\":\"mid\",\"translation\":[0,1,0],\"children\":[2]}," +
             "{\"name\":\"tip\",\"translation\":[0,1,0]},{\"name\":\"body\",\"mesh\":0,\"skin\":0}]," +
             "\"skins\":[{\"joints\":[0,1,2],\"inverseBindMatrices\":0,\"skeleton\":0}]," +
             "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":4,\"JOINTS_0\":5,\"WEIGHTS_0\":6}," +
             "\"targets\":[{\"POSITION\":7}]}],\"weights\":[0],\"extras\":{\"targetNames\":[\"smile\"]}}]," +
             "\"animations\":[{\"name\":\"wave\",\"samplers\":[{\"input\":1,\"output\":2,\"interpolation\":\"LINEAR\"}," +
             "{\"input\":1,\"output\":3,\"interpolation\":\"STEP\"},{\"input\":1,\"output\":8,\"interpolation\":\"LINEAR\"}]," +
             "\"channels\":[{\"sampler\":0,\"target\":{\"node\":1,\"path\":\"rotation\"}}," +
             "{\"sampler\":1,\"target\":{\"node\":0,\"path\":\"translation\"}}," +
             "{\"sampler\":2,\"target\":{\"node\":3,\"path\":\"weights\"}}]}]," +
             "\"buffers\":[{\"byteLength\":" + std::to_string(b.size()) + uri + "}]," +
             "\"bufferViews\":[{\"buffer\":0,\"byteLength\":" + std::to_string(b.size()) + "}]," +
             "\"accessors\":[" +
             "{\"bufferView\":0,\"byteOffset\":0,\"componentType\":5126,\"count\":3,\"type\":\"MAT4\"}," +
             "{\"bufferView\":0,\"byteOffset\":192,\"componentType\":5126,\"count\":3,\"type\":\"SCALAR\",\"min\":[0],\"max\":[1]}," +
             "{\"bufferView\":0,\"byteOffset\":204,\"componentType\":5126,\"count\":3,\"type\":\"VEC4\"}," +
             "{\"bufferView\":0,\"byteOffset\":252,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}," +
             "{\"bufferView\":0,\"byteOffset\":288,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\",\"min\":[0.1,0.5,0],\"max\":[0.1,2,0]}," +
             "{\"bufferView\":0,\"byteOffset\":324,\"componentType\":5123,\"count\":3,\"type\":\"VEC4\"}," +
             "{\"bufferView\":0,\"byteOffset\":348,\"componentType\":5126,\"count\":3,\"type\":\"VEC4\"}," +
             "{\"bufferView\":0,\"byteOffset\":396,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}," +
             "{\"bufferView\":0,\"byteOffset\":432,\"componentType\":5126,\"count\":3,\"type\":\"SCALAR\"}]}";
    return a;
}

std::vector<cysokl::u8> makeGlb(const Asset& a) {
    std::string json = a.json;
    while (json.size() % 4 != 0) {
        json += ' ';
    }
    std::vector<cysokl::u8> bin = a.bin;
    while (bin.size() % 4 != 0) {
        bin.push_back(0);
    }
    std::vector<cysokl::u8> out;
    auto u32 = [&](cysokl::u32 v) {
        for (int i = 0; i < 4; ++i) {
            out.push_back(static_cast<cysokl::u8>((v >> (8 * i)) & 0xFF));
        }
    };
    u32(0x46546C67u);  // "glTF"
    u32(2u);
    u32(static_cast<cysokl::u32>(12 + 8 + json.size() + 8 + bin.size()));
    u32(static_cast<cysokl::u32>(json.size()));
    u32(0x4E4F534Au);  // JSON
    out.insert(out.end(), json.begin(), json.end());
    u32(static_cast<cysokl::u32>(bin.size()));
    u32(0x004E4942u);  // BIN
    out.insert(out.end(), bin.begin(), bin.end());
    return out;
}

void checkResult(const GltfImportResult& r, const char* label) {
    std::printf("- %s\n", label);
    const Skeleton& s = r.skeleton;
    CYK_CHECK(s.boneCount() == 3);
    const cysokl::i32 root = s.findBone("root"), mid = s.findBone("mid"), tip = s.findBone("tip");
    CYK_CHECK(root >= 0 && mid >= 0 && tip >= 0);
    CYK_CHECK(s.parent(static_cast<cysokl::u32>(mid)) == root && s.parent(static_cast<cysokl::u32>(tip)) == mid);
    CYK_CHECK_NEAR((s.bindModel(static_cast<cysokl::u32>(tip))).translation().z, 200.0f, 1e-4f);  // glTF y = 2 m
    const cyskalyr::Mat3x4 id = ((s.bindModel(static_cast<cysokl::u32>(mid))) * (s.inverseBindModel(static_cast<cysokl::u32>(mid))));
    CYK_CHECK_NEAR(id.at(2, 3), 0.0f, 1e-4f);
    CYK_CHECK(r.clips.size() == 1);
    const RawAnimClip& c = r.clips[0];
    CYK_CHECK(c.name == "wave");
    CYK_CHECK(c.frameCount == 31);
    CYK_CHECK_NEAR(c.duration(), 1.0f, 1e-5f);
    const RawBoneTrack& tm = c.tracks[static_cast<cysokl::u32>(mid)];
    CYK_CHECK(tm.rotations.size() == 31);
    CYK_CHECK_NEAR(cyskalyr::rotationAngle(tm.rotations[15] * cyskalyr::conjugate(fromFile(cyskalyr::Vec3{0, 0, 1}, 0.5f))), 0.0f, 1e-4f);
    CYK_CHECK_NEAR(cyskalyr::rotationAngle(tm.rotations[6] * cyskalyr::conjugate(fromFile(cyskalyr::Vec3{0, 0, 1}, 0.2f))), 0.0f, 1e-4f);
    const RawBoneTrack& tr = c.tracks[static_cast<cysokl::u32>(root)];
    CYK_CHECK(tr.translations.size() == 31);
    CYK_CHECK_NEAR(tr.translations[12].x, 0.0f, 1e-4f);  // STEP: t = 0.4 -> key 0 (glTF z = forward = +X)
    CYK_CHECK_NEAR(tr.translations[18].x, 50.0f, 1e-4f);  // t = 0.6 -> key 1
    CYK_CHECK(c.tracks[static_cast<cysokl::u32>(tip)].rotations.empty());
    CYK_CHECK(c.curves.size() == 1 && c.curves[0].name == "smile");
    CYK_CHECK_NEAR(c.curves[0].values[15], 0.5f, 1e-6f);
    CYK_CHECK(r.mesh.vertexCount() == 3);
    CYK_CHECK(r.mesh.validate(3) == Status::Ok);
    CYK_CHECK(r.mesh.joints[2][0] == static_cast<cysokl::u16>(mid) && r.mesh.joints[2][1] == static_cast<cysokl::u16>(tip));
    CYK_CHECK_NEAR(r.mesh.weights[2][1], 0.5f, 1e-6f);
    CYK_CHECK(r.morphTargets.count() == 1 && r.morphTargetNames[0] == "smile");
    CYK_CHECK(r.morphTargets.target(0).vertices.size() == 1 && r.morphTargets.target(0).vertices[0] == 1);
    CYK_CHECK_NEAR(r.morphTargets.target(0).positionDeltas[0].x, 10.0f, 1e-4f);  // glTF z = 0.1 m
}

void testPipeline(const GltfImportResult& r) {
    CYK_SECTION("imported clip -> compression -> sampling -> skinning");
    AnimClip clip;
    CompressionSettings cs;
    CYK_CHECK(compressClip(r.skeleton, r.clips[0], cs, clip) == Status::Ok);
    ClipSampler sampler;
    LocalPose pose;
    ModelPose model;
    CYK_CHECK(sampler.create(r.skeleton) == Status::Ok && pose.create(r.skeleton) == Status::Ok &&
              model.create(r.skeleton) == Status::Ok);
    sampler.sample(clip, 1.0f, pose);
    localToModel(r.skeleton, pose, model);
    std::vector<cyskalyr::DualQuat> dq(3);
    buildDualQuatPalette(model.span(), r.skeleton.inverseBindModels(), dq);
    std::vector<cyskalyr::Vec3> p(3), n(3);
    skinDualQuat(r.mesh, dq, p, n);
    // v1 = (0.1, 1.5, 0) rotated by 1 rad around Z about the mid joint (0, 1, 0), root moved by z = 1
    // (all in the file's frame and metres), converted to the Cyngine frame.
    const cyskalyr::Vec3 expected = fromFile(0, 1, 1.0f) + rotate(fromFile(cyskalyr::Vec3{0, 0, 1}, 1.0f), fromFile(0.1f, 0.5f, 0.0f));
    CYK_CHECK_NEAR(distance(p[1], expected), 0.0f, 0.1f);  // cm (1 mm)
    float curve = 0.0f;
    sampler.sampleCurves(clip, 0.25f, &curve, 1);
    CYK_CHECK_NEAR(curve, 0.25f, 1e-3f);
}

}  // namespace

int main() {
    GltfImportSettings settings;
    settings.loopClips = false;  // the test samples exactly at the clip end
    const Asset embedded = makeAsset(true);
    GltfImportResult fromMemory;
    const std::vector<cysokl::u8> jsonBytes(embedded.json.begin(), embedded.json.end());
    CYK_CHECK(importGltfMemory(jsonBytes, settings, fromMemory) == Status::Ok);
    checkResult(fromMemory, ".gltf (data URI) from memory");
    testPipeline(fromMemory);

    // File with an external .bin.
    const Asset external = makeAsset(false);
    std::string json = external.json;
    const std::string marker = "\"byteLength\":" + std::to_string(external.bin.size()) + "}]";
    json.replace(json.find(marker), marker.size(),
                 "\"byteLength\":" + std::to_string(external.bin.size()) + ",\"uri\":\"cykine_gltf_test.bin\"}]");
    std::FILE* f = std::fopen("cykine_gltf_test.gltf", "wb");
    std::fwrite(json.data(), 1, json.size(), f);
    std::fclose(f);
    f = std::fopen("cykine_gltf_test.bin", "wb");
    std::fwrite(external.bin.data(), 1, external.bin.size(), f);
    std::fclose(f);
    GltfImportResult fromFile;
    CYK_CHECK(importGltfFile("cykine_gltf_test.gltf", settings, fromFile) == Status::Ok);
    checkResult(fromFile, ".gltf + external .bin from file");
    std::remove("cykine_gltf_test.gltf");
    std::remove("cykine_gltf_test.bin");

    GltfImportResult fromGlb;
    CYK_CHECK(importGltfMemory(makeGlb(external), settings, fromGlb) == Status::Ok);
    checkResult(fromGlb, "GLB container from memory");

    GltfImportResult bad;
    const std::vector<cysokl::u8> garbage = {1, 2, 3, 4};
    CYK_CHECK(importGltfMemory(garbage, settings, bad) != Status::Ok);
    return cyktest::finish("cykine_gltf_import_regression");
}
