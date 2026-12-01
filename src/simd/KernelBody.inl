// CyKine — Generic SIMD kernel bodies, instantiated once per ISA translation unit.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Included inside an anonymous namespace by Scalar.cpp / Sse2.cpp / Avx2.cpp /
// Avx512.cpp / Neon.cpp after defining `struct Ops` with:
//   using R; static constexpr uint32_t kLanes;
//   load, store, set1, add, sub, mul, div, sqrt, lessThan(a,b) -> mask,
//   notZero(a) -> mask, select(mask, ifTrue, ifFalse), floor, minv, maxv.
// The operation order is the canonical CyKine order: do not reorder terms,
// bit-exact parity with the scalar reference depends on it.

template <typename O>
struct PoseKernels {
    using R = typename O::R;

    struct Quat4 {
        R x, y, z, w;
    };

    static inline R dot4(const Quat4& a, const Quat4& b) {
        R d = O::mul(a.x, b.x);
        d = O::add(d, O::mul(a.y, b.y));
        d = O::add(d, O::mul(a.z, b.z));
        d = O::add(d, O::mul(a.w, b.w));
        return d;
    }

    static inline Quat4 normalizeQ(const Quat4& q) {
        const R len = O::sqrt(dot4(q, q));
        return {O::div(q.x, len), O::div(q.y, len), O::div(q.z, len), O::div(q.w, len)};
    }

    static inline Quat4 loadQ(const float* p, uint32_t stride, uint32_t i) {
        return {O::load(p + i), O::load(p + stride + i), O::load(p + 2 * stride + i), O::load(p + 3 * stride + i)};
    }

    static inline void storeQ(float* p, uint32_t stride, uint32_t i, const Quat4& q) {
        O::store(p + i, q.x);
        O::store(p + stride + i, q.y);
        O::store(p + 2 * stride + i, q.z);
        O::store(p + 3 * stride + i, q.w);
    }

    static inline R signOf(R d) {
        return O::select(O::lessThan(d, O::set1(0.0f)), O::set1(-1.0f), O::set1(1.0f));
    }

    static inline void blendLanes(const float* a, const float* b, float* out, uint32_t stride, uint32_t i, R w) {
        const Quat4 qa = loadQ(a, stride, i);
        const Quat4 qb = loadQ(b, stride, i);
        const R s = signOf(dot4(qa, qb));
        Quat4 r;
        r.x = O::add(qa.x, O::mul(O::sub(O::mul(qb.x, s), qa.x), w));
        r.y = O::add(qa.y, O::mul(O::sub(O::mul(qb.y, s), qa.y), w));
        r.z = O::add(qa.z, O::mul(O::sub(O::mul(qb.z, s), qa.z), w));
        r.w = O::add(qa.w, O::mul(O::sub(O::mul(qb.w, s), qa.w), w));
        storeQ(out, stride, i, normalizeQ(r));
        for (uint32_t k = 4; k < kPoseStreamCount; ++k) {
            const R va = O::load(a + k * stride + i);
            const R vb = O::load(b + k * stride + i);
            O::store(out + k * stride + i, O::add(va, O::mul(O::sub(vb, va), w)));
        }
    }

    static void blendPose(const float* a, const float* b, float* out, uint32_t stride, float weight) {
        const R w = O::set1(weight);
        for (uint32_t i = 0; i < stride; i += O::kLanes) {
            blendLanes(a, b, out, stride, i, w);
        }
    }

    static void blendPoseMasked(const float* a, const float* b, float* out, uint32_t stride, const float* weights) {
        for (uint32_t i = 0; i < stride; i += O::kLanes) {
            blendLanes(a, b, out, stride, i, O::load(weights + i));
        }
    }

    static void addPose(const float* base, const float* additive, float* out, uint32_t stride, float weight) {
        const R w = O::set1(weight);
        const R one = O::set1(1.0f);
        for (uint32_t i = 0; i < stride; i += O::kLanes) {
            const Quat4 qb = loadQ(base, stride, i);
            const Quat4 qa = loadQ(additive, stride, i);
            const R s = signOf(qa.w);
            // nlerp(identity, s * additive, w)
            Quat4 qw;
            qw.x = O::mul(O::mul(qa.x, s), w);
            qw.y = O::mul(O::mul(qa.y, s), w);
            qw.z = O::mul(O::mul(qa.z, s), w);
            qw.w = O::add(one, O::mul(O::sub(O::mul(qa.w, s), one), w));
            qw = normalizeQ(qw);
            // Hamilton product base * qw
            Quat4 r;
            r.x = O::sub(O::add(O::add(O::mul(qb.w, qw.x), O::mul(qb.x, qw.w)), O::mul(qb.y, qw.z)), O::mul(qb.z, qw.y));
            r.y = O::add(O::add(O::sub(O::mul(qb.w, qw.y), O::mul(qb.x, qw.z)), O::mul(qb.y, qw.w)), O::mul(qb.z, qw.x));
            r.z = O::add(O::sub(O::add(O::mul(qb.w, qw.z), O::mul(qb.x, qw.y)), O::mul(qb.y, qw.x)), O::mul(qb.z, qw.w));
            r.w = O::sub(O::sub(O::sub(O::mul(qb.w, qw.w), O::mul(qb.x, qw.x)), O::mul(qb.y, qw.y)), O::mul(qb.z, qw.z));
            storeQ(out, stride, i, normalizeQ(r));
            for (uint32_t k = 4; k < 7; ++k) {
                const R vb = O::load(base + k * stride + i);
                const R va = O::load(additive + k * stride + i);
                O::store(out + k * stride + i, O::add(vb, O::mul(va, w)));
            }
            for (uint32_t k = 7; k < kPoseStreamCount; ++k) {
                const R vb = O::load(base + k * stride + i);
                const R va = O::load(additive + k * stride + i);
                O::store(out + k * stride + i, O::mul(vb, O::add(one, O::mul(O::sub(va, one), w))));
            }
        }
    }

    static void accumulatePose(const float* src, const float* reference, float* acc, uint32_t stride, float weight) {
        const R w = O::set1(weight);
        for (uint32_t i = 0; i < stride; i += O::kLanes) {
            const Quat4 qs = loadQ(src, stride, i);
            const Quat4 qr = loadQ(reference, stride, i);
            const R s = O::mul(signOf(dot4(qs, qr)), w);
            Quat4 qa = loadQ(acc, stride, i);
            qa.x = O::add(qa.x, O::mul(qs.x, s));
            qa.y = O::add(qa.y, O::mul(qs.y, s));
            qa.z = O::add(qa.z, O::mul(qs.z, s));
            qa.w = O::add(qa.w, O::mul(qs.w, s));
            storeQ(acc, stride, i, qa);
            for (uint32_t k = 4; k < kPoseStreamCount; ++k) {
                const R v = O::load(src + k * stride + i);
                O::store(acc + k * stride + i, O::add(O::load(acc + k * stride + i), O::mul(v, w)));
            }
        }
    }

    static void normalizeRotations(float* pose, uint32_t stride) {
        for (uint32_t i = 0; i < stride; i += O::kLanes) {
            storeQ(pose, stride, i, normalizeQ(loadQ(pose, stride, i)));
        }
    }

    static void poseToMatrices(const float* pose, uint32_t stride, uint32_t count, float* out) {
        const R one = O::set1(1.0f);
        const R two = O::set1(2.0f);
        alignas(64) float tmp[12][O::kLanes];
        for (uint32_t i = 0; i < count; i += O::kLanes) {
            const Quat4 q = loadQ(pose, stride, i);
            const R tx = O::load(pose + 4 * stride + i);
            const R ty = O::load(pose + 5 * stride + i);
            const R tz = O::load(pose + 6 * stride + i);
            const R sx = O::load(pose + 7 * stride + i);
            const R sy = O::load(pose + 8 * stride + i);
            const R sz = O::load(pose + 9 * stride + i);
            const R xx = O::mul(q.x, q.x), yy = O::mul(q.y, q.y), zz = O::mul(q.z, q.z);
            const R xy = O::mul(q.x, q.y), xz = O::mul(q.x, q.z), yz = O::mul(q.y, q.z);
            const R wx = O::mul(q.w, q.x), wy = O::mul(q.w, q.y), wz = O::mul(q.w, q.z);
            O::store(tmp[0], O::mul(O::sub(one, O::mul(two, O::add(yy, zz))), sx));
            O::store(tmp[1], O::mul(O::mul(two, O::sub(xy, wz)), sy));
            O::store(tmp[2], O::mul(O::mul(two, O::add(xz, wy)), sz));
            O::store(tmp[3], tx);
            O::store(tmp[4], O::mul(O::mul(two, O::add(xy, wz)), sx));
            O::store(tmp[5], O::mul(O::sub(one, O::mul(two, O::add(xx, zz))), sy));
            O::store(tmp[6], O::mul(O::mul(two, O::sub(yz, wx)), sz));
            O::store(tmp[7], ty);
            O::store(tmp[8], O::mul(O::mul(two, O::sub(xz, wy)), sx));
            O::store(tmp[9], O::mul(O::mul(two, O::add(yz, wx)), sy));
            O::store(tmp[10], O::mul(O::sub(one, O::mul(two, O::add(xx, yy))), sz));
            O::store(tmp[11], tz);
            const uint32_t lanes = (count - i) < O::kLanes ? (count - i) : O::kLanes;
            for (uint32_t l = 0; l < lanes; ++l) {
                float* m = out + (i + l) * kMatrixFloats;
                for (uint32_t e = 0; e < kMatrixFloats; ++e) {
                    m[e] = tmp[e][l];
                }
            }
        }
    }

    static inline float distanceScalar(const float* f, uint32_t rowStride, uint32_t dims, const float* q,
                                       const float* w, uint32_t r) {
        float acc = 0.0f;
        for (uint32_t d = 0; d < dims; ++d) {
            const float diff = f[d * rowStride + r] - q[d];
            acc = acc + w[d] * (diff * diff);
        }
        return acc;
    }

    static void weightedSquaredDistances(const float* f, uint32_t rowStride, uint32_t dims, const float* q,
                                         const float* w, uint32_t rowBegin, uint32_t rowCount, float* out) {
        uint32_t r = rowBegin;
        const uint32_t end = rowBegin + rowCount;
        // Align to lane boundary with the scalar sequence (identical math).
        while (r < end && (r % O::kLanes) != 0) {
            out[r - rowBegin] = distanceScalar(f, rowStride, dims, q, w, r);
            ++r;
        }
        alignas(64) float lanesOut[O::kLanes];
        for (; r + O::kLanes <= end; r += O::kLanes) {
            R acc = O::set1(0.0f);
            for (uint32_t d = 0; d < dims; ++d) {
                const R diff = O::sub(O::load(f + d * rowStride + r), O::set1(q[d]));
                acc = O::add(acc, O::mul(O::set1(w[d]), O::mul(diff, diff)));
            }
            O::store(lanesOut, acc);
            for (uint32_t l = 0; l < O::kLanes; ++l) {
                out[r - rowBegin + l] = lanesOut[l];
            }
        }
        for (; r < end; ++r) {
            out[r - rowBegin] = distanceScalar(f, rowStride, dims, q, w, r);
        }
    }

    static inline float advanceScalar(float t, float rate, float loop, float dt) {
        float v = t + rate * dt;
        if (loop != 0.0f) {
            v = v - floorExact(v);
        } else {
            v = v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
        }
        return v;
    }

    static void advanceNormalizedTimes(float* times, const float* rates, const float* loopMask, uint32_t count,
                                       float dt) {
        const R vdt = O::set1(dt);
        const R zero = O::set1(0.0f);
        const R one = O::set1(1.0f);
        uint32_t i = 0;
        for (; i + O::kLanes <= count; i += O::kLanes) {
            const R v = O::add(O::load(times + i), O::mul(O::load(rates + i), vdt));
            const R wrapped = O::sub(v, O::floor(v));
            const R clamped = O::minv(O::maxv(v, zero), one);
            O::store(times + i, O::select(O::notZero(O::load(loopMask + i)), wrapped, clamped));
        }
        for (; i < count; ++i) {
            times[i] = advanceScalar(times[i], rates[i], loopMask[i], dt);
        }
    }
};

template <typename O>
constexpr SimdKernels makeKernels(KernelLevel level, void (*multiply)(const float*, const float*, float*, uint32_t)) {
    return SimdKernels{level,
                       &PoseKernels<O>::blendPose,
                       &PoseKernels<O>::blendPoseMasked,
                       &PoseKernels<O>::addPose,
                       &PoseKernels<O>::accumulatePose,
                       &PoseKernels<O>::normalizeRotations,
                       &PoseKernels<O>::poseToMatrices,
                       multiply,
                       &PoseKernels<O>::weightedSquaredDistances,
                       &PoseKernels<O>::advanceNormalizedTimes};
}
