# Validation

## Tests (CTest, `CYKINE_BUILD_TESTS=ON`)

| Test | Jalon | Contenu |
| --- | --- | --- |
| `cykine_contracts` | 0 | `sizeof/alignof/offsetof` des structs partagées (GpuAnimDriver = 32 o), SoA, tri topologique, hash, allocateur, dispatch, job system, maths |
| `cykine_compression_simd_regression` | 0 | erreur < 1 mm (clés et entre clés), ratio > 5x, codec `.cykine` (corruption, version), parité de tous les ISA vs scalaire (bit à bit), root motion, 0 allocation |
| `cykine_graph_motionmatch_regression` | 1 | notifies, BlendSpaces, SyncGroups (100k pas), Inertialization C1 (quintique / cubique), graphe + state machine, layered / additive, Motion Matching, parité SIMD de la recherche, 0 allocation |
| `cykine_ik_retarget_regression` | 2 | Two-Bone, Aim, FABRIK, FBIK, Foot Lock (escalier, verrou, mur 90°, plafond 180°, pente), secondary motion, FACS, retargeting 1,80 → 3,20 m |
| `cykine_physical_animation_regression` | 3 | simulateur rig mock : PD, hit reaction, pas de rattrapage, catch-fall, full ragdoll, FaceUp / FaceDown, get-up sans pop, 0 allocation |
| `cykine_unified_tier_batvat_regression` | 4 | bake BAT/VAT, parité CPU == BAT, VAT == BAT, promotion VAT → BAT → CPU et démotion < 1 mm, 50k drivers, hystérésis, 0 allocation |
| `cykine_gltf_import_regression` | 5 | glTF data URI, `.gltf` + `.bin`, GLB : squelette, IBM, LINEAR/STEP, courbes de morph, mesh skinné, morph target, pipeline complet |
| `cykine_cyphys_bridge_regression` | 5 | (preset `windows-x64-cyphys`) capsules + ConeTwist, cinématique, couples PD vs limp, raycasts, contrôleur sur Cyphys |
| `cykine_measurements_quick` | 5 | mesures rapides + preuve 0 allocation `evaluate()` / `updateTiers()` |
| `cykine_slang_layout` | 0/4 | offsets C++ == réflexion `slangc` pour chaque struct partagée + compilation SPIR-V des 3 points d'entrée |

Tous les tests sont compilés en `/W4 /WX` (MSVC) ou `-Wall -Wextra -Wpedantic -Werror`.

État vérifié (Windows x64, MSVC 2022, Release) :

| Preset | Résultat |
| --- | --- |
| `windows-x64-tests` (SIMD + glTF + exemples + mesures) | 9/9 |
| `windows-x64-cyphys` (+ `CyKine::CyphysBridge` sur Cyphys::Runtime installé) | 10/10 |
| `windows-x64-scalar` (`CYKINE_ENABLE_SIMD=OFF`) | 9/9 |
| `windows-x64-asan` (Debug, AddressSanitizer sur toutes les cibles, exemples compris) | 8/8 (sans `cykine_measurements_quick`) |
| `scripts/verify_simd.py` (CYKINE_SIMD = scalar … sve) | PASS |
| `cmake --install … --prefix build/install` + `tests/consumer` | OK ; shaders compilés en SPIR-V depuis `CyKine_SHADERS_DIR` seul |

Non vérifié sur cette machine : Linux / macOS (preset `portable-tests`), Android NDK
(`scripts/build_android.py`), exécution réelle des kernels NEON / SVE.

## Scripts

```text
python scripts/build.py [--preset windows-x64-tests] [--with-cyphys auto] [--install-prefix build/install]
python scripts/validate.py         # tests + scalar + ASan + cyphys (si installé) + install + consommateur + sweep SIMD
python scripts/verify_simd.py      # CYKINE_SIMD=scalar|sse2|avx2|avx512|neon|sve sur les tests SIMD
python scripts/build_android.py    # NDK arm64-v8a (preset android-arm64)
```

## Mesures (`cykine_measurements`, Windows x64, MSVC 2022, Release, AVX-512)

| Mesure | Valeur |
| --- | --- |
| 1 000 rigs CPU (2 clips + blend + FK + palette) — scalaire | 7,57 ms/frame |
| idem — SSE2 / AVX2 / AVX-512 | 6,35 / 4,12 / 3,59 ms/frame |
| idem — pool de threads (24 workers) | 0,81 ms/frame |
| 50 000 `GpuAnimDriver` `updateTiers()` | 0,12 ms/frame |
| Drivers à uploader (50 000 agents) | 1 600 000 o |
| BAT | 16 o / os / frame (≈ 1,89 Mo pour 100 clips × 1 s × 30 Hz × 40 os) |
| Recherche Motion Matching (81 entrées) | 0,25 µs |
| Ratio de compression (marche) | 10,4x |
| Allocations dans `evaluate()` / `updateTiers()` | 0 / 0 |

Les chiffres varient selon la machine ; `cykine_measurements --json out.json` les exporte.
