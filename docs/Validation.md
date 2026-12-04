# Validation

## Tests (CTest, `CYKINE_BUILD_TESTS=ON`)

| Test | Jalon | Contenu |
| --- | --- | --- |
| `cykine_contracts` | 0 | `sizeof/alignof/offsetof` des structs partagées (GpuAnimDriver = 32 o), SoA, tri topologique, hash, allocateur, dispatch, job system, maths |
| `cykine_cyngine_base_link` | portage | CySkalyr 0.12.0 et CySokl 0.3.1 liés une seule fois (versions des en-têtes == bibliothèques), variante statique ou partagée, environnement flottant strict dans le test, CySkalyr et CyKine::Core, palier actif de chaque bibliothèque |
| `cykine_frame_invariance` | portage | même animation avant / après le passage au repère Cyngine et aux cm (références glTF / m de `tests/data/FrameInvarianceGolden.h` converties par `kGltfFrame`) : poses (clé brute + FK < 1e-3 cm, compressée < 0,1 cm), même entrée de motion matching à chaque image (600), même cadence / taille des atlas BAT et VAT |
| `cykine_job_system_stress` | portage | pools de 0 à 6 threads créés et détruits, grains 1 à 300, plages vides, `defaultJobSystem`, 64 personnages évalués en parallèle == en série au bit près (écrit pour TSan) |
| `cykine_compression_simd_regression` | 0 | erreur < 1 mm (clés et entre clés), ratio > 5x, codec `.cykine` format 2 (corruption, version, format 1 refusé avec son message, taille = section `CLIP`), ordre stable des notifies / sync markers à temps égal, parité de tous les ISA vs scalaire (bit à bit), root motion, 0 allocation |
| `cykine_graph_motionmatch_regression` | 1 | notifies, BlendSpaces, SyncGroups (100k pas), Inertialization C1 (quintique / cubique), graphe + state machine, layered / additive, Motion Matching, parité SIMD de la recherche, 0 allocation |
| `cykine_ik_retarget_regression` | 2 | Two-Bone, Aim, FABRIK, FBIK, Foot Lock (escalier, verrou, mur 90°, plafond 180°, pente), secondary motion, FACS, retargeting 1,80 → 3,20 m |
| `cykine_physical_animation_regression` | 3 | simulateur rig mock : PD, hit reaction, pas de rattrapage, catch-fall, full ragdoll, FaceUp / FaceDown, get-up sans pop, 0 allocation |
| `cykine_unified_tier_batvat_regression` | 4 | bake BAT/VAT, parité CPU == BAT, VAT == BAT, promotion VAT → BAT → CPU et démotion < 1 mm, 50k drivers, hystérésis, 0 allocation |
| `cykine_gltf_import_regression` | 5 | glTF data URI, `.gltf` + `.bin`, GLB : squelette, IBM, LINEAR/STEP, courbes de morph, mesh skinné, morph target, pipeline complet |
| `cykine_cyphys_bridge_regression` | 5 | (presets `*-cyphys*`, Cyphys 0.3.1) capsules + ConeTwist, pose tenue par Cyphys (`WorldRigidTransform`) == pose animée, collisions internes (paires articulées, chevauchement à la création, `disableSelfCollision`), gravité (0, 0, −981), cinématique, couples PD vs limp, raycasts, chute limp sans énergie ajoutée et au repos, contrôleur sur Cyphys |
| `cykine_measurements_quick` | 5 | mesures rapides + preuve 0 allocation `evaluate()` / `updateTiers()` |
| `cykine_slang_layout` | 0/4 | offsets C++ == réflexion `slangc` pour chaque struct partagée + compilation SPIR-V des 3 points d'entrée |

Tous les tests sont compilés en `/W4 /WX` (MSVC) ou `-Wall -Wextra -Wpedantic -Werror`.

État vérifié (CyKine 0.2.0, phase 3 du portage : API, format `.cykine` 2, pont Cyphys 0.3.1) :

| Plateforme / preset | Résultat |
| --- | --- |
| Windows x64, MSVC 2022 : `windows-x64-tests` (statique), `windows-x64-tests-shared` | 12/12, 12/12 |
| Windows : `windows-x64-cyphys`, `windows-x64-cyphys-shared` (pont sur les préfixes `install`, `install-shared` de Cyphys) | 13/13, 13/13 |
| Windows : `windows-x64-scalar`, `windows-x64-debug` (dépendances Debug depuis leur commit) | 12/12, 12/12 |
| Windows : `windows-x64-asan` (Debug, AddressSanitizer sur toutes les cibles et les dépendances) | 11/11 (sans `cykine_measurements_quick`) |
| Linux x64 (Ubuntu 24.04) : `portable-tests`, `portable-tests-shared`, GCC 13.3 et Clang 18.1 | 11/11 dans les quatre cas |
| Linux : `portable-cyphys`, `portable-cyphys-shared` (préfixes `install-linux`, `install-linux-shared`), GCC 13.3 et Clang 18.1 | 12/12 dans les quatre cas |
| Linux : `portable-tsan`, Clang 18.1, ThreadSanitizer sur CyKine, CySkalyr et CySokl | 11/11, aucun rapport |
| Android arm64 (Meta Quest 3, NDK 27.2, API 28) : `android-arm64`, `android-arm64-shared` | 11 tests × 2 variantes × paliers NEON et scalaire : tous passent |
| Android : `android-arm64-cyphys` (préfixe `install-android-arm64-v8a`, CySkalyr statique) | pont : NEON et scalaire, passe |
| `scripts/verify_simd.py` (CYSOKL_MAX_CPU_BACKEND = scalar … sve) | PASS |
| `cmake --install` dans `build/install-check` + `tests/consumer` | OK |
| Préfixe publié `build/install` (0.2.0, remplacé fichier par fichier depuis une installation vérifiée) + `tests/consumer` | OK |

CyKine 0.3.0 sur CySkalyr 0.12.0, CySokl 0.3.1 et CyInsightLib 0.1.1 (2026-12-04, Windows x64, MSVC 2022) :

| Plateforme / preset | Résultat |
| --- | --- |
| `windows-x64-tests`, `windows-x64-tests-shared`, `windows-x64-scalar` | 12/12, 12/12, 12/12 |
| `windows-x64-debug`, `windows-x64-asan` (préfixes `build/deps` reconstruits depuis CySokl `a2a6c2d` et CySkalyr `a1414a4`) | 11/11, 10/10 |
| `windows-x64-trace` (CyInsightLib récupéré au tag `v0.1.1`, commit `bc84472`) | 12/12 |
| `scripts/verify_simd.py`, `build/install-check` + consommateur, préfixe publié `build/install` (0.3.0) + consommateur | PASS, OK, OK |
| Pont sur Cyphys 0.3.1 (commit `36e75ee`, compilé contre CySkalyr 0.12.0) | 194/194 vérifications |
| `windows-x64-cyphys` sur le préfixe Cyphys installé, 0.4.0 (`e02407a`) | 12/13 : la chute avec moteurs finit à 110,7 cm/s (seuil 100). Même résultat avec Cyphys 0.4.0 recompilé contre CySkalyr 0.12.0 : changement de comportement du solveur de Cyphys 0.4.0, à traiter avec sa mise à jour |

Non revérifiés pour ce passage : Linux, ThreadSanitizer et Android.

Non vérifié : macOS, Windows ARM64, exécution des noyaux SVE (le Quest 3 n'a pas SVE).

## Scripts

```text
python scripts/build.py [--preset windows-x64-tests] [--with-cyphys auto] [--install-prefix build/install]
python scripts/validate.py         # statique + partagé + scalar + Debug + ASan (+ --with-cyphys) + install-check + consommateur + sweep SIMD
python scripts/build_deps.py --variant windows-debug|windows-asan|linux-tsan   # CySkalyr / CySokl depuis leur commit
python scripts/verify_simd.py      # CYSOKL_MAX_CPU_BACKEND=scalar|sse2|sse42|avx2|avx512|neon|sve sur les tests SIMD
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
