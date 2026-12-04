---
id: quickstart
title: Compiler et installer
description: Préparer les dépendances, choisir un preset et installer le package CMake.
section: CyKine
order: 10
parent: overview
sourceRevision: 3
---
## Prérequis {#requirements}

Utilisez un compilateur C++20 et CMake 3.24 ou ultérieur. Les presets Windows utilisent Visual Studio 2022 x64 ; les presets Linux portables utilisent Ninja. Android demande une chaîne NDK arm64. Slang est optionnel pour valider les shaders et nécessaire pour compiler les shaders fournis dans votre moteur de rendu.

Installez **CySkalyr 0.12.0** et **CySokl 0.3.1** dans des dépôts voisins. Les préfixes Windows par défaut sont `../CySkalyr/build/install` et `../CySokl/build/install` ; les presets Linux utilisent `install-linux`. Gardez la même variante statique/partagée pour toutes les bibliothèques d'un processus. Pour d'autres emplacements, fournissez `CMAKE_PREFIX_PATH` à la configuration.

## Compiler sous Windows {#windows}

```bash
git clone https://github.com/MrMybal/CyKine.git
cd CyKine
python scripts/build.py --preset windows-x64-tests --install-prefix build/install
```

Cette commande construit l'exécution, les outils de cuisson, l'importeur glTF et les exemples, puis installe bibliothèques, en-têtes, shaders, fichiers CMake et ce manuel. `windows-x64-tests-shared` choisit les dépendances CySkalyr/CySokl partagées ; les bibliothèques compilées de CyKine restent statiques.

## Compiler sous Linux {#linux}

```bash
cmake --preset portable-tests
cmake --build build/portable-tests --parallel
cmake --install build/portable-tests --prefix build/install
```

Utilisez `portable-tests-shared` pour les dépendances de base partagées. Android utilise `android-arm64` ou `android-arm64-shared` et `scripts/build_android.py`.

## Choisir les modules {#modules}

| Option CMake | Défaut | Rôle |
| --- | --- | --- |
| `CYKINE_TRACE` | OFF | [Suivi CyInsightLib](doc:tracing), uniquement dans CyKine |
| `CYKINE_BUILD_COOK` | ON | Compression, base de mouvements et cuisson d'atlas |
| `CYKINE_BUILD_GLTF` | OFF | Importeur glTF/GLB ; nécessite Cook |
| `CYKINE_ENABLE_CYPHYS` | OFF | Adaptateur optionnel Cyphys 0.3.1 |
| `CYKINE_ENABLE_SIMD` | ON | Noyaux propres aux architectures |
| `CYKINE_DETERMINISTIC` | ON | Compilation flottante stricte |
| `CYKINE_BUILD_EXAMPLES` | OFF | Exemples en ligne de commande |

Les presets de test activent glTF et les exemples. Les presets Cyphys comprennent `windows-x64-cyphys`, `windows-x64-cyphys-shared`, `portable-cyphys`, `portable-cyphys-shared` et `android-arm64-cyphys`. Ils attendent les dépendances installées correspondantes ; le préfixe Cyphys Windows statique demande aussi son préfixe Cyprism.

Suite : [consommer le package](doc:integration#cmake).
