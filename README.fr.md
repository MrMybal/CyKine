<table width="100%">
  <tr>
    <td width="300" align="left" valign="top">
      <a href="Documentation/Documentation.html#/fr/overview">Manuel local</a><br>
      <a href="https://github.com/MrMybal/CyKine">GitHub</a><br><br>
      <sub>README</sub><br>
      <a href="README.md">English</a> · <a href="README.fr.md">Français</a>
    </td>
    <td width="400" align="center" valign="middle"><strong>CyKine</strong><br><sub>C++20 · Slang</sub></td>
    <td width="300" align="right" valign="top">
      <p><sub>Licence</sub><br><a href="LICENSE"><strong>MIT</strong></a></p>
      <p><sub>Version</sub><br><a href="VERSION.fr.md"><strong>0.3.0</strong></a><br><sub>Distribution source</sub></p>
      <sub>Windows x64 · Linux x64 · Android arm64</sub>
    </td>
  </tr>
</table>

<h1 align="center">CyKine</h1>

Bibliothèque C++20 et Slang d'animation squelettique, de rigging procédural, d'animation physique et de foules GPU de **Cyngine**, destinée aux développeurs de moteurs et de jeux.

> **0.3.0** — Suivi CyInsightLib optionnel, CySkalyr 0.12.0 et CySokl 0.3.1. Mêmes API et format `.cykine` que la 0.2. Consultez les [notes de version et limites connues](VERSION.fr.md).

## Utiliser CyKine

Préparez des clips depuis glTF, compressez-les et partagez-les entre personnages CPU, rigs physiques et foules GPU. L'hôte garde la gestion du rendu, de la navigation et du monde physique. Repère : **+X avant, +Y droite, +Z haut**, main gauche ; **1 unité = 1 cm**.

## Fonctionnalités

- **Animation CPU** : squelettes SoA, dispatch SIMD, compression Smallest-Three adaptative, graphes, machines d'états, SyncGroups, BlendSpaces et inertialisation.
- **Locomotion et rigging** : motion matching SIMD, IK Two-Bone/Aim/FABRIK/full-body, contacts des pieds, retargeting, mouvements secondaires et canaux faciaux ARKit/FACS.
- **Animation physique** : pont agnostique, profils PD par os, équilibre, réactions aux impacts, protection et transitions ragdoll/relevé ; pont Cyphys optionnel.
- **Foules CPU/GPU** : quatre tiers, driver commun de 32 octets, atlas BAT/VAT et promotion à la demande.

---

## Installation

CyKine se construit depuis les sources. Le projet fournit des presets Windows x64 (MSVC 2022), Linux x64 (Ninja) et Android arm64 (NDK). Le moteur de rendu compile les shaders Slang pour sa propre intégration.

Après compilation, installez le package avec `--install-prefix build/install`, puis liez-le depuis votre application :

```cmake
find_package(CyKine 0.3 CONFIG REQUIRED)
target_link_libraries(game PRIVATE CyKine::CyKine)
# CyKine::Core / CyKine::Cook / CyKine::Gltf / CyKine::CyphysBridge
```

## Sources, compilation et dépendances

Prérequis : compilateur **C++20**, **CMake ≥ 3.24**, Python 3 pour les scripts, **CySkalyr 0.12.0** et **CySokl 0.3.1** installés dans des dépôts voisins. Les presets Windows attendent `../CySkalyr/build/install` et `../CySokl/build/install` ; Linux utilise `install-linux`. Fournissez `CMAKE_PREFIX_PATH` pour d'autres emplacements. Gardez la même variante statique/partagée dans le processus.

```bash
git clone https://github.com/MrMybal/CyKine.git
cd CyKine
python scripts/build.py --preset windows-x64-tests --install-prefix build/install
```

Sous Linux, utilisez `--preset portable-tests`. `windows-x64-tests-shared` et `portable-tests-shared` choisissent les dépendances partagées. Pour Android : `python scripts/build_android.py`. L'importeur glTF est activé par les presets de test ; le pont **Cyphys 0.3.1** reste optionnel (`CYKINE_ENABLE_CYPHYS=OFF`). Le build CMake ordinaire ne télécharge aucune dépendance ; le build de suivi peut récupérer la révision figée du runtime CyInsightLib.

Ouvrez [Documentation/Documentation.html](Documentation/Documentation.html#/fr/overview) après clonage ou depuis le package installé : le lecteur complet fonctionne en local, sans serveur. GitHub affiche le fichier HTML comme une source ; clonez le dépôt pour lire le manuel.

Pour capturer les durées et diagnostics, utilisez `--preset windows-x64-trace` (ou `portable-trace`), puis `cykine_ex_trace`. Le mode `CYKINE_TRACE` est désactivé par défaut et ne modifie pas les dépendances. Consultez le [guide CyInsightLib](Documentation/Documentation.html#/fr/tracing).

---

## Licence

CyKine est sous [licence MIT](LICENSE). Copyright © 2026 MrMybal CyberAlien.

| Bibliothèque · sources | Licence · texte | Utilisation / périmètre |
| --- | --- | --- |
| [CySkalyr 0.12.0](https://github.com/MrMybal/CySkalyr) | [MIT](https://github.com/MrMybal/CySkalyr/blob/main/LICENSE) | Mathématiques, requises |
| [CySokl 0.3.1](https://github.com/MrMybal/CySokl) | [MIT](https://github.com/MrMybal/CySokl/blob/main/LICENSE) | Types et détection CPU, requis |
| [cgltf 1.15](https://github.com/jkuhlmann/cgltf) | [MIT](third_party/licenses/cgltf.LICENSE.txt) | Importeur glTF optionnel, vendorisé |
| [Cyphys 0.3.1](https://github.com/MrMybal/Cyphys) | [MIT](https://github.com/MrMybal/Cyphys/blob/main/LICENSE) | Pont physique optionnel ; conserver ses notices tierces |
| [CyInsightLib 0.1.1](https://github.com/MrMybal/CyInsightLib) | [MIT](third_party/licenses/CyInsightLib.LICENSE.txt) | Runtime partagé optionnel pour le débogage |
| [CyDoc 0.2.0](https://github.com/MrMybal/CyDoc) | [MIT](Documentation/DocData/assets/notices/CyDoc.LICENSE.txt) | Lecteur du manuel uniquement |
| [marked](https://github.com/markedjs/marked) / [PrismJS](https://github.com/PrismJS/prism) / [esbuild](https://github.com/evanw/esbuild) | [MIT: marked](Documentation/DocData/assets/notices/marked.LICENSE.txt) · [PrismJS](Documentation/DocData/assets/notices/prismjs.LICENSE.txt) · [esbuild](Documentation/DocData/assets/notices/esbuild.LICENSE.txt) | Génération du manuel uniquement ; notices dans la chaîne npm |

Conservez les notices complètes distribuées avec les composants. Ce tableau en est l'index.

## Références

- [Manuel](Documentation/Documentation.html#/fr/overview) · [Notes de version](VERSION.fr.md)
- [Dépôt](https://github.com/MrMybal/CyKine) · [Problèmes](https://github.com/MrMybal/CyKine/issues)
