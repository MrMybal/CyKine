---
id: tracing
title: Débogage avec CyInsightLib
description: Capturer les portées CPU, métriques de charge et diagnostics de CyKine dans la session hôte.
section: CyKine
order: 85
parent: overview
sourceRevision: 2
---
## Activer l'instrumentation {#build}

`CYKINE_TRACE=ON` instrumente les modules compilés de CyKine. Il n'active pas l'instrumentation de CySkalyr, CySokl, Cyphys ou cgltf. Le défaut est OFF : CyKine n'ajoute ni recherche du SDK, ni téléchargement, ni liaison au runtime et les arguments des sondes ne sont pas évalués. Optimisation du build et suivi sont indépendants.

```bash
python scripts/build.py --preset windows-x64-trace
build/windows-x64-trace/Release/cykine_ex_trace.exe build/windows-x64-trace/cykine.cytrace
```

Sous Linux, utilisez le preset `portable-trace` et lancez `build/portable-trace/cykine_ex_trace`. L'exemple évalue 120 images et 128 agents, puis indique le nombre d'événements capturés/perdus. Avec le suivi désactivé, le même exemple effectue le calcul sans ouvrir de fichier de trace. Il nécessite le module Cook.

Le preset de suivi utilise les mêmes préfixes des dépendances de base que le preset de test ordinaire. Sans cible fournie par le parent ni package installé, CyKine récupère CyInsightLib depuis son dépôt public GitHub au tag `v0.1.1` (commit `bc844721f2c1be0d037cc506be4f7d0d921329a4`), la version utilisée par toutes les bibliothèques de l'application. Aucun identifiant ne doit figurer dans les fichiers CMake ou les URL.

## Réutiliser le runtime hôte {#runtime}

Privilégiez la cible `CyInsightLib::CyInsightLib` existante de l'hôte. CyKine la réutilise et exige un runtime **partagé** pour que chaque DLL/plugin instrumenté voie la même session. Vous pouvez aussi fournir un package CyInsightLib 0.1.1 installé dans `CMAKE_PREFIX_PATH`. Réglez `CYKINE_TRACE_FETCH=OFF` pour imposer ces sources et empêcher un téléchargement. `FETCHCONTENT_SOURCE_DIR_CYINSIGHTLIB` peut désigner une copie locale du SDK.

CyKine reste statique quel que soit le choix partagé du runtime. `BUILD_SHARED_LIBS` et les options du SDK sont limités à sa configuration. Les packages instrumentés installés exposent `CyKine_HAS_TRACE=ON` et résolvent CyInsightLib par `find_dependency` ; les packages ordinaires exposent OFF. Déployez une seule `CyInsightLib.dll` compatible à côté de l'application sous Windows, ou résolvez la même `.so` dans votre déploiement Linux/Android. Les exemples/tests CyKine copient automatiquement leurs DLL d'exécution sous Windows. Alignez compilateur, architecture, runtime C++ et configuration dans le processus.

## Piloter la session depuis l'application {#session}

Les bibliothèques émettent des sondes ; elles ne démarrent pas de session, ne marquent pas les images de l'application et n'ouvrent pas de fichiers. L'hôte peut collecter CyKine avec ses propres sondes :

```cpp
#include <CyInsightLib/CyInsight.hpp>

cyi::Session session;
cyi::Config config;
config.file = "animation.cytrace";
std::string error;
const bool tracing = session.Start(config, error);
CYI_THREAD_NAME("Main");
for (std::uint64_t frame = 0; frame < 120; ++frame) {
    CYI_FRAME_BEGIN(frame);
    // Mettre à jour et évaluer vos objets CyKine ici.
    CYI_FRAME_END();
}
// Fermer les portées et rejoindre les threads de l'application/CyKine avant Stop.
session.Stop();
```

Liez l'hôte à la même cible runtime. Traitez les erreurs de `Start` tout en laissant le travail applicatif s'exécuter. Une chaîne `config.file` vide active seulement le direct. `session.Read()` peut allouer : appelez-le depuis l'éditeur ou l'overlay, hors du travail mesuré. Par défaut, la collecte tourne en arrière-plan ; avec `background_thread=false`, appelez `Pump()` depuis la boucle de contrôle. Ne gérez jamais une session dans `DllMain` ou un destructeur statique de DLL. Arrêtez-la avant de décharger les modules qui possèdent les descriptions de sondes.

## Lire la capture {#events}

Les portées portent le préfixe `CyKine.` et identifient échantillonnage, mise à jour/évaluation du graphe, inertialisation, recherche de mouvements, mélange de poses/FK/skinning, IK, contact au terrain, retargeting, mouvements faciaux/secondaires, contrôleurs physiques, évaluation CPU de référence BAT/VAT, tiers/promotion, cuisson, entrées/sorties binaires et adaptateurs optionnels. Les noyaux SIMD, accesseurs par os et shaders ne sont pas instrumentés. Les durées CPU autour d'un adaptateur comprennent ses appels à sa dépendance ; elles n'ajoutent pas de sondes dans celle-ci et ne représentent pas un temps GPU.

Les jauges rapportent `CyKine.SampleBones`, `CyKine.MotionSearchEntries`, `CyKine.TierAgents`, `CyKine.CompressionError` (cm) et `CyKine.CompressionRatio`. Les échecs de compression, assets binaires invalides et échecs de lecture/analyse glTF émettent des avertissements. Les threads de travail CyKine sont nommés `CyKine.Worker` et les lots ont leur propre portée CPU.

Ouvrez le `.cytrace` avec vos outils CyInsight, ou lisez-le avec `CyInsightLib::Trace` et `cyi::ReadTrace`. Augmentez les capacités de threads/événements ou la fréquence de collecte si la capture rapporte des pertes. Les fichiers contiennent durées, emplacements source et messages de diagnostic ; conservez-les comme artefacts de développement.
