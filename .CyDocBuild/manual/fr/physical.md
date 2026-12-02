---
id: physical
title: Animation physique
description: Raccorder un rig physique et piloter ragdolls actifs, réflexes et relevés.
section: CyKine
order: 50
parent: overview
sourceRevision: 1
---
## Pont et profils {#bridge}

Implémentez `IPhysicsRigBridge` pour lire les corps, fournir les cibles cinématiques et les moteurs, ou activez `CyKine::CyphysBridge` sur Cyphys 0.3.1. CyKine n'avance pas automatiquement un monde physique arbitraire.

`PhysicalProfile` règle par os raideur, amortissement, limite de couple et poids physique. Commencez par `makeAnimated`, `makeActive` ou `makeLimp` ; mélangez les profils pour les transitions. `computePdTorque` borne la réponse proportionnelle/dérivée par `maxTorque`. Gardez les gains angulaires dans les [unités Cyngine](doc:overview#coordinates).

## Équilibre, réflexes et récupération {#recovery}

`BalanceController` calcule centre de masse, polygone d'appui et capture point, prévoit les pas de rattrapage et attend le contact réel. `ReflexBehaviors` fournit réactions localisées aux impacts, mains d'amortissement de chute et protection de la tête. `PhysicalAnimationController` les combine avec les profils, l'IK et `RagdollTransition`.

La chaîne d'états est Animated ↔ ActiveRagdoll ↔ FullRagdoll → Resting → GettingUp → Animated. Les seuils de vitesse et de durée au repos déterminent le relevé. L'orientation du torse choisit FaceUp/FaceDown, la racine se réaligne sous le bassin et la pose physique initialise l'inertialisation. Fournissez les clips de relevé adaptés.

## Avancer Cyphys {#cyphys}

Créez le pont avec le squelette, la liste des os simulés, la pose initiale et la transformation du personnage. Les capsules suivent Z local ; la torsion ConeTwist utilise X local. L'adaptateur exclut des collisions internes les corps articulés et les capsules qui se chevauchent initialement ; `disableSelfCollision` désactive tous les contacts internes.

Appelez `update()` du contrôleur, puis `CyphysRigBridge::step(world, dt, 4)` pour quatre sous-pas moteurs/physique. Si le moteur avance le monde ailleurs, appelez plutôt `applyDrives(h)` avant chaque `step(h)` physique. Gardez un seul responsable de l'avancement du monde. Détruisez le pont pour retirer ses exclusions de collision. Consultez `examples/PhysicalAnimationBalanceDemo.cpp` pour le parcours du contrôleur.
