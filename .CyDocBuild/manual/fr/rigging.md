---
id: rigging
title: Rigging procédural
description: Utiliser IK, contacts au sol, retargeting, mouvements secondaires et morphs faciaux.
section: CyKine
order: 40
parent: overview
sourceRevision: 1
---
## Choisir un solveur IK {#ik}

| Solveur | Usage |
| --- | --- |
| Two-Bone | Bras et jambes ; pôle, portée adoucie, limites d'angle et alignement de l'effecteur |
| Aim / Look-At | Regard réparti le long d'une chaîne avec limite conique |
| FABRIK | Chaînes itératives avec cônes articulaires et gestion des cibles inatteignables |
| Full-Body IK | Effecteurs multiples, ajustement du bassin et réponse du haut du corps |

Les solveurs travaillent sur les paires de poses locale/modèle dans l'espace du personnage et actualisent le sous-arbre concerné. `IkResult::distanceError` est en cm ; `angleError` est en radians. Vérifiez le résultat pertinent à la place du champ `error` supprimé de la 0.1.

## Verrouiller les pieds au terrain {#feet}

Fournissez `ITerrainRaycastProvider`. FootLock lance les rayons dans la direction opposée au haut du personnage, gère escaliers et surfaces orientées, verrouille les pieds plantés et les libère au-delà de `unlockDistance`. Réglez la hauteur de cheville et tous les seuils de distance en cm. Fournissez l'orientation réelle du personnage pour les murs et plafonds. Le bassin suit l'appui le plus bas ; les pieds en vol conservent leur dégagement animé.

## Transférer et enrichir le mouvement {#retarget}

Le retargeting transfère les rotations en espace modèle avec compensation de pose de référence, adapte translation des hanches et root motion au rapport des hauteurs de hanches et peut corriger les pieds par IK. `alignBindDirections` gère les directions de référence différentes, comme les poses T/A.

SecondaryMotion utilise des chaînes Verlet amorties à sous-pas fixes, avec contraintes de longueur et limites angulaires. Initialisez les chaînes depuis la pose animée ; conservez des sous-pas stables pour capes, queues ou antennes.

## Animation faciale {#facial}

FacialRig associe 52 canaux ARKit aux morph targets creux, couples correctifs et pilotes d'os. Liez les courbes de clip avec `bindClip`, puis ajoutez des overrides procéduraux de clignement ou de visèmes avec `setOverride`. `MorphTargetSet` stocke les deltas creux de position/normale. Consultez `examples/RetargetingAndFacialDemo.cpp`.
