---
id: animation
title: Graphes d'animation et motion matching
description: Mélanger les clips, synchroniser la locomotion et changer de mouvement.
section: CyKine
order: 30
parent: overview
sourceRevision: 1
---
## Graphes et états {#graph}

Construisez un `AnimGraph` avec des nœuds de clip, BlendSpace 1D/2D, mélange à deux entrées, couches, animation additive et machine d'états, puis compilez-le avant de créer les instances. Le graphe compilé utilise une table plate de nœuds. Allouez la pile de poses de chaque instance avant l'évaluation.

Les paramètres des machines d'états sont des flottants, booléens ou triggers. Les conditions se combinent avec ET ; les transitions gèrent temps de sortie normalisés, priorités, départ depuis tout état et interruptions. Choisissez Crossfade, Inertialize ou Immediate selon la continuité souhaitée.

## Synchronisation et événements {#sync}

Utilisez les SyncGroups pour les clips de locomotion qui doivent partager leur phase. Le membre de poids le plus élevé dirige l'accumulateur commun. Le mode marqueurs aligne les segments définis, comme les contacts des pieds gauche/droit ; le mode normalisé aligne le cycle entier. Les notifies comprennent des événements instantanés et des fenêtres Begin/End. À temps égal, événements et marqueurs gardent l'ordre source. Filtrez si nécessaire les événements de pas de faible poids dans le consommateur audio.

## Inertialisation {#inertial}

`Inertializer` enregistre l'écart de pose et de vitesse entre la sortie et la cible, puis le réduit par une courbe quintique ou cubique. Il évite d'évaluer deux graphes complets pendant toute la transition. `start()` utilise les poses précédentes ; `startFromPose()` démarre avec une vitesse d'écart nulle et sert aux promotions GPU et aux relevés. Conservez l'historique de poses et un pas de temps cohérent.

## Motion matching {#matching}

`MotionDbBuilder` échantillonne les clips en features de 27 dimensions dans le repère racine : positions/vitesses des pieds, vitesse des hanches et positions/directions de trajectoire prévue. `MotionMatchingController` recherche les features normalisées et pondérées à chaque `searchInterval`, applique un biais de continuation et exclut les images proches du clip courant. `trajectoryHalflife` règle le lissage de trajectoire. Chaque changement sélectionné lance une inertialisation.

Préparez la base à la cuisson et fournissez les objectifs de trajectoire depuis la navigation. L'exemple `examples/MotionMatchingAndIkDemo.cpp` de la distribution source réunit ces étapes.
