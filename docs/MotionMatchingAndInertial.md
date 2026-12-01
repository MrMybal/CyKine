# Motion Matching, graphe d'animation & Inertialization

## Inertialization (`graph/Inertializer.h`)

Au lieu d'évaluer source **et** cible pendant un fondu (double évaluation), on enregistre une seule
fois l'offset entre la dernière pose affichée et la nouvelle cible, puis on le fait décroître par
canal (translation xyz + rotation en axe×angle xyz, par os) :

* **quintique** (Bollo) : `x(0)=x0, x'(0)=v0, x(T)=x'(T)=x''(T)=0`, durée réduite à `−5·x0/v0` si la
  vitesse va vers zéro (évite le dépassement) ;
* **cubique** : `x(0)=x0, x'(0)=v0, x(T)=x'(T)=0`.

`start()` part de la **source extrapolée** à la frame courante (`prev + (prev − prevPrev)`), l'offset
de vitesse vaut `v_source − v_cible` (cible à la frame précédente optionnelle) : C0 et C1 exacts par
construction. `startFromPose()` (vitesse nulle) sert aux promotions BAT → CPU et aux relevés.

Mesuré (marche → course) : |Δv| à la frame de bascule 0,17 m/s (variation naturelle 0,24 m/s) contre
10,7 m/s pour une coupure sèche ; offset nul (< 1e-5) après `T`.

## Graphe (`graph/AnimGraph.h`)

Graphe **compilé plat** (tableau de nœuds, arbre validé) : `Clip`, `BlendSpace1D`, `BlendSpace2D`
(triangulation de Delaunay Bowyer-Watson + projection sur l'enveloppe), `Blend2`, `Layered`
(`BoneMask`), `Additive` (référence = clip ou bind), `StateMachine` (états → nœuds, donc
hiérarchique). Mise à jour en deux passes (poids + temps, puis SyncGroups), évaluation récursive sur
une pile de poses préallouée, notifies (`AnimNotifies.h`, événements instantanés + fenêtres
Begin/End, bouclage) et root motion pondéré.

* **State machines** : paramètres float / bool / trigger (consommés au tir), conditions ET, exit
  time normalisé, priorités, transitions `Crossfade` / `Inertialize` / `Immediate`, transitions
  « any state », interruptibles.
* **SyncGroups** : un seul accumulateur de phase (leader = plus fort poids), mode phase normalisée
  ou **marqueurs** (pied gauche/droit). Mesuré : dérive 6e-8 après 100 000 pas, désaccord de segment
  1,2e-7 en mode marqueurs.

## Motion Matching (`locomotion/`)

* **Features (27 dims)** en espace racine : positions et vitesses des 2 pieds, vitesse des hanches,
  3 points de trajectoire future (+0,2 / +0,5 / +1,0 s) et 3 directions. Normalisation : moyenne par
  dimension, écart-type moyen **par groupe** ; poids par groupe à l'exécution.
* **Stockage dimension-major** (`features[d * rowStride + r]`) ⇒ le kernel SIMD
  `weightedSquaredDistances` traite 4/8/16 lignes par instruction avec exactement la même somme que
  le scalaire (parité bit à bit des coûts et des indices).
* **`MotionDbBuilder`** (Cook) : échantillonne chaque clip (sans root motion), différences centrées
  pour les vitesses ramenées dans le repère courant, deltas de racine multi-boucles pour la
  trajectoire, entrées invalides en fin de clip non bouclé.
* **`MotionMatchingController`** : recherche toutes les `searchInterval` s, biais de continuation,
  exclusion des voisins proches du même clip, prédiction de trajectoire par ressort critique
  (`trajectoryHalflife`), **Inertialization automatique** à chaque saut.

Mesuré : sélection correcte idle / marche / course / strafe ±X sur la base synthétique, ≤ 4 sauts en
2 s de régime établi, 0 allocation ; recherche 0,25 µs sur 81 entrées.
