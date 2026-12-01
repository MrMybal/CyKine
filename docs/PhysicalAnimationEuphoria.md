# Physical Animation & Active Ragdoll (style GTA / Euphoria)

Tout passe par l'interface agnostique **`IPhysicsRigBridge`** (`physical/PhysicsRigBridge.h`) :
CyKine ne fait jamais avancer le monde physique, il lit les corps, écrit des cibles de moteurs et des
modes. Implémentations : `CyKine::CyphysBridge` (Cyphys::Runtime) et le simulateur rig mock de
`tests/PhysicalAnimationRegression.cpp`.

## Briques

| Composant | Rôle |
| --- | --- |
| `computePdTorque` | `τ = k·log(cible·courant⁻¹) − d·(ω − ω_cible)`, borné par `maxTorque` |
| `PhysicalProfile` | raideur / amortissement / couple max / poids physique **par os**, régions automatiques (bassin, colonne, poitrine, cou, tête, bras, mains, jambes, pieds), presets `makeActive` / `makeLimp` / `makeAnimated`, `blend`, `buildDrives` (multiplicateurs de raideur par os, amortissement en √) |
| `BalanceController` | centre de masse, polygone de sustentation (enveloppe convexe des semelles, n'importe quelle gravité), capture point `XCoM = CoM + v/ω0`, pas de rattrapage avec atterrissage prédit `cp(t) = cop + (cp0 − cop)·e^{ω0 t}`, test de capturabilité sur le polygone d'atterrissage, attente du contact réel, chute |
| `ReflexBehaviors` | `LocalizedHitReaction` (chute de raideur autour de l'os touché, atténuation par saut de graphe, récupération quadratique), `CatchFall` (mains vers l'impact prédit), `HeadProtect` (cou/tête raidis, menton rentré en chute arrière, tête tournée en chute avant) |
| `RagdollTransition` | `Animated ↔ ActiveRagdoll ↔ FullRagdoll → Resting → GettingUp → Animated` |
| `PhysicalAnimationController` | colle profil + équilibre + réflexes + IK + transitions + pont |

## Machine d'états

* **Animated** : corps cinématiques suivant la pose affichée.
* **ActiveRagdoll** : poids physique monté en `activeBlendIn` ; la cible = animation re-racinée sur
  le bassin physique + IK des pieds (appui / pas) + IK des bras (catch-fall) + offset de tête ;
  feed-forward de vitesse angulaire cible (réduit le retard des PD).
* **Pas larges** : le bassin cible est abaissé pour que la jambe libre atteigne l'atterrissage
  (`maxPelvisDrop`).
* **FullRagdoll** : raideur → 0 en `limpBlend` quand le CoM passe sous `limpComHeight` en chute.
* **Resting → GetUp** : vitesses < `restVelocity` pendant `restTime` ; orientation du torse ⇒
  **FaceUp / FaceDown** ; choix du clip ; racine réalignée sous le bassin (lacet tête→bassin) ; la
  pose physique exprimée dans le nouveau repère initialise `Inertializer::startFromPose` ⇒ la
  première frame du relevé **est** la pose physique.

## Résultats (`PhysicalAnimationRegression.cpp`, simulateur mock intégré)

| Scénario | Résultat mesuré |
| --- | --- |
| Suivi PD en ragdoll actif (1 s) | erreur articulaire max 0,0000 rad, Balanced |
| Coup localisé sur la poitrine | raideur poitrine ×0,20, cou ×0,60, pieds ×1,00 ; déviation 0,083 rad (réflexe) vs 0,041 (rigide) ; récupération ×1,00 |
| Poussée latérale 40 N·s | 1 pas de rattrapage, écartement 0,20 → 0,53 m, vitesse CoM → 0, Balanced, pas de chute |
| Poussée avant 260 N·s | catch-fall (mains devant), head-protect, full ragdoll, **FaceDown**, pop 0,07 mm, Δ² max 2,3 cm/frame |
| Poussée arrière | **FaceUp**, pop 0,02 mm |
| Allocation dans `update()` | 0 |

Le « pop » est mesuré sur les os simulés (l'os `root`, simple référence du personnage, se recale sous le bassin).

## Pont Cyphys

`CyphysRigBridge` crée une capsule (axe Y) par os listé et une articulation **ConeTwist** au niveau de
l'origine de l'os enfant. Les gains des drives angulaires Cyphys étant figés à la création, le pont
applique lui-même les couples PD de CyKine : raideur / amortissement / couple max modulables chaque
frame (réflexes, fondu vers le limp).

* **PD stable** : Cyphys maintient le couple accumulé constant sur toute la frame (tous ses
  sous-pas). Chaque composante du couple est donc divisée par `1 + (d·h + k·h²)·(1/I_enfant + 1/I_parent)`
  — torsion : inertie axiale de la capsule ; flexion : inertie du sous-arbre autour de l'articulation.
  Sans cela, l'amortissement des corps légers (mains) fait exploser le ragdoll.
* **Sous-pas** : `rig.step(world, dt, 4)` = 4 × { `applyDrives(dt/4)` ; `world.step(dt/4)` }.
* **Cibles relatives au corps parent** : `PhysicalProfile::buildDrives` compose les rotations des os
  non simulés intermédiaires (ex. clavicules) dans la cible.

Mesuré (`CyphysBridgeRegression.cpp`, Cyphys::Runtime réel) : corps == pose à 6e-8 près ; bras tenu
sous PD à 0,050 rad (estimation statique 0,046 rad) contre 1,25 rad en limp ; ragdoll limp lâché au sol
stable (hauteur max 0,72 m, vitesse max 1,3 m/s, identique à Cyphys seul) ; raycasts de terrain ;
contrôleur complet poussé → ragdoll actif → ragdoll complet au repos, sans divergence.
`CyphysTerrainRaycaster` implémente `ITerrainRaycastProvider` sur `PhysicsWorld::queries()`.
