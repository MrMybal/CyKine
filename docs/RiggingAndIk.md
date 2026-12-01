# Rigging procédural, IK, Foot Locking, Retargeting & Facial

Tous les solveurs travaillent en espace modèle sur une paire `(LocalPose, ModelPose)` et
recalculent uniquement le sous-arbre modifié (`updateModelSubtree`). Aucune allocation.

## IK (`rigging/IkSolvers.h`)

| Solveur | Détails | Mesuré |
| --- | --- | --- |
| Two-Bone | analytique (loi des cosinus), flexion puis swing, **pôle**, soft IK, limites d'angle intérieur (genou/coude), alignement de l'effecteur | 200 cibles : erreur max 2,7e-7 m ; pôle < 2e-3 rad |
| Aim / Look-At | chaîne distribuée (parts par os), offset d'œil, **cône** autour de la direction animée | erreur < 0,5° ; cône respecté |
| FABRIK | itératif, **cônes par articulation**, chaîne étirée si inatteignable | 5,5e-6 m en 3 itérations ; angle max 0,600 rad pour limite 0,6 |
| Full-Body IK | multi-effecteurs : translation du bassin par excès de portée, rotation de la poitrine vers les effecteurs du haut du corps, membres en Two-Bone, itérations | pieds fixés + mains hors de portée : erreur < 1 cm, bassin déplacé de 16 cm |

## Foot Locking (`rigging/FootLock.h`)

* `ITerrainRaycastProvider` (Cyphys, navmesh CyVekyr, heightfield…), rayons le long de **−up du
  personnage** : sol, escaliers, **murs à 90° et plafonds à 180°**.
* Pied **planté** (vitesse < seuil) : plaqué sur la surface (`hit + n·ankleHeight`) et verrouillé,
  libéré si dérive > `unlockDistance`. Pied **en vol** : garde sa hauteur animée et suit seulement la
  différence de hauteur du terrain par rapport au sol sous la racine (pas de bassin tiré vers le bas
  pendant la course).
* Abaissement du bassin par le pied le plus bas, IK jambe avec pôle dans le plan animé, semelle
  inclinée sur la normale.

Mesuré : marche de 18 cm (cheville 0,2300 / 0,0500 m attendues 0,23 / 0,05), pied verrouillé
pendant que la racine glisse (< 2 mm), mur (x = 0,0500), plafond (y = 2,9500), pente 20° (inclinaison
0,35 rad).

## Secondary Motion (`rigging/SecondaryMotion.h`)

Chaînes Verlet amorties (capes, queues, antennes) épinglées à l'animation, raideur vers la pose
animée, contraintes de longueur, déviation angulaire max, sous-pas fixes (déterministe). Mesuré :
retard 0,166 rad pendant un déplacement à 3 m/s, résidu 0 après stabilisation, deux exécutions
identiques bit à bit.

## Retargeting (`skeleton/Retargeting.h`)

Transfert des rotations en espace modèle avec compensation de bind pose ; option
`alignBindDirections` (T-pose ↔ A-pose : directions os → premier enfant alignées) ; translation des
hanches et root motion mises à l'échelle (rapport des hauteurs de hanches) ; correction IK des
membres (pieds) vers les effecteurs source × échelle. Mesuré humain 1,80 m → géant 3,20 m (A-pose,
bras +15 %) : hanches 0 m, pieds 0,57 mm, directions 6e-4 rad.

## Facial / FACS (`rigging/FacialRig.h`)

52 canaux ARKit, `MorphTargetSet` creux (codec inclus), liaison courbes de clip → canaux
(`bindClip`), overrides procéduraux (clignements, visèmes CyPhonyr), mapping canal → cibles,
correctifs combinés (produit de deux canaux), pilotes d'os (mâchoire / yeux), application CPU de
référence des morphs. Les poids sont des courbes compressées (16 bits) dans les clips.
