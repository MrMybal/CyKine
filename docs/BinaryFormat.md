# Format binaire `.cykine`

Little-endian, sections typées, hash FNV-1a 64 bits du payload. Les sections inconnues sont
conservées telles quelles (compatibilité ascendante). Lecture dans `CyKine::Core`
(`cook/BinaryCodec.h`), écriture partagée.

**Format 2** (CyKine 0.2) : centimètres dans le repère Cyngine (+X avant, +Y droite, +Z haut), toutes
les structures écrites **champ par champ**. Aucun octet de bourrage, aucune disposition propre au
compilateur ou à la bibliothèque standard n'atteint le fichier : les mêmes données donnent les mêmes
octets sur toutes les plateformes. `BinaryWriter` / `BinaryReader` n'écrivent et ne lisent que des
scalaires et des tableaux de scalaires.

Un fichier du **format 1** (CyKine 0.1 : mètres, +Y haut) est refusé, jamais converti :
`readCykine` / `loadCykineFile` rendent `Status::VersionMismatch` et, si on leur passe un
`std::string* message`, une phrase qui dit quel format est en cause et quoi faire (recuire l'asset
depuis sa source, glTF, avec CyKine 0.2). `peekCykineFormat(bytes)` lit la version de l'en-tête seul.

```
FileHeader (24 o)
  u32  magic   = 'CYKN'
  u16  major   = 2      (kBinaryFormatMajor, refusé si différent)
  u16  minor   = 0
  u32  sectionCount
  u32  flags   = 0
  u64  payloadFnv1a     (sur tout ce qui suit l'en-tête)
Section * sectionCount
  u32  tag     ('SKEL', 'CLIP', 'MDB0', 'BAT0', 'VAT0', 'MRPH', ...)
  u32  version
  u64  byteSize
  u8   bytes[byteSize]
```

Tableaux : `u64 count` puis les éléments, chacun champ par champ (tailles ci-dessous). Chaînes :
`u32 length` + octets. Flottants : `f32` IEEE 754.

## SKEL

`u32 boneCount`, puis par os (ordre topologique) : nom, `u16 parent` (0xFFFF = racine), `u8 maxLod`,
`bindLocal` (10 × `f32` : rotation x y z w, translation, échelle ; cm), matrice de bind inverse
(12 × `f32`, ligne par ligne : r0, r1, r2, chacune m_i0 m_i1 m_i2 translation_i).

## CLIP

nom, `u64 clipId`, `f32 sampleRate`, `u32 frameCount`, `u32 boneCount`, `u8 loop`, `u8 rootMotion`,
`u32 rootBone`, `u32 frameStrideBits`, puis :

| Tableau | Élément (octets) | Champs |
| --- | --- | --- |
| pistes | 28 | `u8` rotationMode, translationMode, scaleMode, rotationBits, translationBits, scaleBits ; `u16` réservé ; `u32` rotationBitOffset, translationBitOffset, scaleBitOffset, constantOffset, rangeOffset |
| courbes | 24 | `u64` id, `u8` mode, `u8` bits, `u16` réservé, `u32` bitOffset, `f32` minValue, `f32` extent |
| constantes, plages | 4 | `f32` (cm pour les translations) |
| flux de bits | 4 | `u32`, frame-major, +1 mot de garde |
| notifies | 20 | `u64` id, `f32` time, `f32` duration, `u32` payload |
| sync markers | 12 | `u64` id, `f32` time |

Les notifies et les sync markers sont triés par temps de façon **stable** : deux événements au même
temps gardent l'ordre de leur source, quelle que soit la bibliothèque standard.
`AnimClip::compressedSizeBytes()` est la taille de cette section, nom exclu (identique sur toutes
les plateformes).

Compression : pistes **Bind** (aucun stockage) / **Constant** / **Animated** ; rotations
Smallest-Three (index 2 bits + 3 composantes sur `b` bits adaptatifs par piste dans
[−1/√2, 1/√2]) ; translations / échelles réduites par plage (min + étendue par axe, bits
adaptatifs) ; courbes 16 bits. La largeur de bits est augmentée piste par piste sur la chaîne de l'os
le plus fautif jusqu'à ce que l'erreur aux **sommets virtuels** (espace modèle) soit sous la
tolérance (`CompressionSettings::tolerance`, 0,05 cm par défaut).

## MDB0 — base Motion Matching

`u32 dims (27)`, `f32 sampleRate`, temps de trajectoire (3 × `f32`), moyennes (27 × `f32`), échelles
(27 × `f32`), poids par groupe (5 × `f32`), entrées (tableau de 16 o : `u32` clip, `u32` frame,
`f32` time, `u32` valid), premiers indices / nombres par clip (`u32[]`), `u32 rowStride`, puis
`rowStride × 27` features `f32`, dimension-major.

## BAT0 / VAT0 — atlas GPU

Descripteur (8 × 4 o : nombre d'os ou de sommets, `clipCount`, `clipTableByteOffset`, offset des
données, échelle `f32`, `encoding`, `totalFrames`, réservé), table de clips (tableau de 16 o :
`u32` frameOffset, `u32` frameCount, `f32` sampleRate, `f32` duration), puis le buffer GPU complet
(`u32[]` : table de clips + enregistrements) tel qu'il est uploadé (voir
[UnifiedTieringBatVat.md](UnifiedTieringBatVat.md)).

## MRPH — morph targets

`u32 vertexCount`, `u32 count`, puis par cible : nom, `u64 id`, indices (`u32[]`), deltas de position
et deltas de normale (tableaux de 12 o : `f32` x y z, cm pour les positions).
