# Format binaire `.cykine`

Little-endian, sections typées, hash FNV-1a 64 bits du payload. Les sections inconnues sont
conservées telles quelles (compatibilité ascendante). Lecture dans `CyKine::Core`
(`cook/BinaryCodec.h`), écriture partagée.

```
FileHeader (24 o)
  u32  magic   = 'CYKN'
  u16  major   = 1      (kBinaryFormatMajor, incompatible si différent)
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

Tableaux : `u64 count` + éléments POD. Chaînes : `u32 length` + octets.

## SKEL

`u32 boneCount`, puis par os (ordre topologique) : nom, `u16 parent` (0xFFFF = racine), `u8 maxLod`,
`Transform bindLocal` (40 o), `Mat3x4 inverseBind` (48 o).

## CLIP

nom, `u64 clipId`, `f32 sampleRate`, `u32 frameCount`, `u32 boneCount`, `u8 loop`, `u8 rootMotion`,
`u32 rootBone`, `u32 frameStrideBits`, puis `BoneTrackFormat[]`, `CurveFormat[]`, constantes,
plages, flux de bits (`u32[]`, frame-major, +1 mot de garde), notifies, sync markers.

Compression : pistes **Bind** (aucun stockage) / **Constant** / **Animated** ; rotations
Smallest-Three (index 2 bits + 3 composantes sur `b` bits adaptatifs par piste dans
[−1/√2, 1/√2]) ; translations / échelles réduites par plage (min + étendue par axe, bits
adaptatifs) ; courbes 16 bits. La largeur de bits est augmentée piste par piste sur la chaîne de l'os
le plus fautif jusqu'à ce que l'erreur aux **sommets virtuels** (espace modèle) soit sous la
tolérance (0,5 mm par défaut).

## MDB0 — base Motion Matching

`u32 dims (27)`, `f32 sampleRate`, temps de trajectoire, moyennes, échelles, poids, entrées,
premiers indices / nombres par clip, `u32 rowStride`, features dimension-major.

## BAT0 / VAT0 — atlas GPU

`GpuBatAtlasDesc` / `GpuVatAtlasDesc` (32 o), table `GpuAtlasClip[]` (16 o), puis le buffer GPU
complet (table de clips + enregistrements) tel qu'il est uploadé (voir
[UnifiedTieringBatVat.md](UnifiedTieringBatVat.md)).

## MRPH — morph targets

`u32 vertexCount`, `u32 count`, puis par cible : nom, `u64 id`, indices, deltas de position, deltas de
normale.
