# CyKine documentation sources

The manual uses **CyDoc reader 0.2.0**, packaged from the local CyDoc checkout.
Its reader sources, tools and package manifest match upstream tag `v0.2.0`
(`dd4e7dd2e0372871ae4540d6fb4d4508b0be5924`). The package archive and npm lockfile
keep the generation toolchain reproducible without a dependency on a sibling checkout.

With Node.js 22+ and npm, run here:

```sh
npm ci
npm run build
npm run check
```

Edit `manual/en/` first and fully translate `manual/fr/`, preserving IDs and explicit
anchors. Update `revision` and the matching `sourceRevision` when the meaning changes.
Keep private working notes in `internal/`, outside the content roots.

Both commands regenerate `../Documentation/`. Open
`../Documentation/Documentation.html` directly, and distribute the entire folder.
The CMake install places it under `share/doc/CyKine/Documentation/`.
Do not edit generated manifests or bundles. Runtime license notices are authored
in `assets/notices/` and copied with the manual.
