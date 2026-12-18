<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
<!-- Copyright (c) 2026 hxyulin <hxyulin@proton.me> -->
# Semantic assets

The simulator loads rm-map-tools' `articulation.json` alongside checksummed
visual and collision GLBs. The loader verifies file hashes, schema, units,
coordinate conventions, unique IDs, hierarchy, joint frames and zero rest
transforms. A declared but invalid sidecar stops loading. Packages without a
sidecar retain the legacy loader. See [field package](field-package.md) for
package discovery, composition, collision contracts and deployment.

The checked-in `field-2027/` package contains runtime manifests and native
source bindings. `scripts/release-field-2027.json` pins its files. Historical
2026 composition inputs and their inventory live at Git tag `rm2026-final`.

## December 17 Outpost fixes

The rm-map-tools tags `rmuc2026-articulated-20261217` and
`rmuc2027-articulated-20261217` point to `41b4abb`. Their downloads contain
equipment models. To apply the same fixes to complete fields, use
`scripts/update-outposts.py` with that revision's Python modules and rules.
It writes a new directory and leaves the input intact.

For RMUC 2027, the reviewed Outpost GLBs stored the opposite tower's placement
inside both the fixed groups and the rotor. This swapped the two towers at
rest and moved the armor away from its scoring faces during rotation. The
script removes that transform from both GLBs and corrects the two reference
collision bakes. It checks each mesh against the exporter's joint-local
vertices. The existing arena placements, pivots and scoring faces stay fixed.
The Base target and Dart station slides in the inspection export remain
outside match control.

To reproduce the tracked field, start with the hydrated `field-2027/` from
simulator commit `199f322`.

```sh
../rm-map-tools/ocpenv/bin/python scripts/update-outposts.py \
  --map-tools ../rm-map-tools --input /path/to/199f322/field-2027 \
  --output local-assets/field-2027-fixed
cargo run -p rm-sim-server --example inspect_assets -- local-assets/field-2027-fixed
```

For offline 2026 inspection, use the hydrated `field/` from `rm2026-final`
and the original unsimplified `rm2026-field` donor. The script copies the
red bar pair from plate 0 to all three armor plates with the upstream
0.25 mm offset. It adds 660 visual triangles and regenerates the minimap.
The archive's collision files stay byte-identical. This package is never
selected for a live session.

```sh
../rm-map-tools/ocpenv/bin/python scripts/update-outposts.py \
  --map-tools ../rm-map-tools --input /path/to/rm2026-final/field \
  --donor ../assets/rm2026-field --output local-assets/field-2026-fixed
cargo run -p rm-sim-server --example inspect_assets -- local-assets/field-2026-fixed
```

## Compose a package

`scripts/build-semantic-assets.py` composes optimized scenery with a semantic
reference package into a new directory. It verifies source hashes, copies the
reference's semantic assets and joint bindings, and records its inputs in the
output's `build-provenance.json`. It performs no STEP tessellation or mesh
simplification. Pass explicit, existing input packages and an unused output path:

```sh
python3 scripts/build-semantic-assets.py \
  --optimized /path/to/optimized-field \
  --semantic /path/to/semantic-reference \
  --out local-assets/field-candidate
cargo run -p rm-sim-server --example inspect_assets -- local-assets/field-candidate
```

The compositor preserves the selected gate source geometry because its triangle
ranges are tied to that tessellation. A later simplification pass may reduce
meshes within their already bound primitives. Keep source versions and manifest
hashes with any measured comparison.

## What the sidecar supplies

- Semantic IDs, node and primitive bindings, joint origins, axes, types, limits
  and the selected glTF scene.
- Rune and outpost motion nodes with pivots and rebased child rest poses.
- Stationary geometry selected by joint hierarchy, including fixed rune caps
  and logos.
- Outpost gameplay pivot and rune gameplay hub positions. Rule direction and
  team assignment remain in the simulator.
- Collision exclusions from live node and primitive metadata. Historical
  pre-filter indices are not applied to a compacted collision mesh again.

The reference does not supply all LED surfaces or detector frames. Procedural
optics and fitted detector dimensions remain in use. Base shield slides and
dart targets follow referee overrides, including their collision meshes. Tech
core arm frames load at rest until their shared hardware is partitioned into
rigid links for animation.

## Base armor artwork

`scripts/apply-base-armor-artwork.py` adds the atlas's `Bs` sprite as passive
printing on checksum-pinned base faces in a new package. Its default placement
recipe is `docs/base-armor-artwork.json`; the script verifies the source GLB and
atlas hashes. It changes visual assets and manifest hashes, leaving collider
files unchanged. Run `--help` for its input, output and map-tools options, then
inspect the candidate before installing it.
