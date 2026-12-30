<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
<!-- Copyright (c) 2026 hxyulin <hxyulin@proton.me> -->
# Semantic assets

The simulator can load an rm-map-tools `articulation.json` alongside checksummed
visual and collision GLBs. The loader verifies file hashes, schema, units,
coordinate conventions, unique IDs, hierarchy, joint frames and zero rest
transforms. A declared but invalid sidecar stops loading. The tracked packages
carry no sidecar; `field-2027/` uses native source bindings instead. See [field package](field-package.md) for
package discovery, composition, collision contracts and deployment.

`scripts/release-field-2027.json` pins the files of `field-2027/`.

## December 17 Outpost fixes

The rm-map-tools tag `rmuc2027-articulated-20261217` points to `41b4abb`. Its
download contains equipment models. To apply the same fix to a complete field, use
`scripts/update-outposts.py` with that revision's Python modules and rules.
It writes a new directory and leaves the input intact.

The reviewed Outpost GLBs stored the opposite tower's placement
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
dart targets follow caller mechanism state, including their collision meshes. Tech
core arm frames load at rest until their shared hardware is partitioned into
rigid links for animation.
