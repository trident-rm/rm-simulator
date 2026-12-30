<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
<!-- Copyright (c) 2026 hxyulin <hxyulin@proton.me> -->
# Supported competitions

The application and headless host support three competitions. Select one with
`--competition`:

| Value | Competition | Field package | Authority |
|---|---|---|---|
| `rmuc-2027` (default) | RMUC 2027 | `field-2027/` | `rmuc_2027::match_rules::Match` |
| `rmul-2027` | RMUL 2027 3v3 | `field-rmul-2027-3v3/` | `rmul_2027::Match` |
| `rmul-infantry-2027` | RMUL 2027 Infantry 1v1 | `field-rmul-2027-1v1/` | `rmul_2027::Match` |

The two authorities are mutually exclusive in layouts and checkpoints. There are
no season Cargo features. `steam` and `referee-link` are independent optional
app integrations.

## Admission

Discovery checks beside an installed `bin/` directory, then in the checkout.
`--cad-assets` selects an explicit package, which must match the competition.
Both of its manifests must declare `"season": "2027"`. A missing or different
season is rejected before any terrain is processed.

Live RMUC matches require checksummed native structure and rule bindings.
Unbound rest-pose exports may be inspected with `--no-referee`.

Both network peers must use the same checkpoint protocol version.

See [2027 rules](rules-2027.md), [the RMUC field](rmuc2027-field.md) and
[RMUL](rmul-2027.md) for coverage and remaining gaps. `just runtime-test` runs
the native gameplay and world rule tests with default features off.

RMUC 2026 support was removed; Git tag `rm2026-final` preserves its source and field.
