// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Rune hit reports and pure physical pose reconstruction; the live rule
//! authority is `rmuc_2027::rune::Rune`.
use serde::{Deserialize, Serialize};
/// Effective scoring disk radius, metres.
pub const EFFECTIVE_TARGET_RADIUS_M: f64 = 0.150;

/// What a rune did with a hit, including the hits it refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum HitOutcome {
    /// A Big Rune target was hit: the first of the pair, or the optional bonus
    /// when `bonus` is set and it landed within one second of the first.
    GroupHit {
        /// Blade that was struck.
        blade: u32,
        /// Groups completed before this hit.
        group: u32,
        /// The pair's first target was already hit within the last second.
        bonus: bool,
    },
    /// A Small Rune target was hit; `next_blade` is now lit.
    Accepted {
        /// Blade that was struck.
        blade: u32,
        /// Blade the rune now demands.
        next_blade: u32,
    },
    /// The hit completed the rune, which now holds Activated.
    Activated {
        /// Blade that completed the sequence.
        blade: u32,
    },
    /// Resets progress, as required for hitting a non-illuminated armor module.
    WrongBlade {
        /// Blade that was struck.
        blade: u32,
        /// Blade that was lit instead.
        expected: u32,
    },
    /// No active target: the rune is Inactive or already Activated.
    Inactive,
}

pub use rm_sim_physics::motion::rune::{scoring_pose, target_poses};
