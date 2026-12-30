// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Field layout records; construction and validation remain in `Field`.
use crate::{ChassisConfig, Pose, RobotKind, StepDuration, Team, gameplay, projectile, rmuc_2027};
use serde::{Deserialize, Serialize};

/// A driven chassis, whose team it plays for and where it starts.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ChassisPlacement {
    /// Preset dimensions, suspension, armor geometry and drivetrain budget.
    pub config: ChassisConfig,
    /// Body centre pose; the wheels find the ground on the first tick.
    pub spawn: Pose,
    /// Team whose referee record, base and buffs this chassis belongs to.
    pub team: Team,
    /// Robot class the referee records for it; a placement that names none
    /// is an infantry, which is what older serialized layouts hold.
    #[serde(default)]
    pub kind: RobotKind,
    /// Performance type the robot selected; `None` takes the
    /// class default (a long-range Hero, an HP-focused cooling-focused Infantry).
    #[serde(default)]
    pub performance: Option<rm_sim_gameplay::Performance>,
}

/// Static field layout. Everything here is placed once; motion comes from the clock.
///
/// ```rust
/// use rm_sim_world::FieldConfig;
///
/// // Defaults provide bare physics; native bindings opt into match rules.
/// let config = FieldConfig::default();
/// assert!(config.rmuc_2027.is_none());
/// assert_eq!(config.floor_height_m, 0.0);
/// ```
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FieldConfig {
    /// Immutable physical/rules step. Custom rates are API-only; server sessions
    /// accept only the default until protocol prediction/planning supports them.
    #[serde(default)]
    pub step_duration: StepDuration,
    /// Native RMUC 2027 rules and source geometry; absent for bare physics.
    #[serde(default)]
    pub rmuc_2027: Option<rmuc_2027::Config>,
    /// RMUL 2027 competition on explicitly approximate practice geometry.
    /// Mutually exclusive with native RMUC structure bindings.
    #[serde(default)]
    pub rmul_2027: Option<gameplay::rmul_2027::Format>,
    /// Height of the flat floor plane. Zero is the playing floor; a field
    /// that supplies its own ground mesh lowers it to a catch surface.
    pub floor_height_m: f64,
    /// Chassis present from the start, in id order; more can join and
    /// leave with [`crate::Field::add_chassis`] and [`Field::remove_chassis`].
    #[serde(default)]
    pub chassis: Vec<ChassisPlacement>,
    /// Ball restitution, hard flight limit and low-speed retirement rule. The
    /// default is the simulator's control behaviour. A host and every client
    /// predicting for it must use the same value, so it travels in the
    /// snapshot's [`FieldRestore`] as well.
    #[serde(default)]
    pub projectile_policy: projectile::ProjectilePolicy,
}

impl Default for FieldConfig {
    fn default() -> Self {
        Self {
            step_duration: StepDuration::default(),
            rmuc_2027: None,
            rmul_2027: None,
            floor_height_m: 0.0,
            chassis: Vec::new(),
            projectile_policy: projectile::ProjectilePolicy::default(),
        }
    }
}
