// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Frozen complete scene output of a native match, including chassis geometry,
//! target IDs, flashes and HP. Recorded on 2026-12-31, after commit `11a85de`
//! deliberately changed the Rune light cues of the 2026-10-23 baseline.
//! Update a hash only for an intended change of appearance.
//! Unmeasured platforms retain all numerical/semantic and fresh/retained checks;
//! they do not assume either platform's exact floating-point byte representation.
use rm_sim_render::sync::SceneState;
mod support;

// Exact hashes are independently measured on these targets. Floating-point fixture construction and Debug bytes are not promised
// bitwise portable. Other targets still run every fresh/retained equality and
// semantic assertion below, plus the numerical geometry/native tests.
fn platform_golden() -> Option<&'static str> {
    if cfg!(all(target_os = "macos", target_arch = "aarch64")) {
        Some("d9bce3abf1f26d4eebf59f2cc39d258257ab966b67257398a1f105c742352e4f")
    } else if cfg!(all(
        target_os = "linux",
        target_arch = "x86_64",
        target_env = "gnu"
    )) {
        Some("6043e92096f56a9b2eaa534de8a45493d05a4d632c71e83e0af8e0d40ea0763c")
    } else {
        None
    }
}

#[test]
fn retained_output_matches_fresh_and_the_native_golden() {
    for (native, flashing) in [(false, false), (false, true), (true, true)] {
        let snapshot = support::fixture(native, flashing);
        let fixture_hash = support::hash(serde_json::to_vec(&snapshot).unwrap());
        let mut fresh = SceneState::default();
        let mut fresh_targets = Vec::new();
        support::adapt(&snapshot, false, &mut fresh, &mut fresh_targets);
        let mut scene = SceneState::default();
        let mut targets = Vec::new();
        for _ in 0..2 {
            support::adapt(&snapshot, true, &mut scene, &mut targets);
            assert_eq!(scene, fresh);
            assert_eq!(targets, fresh_targets);
            if native && let Some(golden) = platform_golden() {
                assert_eq!(support::hash(format!("{scene:?}{targets:?}")), golden);
            }
        }
        assert_eq!(scene.source.time_ns, snapshot.time_ns);
        assert_eq!(scene.source.tick, snapshot.tick);
        assert_eq!(scene.chassis.len(), snapshot.chassis.len());
        assert_eq!(scene.projectiles.len(), snapshot.projectiles.len());
        assert_eq!(scene.chassis[0].armor[1].hit_flash, flashing);
        assert_eq!(
            support::hash(serde_json::to_vec(&snapshot).unwrap()),
            fixture_hash
        );
        if native {
            assert_eq!(targets.len(), 18);
            assert!(targets.iter().any(|t| t.id == 514 && t.flash));
            assert_eq!(scene.base_open_fraction, [1., 0.]);
            assert!(
                scene
                    .chassis
                    .iter()
                    .any(|c| c.defeated && c.hp_fraction == 0.)
            );
            assert!(
                scene
                    .chassis
                    .iter()
                    .any(|c| c.hp_fraction > 0. && c.hp_fraction < 1.)
            );
            assert!(targets.iter().any(|t| t.disabled));
        }
    }
}

#[test]
fn native_time_is_explicit_pause_is_respected_and_targets_clear() {
    use rm_sim_presentation::{native_scene_into, scene_state_into};
    let snapshot = support::fixture(true, false);
    let mut scene = SceneState::default();
    let mut targets = Vec::new();
    scene_state_into(&snapshot, &mut scene);
    native_scene_into(
        &snapshot,
        snapshot.time_ns,
        true,
        &[],
        &mut scene,
        &mut targets,
    );
    let paused_angle = scene.outposts[0].angle_rad;
    native_scene_into(
        &snapshot,
        snapshot.time_ns + 123_000_000,
        true,
        &[],
        &mut scene,
        &mut targets,
    );
    assert_eq!(scene.outposts[0].angle_rad, paused_angle);
    native_scene_into(
        &snapshot,
        snapshot.time_ns + 123_000_000,
        false,
        &[],
        &mut scene,
        &mut targets,
    );
    assert_ne!(scene.outposts[0].angle_rad, paused_angle);
    assert_eq!(scene.source.time_ns, snapshot.time_ns);
    let bare = support::fixture(false, false);
    scene_state_into(&bare, &mut scene);
    native_scene_into(&bare, bare.time_ns, false, &[], &mut scene, &mut targets);
    assert!(targets.is_empty());
}

#[test]
fn native_outpost_lights_follow_captured_owner_and_bases_keep_their_side() {
    use rm_sim_presentation::native_scene_into;
    use rm_sim_render::TeamColor;
    use rm_sim_world::gameplay::{
        Team,
        rmuc_2027::{Control, ControlState, Territory},
    };
    let mut snapshot = support::fixture(true, false);
    let state = snapshot.rmuc_2027.as_mut().unwrap();
    let mut control = state.game.control.snapshot().clone();
    control.outposts[0].owner = Team::Blue;
    control.territories[Territory::RedOutpost.index()].control = ControlState::Full(Team::Blue);
    state.game.control = Control::restore(control).unwrap();
    let mut scene = SceneState::default();
    let mut targets = Vec::new();
    native_scene_into(
        &snapshot,
        snapshot.time_ns,
        true,
        &[],
        &mut scene,
        &mut targets,
    );
    assert_eq!(
        targets.iter().find(|t| t.id == 128).unwrap().team,
        TeamColor::Blue
    );
    assert_eq!(
        targets.iter().find(|t| t.id == 0).unwrap().team,
        TeamColor::Red
    );
}
