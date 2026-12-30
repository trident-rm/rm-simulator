// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Shared Outpost armor geometry and motion constants; HP and rotation belong
//! to the native 2027 rules.
//! Geometry was fitted from the extracted RMUC2026 CAD in `rm-vision-sim`.
pub use rm_sim_physics::motion::outpost::{
    BODY_CENTER_M, BODY_SIZE_M, DEFAULT_SPEED_RAD_S, DETECTION_HEIGHT_M, DETECTION_WIDTH_M,
    FACE_HEIGHT_M, FACE_WIDTH_M, FRONT_CAD_M, HOUSING_BOXES, LIGHT_LENGTH_M, LIGHT_SPAN_M,
    PIVOT_CAD_M, armor_poses_at, offset_pose, rotate,
};
