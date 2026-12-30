<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
<!-- Copyright (c) 2026 hxyulin <hxyulin@proton.me> -->
# Documentation

Start with the [project README](../README.md) for installation, controls,
asset discovery and current server/client behavior. The guides below describe
the live implementation. Old investigations and measurements are available in
Git history.

## Current guides

| Topic | Guide |
|---|---|
| Features, readiness and experimental limits | [Capability overview](capabilities.md) |
| Torque response and optional MuJoCo numerical comparison | [MuJoCo servo comparison](mujoco-servo-comparison.md) |
| Contribution rules and review | [Contributing](../CONTRIBUTING.md) |
| Environment, `just` targets, tests and commits | [Development](development.md) |
| CI checks, validation reuse and releases | [CI and releases](releases.md) |
| Native hosting, shared client codecs and Wasm compilation | [Platform boundaries](platforms.md) |
| Crate ownership, ticks, restore and ECS | [Simulation architecture](architecture-refactor.md) |
| Engine core, component lifecycle and staged architecture migration | [Engine architecture](engine-architecture.md) |
| Joint foundation, robot assembly and remaining physics migration gates | [Physics migration](physics-migration.md) |
| Physical joint frames, motor/effort control and standalone yaw/pitch fixture | [Jointed mechanisms](jointed-mechanisms.md) |
| Standalone physical runtime, preparation, commands and reconstruction | [Physical runtime](physical-runtime.md) |
| Generic CPU controller bench, session reset and resource measurements | [Controller bench](controller-bench.md) |
| Independent motor/encoder/controller composition and shared viewer | [Pendulum example](../examples/pendulum/README.md) |
| Physical participant identities, contact observations and scoring ownership | [Physical contacts](physical-contacts.md) |
| Explicit convex sources, cooking, capture/export and chassis shape parity | [Convex colliders](convex-colliders.md) |
| Portable terrain tiers, native heightfields and matched-mesh benchmarks | [Terrain collisions](terrain-collisions.md) |
| Runtime/game split, two session layers and backend migration risks | [Runtime split](runtime-game-split.md) |
| Batch boundaries, resource lifetimes, identities and performance acceptance | [Engine performance contract](engine-performance-contract.md) |
| Standalone physics and optional rendering | [Physics reuse](physics-reuse.md) |
| In-process sessions, clocks, controls and future adapters | [Simulation embedding](simulation-embedding.md) |
| Source equipment presets, recipe resets and modular rule observations | [Standalone scenarios](standalone-scenarios.md) |
| Standalone native Outpost/Base transitions and Rune authority | [Equipment rule modules](equipment-rule-modules.md) |
| Independent CPU batches, selective reset and rollout measurements | [Batched rollouts](batched-rollouts.md) |
| Composable equipment, terrain, robot and RFID scenarios | [Scenario composition](composable-scenarios.md) |
| Borrowed wheel, payload, projectile and event truth | [Telemetry](telemetry.md) |
| Bounded CPU rollout workers and measured scaling | [Parallel rollouts](parallel-rollouts.md) |
| Optional RXUI inspector, source-color 3D, robot controls and overlays | [Scenario inspector](scenario-inspector.md) |
| Generic physical viewer, optional RXUI panels and shared GPU viewport | [Scenario viewer](scenario-viewer.md) |
| Native SolidWorks groups, recovered-joint review and physical previews | [SolidWorks importer](solidworks-importer.md) |
| RoboMaster presentation adapter, generic rendering and performance contracts | [Presentation/render split](presentation-render-split.md) |
| Reusable navigation/assembly controllers and host authority boundary | [Controllers](controllers.md) |
| Live-game navigation integration design, joint feedback and deferred MuJoCo | [Robotics next steps](robotics-next-steps.md) |
| Graphics presets, render limits and CPU-contention measurements | [Graphics performance](performance-graphics-20261023.md) |
| Nearest-hit geometry and ideal LiDAR acquisition | [Navigation sensors](navigation-sensors.md) |
| Live synchronized LiDAR/IMU, mounts and bounded attachments | [Synchronized sensors](synchronized-sensors.md) |
| Live sensor queue, acquisition and HTTP stage profiling | [Sensor transport telemetry](sensor-transport-telemetry.md) |
| ROS delivery/shutdown and middleware trials | [ROS transport](ros-transport.md) |
| Optional ROS 2 / Livox Driver 2 publishing through rclrs | [ROS 2 adapter](../integrations/ros2/README.md) |
| Calibrated serial-arm IK optimization and paired benchmark | [Serial arm search](serial-arm-search.md) |
| Standalone gameplay and its live integration | [Gameplay](gameplay.md) |
| RM2027 manuals, changes and implementation decisions | [2027 rules reference](rules-2027.md) |
| RMUL 2027 3v3/Infantry rules and practice limits | [RMUL 2027](rmul-2027.md) |
| Competitions and package admission | [Supported competitions](seasons.md) |
| Command-line options, controls and interface | [App options](app-options.md) |
| App automation, headless rendering and screenshots | [Console](console.md) |
| Transport-independent referee DTOs/mocks and custom-client link | [Referee link](referee-link.md) |
| Gimbal camera frames and board emulation for an external vision program | [Vision loopback](vision-loopback.md) |
| Packet metadata and local channel diagnostics | [Network tracing](network-tracing.md) |
| RMUC 2027 source partitions, runtime build and visual review | [2027 field](rmuc2027-field.md) |
| Field package layout, discovery, composition, collision | [Field package](field-package.md) |
| Asset contracts and composition | [Semantic assets](semantic-assets.md) |
| Reproducible simplification and installation | [Field detail](field-detail.md) |
| Robot geometry and artwork assumptions | [Robot equipment](robot-equipment.md) |
| Magnetic supply inventory, force limits and Unit retrieval | [Supply retrieval](supply-retrieval.md) |
| Cartesian Engineer assembly prototype and boundaries | [Assembly workbench](assembly-workbench.md) |
| CPU measurements and reproducibility | [Performance](performance.md) |
| Native rules, physical stepping and query baseline | [2026-10-21 measurements](performance-20261021.md) |
| Renderer benchmark commands and interpretation | [Render benchmark](render-benchmark.md) |
| Optional Steam integration | [Steam](steam.md) |
| License, provenance and third-party notices | [Notices](../NOTICE.md) |

- [Hardware and robot model candidates](hardware-models.md): source-derived referee modules, team CAD survey and assembled Omni prototype.

- [Tunnel RFID calibration](tunnel-rfid-calibration.md): CAD measurements, antenna approximations and live reward checks.

- [Suspension recovery evidence](suspension-recovery.md): EGA native mates, linkage geometry and mass/force-law gaps.

- [Guided wheel contact](wheel-contact.md): loaded source-derived linkage, driven tyre and a small-obstacle control experiment.
- [Free four-wheel chassis](whole-chassis.md): shared-runtime suspension modules, six-DOF motion, load transfer, braking and asymmetric terrain tests.
