<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
<!-- Copyright (c) 2026 hxyulin <hxyulin@proton.me> -->
# RoboMaster 2027 rules reference

Engineering interpretation of the three Chinese V1.1.0 manuals released on
2026-12-30. [The change table](#v110-change-classification) classifies every
substantive difference from V1.0.0 (2026-10-15). The supplied 2026-10-22
rules-presentation Q&A is audited against its own V1.0.0 baseline below.
This is a reference for implementation, not a claim that the simulator
implements the full 2027 season. The [control component](gameplay.md#rmuc-2027-control-component) now drives a
[source-bound RMUC 2027 control/structure subset](rmuc2027-field.md#enable-the-live-controlstructure-subset)
in every build.
[Runtime admission](seasons.md) lists the supported competitions.

The largest changes are the merger of Hero and Engineer into 重装机器人,
adaptive armor, outpost ownership and battlefield control, assembly-driven
progression, and a replacement aerial system. A season flag alone cannot express
the rules: RMUC, RMUL 3v3 and RMUL Infantry have different rosters, fields,
resource systems and victory conditions.

## Contents

- [Sources and citation convention](#sources-and-citation-convention)
- [V1.1.0 change classification](#v110-change-classification)
- [2026-10-22 Q&A audit](#2026-10-22-qa-audit)
- [Existing 2026 references and comparison scope](#existing-2026-references-and-comparison-scope)
- [Separate competition profiles](#separate-competition-profiles)
- [UC roster and field](#uc-roster-and-field)
- [UC damage and equipment limits](#uc-damage-and-equipment-limits)
- [UC adaptive armor](#uc-adaptive-armor)
- [UC Heavy and assembly progression](#uc-heavy-and-assembly-progression)
- [UC Infantry experience and performance](#uc-infantry-experience-and-performance)
- [UC healing, respawn and economy](#uc-healing-respawn-and-economy)
- [UC territory, logistics and victory](#uc-territory-logistics-and-victory)
- [UC rune and field benefits](#uc-rune-and-field-benefits)
- [UC Sentry, aerial, dart and Radar systems](#uc-sentry-aerial-dart-and-radar-systems)
- [UL 3v3 rules](#ul-3v3-rules)
- [UL Infantry 1v1 rules](#ul-infantry-1v1-rules)
- [Robot construction and visual implications](#robot-construction-and-visual-implications)
- [Decisions and missing inputs before implementation](#decisions-and-missing-inputs-before-implementation)
- [Implementation boundaries and migration order](#implementation-boundaries-and-migration-order)

## Sources and citation convention

| Key | Supplied manual | Revision | PDF pages |
|---|---|---|---|
| UC | RoboMaster 2027 机甲大师超级对抗赛比赛规则手册 | V1.1.0, 20261230 | 148 |
| UL | RoboMaster 2027 机甲大师高校联盟赛比赛规则手册 | V1.1.0, 20261230 | 69 |
| ROB | RoboMaster 2027 机甲大师高校系列赛机器人制作规范手册 | V1.1.0, 20261230 | 101 |
| QA22 | 2026.10.22规则答疑.pdf, supplied presentation capture | 2026-10-22 | 15 |
| Q&A #n | Official RM2027 rules Q&A dataset, answer number n | 789 answers | — |

QA22 citations use one-based PDF page numbers; its screenshot compilation has
no printed page numbering. UC/UL/ROB citations use the manual's **printed page
number**; PDF viewer page is
printed page + 1 in all three supplied files. Section and table numbers are
scoped to the source key. Retain the Chinese term when an English translation
could accidentally identify an old robot or mechanism. “Heavy” below means
重装机器人 and is a working translation, not an official English class name.

Exact source fingerprints (SHA-256):

```text
UC   26a7a7e45f324f680b781f5fc54a01257df4d9d6ba47cb48f54efdfa48cfc424
UL   92b880bf22fdb387209992b1f4b993d81118eb7c86287de17903357daddb218f
ROB  95b3d3c5d426871b8d48a32109ddae11df0bf7279a14ebbc2064606afbaccb0b
QA22 6792de6dfaf27053314b2e029fb312054a257ae10daa6bee26b6b458ad417709
```

The supplied PDFs remain external source material, under DJI's notices; they
are not relicensed or embedded here. Local text extracts and inspection images
belong in ignored `local-assets/rm2027-rules/`. Obtain the matching source files
before relying on figure dimensions; the filenames, versions and fingerprints
above distinguish these releases from subsequent corrections. Text extraction
can corrupt mathematical notation and omits dimension drawings. In particular,
the adaptive-armor area formula below was checked against the rendered page.

This digest prioritizes simulation, equipment and client integration. Inspection,
conduct, penalties, appeals and event administration remain governed by the
manuals, not exhaustively restated here. Later publications and official answers
must be incorporated explicitly; do not silently replace this baseline. UC/UL
§§1.2–1.3 describe amendments and the authority of official answers.

## V1.1.0 change classification

This table compares V1.1.0 with V1.0.0. The runtime follows V1.1.0 only; it has
no revision switch. Classes are **implemented** (runtime changed), **already
satisfied** (runtime already behaved this way), **not modelled** (the mechanic
is absent) and **no runtime effect**.

| Change | Source | Class | Runtime |
|---|---|---|---|
| Permanent heat lock needs heat **above** limit +100/+200; the figure now agrees with the text | UC §5.1.3, Figure 5-1; UL Figure 3-11 | Implemented | Strict `>` in both authorities |
| Reinforcement needs both teams to reach 10 launches and 10 hits since either side's armor last changed | UC §5.2 | Implemented | `Adaptive::selection_ready` |
| Spread σ uses hits since the opponent's armor last changed | UC §5.2 | Implemented | `Adaptive::accuracy`; hit rate η stays whole-round |
| One opportunity can restore the default state | UC §5.2 | Implemented | `RestoreDefaultArmor`, referee panel button |
| Base territory contains only the Base zone; the Fortress no longer controls territory | UC §5.6.2, Table 5-21 | Implemented | `Point::location` returns `None` for Fortress |
| Temporary control returns to the other side after that side activates a constituent zone for 5 s, not after absence | UC §5.6.2, Table 5-22 | Implemented | `Control`; an empty territory keeps its state |
| Both teams can activate the Central Highland at once | UC §5.6.4.4 | Implemented | Exclusive latch removed |
| A different terrain benefit gained while one is held gives 50% defense for the longest **initial** duration | UC §5.6.4.5 | Implemented | `Terrain` |
| Enhanced Sentry Defense posture is 100% defense, was 99% | UC Table 5-29 | Implemented | `Match::field_effects` |
| New table lists 42 mm suppression causes and releases | UC §5.4.2, Table 5-8 | Implemented | `combat::Suppression`; previously absent in UC |
| New table separates suppression causes and releases | UL Table 3-13 | Implemented | Link recovery releases only the link cause |
| A Heavy is installed once permission is unlocked and the 42 mm speed module is online; no confirmation shot | UC §5.7.1; UL §3.3.6 | Implemented | UL upgrade; UC conversion requires an online speed module |
| Buffs and suppression are judged when the hit is detected | UC §5.6.4.1 | Already satisfied | Effects resolve in the hit path |
| M or N at or below 0 counts as 0 in the launcher time formula | UC §5.7.1 | Already satisfied | Maxima start at 0 |
| A Heavy defeated while assembling fails the attempt at once | UC §5.4.3 | Already satisfied | World assembly cancels the attempt |
| Control cannot fall below 0; catch-up gold is paid the first time a gap reaches 200/400; weakness blocks every zone effect | UL §§3.3.2–3.3.4 | Already satisfied | `rmul_2027` |
| Defeated Heavy keeps chassis power for 15 s; Core recovery after defeat | UC §5.4.3 | Not modelled | — |
| Dart hits on an Outpost no longer remove benefits; dart wording changes | UC §5.7.3 | Implemented in the engine | `strike::dart_outpost`; the live host has no launching station |
| Aerial-impact thresholds published | UC Table 5-1 | Not modelled | Values recorded [below](#aerial-system) |
| Radar information-wave parameters published | UC Appendix 1 | Not modelled | Decoded information is injected, not demodulated |
| Region information reaches the attacker over the Radar link | UC §5.2 | Not modelled | — |
| Penalties and result adjudication; the V1.0.0 clause R63 is removed | UC chapter 7; UL §6.2 | Not modelled | — |
| One fewer custom terminal for the UL Sentry (1 → 0) | UL Table 3-1 | No runtime effect | — |
| Robot construction changes: hangar battery, near-field and wireless power, gloss, module mounting, dart trigger dimensions | ROB | No runtime effect | Modelled masses and envelopes are unchanged |
| Season-change section removed; UC tables from 5-8, UL figures from 3-8 and many ROB clauses renumbered | All | No runtime effect | Citations updated |
| Operator area, training props, pre-match process and wording | All | No runtime effect | — |

### Readings of ambiguous V1.1.0 clauses

These choices take the most literal reading of the text. They are not official
answers unless a number is cited.

- “一方…状态发生改变” is either side's change. One change restarts both
  teams' launch and hit counters.
- “双方…均≥10” means each team needs both ten launches and ten hits.
- Restoring default armor needs an opportunity but not the ten-shot trigger,
  because the manual attaches the trigger to choosing a center. It counts as an
  armor change. The simulator refuses it while armor is already default.
- “命中率” has no stated window, so η still covers the whole round.
- The manual does not state when the area is recomputed. Q&A #50 answers that it
  updates in real time. The simulator recomputes it after every counted launch
  and armor hit.
- Any ground robot can activate an Outpost zone to change control, whoever holds
  the territory (Table 5-22, Q&A #121). Exchange, healing and weakness removal
  still need full control (§5.6.4.6).
- Temporary control has no expiry. It persists while nobody is present.
- An offline speed module counts as total launcher packet loss. Release then
  needs the module online again.
- Release “while alive” also requires the main controller to be online.
- A Heavy that has not launched this round is idle, so its hits are suppressed.
- When terrain benefits combine, the 50% defense starts at the new gain. The
  duration is the maximum over every held benefit that grants defense and the
  new one.

## 2026-10-22 Q&A audit

This audit assessed the V1.0.0 manuals and the runtime of that time. Rows marked
**superseded** no longer describe the rules; the change table above does.

The supplied QA22 file contains screenshots of DJI's “RMU 2027 规则解读与答疑”
presentation, plus short surrounding annotations. This audit uses the visible
slides as clarification evidence; surrounding commentary (for example on PDF
pp.2 and 6) is not promoted to a competition requirement. The complete talk/audio
is not included. No gameplay constants or simulator policies were changed by
this audit. The source PDF and rendered pages remain outside tracked source.

The implemented RMUC/RMUL control state machines and adaptive-area formula agree
with the mechanisms shown. The presentation adds a useful aerial-contact model,
but does not supply its numeric thresholds. Physical launcher installation and
two logistics outputs remain implementation gaps, distinguished below from
incorrect interpretations.

| PDF page(s) | Clarification | Documentation/runtime assessment |
|---|---|---|
| 1 | Heavy is a manipulation platform; the modular 42 mm launcher is a picked-up, installed tool. Power and electrical interfaces are part of the engineering task. | Interpretation matches [Heavy installation](#launcher-installation-and-heavy-properties). Runtime still uses the explicitly approximate [Hero conversion](#temporary-hero-conversion-for-heavy), rather than physical tool pickup, attachment and electrical connection. |
| 1 | Hardware research should address whole-robot integration rather than only isolated reusable modules. | Design rationale; no new numeric rule or simulator state transition. |
| 2 | 2027 first adds the modular launcher; later seasons may expand tools and tasks. | Future direction, not a requirement to add unspecified props or assembly tasks to this release. The surrounding note about future field-made props is not an independently specified current rule. |
| 3–5 | Aerial impacts are complete contact events: begin when any local contact exceeds the threshold, reselect the qualifying contact region every instant, integrate its weighted contribution over area and time, and end when all locations are below threshold. Qualifying regions may move or be disconnected. Check event duration and the accumulated quantity after completion. | Existing documentation correctly leaves aerial-impact detection unimplemented. Extend that reference with this event model; a single projectile-speed threshold, peak force, fixed contact patch or first-contact damage would not reproduce it. Numerical thresholds and the exact boundary policy remain absent. |
| 6–7 top | Adaptive mechanics compare relative performance; historical hit-rate and outpost-destruction plots explain the design. | Context only. The plotted 2026 percentiles and destruction times are not 2027 rule constants or calibration targets. |
| 7 bottom | Accuracy is hit rate divided by spread; relative accuracy determines area through `rho² / (2 + rho²)`. A team spends an accumulating once-per-minute opportunity on a common center, after at least ten hits. Applies across robots, outposts and base. | Trigger **superseded** by UC V1.1.0 §5.2. Otherwise matches [`adaptive`](../crates/rm-sim-gameplay/src/rmuc_2027/adaptive.rs): common center, accumulated opportunities and team accuracy ratio. |
| 7–8 top | Default damage ×1; reinforced ×0.5; outside ×1.5. These multiply attack/defense effects. Equal accuracy gives 1/3 area; rho 0.7 gives about 20%, rho 1.4 about 49%. | Matches `Adaptive::area_share`, `Region::half_units` and native `Match::hit_with_region`. The sample shares are approximately 0.1968, 0.3333 and 0.4949. No change required. |
| 8 bottom–9 | Timeout Base-HP comparison encouraged retaining small distant damage advantages; 2027 moves accumulated advantage to contestable territories. | Matches timeout control-first adjudication. The historical 500 HP comparisons do not create a new 2027 tie margin. |
| 10 top | Outpost territory joins Outpost + Central Highland; Base territory joins Base + Fortress. R/B name physical locations, not current owners. Both outpost territories give +1/s; both base territories +3/s. Only the initial side can fully control a Base territory. | Fortress membership **superseded** by UC V1.1.0 Table 5-21. Otherwise matches `Territory`, point aggregation and `Control::score_rate`. Temporary control qualifies in our implementation. This is strongly corroborated by the slides together: enemy Base territory can only be temporary, so excluding temporary control would make the advertised both-Base +3/s condition unattainable. This conclusion is an inference from the combined rules, not a verbatim “temporary earns points” sentence. |
| 10 bottom–11 top | Physical Outpost owner/alive status differs from territory controller/strength. Capture-then-destroy and destroy-then-convert both lead to the other team's full control and a 500 HP rebuild. | Matches `Control::outpost_destroyed` / `transition`; destruction first produces temporary control for the previous controller, not an immediate enemy full capture. Both paths already have regressions. |
| 11 bottom | UC partial capture advances/retreats equally; simultaneous activation pauses. Example: blue alone 3 s → leaves 2 s → both 2 s → blue alone 4 s gives progress 3 → 1 → 1 → 5. | Matches `TerritoryState::direction` and `Control::advance_ns`, including constituent-point aggregation. |
| 11 bottom, 12 top, 15 | Once temporary control exists, five continuous seconds without its controller activating returns full control to the other side even if that side has no robot present. Full UC control persists when both sides are absent; UC has no neutral territory state. Enemy Base control stays temporary. | Absence recovery **superseded** by UC V1.1.0 Table 5-22: the other side must activate a constituent zone for five seconds. The full/temporary enum and the absence of a neutral state still match. |
| 12 bottom | Base has 10,000 HP. Destruction remains an early victory condition; if neither Base is destroyed after seven minutes, compare accumulated control. | Matches native `Match::finish`; surviving Base HP is not a timeout tiebreaker. The slide's more radical discarded design is not the current rule. |
| 13 top | With lost own-Base HP delta, lambda = `1 - delta / 20000`. Respawn requirement divides by lambda; supply healing, remote healing fraction and robot interaction bandwidth multiply by lambda; video resolution multiplies by lambda². At delta 5000: lambda .75, respawn ×4/3, video ×.5625. | Interpretation and native healing/respawn arithmetic match. Interaction-bandwidth reduction and image downsampling are documented requirements but are not implemented by the app/referee adapters. This is robot/referee interaction bandwidth, not permission to throttle the entire multiplayer transport. |
| 13 bottom | RMUL 3v3: five minutes, no Base, 600 starting control; each held zone drains the opponent by 1/s; a death costs its team 10; zero ends immediately; timeout compares remaining control, attack damage, total robot HP. | Matches the separate `rmul_2027` authority. No UC control/assembly/adaptive mechanics are inherited. |
| 14 top | RMUL keeps independent 0–5 team progress. Erode opposing progress before building one's own; at 5 acquire control, at 0 lose it; both active pauses. A fully controlled zone therefore takes 5 s to neutralize then 5 s to capture. A neutral zone with 3 opposing progress first takes 3 s to erode. | Matches `rmul_2027::Match::settle`. Existing regressions cover contest, erosion and acquisition. This differs deliberately from UC's full/temporary transitions. |
| 14 bottom, 15 | All three UL zones start neutral. With nobody activating a controlled zone, progress decays at 1/s and control persists until zero, then becomes neutral and stops draining the opponent. | Matches `ZoneState` and native settlement. This is decay after resolved activation loss; the world adapter retains the manual's RFID grace. The slides do not unambiguously settle the separate case of unattended partial progress on a never-controlled neutral zone. |
| 15 | UC and UL intentionally have different initialization, inactivity and victory semantics. | Separate authorities and identities match. UC full control never becomes UL-style neutral merely because a point is empty. |

### Policies the presentation does not settle

Keep the existing explicitly user-selected policies until a source resolves them:

- Adaptive circle clipping, the exact circle boundary and undefined-accuracy
  behavior. Schematic circles are not a specification for edge cases.
- Resolved by V1.1.0: the permanent heat-lock threshold is exclusive in both
  text and figure.
- Capture/scoring ordering on an exactly shared timestamp and simultaneous
  destruction ordering. The conceptual diagrams do not resolve event scheduling.
- The aerial thresholds, which UC V1.1.0 Table 5-1 now publishes. Slide examples
  are normalized illustrations, not numerical calibration data.

The aerial animation screenshots also contain mismatched intermediate curve
labels versus their displayed block sums. Do not turn those illustration labels
into test expectations; use the stated event model and actual future thresholds.

### Implementation follow-ups

1. Preserve the confirmed control paths; no state-machine rewrite is indicated.
2. Add aerial-contact event accumulation only with an explicit physical model
   and the thresholds in UC V1.1.0 Table 5-1.
3. Implement/refine physical Heavy launcher installation when replacing the
   approved conversion approximation.
4. Apply logistics to the intended referee interaction and image paths while
   leaving HUD clarity intact; healing/respawn already use lambda.

## Existing 2026 references and comparison scope

The repository already has a useful pattern:

- `docs/referee-rules.md` at Git tag `rm2026-final`: the former live rules.
  Baseline: RMUC 2026 V2.1.0, with a limited V2.2.0 update for base damage.
- [Gameplay](gameplay.md): standalone engine coverage, integration boundaries,
  and ambiguities. It must not become a mixture of 2026 and 2027 requirements.
- [Robot equipment](robot-equipment.md): current modeled robot geometry and
  artwork assumptions, rather than an inspection certificate.

The comparison below is against those documented simulator rules, not an
exhaustive diff of every edition of the 2026 manuals. Changes expressly announced
by the 2027 V1.0.0 manuals are cited to their §1.2, which V1.1.0 removed.

| Area | Current documented 2026 behavior | 2027 requirement | Source |
|---|---|---|---|
| Ground roster | Hero, Engineer, Infantry 3/4/5 and Sentry records/prototypes | UC: Heavy 1, Infantry 3/4, Sentry 7 | UC §3, Table 3-1, p.19 |
| Hero and Engineer | Separate classes | Merge into Heavy; manipulation and detachable 42 mm launcher | UC V1.0.0 §1.2; §3.1.1, §5.7.1 |
| Base and outpost | Base 5,000 HP plus 150 shield; fixed team; outpost destruction/protection | Base 10,000 HP; outpost 1,000 HP, capture and rebuild for the other team | UC §5.6.1, pp.93–95 |
| Timeout result | Base HP, outposts, attack damage, remaining robot HP | Accumulated control, attack damage, remaining robot HP | UC §5.8, pp.113–114 |
| Armor | Fixed detection faces and damage paths | Hit coordinates, team accuracy statistics and selectable reinforcement circle | UC §5.2, pp.71–72 |
| Progression | Hero and Infantry performance/experience | Only Infantry earns experience; Heavy progresses through assembly; team level caps unlock | UC §§5.4.3, 5.5 |
| Field | 2026 CAD and buff areas | New tunnels, vantage point, hangar platforms, workbench and revised field layout | UC V1.0.0 §1.2; chapter 4 |
| Aerial robot | Manually driven, tethered 17 mm prototype | Autonomous miniature aerial robots, hangar, impact attack; no launcher | UC §3.2.1; ROB §2.4.4 |
| Client equipment | Existing custom-client/referee-link integration | Custom controller and client combined as 自定义终端 | UC §3.3.1; ROB §2.1.7 |

The native RMUL authorities and approximate selectable practice support are
documented in [RMUL 2027](rmul-2027.md). They retain separate competition
identities from RMUC even though all use the same calendar year.

## Separate competition profiles

| Property | UC | UL 3v3 | UL Infantry 1v1 |
|---|---|---|---|
| Round duration | 420 s | 300 s | 120 s |
| Nominal field | 28 × 15 m | 12 × 8 m | 5 × 5 m |
| Main ground roster | Heavy 1, Infantry 3/4, Sentry 7 | Heavy 1, Infantry 3, Sentry 7 | Infantry 3 |
| Other systems | Aerial 6, Dart 8, Radar 9 | None in the listed roster | None |
| Main objective | Destroy base; otherwise accumulated control | Reduce opponent's 600 control to zero | Defeat opponent; otherwise HP |
| Progression | Infantry experience; assembly | Fixed class configurations | Fixed configuration |
| Economy | Periodic and assembly income; ammunition, HP and respawn purchases | Periodic/catch-up income; ammunition only | Fixed 200 rounds, no replenishment |

Sources: UC Table 3-1, §4.1, §5.8, §6.6; UL Table 3-1, §3.2.1,
§§3.3.3–3.3.7, §§4.1–4.4. UL V1.0.0 §1.2 removes the Engineer challenge event.
Neither UL mode should inherit UC base, rune, assembly or adaptive-armor rules
merely because both use the 2027 season.

## UC roster and field

UC Table 3-1 (p.19) lists one Heavy, two Infantry and one Sentry; four aerial
robots in one hangar; four darts with one launcher; and one Radar system with
compute and sensor components. The minimum first-round lineup is three ground
robots (§3, p.20). Registration and reserve limits are competition administration,
not a reason to change the simulator's connection capacity.

Ground pilots operate Heavy and the two Infantry. A commander operates the
optional aerial/dart systems and Sentry interventions; an aerial safety operator
has restricted emergency control. The former gimbal operator and pilot roles
are removed (UC V1.0.0 §1.2, Table 3-2). These competition roles are distinct from the
simulator's host-authorized pilot, spectator and referee network roles.

The field remains centrally symmetric, with a 28 × 15 m footprint and nominal
2 mm PVC surface (UC §4.1, p.28). The manual changes terrain and equipment;
existing 2026 CAD, collision triangles, ownership mapping and buff rectangles
are not a 2027 field package. Principal geometry references are:

| Element | Reference |
|---|---|
| Six base armor modules, dart module, closed/open base armor | UC §4.2.2, Figures 4-10–4-13 |
| Vantage point reached by three steps | UC §4.2.4, Figures 4-17–4-18 |
| Supply zone, energy-unit source and workbench | UC §4.2.6, Figures 4-20–4-24 |
| Central highland and assembly zone | UC §§4.3.2–4.3.2.1, Figures 4-27–4-29 |
| Hangar platforms | UC §4.3.2.2, Figure 4-30 |
| Rune | UC §4.3.2.3, Figures 4-31–4-33 |
| Outpost with three rotating middle armor modules and dart module | UC §4.3.2.4, Figure 4-34 |
| Road, undulations and tunnels | UC §4.4, Figures 4-35–4-38 |
| Energy unit | UC §4.5.1, Figure 4-39 |
| Buff card coverage | UC §5.6.4.1, Figures 5-23–5-24 |

The rune's physical circular target is at most 308 mm across; its effective
detection diameter is 300 mm (UC §4.3.2.3, p.54). An energy unit is an asymmetric
hollow body of approximately 400 ± 50 g (UC §4.5.1). Detailed shape and placement
must come from verified drawings/CAD; do not convert perspective illustrations
into exact collision geometry.

### Resource-station retrieval

UC §4.2.6 (printed p.44), Figures 4-21–4-22, specifies six Units per
resource station, held magnetically. Withdrawal follows the Unit's rotational
symmetry axis and needs at most 10 N in addition to overcoming gravity. The
manual permits angular placement deviations about that axis. It does not give
a magnetic force-distance curve, gripper capacity, arm force limit or extraction
stroke. The simulator uses the 10 N upper bound; other mechanical defaults and
the reduced axial model are documented in [supply retrieval](supply-retrieval.md).

## UC damage and equipment limits

UC §5.1.1 and Tables 5-1–5-2 (pp.63–64): detection uses the **normal component**
of impact velocity, strictly greater than 12 m/s for 17 mm and 8 m/s for 42 mm.
Minimum detection intervals are 50 ms and 200 ms respectively. Rune detection
accepts only 17 mm, above 12 m/s.

| Target | 17 mm | 42 mm | Aerial impact | Collision |
|---|---:|---:|---:|---:|
| Ground robot armor | 20 | 200 | — | 2 |
| Base armor | 20 | 200 | 200 | — |
| Outpost middle armor | 20 | 200 | 200 | — |

Base dart damage is 200/300/800/1,250 for fixed/random-fixed/random-moving/
terminal-moving targets. Outpost dart damage is 1,000. Do not carry the 2026
base upper-front 5 HP value or center-square bonus into this table without a
2027 source. Table 5-1 defines aerial impacts by contact time, force and
integrated impulse, so a projectile-like speed threshold would be an invented rule.

Heavy's 42 mm maximum launch speed is 16.5 m/s; Infantry and Sentry 17 mm is
25 m/s (UC Tables 3-3, 3-5, 3-6). Opposing armor suppresses 42 mm damage under
the conditions in Table 5-8 (see [economy](#uc-healing-respawn-and-economy)).
This is independent of flight integration.

UC Table 4-1 (p.60) gives projectile physical specifications: 42.5 ± 0.5 mm,
44.5 ± 0.5 g for the nominal 42 mm projectile; 16.8 ± 0.2 mm, 3.2 ± 0.1 g
for nominal 17 mm. These are source tolerances, not a demand to randomize physics.

### Heat, speed and power penalties

UC §5.1.2, Table 5-3: 17 mm overspeed by less than 5 m/s locks for 15 s;
5 to less than 10 m/s locks for 20 s; 10 m/s or more locks for the round.
For 42 mm, above its limit through 18 m/s locks for 15 s; above 18 m/s locks
for the round. Lock causes remain independent.

UC §5.1.3: each 17 mm launch adds 10 heat and each 42 mm launch 100; cooling
settles at 10 Hz. Exceeding the normal heat limit locks the launcher **and cuts
first-person video until heat reaches zero**. The permanent threshold is the
normal limit +100 (17 mm) or +200 (42 mm). Only heat **above** it locks the
launcher for the round; Figure 5-1 now agrees with the text.
Minimap and custom UI remain available during the heat-related video cut.

UC §5.1.4, Figure 5-2: at 10 Hz update the 60 J buffer by
`Z = Z - (P_actual - P_limit) × 0.1 s`, capped at 60 J. Exhaustion causes a
five-second chassis power cut. This referee buffer is separate from the
simulator's drivetrain power budget and the hardware supercapacitor energy.

UC §5.1.5: module connectivity is checked at 2 Hz. Main-controller offline cuts
actuation, damages at 5% maximum HP/s, disables field interaction and
communication, suspends respawn progress, and stops ordinary hit/module damage;
Infantry experience/levels continue. Each offline armor or supercapacitor
management module costs 4 HP per 500 ms. A disconnected speed module locks its
launcher; reconnecting only removes that lock cause. Missing localization makes
enemy Radar observations count as accurate and friendly ones as wrong.

## UC adaptive armor

UC §5.2, Table 5-5 (pp.71–72) applies a team-selected reinforcement region to
robot, base and outpost armor. All plates start in the default state. Each team
gains an accumulating reinforcement opportunity every minute. Counting starts at
round start and restarts whenever either side's armor state changes. Once both
teams have at least ten launches and ten hits, a team's Radar can spend one
opportunity to select or change a common center point. An opportunity can also
restore that team's armor to the default state.

| Region | Multiplier on raw projectile damage |
|---|---:|
| Default, before reinforcement selection | 1.0 |
| Inside reinforced circle | 0.5 |
| Outside reinforced circle | 1.5 |

This multiplier multiplies attack and defense effects; it is not an alternative
buff to discard under the strongest-buff rule. The plate coordinate system has
origin at the **bottom left of the detection face**, horizontal right as x and
up as y. It is not the simulator's FLU world frame or centered target face frame.

The source defines:

```text
η = opposing armor projectile hits / own projectiles launched
(x0, y0) = coordinate-wise medians of hit positions over all armor plates
σ = median distance of hit positions from (x0, y0)
    (both over hits since the opponent's armor state last changed)
Λ = η / σ
ρ = Λ_own / Λ_opponent
A = plate_area × ρ² / (2 + ρ²)
```

The common center and area define a circular reinforced region on each plate.
Hit coordinates and region classification are delivered to the victim over the
ordinary referee link and to the attacker over the Radar wireless link.

The native simulator now supports selection and damage classification. Adopted
user policies (not official clarifications): the circle boundary is reinforced;
the circle may extend beyond a plate without resizing. The center holds until
another opportunity is spent. **The area updates in real time** (Q&A #50): it is
recomputed after every counted launch and armor hit, and a hit is classified with
the area in force before it. Both persist through death, ownership transfers and
checkpoints. Each plate's own detection area determines the circle's radius from
the current share.

The formula is undefined while either team has no launches, no hits in its spread
window or zero spread. This always happens right after a selection, because
selecting restarts the opponent's window. The manual does not say what applies
then. Simulator policy: **the last defined area stays in force**. A team whose
area has never been defined has default 1× armor until it is; the opportunity is
still consumed. Area fraction is rounded to parts per billion for exact
checkpoint equality; hit positions/centers use micrometres.
Centers use nonnegative bottom-left coordinates; a center may lie outside a
smaller plate. No circle renormalization is performed at the edge.

A referee/console action stands in for Radar selection; playable Radar and
2027 hardware-message compatibility remain unavailable. Protected/immune accepted
hits still enter statistics and retain their historical region classification;
unknown and friendly attackers do not contribute to an opposing-hit count.

## UC Heavy and assembly progression

Heavy is not the old Hero with a renamed label. It starts without permission to
power a detachable 42 mm launcher and combines manipulation, economy and later
combat (UC §§3.1.1, 5.4.3, 5.7.1).

Assembly difficulty unlocks at elapsed 0/60/120/180 s for levels 1/2/3/4, and
the previous difficulty must have been completed before selecting the next
(UC Table 5-12, pp.81–82). Both sides have matching poses at the same difficulty.
Difficulty 4 uses both cores, has a 45 s completion limit after positioning,
and excludes competing assembly attempts under the priority rules in §5.4.3.

| Difficulty | First completion | Repeat completion |
|---|---|---|
| 1 | Heavy level 5; income 40 gold/10 s | Additional 4 gold/10 s |
| 2 | Heavy level 7; team level cap 5 → 7; additional 20 gold/10 s | Additional 8 gold/10 s |
| 3 | Heavy level 10; team level cap → 10; team robots/base/outposts 25% defense through round end; unlock launcher; additional 20 gold/10 s | Additional 12 gold/10 s |
| 4 | Team robots/base/outposts 50% defense through round end; additional 40 gold/10 s | Only once |

Source: UC Table 5-13. Income additions accumulate; the manual's example
1→2→3→2→1 yields 92 gold/10 s. Robots at their current level cap stop acquiring
experience (p.83). The 25% and 50% defense effects follow the strongest-effect
rule, not 75% summed defense.

UC Table 5-11 and Figures 5-6–5-15 define core coordinates and manipulation.
The assembly frame is equipment-local and must be transformed into FLU.
Its initial pose is `(-200, 200, 800) mm`, `(θ, φ, α) = (0, 90, 0)°`.
Assembly positions use x ∈ [-100,0], y ∈ [100,300], z ∈ [500,700] mm.
Difficulty 1 has fixed orientation; levels 2–4 allow θ ∈ [-90,90],
φ ∈ [0,90], α ∈ [-45,45] degrees. Do not substitute these angles directly for
world yaw/pitch/roll. The standalone workbench now generates seeded candidates
with normal `(sinφ cosθ, sinφ sinθ, cosφ)` and an explicit roll-zero convention;
see `docs/assembly-workbench.md` for sampling policies and CAD/IK rejection.
Figures 5-7/5-15 distinguish the insertion post from Q: Q tilts the raised unit
sideways. Figure 5-7 places P 208 mm above the original post axis and 15 mm ahead of the
panel plane (post reach 169 mm); lifting must not translate P. The resulting
flip sweeps forward/up and reproduces the drawing's 54/15 mm final offsets.
These source bindings remain workbench calibration, not live match authority.

The required actions are selecting difficulty while activating the assembly
zone, inserting 100 mm in local −x, translating 100 mm in +z, rotating upward
90° about P, rotating to the target about Q, and confirming. Difficulty 1 uses
steps 1/2/6; level 2 adds step 3; level 3 uses all six. Level 4 requires both
cores to complete corresponding steps within 5 s of each other, except steps 1
and 4. Q alignment tolerance is 5°; the correct-position indication requires
0.3–0.5 s. Failed confirmation ignores new confirmation for one second.

UC §5.4.3 also defines removal/failure, loss of assembly-zone detection for
15 s, recovery, and Heavy death while attached. A Heavy defeated during assembly
retains chassis/gimbal power for up to 15 s to disengage; its launcher is off.
This is a specific exception to ordinary defeated-robot actuation.

### Tech Core indicators

UC §5.4.3, Figure 5-11 and Table 5-14 (printed pp.83–84) specify three
independent groups: the radial angular strips (1), the two vertical side bars
(2), and the small indicators around the insertion mechanism (3). The supplied
2026 English V2.1.0 manual has the same patterns in Figure 5-11 and Table 5-10
(printed pp.88–90).

| Physical state | Radial group 1 | Side group 2 | Insertion group 3 |
|---|---|---|---|
| No assembly in progress | Off | Steady team color | Steady team color |
| Difficulty selected, Core arm positioning | Flowing lights | Steady team color | Steady team color |
| Core positioned, ready to insert | White, 1 Hz | Team color, 1 Hz | Team color, 1 Hz |
| Step 2 complete: inserted | White, 1 Hz | Team color, 1 Hz | Team color, 3 Hz |
| Step 3 complete: lifted | White, 1 Hz | Team color, 3 Hz | Team color, 3 Hz |
| Step 4 complete: raised 90° about P | White, 1 Hz | Steady team color | Steady team color |
| Step 5: rotating Q | Target angle in team color; current angle in white | Steady team color | Steady team color |
| Step 5 complete: alignment accepted | Target angle in green | Steady team color | Steady team color |
| Confirmed, Unit recovery | White, 3 Hz | Team color, 3 Hz | Team color, 3 Hz |

The manual does not define flash duty cycle, phase origin, luminous intensity,
flowing-light speed or overlapping angular-indicator priority. Simulator display
policies use a 50% duty cycle on explicit field time, nearest source strip per
angular marker, and team-target priority if current and target choose the same
strip. A paused simulation freezes the lights. The live prototype samples light angles
and accepted motion from the same presentation clock. Recovery flashing ends when automatic Core discharge and reset finish; that
lifecycle boundary is simulator policy. No special failure pattern is
specified; cancelled/failed attempts return to idle indication.

Live source-CAD assembly binds these effects to accepted manipulation steps,
not planner progress or elapsed animation percentage. A restorable positioning
phase first moves the Core from its previous joint/lift/P/Q state (the source
CAD rest state on first use) into its selected pose with flowing radial lights.
Only arrival releases the robot planner; ready-to-insert lights remain active
while that planner searches. The selected Core positioning branch stays fixed.
The native 45-second attempt begins at arrival. For live L3, the final
Q target remains unavailable through insertion/lift/P flip. The world samples
and reveals it only at the completed flip; target LEDs then guide a separate
attached solve. The initial path never sees that target. Failed late planning
does not resample it or retroactively change the grasp. Confirmed indication is shown after acceptance and throughout the live Core
recovery described below. These effects currently apply to
the articulated source Core loaded for a live assembly, not the untouched
static arena Core or the standalone workbench renderer.

### Successful Core recovery and spent Units

UC §5.4.3 step 6 requires recovery after accepted assembly and grants the
corresponding reward. It does not specify the recovery trajectory, discharge
location or timings. R64 prohibits obtaining, carrying or reusing an already
successfully assembled Unit. The manual's initial Core pose is
OXYZ (−200, 200, 800) mm, θ=0°, φ=90°, α=0° (§5.4.3, after Figure 5-10).
Figure 4-39 describes the Unit as 400±50 g; free-body dynamics use 400 g.

The live simulator waits for the Engineer's validated jaw-release and neutral
return before moving the Core. It retracts to that initial pose, then positions
the entire Core wrist above the recessed collection opening behind the curved
front wall, with the shaft pointing down. The fitted discharge post centre is
OXYZ (−450, 0, 650) mm in the verified Figure 4-29 arena adapter. This is a
source-layout fit and simulator policy, outside the assembly-pose selection
domain, not an official recovery coordinate. The central bay floor is 250 mm
below the standing deck in the source crop. The P hinge is reset to zero;
discharge turns the six-axis Core wrist rather than reversing the P hinge.

A 250 ms stationary hold removes wrist momentum before release. The **same**
Unit then becomes a free Rapier body and falls through the opening under gravity.
After a 500 ms clearance dwell, the Core returns to its initial pose and idle
lights. These delays and the 1 rad/s Core rotary / 0.1 m/s carriage limits are
simulator defaults. Motion, attachment, spent state and progress survive restore.
The Engineer can drive away or disconnect during Core recovery without stopping
it. Recovery reserves the station and does not re-award success or consume the
attempt deadline. Spent Units remain physical scenery and cannot be gripped;
R64's match forfeiture penalty is not automated. Base inventory and recovery of
failed/interrupted attempts remain separate future work. Core travel remains
prescribed, without obstacle/overload response, as documented for positioning.

### Virtual assembly prototype

The live simulator supports referee Start/Finish/Cancel rather than physical
assembly. Start represents positioned cores; Finish certifies the complete
attempt, including both cores at difficulty 4. All difficulties have a 45-second
simulation-time limit in this prototype (only difficulty 4 has this limit in
the manual). Timeout is settled before an action at the exact deadline; failure
and cancellation grant no rewards and free the cores immediately. No physical
recovery delay, contact loss, attached-Heavy death or zone invincibility is
modeled. Income is paid on round-aligned ten-second boundaries before 7:00;
a completion submitted on a boundary affects later payments. UC unlocks,
prerequisites, shared-core priority, one-time level 4, income, Infantry caps and
strongest permanent defense are implemented, as are Heavy's assembly levels and
maximum HP. Launcher installation is deferred. See [gameplay](gameplay.md#rmuc-2027-virtual-assembly).

### Launcher installation and Heavy properties

UC §5.7.1: launcher permission unlocks by difficulty 3 **or** after elapsed time

```text
300 - M / 50 - 2N / 3 seconds
M = maximum observed (opponent base HP - own base HP) during the round
N = maximum observed (opponent control - own control) during the round
```

These are historical maxima, not current deficits. Each counts as 0 when it is
not positive. A sufficiently large deficit can still make the threshold negative,
which unlocks immediately. Installation/removal and splitting/recombining
subsystems are restricted to the workbench. Installation succeeds once permission
is unlocked and the 42 mm speed module is online. No confirmation shot exists.
The launcher stays unpowered before permission unlocks.

| State | Maximum HP | Power limit W | Heat limit | Cooling /s | Speed m/s |
|---|---:|---:|---:|---:|---:|
| Initial | 400 | 50 | — | — | — |
| First difficulty 1 complete | 450 | 50 | — | — | — |
| First difficulty 2 complete | 500 | 50 | — | — | — |
| Difficulty 3 complete or launcher successfully installed | 600 | 50 | 300 | 100 | 16.5 |

Source: UC Table 5-17, pp.90–91. During the first three minutes, before successful
installation, Heavy has 50% defense (§5.7.1). A Heavy activating its supply zone
is invincible (§5.6.4.8). Assembly-zone invincibility has a separate cumulative
45 s allowance refreshed when the highest completed assembly level increases
(§5.6.4.7).

## UC Infantry experience and performance

Only Infantry earns experience (UC §5.5.1). Launching earns 1 per projectile;
robot damage earns 4 per HP, outpost armor damage 2 per HP and base armor damage
1 per 2 HP, rounded up for odd damage. Kill rewards depend on victim level and
positive level difference; unidentified/ineligible sources use the distribution
rules in Table 5-15. First acquisition of each listed road/highland/tunnel/
vantage-point benefit earns 300 experience. Rune and dart awards are separate.

Table 5-16 cumulative thresholds for levels 1–10 are:
`0, 550, 1100, 1650, 2200, 2750, 3300, 3850, 4400, 5000`.
Assembly controls the team's level cap. The Infantry chooses chassis and launcher
performance independently; defaults are HP priority and cooling priority.
Choices lock once selected after the round starts; leveling immediately adds the
increase in maximum HP to current HP (§5.5.2).

| Level | Power chassis HP/W | HP chassis HP/W | Burst heat/cooling per s | Cooling heat/cooling per s |
|---|---|---|---|---|
| 1 | 150/60 | 200/45 | 170/5 | 40/12 |
| 2 | 175/65 | 225/50 | 180/7 | 48/14 |
| 3 | 200/70 | 250/55 | 190/9 | 56/16 |
| 4 | 225/75 | 275/60 | 200/11 | 64/18 |
| 5 | 250/80 | 300/65 | 210/12 | 72/20 |
| 6 | 275/85 | 325/70 | 220/13 | 80/22 |
| 7 | 300/90 | 350/75 | 230/14 | 88/24 |
| 8 | 325/95 | 375/80 | 240/16 | 96/26 |
| 9 | 350/100 | 400/90 | 250/18 | 104/28 |
| 10 | 400/100 | 400/100 | 260/20 | 120/30 |

Source: UC Tables 5-18–5-19, pp.91–93. These tables are reference data, not changes
to the existing 2026 presets.

## UC healing, respawn and economy

UC Table 2-1 defines out of combat as alive with no launch and no HP loss for
six continuous seconds; robots start out of combat. This gates remote purchases.

Supply-zone healing is 10% maximum HP/s, increasing to 25%/s after four minutes
while out of combat; leaving that state immediately removes the stronger rate.
An outpost zone in fully controlled territory heals at half the contemporary
supply rate. Remote HP purchase delivers 60% maximum HP after 6 s; death during
the delay invalidates it without refund (UC §5.3.1).

Death resets heat to zero and the power buffer to full. Normal respawn progress
length is `round(10 + elapsed_seconds / 10 + 20 × prior_paid_respawns)`.
It advances at 1/s, or 4/s in the supply zone or while own base HP is below 4,000.
Normal respawn restores 10% HP and grants weakness plus 30 s invincibility.
Detecting an eligible outpost/base/supply card clears weakness, but respawn
invincibility lasts at least 10 s. Paid respawn restores full HP, grants 3 s
weakness/invincibility and doubles the power limit for 4 s, capped at 200 W.
Weakness locks the launcher and prevents ordinary buff benefits (UC §5.3.2).
The supply/weakness interaction and exact timing are worth testing explicitly.

UC Tables 5-6–5-10:

| Transaction | Cost and delivery | Team purchase cap |
|---|---|---|
| Periodic income | Countdown 6:59 → 800; 5:59, 4:59, 3:59, 2:59, 1:59 → 100 each; 0:59 → 300 | — |
| Zone 17 mm | 10 gold / 10 rounds | 1,000 rounds |
| Zone 42 mm | 10 gold / 1 round | 100 rounds |
| Remote 17 mm | 150 gold / 100 rounds; 6 s delay | Same purchase cap |
| Remote 42 mm | 150 gold / 10 rounds; 6 s delay | Same purchase cap |
| Remote HP | `50 + ceil(elapsed_seconds / 60 × 20)` gold | No count limit |
| Instant respawn | `ceil(elapsed_seconds / 60) × 80 + robot_level × 20` gold | No count limit |

The table preserves displayed countdown labels. UC Table 2-1's time convention
(p.18) means a displayed 6:59 initial award must not be silently changed to the
old engine's elapsed-one-second schedule without deciding clock boundaries.
Initial allowance is zero for Heavy and Infantry; Sentry starts with 300.
Each elapsed minute adds 100 collectable Sentry rounds at supply, accumulating
until collected (UC Tables 3-3, 3-5, 3-6; §5.4.2).

UC Table 5-8 (p.76) lists when opposing armor suppresses 42 mm damage:

| Cause | Release |
|---|---|
| Launch at zero allowance (overfiring) | Alive with positive allowance |
| Three seconds after defeat or going offline | Alive with positive allowance |
| Third launch after defeat | Alive with positive allowance |
| Launcher-to-controller packet loss ≥5% | Loss below 5% |
| No launch for four seconds | A detected launch |

Each cause is independent. The state at the moment of the hit decides. The native
combat authority implements the table, and 17 mm damage is unaffected. The final
legal round is not overfiring, so it still deals damage.

## UC territory, logistics and victory

UC §5.6.1 sets base HP to 10,000 and outpost HP to 1,000. Fully controlling one's
own outpost territory grants one's base 100% defense; otherwise that protection
is lost. An outpost destroyed to change full control rebuilds for its new owner
with 500 HP. Ownership is mutable; array index or arena half cannot remain the
only source of its team color, damage attribution or benefits.

There are two territories per initial side (UC §5.6.2, Tables 5-21–5-22):

- Outpost territory comprises its outpost zone and central-highland zone and
  supports temporary and full control.
- Base territory comprises only its base zone; only its initial owner can fully
  control it. The Fortress keeps its own benefits but controls no territory.

Initially each side fully controls its own two territories. Continuously
activating either constituent zone for 5 s converts opponent full control to
one's temporary control. Activating a constituent zone for 5 s also converts an
opponent's temporary control to one's full control. An empty territory never
changes state, so temporary control persists without anyone present. Incomplete progress
recedes at the same speed instead of resetting, and opposing simultaneous
activation pauses progress. Destroying an outpost converts an opponent's full
outpost territory to their temporary control, or one's temporary outpost
territory to one's full control, according to Table 5-22. That distinction must
survive snapshots rather than be reduced to a single owner bit.

Controlling both outpost territories adds 1 control/s; controlling both base
territories adds 3 control/s (p.96). The sentence says “control” without
qualifying temporary/full. The implemented component counts both, per the user
instruction; QA22 pp.10, 12 and 15 corroborate that interpretation through the
state and scoring diagrams (see the audit above). Base protection separately
requires full control.

Base damage also reduces logistics. With `Δ = lost base HP`,
`λ = 1 - Δ / 20000` (UC Table 5-20):

| Property | Adjusted value |
|---|---|
| Required respawn progress | Original / λ |
| Supply healing rate | Original × λ |
| Remote HP recovery fraction | Original × λ |
| Robot interaction bandwidth | Original × λ |
| Video resolution by pixel area | Original 1920 × 1080 area × λ² |

The specified image process is area-average downsampling followed by bilinear
upscaling; player UI clarity is unchanged. Whether the outpost's derived healing
rate receives the logistics coefficient once or twice must be made explicit.

Outpost rotors reach 0.8π rad/s within 5 s, with one shared random direction
for both initial outposts. They stop permanently for the round on first
destruction, opposing base armor opening, or after 3 min (UC §5.6.1). Rebuilding
under a new owner must not restart the rotor.

UC §5.8 decides a round in order: on base destruction, higher remaining base HP;
at timeout with both bases surviving, higher accumulated control; then team
attack damage; then total remaining robot HP; otherwise draw. Surviving base HP
and surviving outpost count are no longer timeout tiebreakers. UC uses BO2/BO3
groups and BO3/BO5 eliminations; tied BO3/BO5 rounds require another round.
The phase durations remain 180 s preparation, 15 s self-check, 5 s countdown,
420 s running (UC §§6.3–6.6).

## UC rune and field benefits

UC §5.6.3 retains the small stage until 3 min and big stage thereafter.
Small opportunities arrive at 0 and 90 s; big opportunities at 180, 255 and
330 s. Opportunities accumulate. Activation attempts last 20 s. Small and
nonactivating big runes turn at π/3 rad/s; activating big uses
`a sin(ωt) + b`, `a ∈ [0.780,1.045]`, `ω ∈ [1.884,2.000]`, `b = 2.090 - a`,
with parameters/time reset for each attempt and up to 500 ms target-speed error.

Small activation chooses one lit target at a time. Big chooses two; hit the
first within 2.5 s, then optionally the second within 1 s, for five groups.
Wrong-target hits or missing the 2.5 s deadline reset activation progress.
Between groups the lamps may go dark for up to 200 ms (§5.6.3.1).

Small activation grants 25% defense for 45 s to robots, base and outposts;
Infantry receives 100% extra experience during it, capped at 1,200 extra per
team per activation. Big activation divides 750 experience among surviving
Infantry and supplies the following effects (Tables 5-23–5-25):

| Mean ring | Attack multiplier | Defense | Cooling multiplier |
|---|---:|---:|---:|
| [1,3] | 1.5 | 25% | None |
| (3,7] | 1.5 | 25% | 2 |
| (7,8] | 2 | 25% | 2 |
| (8,9] | 2 | 25% | 3 |
| (9,10] | 3 | 50% | 5 |

Five/six/seven/eight/nine/ten lit arms give 30/35/40/45/50/60 s.
After the first successful big activation, only rings 4–10 detect; after the
second, only rings 7–10. The manual names four states, including activation
failure; do not assume the existing three-state representation expresses every
2027 visual transition. It still does not define the simulator's hit-flash time.

Native Rune implementation policy: first-hit and optional-hit deadlines are
inclusive; the overall 20 s attempt endpoint is exclusive. If the fifth first
hit has landed when the attempt ends, it finalizes a five-group success without
waiting past that endpoint for its bonus. At 180 s, an unfinished Small attempt
ends without refund; an already awarded Small benefit keeps its original expiry.
Motion has zero motor lag; group transitions use zero blackout and failed
progress uses a one-nanosecond state marker. Ring radius rounds to nearest
millimetre before inward-inclusive 15 mm bands. These tie/rounding policies make
unspecified boundaries deterministic and are separate from manual constants.

UC §§5.6.4.1–5.6.4.9 define a 2 s activation expiry delay and distinguish
continuous field, timed terrain and non-field benefits. Terrain benefits clear
on death; non-field sources survive a recipient's death and apply to a newly
rebuilt outpost. Same-type attack, defense, vulnerability, healing and cooling
use the strongest effect; defense and vulnerability combine as described in
§5.6.4.1. Final noninteger damage/healing rounds to nearest integer.

| Zone or traversal | Principal effect and conditions | UC section |
|---|---|---|
| Own base | 50% defense, ammunition exchange, clear weakness | 5.6.4.2 |
| Own vantage point | 50% defense, zone ammunition exchange | 5.6.4.3 |
| Central highland | 25% defense; both teams can activate it at the same time | 5.6.4.4 |
| Highland, low then high in 5 s | 25% defense for 30 s | 5.6.4.5 |
| Road, low then high in 3 s | 25% defense for 5 s; 15 s repeat cooldown | 5.6.4.5 |
| Across tunnel, end then end in 3 s | 25% defense for 30 s | Table 5-28 |
| Through tunnel, end/interior/end in 3 s | 1.5× cooling for 120 s | Table 5-28 |
| Fully controlled outpost territory | Exchange, healing, clear weakness and associated invincibility subject to respawn timing | 5.6.4.6 |
| Assembly | Own Heavy only; active assembly gives invincibility and disables launcher, with cumulative 45 s limit | 5.6.4.7 |
| Own supply | Exchange, healing/respawn acceleration; Heavy invincible | 5.6.4.8 |
| Own Fortress | Enabled when own outpost territory is not controlled; first own robot gets 50% defense, extra cooling and reserve ammunition | 5.6.4.9 |
| Opponent Fortress | After 3 min and control of opponent outpost territory; 100% vulnerability until base armor opens after 10 s activation | 5.6.4.9 |

Terrain sequences must not detect another card along the way. Gaining a
different terrain benefit while one is held grants 50% defense for the longest
initial duration among the combined defense benefits. UC lists nine tunnel cards per side, not the old
simulator's six-pad tunnel assumption.

Fortress uses the maximum base HP loss reached this round:
`Δ = max_base_HP - lowest_base_HP`. Cooling is `floor(Δ / 80)`, capped at +75/s;
reserve ammunition is `100 + floor(Δ / 15)`, capped at 500. Each 17 mm launch
consumes 1 reserve, each 42 mm launch 10, before personal allowance. Opposing
Fortress activation progress pauses and remains for 3 s after death/expiry;
base armor opening ends the vulnerability. UC examples on pp.103–104 use an
older 75% Fortress vulnerability value in one example, inconsistent with the
100% mechanism on p.106; retain this conflict rather than importing 75%.

The native continuous-field implementation follows §5.6.4.9's **100%** enemy
Fortress vulnerability, combined additively with the strongest defense under
§5.6.4.1. Fortress reserve is a persistent **per-side, per-round pool**: its
capacity grows with historical Base HP loss; consumption survives handover,
leaving, death and Base repairs. Re-entry does not refill it. This reserve
lifetime is an explicit simulator policy because the manual specifies capacity
and spending priority but no replenishment schedule. Only a new round resets it.

## UC Sentry, aerial, dart and Radar systems

### Sentry

UC Table 3-6 and §5.7.2 distinguish automatic Sentry (400 HP, 260 heat, 30/s
cooling, 100 W) and semi-automatic Sentry (200 HP, 100 heat, 10/s, 60 W).
Choose before the 15 s self-check; automatic is the default. A commander
intervention for automatic Sentry costs 50 gold; the corresponding intervention
for semi-automatic Sentry has no intervention fee. Purchase prices still need
their own accounting.

Sentry starts in movement posture. Switching has a 5 s cooldown. Each posture
weakens after more than 3 min cumulative use. Each enhanced posture has an
independent 15 s cumulative allowance (UC Table 5-29).

| Posture | Normal | Weakened | Enhanced |
|---|---|---|---|
| Attack | 3× cooling; half power; 25% vulnerability | 2× cooling; same penalties | Heat stays zero; same penalties |
| Defense | 50% defense; half power; one-third cooling | 25% defense; same penalties | 100% defense; same penalties |
| Movement | 1.5× power; 25% vulnerability; one-third cooling | 1.2× power; same penalties | 200 W limit; same other penalties |

Power/cooling reductions multiply the value after other benefits; Table 5-29
specifies integer values. A robot death must not erase cumulative posture use. The native implementation
and explicit timing/selection policies are described in [gameplay](gameplay.md#sentry-modes-postures-and-interventions).

### Aerial system

UC §3.2.1 and ROB §2.4.4 replace the old shooting drone: autonomous aircraft
communicate only indirectly via the hangar, carry no launcher, and use an
emergency-stop remote. A hangar holds up to four aircraft. Impact attacks can
score on base/outpost armor. UC Table 5-1 (p.63) defines an impact event. It starts
when any contact force exceeds 35 N and ends when all are below 35 N. The event
counts when it lasts 50–2,000 ms and `∬F dt dS ≥ 34 N·s·mm²`, over contact regions
above 35 N that contain at least a 5 mm diameter circle. QA22 pp.3–5 illustrate
the same model. A single projectile-speed or peak-force check cannot stand in for
this unimplemented model.
No 2026 aerial support timer, tether or 17 mm launcher can be assumed.
`Match::drone_impact` settles an impact that the caller has already accepted:
200 HP before attack and defense (Table 5-2).

### Darts

UC §5.7.3 grants four darts and gate opportunities at 30 s and 240 s; unused
opportunities accumulate. Gate opening takes about 7 s; the fully open launch
period lasts 30 s, target detection 40 s, and the first closure starts a 15 s
cooldown. Launch is disabled during gate motion. A hit closes that target's
detection window for 2 s.

Targets include outpost and four base modes. A moving base target travels
within ±280 mm along the field-width direction. Random-moving mode relocates
within 600 ms after launch detection; terminal-moving waits 1.2 s before that
relocation. Hits in these modes require the target to be stationary. Details of
reset/restart and the one outpost-to-base switch are in pp.109–110.

Beyond raw damage, fixed/random-fixed hits obscure opposing operator UI,
minimap robot positions and custom UI for 10/5/3/2 s on successive hits; base
hits distribute 200/600 experience to surviving Infantry. Random-fixed base
hits suspend current terrain/rune benefits for that duration while timers run.
Moving/terminal-moving base hits obscure for 10 s, award 2,500 shared experience,
invalidate current terrain/rune benefits and remove 20%/50% maximum HP from all
surviving opposing ground robots without damage/kill experience. Repeated
obscurations add. Four fixed/random-fixed base hits or any moving-mode base hit
open base armor. A hit disables the corresponding base/outpost zone for 30 s,
refreshed on another hit.

`strike::DartTarget`, `Match::dart_outpost` and `Match::dart_base` settle hits
that the caller accepts. They cover damage, experience, lost benefits and the
base armor that a moving target opens. The caller must count fixed-target hits
for the armor and suspend the hit zone. Gates, flight and obscured screens are
not modelled.

The manual allows a map-based fallback control interface during obscuration
with commands at least 3 s apart, and says custom terminals still receive video
data. Model visibility restrictions separately from network delivery.

### Radar

UC §5.7.4 replaces a simple mark flag with progress `P ∈ [0,150]` and history
variable `x`. Accurate position error is <0.8 m, semi-accurate is [0.8,1.6) m,
and wrong is ≥1.6 m. Accurate/semi-accurate samples add 1/0.5 to `x` after a
previous nonwrong sample, otherwise reset it to 1/0.5. Wrong samples subtract
0.8 after a previous wrong/interrupted sample, otherwise reset to −0.8.
Then `P = clamp(P + x, 0, 150)`. Every 0.5 s without data produces a wrong sample
(Table 5-30).

Opponent marks give 15% vulnerability at `P ∈ [100,120)`, 20% at `[120,150]`,
and authoritative positions from 100. Friendly marks reveal authoritative
positions from 50 (Table 5-31). Respawn retains P but resets x to zero.
Each accumulated minute with at least one opposing robot vulnerable earns a
double-vulnerability opportunity; overlapping robots do not multiply time.
Activation doubles Radar vulnerability for 30 s, at most twice per round.

The new information-wave mechanism exposes opponent state through an official
radio source with three interference difficulty levels. Decoding the opponent's
six-character alphanumeric key raises the interference that the decoding Radar
faces. While a team faces the higher level, the opponent's accurate marks cannot
cause vulnerability on it or build double-vulnerability progress. UC Appendix 1
(p.139) publishes the signal: 2-GFSK at 433.200 MHz, with interference levels 1–3
at 432.700, 432.900 and 433.100 MHz. The simulator does not model the waveform.
The 2027 communication protocol V1.0.0 defines the packets; see
[referee link](referee-link.md).

The native engine now implements the marking/history, interruption,
vulnerability, union opportunity timers and interference handicap above.
Typed Radar reports and decoded information injections feed independently
sourced enemy contacts; the latter is a simulator receiver proxy, with explicit
freshness policies. See [gameplay](gameplay.md#native-radar-and-team-intelligence).

## UL 3v3 rules

UL chapter 3 defines its own game; UC economy, assembly unlocks, adaptive armor,
base HP and control accumulation do not apply automatically.

| Robot | HP | Power W | Heat | Cooling /s | Initial allowance |
|---|---:|---:|---:|---:|---:|
| Heavy before installation | 100 | 50 | — | — | 0 |
| Heavy after installation | 450 | 50 | 250 | 66 | 0 |
| Infantry power chassis | 300 | 90 | Depends on launcher | Depends on launcher | 0 |
| Infantry HP chassis | 350 | 75 | Depends on launcher | Depends on launcher | 0 |
| Sentry | 400 | 100 | 260 | 30 | 750, no additions |

Infantry burst launcher is 230 heat / 14 per s; cooling launcher 88 / 24 per s.
Defaults are HP/cooling priority. Heavy maximum speed is 16.5 m/s after launcher
installation, Infantry/Sentry 25 m/s (UL Tables 3-2–3-5). UL Sentry must be
fully automatic and does not use multi-robot communication (§3.1.3).
Installation at the workbench with the 42 mm speed module online unlocks Heavy's
improved properties; invincibility in own supply applies only before successful
installation (§3.3.6). UC's assembly/time/deficit permission formula is not stated.

UL §§3.3.1–3.3.3 keep normal impact-speed thresholds and 20/200/2 damage, heat
increments/cooling cadence, a 60 J power buffer and five-second cut, and the 42 mm
suppression causes in Table 3-13. However **42 mm overspeed differs from UC**: through 1.1×
limit → 15 s; through 1.2× → 20 s; above → round lock (Table 3-9).

Supply heals at 25% maximum HP/s. Respawn progress is 5 for the first death,
then increases by 5 per death; automatic progress is 1/s. Respawn restores 20%
HP, grants 30 s invincibility and weakness (launcher locked, cannot activate
control zones). Own supply-card detection clears weakness and invincibility
(§3.3.2). Death resets heat and buffer.

Income at countdown 4:59/3:59/2:59/1:59/0:59 is 200/200/200/300/300 gold.
Only ammunition is purchasable, at 10 gold per ten 17 mm or one 42 mm round.
At the first 200- and 400-point control gaps, the trailing team earns 200 gold,
at most 400 per team via catch-up (§3.3.3). Heavy and Infantry buy at supply;
Sentry's 750 allowance cannot increase.

### Control and victory

UL §3.3.4 starts both teams at 600 control and the three zones (red highland,
blue highland, center) neutral. Each team's progress per zone ranges from 0–5.
One team alone gains 1/s if opposing progress is zero; otherwise it removes
1/s from opposing progress first. Five grants control; zero removes it.
Both teams activating pauses progress. With nobody activating a nonneutral
zone, progress decays 1/s. Do not reuse UC temporary/full territory states.

Each controlled zone drains the opponent by 1 control/s. Each robot death costs
its team 10 control. A trailing team at ≥200 gap needs 33% less respawn progress
and heals at 33%/s; at ≥400 gap, 50% less progress and 50%/s healing. These are
active catch-up conditions, distinct from the one-time gold awards.

Highland activation gives 25% defense. Detecting the two own tunnel cards within
3 s, with no intervening other card, gives 1.5× cooling for 60 s. Buff activation
expires 2 s after losing card detection (§3.3.5).

Zero control ends the round immediately. Otherwise at 300 s compare control,
team attack damage, remaining team robot HP, then draw. Groups use BO2 and
eliminations BO3, with another round for an elimination draw (§3.3.7).

## UL Infantry 1v1 rules

UL chapter 4 uses Infantry 3 with 200 HP, 120 W, 80 heat, 12/s cooling, 25 m/s
maximum speed and 200 initial rounds without replenishment (Table 4-2).
Preparation and running each last 2 min. There is no ordinary respawn system.
Despite Table 4-2 saying healing/respawn is inapplicable, §4.3.1 explicitly adds
**healing equal to 50% of projectile damage dealt**. This specific new mechanism
must not be lost when translating the table.

UL §4.4 resolves a round by defeat, then at timeout higher remaining HP, then
later first HP-loss time when nonzero HP is tied. When both finish full HP,
compare total rounds fired (higher wins), then earlier first launch, then draw.
With lifesteal, both robots can have been damaged and finish full. The simulator
applies the more specific full-HP clauses first in that case: shot count, then
earlier first launch. This is an explicit simulator interpretation pending
official clarification, rather than a claim that the manual resolves the overlap.
Group format is BO2 and elimination BO3, with special incomplete/tied series
resolution in §4.4.1; do not blindly reuse UC overtime behavior.

## Robot construction and visual implications

ROB is a hardware/inspection specification. The values below constrain future
presets and visuals; they are not a request to add automated inspection rules.

| Equipment | Construction envelope or limit | Source |
|---|---|---|
| Heavy | 36 kg excluding launcher; 41 kg including; stows in 600 mm cube; 300 Wh, 30 V | ROB Table 2-5, §§2.4.1, S70–S71 |
| Heavy extension | Either 1200 × 1200 × 1100 mm or the alternative locked-chassis envelope test | ROB Table 2-5, pp.29–30 |
| Modular 42 mm launcher | 6 kg including referee hardware, 400 mm stowed cube; no battery; internal voltage limit 140 V | ROB Table 2-6, S72–S73 |
| Infantry and Sentry | 28 kg; 600 mm stowed cube; 800 mm maximum cube; 300 Wh, 30 V | ROB Tables 2-7–2-8 |
| Aerial robot | 4 Wh, 30 V; no launcher; weight/dimension relation below | ROB Table 2-9, S78–S84 |
| Hangar | Up to 4 aircraft; 300 × 300 × 200 mm stowed, 600 × 300 × 400 mm extended; 300 Wh, 30 V | ROB Table 2-10, S85–S86 |
| Radar compute | 750 W; 600 × 350 × 600 mm | ROB Table 2-13 |
| Custom terminal | 600 mm stowed cube; 30 V; wired interface | ROB Table 2-4, S49–S53 |

Aerial weight `x ∈ [0.15,0.249] kg` sets maximum cube side
`round((0.3225 - x) / 0.001225) mm`; below 0.15 kg the limit is 141 mm
(ROB Table 2-9). S81 requires full propeller enclosure that blocks a 17 mm ball;
S82 requires simultaneous emergency stop and stop on loss of remote signal.
S83 specifies a top circular team-color lamp of seven LEDs within a 24 mm
outer envelope; self-test details are pending.

Armor is especially consequential for rendering and scoring:

- ROB §2.1.4 (p.16) says the 2027 detection face is a **dot-matrix screen**
  displaying robot numbers/patterns, with exact artwork to follow. Current
  artwork masks and digit atlases cannot be claimed as final 2027 artwork.
- ROB §3.6.1, S124–S129 requires four armor modules facing the body ±X/±Y,
  rigidly mounted with the specified 75° normal/up relationship and installation
  tolerances. Armor bottom edges are ≤400 mm above the supporting surface and
  may not touch it; pairwise bottom-edge height difference is ≤100 mm, except
  transiently while crossing terrain. The ROB body frame uses **Z downward**;
  convert explicitly rather than copying it into FLU.
- ROB §3.6.3, S133–S134 sets occlusion limits: lower edge 105°, upper 120°,
  sides 145°. Heavy may conditionally obscure at most one plate within the
  specified 150/170 mm clearances. The drawings are needed for precise cones.
- ROB §2.1.8 requires 17 mm fluorescent-projectile charging equipment, except
  in UL; detailed brightness self-test is still pending. This affects projectile
  appearance without defining a new damage multiplier.

ROB §2.1.7 specifies UDP video and MQTT + Protobuf match data for custom
terminals. The 2027 communication protocol V1.0.0 defines their messages; see
[referee link](referee-link.md).
ROB S5–S8 distinguishes hardware supercapacitors (2,000 J nominal, 2,200 J
measured maximum) from the 60 J referee buffer. Physical inspection limits are
not interchangeable with the drivetrain's assumed shared power budget.

## Decisions and missing inputs before implementation

| Issue | Evidence | Required follow-up |
|---|---|---|
| 2027 field/collision geometry | UC chapter 4; checksum-pinned RMUC source package now adapted by [the runtime builder](rmuc2027-field.md) | Rest-pose composition reviewed; live source-bound outpost rotation, base motion and fitted detector envelopes available. Final masks and base travel remain approximate; see runtime guide. UL remains separate |
| Armor detection geometry/artwork | ROB §2.1.4 promises pattern details later | Obtain module/drawing assets; do not carry old 101 × 94 mm detection area forward without validation |
| Aerial-impact detection | UC Table 5-1 thresholds published | Needs a contact force/area model; do not approximate as a projectile rule |
| Armor statistics singularities | UC §5.2 divides by σ and opposing accuracy | Simulator policy: the last defined area stays in force, or default 1× armor if none was ever defined; opportunity is consumed |
| Reinforcement clipping and updates | UC §5.2 specifies circle and area but not edge treatment, exact boundary or update cadence; Q&A #50 answers that the area updates in real time | Area recomputed after every counted launch and armor hit, per Q&A #50. Adopted user policy: boundary inside, clip without resizing; common nonnegative coordinates may lie outside smaller plates |
| Permanent heat-lock equality | UC Figure 5-1 and UL Figure 3-11 now match the text's `>` | Resolved: exclusive `>` |
| Control scoring and contested timing | UC Table 5-22 and p.96 | Adopted: temporary control scores; capture before coincident whole-second scoring; fresh progress after transitions. The native adapter resolves per-robot 2 s expiry. Physical destruction follows stable contact order |
| Heavy unlock and upgrades | UC §5.7.1, Table 5-17 | Resolve HP adjustment on Heavy upgrades and removal/reinstallation |
| Assembly splitting | ROB S62 generally forbids splitting, UC §5.7.1 and UL §3.3.6 permit it at workbench | Apply/document the specific exception without broadly permitting disassembly |
| Launcher installation phase | ROB Table 2-5 now says the round phase, not the seven-minute phase | Resolved: applies to UC and UL rounds alike |
| Fortress example conflict | UC p.104 example says 75% vulnerability; §5.6.4.9 says 100% | V1.1.0 keeps the conflict; the runtime uses the clause's 100% |
| Healing and logistics | UC §§5.3.1, 5.6.1 | Adopted in the native lifecycle: apply logistics once to outpost healing, fixed-point 10 Hz healing, continuous respawn progress. Other buff stacking remains pending |
| Time and event ordering | UC Table 2-1, countdown-based income tables | Specify tick boundary, settlement order, capture/death/purchase ties; keep 128 Hz world time |
| Radar information-wave details | UC Appendix 1 | Waveform not modelled; clarify difficulty ceiling/key failures. Packets are in the [2027 communication protocol](referee-link.md) |
| UL full-HP tiebreak | UL §4.4 includes first damage and full-HP launch comparisons | Adopted simulator policy: the specific full-HP branch takes precedence after lifesteal; official clarification remains pending |
| UL lifesteal rounding/cap | UL §4.3.1 gives 50% but not all settlement cases | Specify overkill basis, rounding, HP cap and simultaneous lethal hits |

## Implementation boundaries and migration order

The following is engineering guidance, not additional competition rules:

1. Preserve the complete 2026 implementation at `rm2026-final`, without a 2026
   execution path or season Cargo features on main. An explicit competition and
   manual revision identifies each 2027 match. Unknown selections fail clearly.
2. Identify a ruleset by season, competition mode and manual revision. Treat
   field package identity separately; a 2027 label on a 2026 field is insufficient.
3. Add independent 2027 rule data and state machines in gameplay/world according
   to existing crate boundaries. Shared physical integration remains in physics,
   with variant equipment geometry where needed; rendering stays passive.
4. Carry ruleset identity and every authoritative new state through admission,
   snapshots, restore and prediction before exposing a running 2027 match.
   This includes mutable ownership, capture progress, control totals, historical
   deficits, armor hit statistics/selection, assembly/income state, buff sources
   and Sentry/Radar timers. Reject incompatible peers rather than infer season
   from the local binary default.
5. Validate isolated mechanics with explicit clocks, then integrate host commands,
   presentation and field assets. Keep uncertain/pending requirements unavailable
   or explicitly marked assumptions; do not add unrelated enforcement.

The behavior test matrix covers each active 2027 competition's timeout order, contested capture and decay, outpost ownership
transfer without rotor restart, adaptive-armor boundary/statistics cases,
assembly prerequisites and recurring income, historical-deficit unlocks,
independent launcher lock causes, logistics degradation, weak respawn benefits,
Sentry posture budgets, Radar mark history and UL lifesteal ties. Partitioning
elapsed time into different tick batches must continue to produce identical
results. Build availability alone is not evidence of any of those rules passing.

## Temporary Hero conversion for Heavy

In an RMUC 2027 running round, **J → Convert to Hero** replaces the parked
Engineer's chassis and visual model with the source folding Hero. The player
keeps its id, team and Heavy roster slot. Launcher permission follows UC §5.7.1:
L3 completion or `300 - M/50 - 2N/3` elapsed seconds, with historical maxima
of opponent-minus-own Base HP and control. Negative thresholds unlock immediately;
the exact fractional boundary is inclusive. No conversion is allowed during an unfinished assembly/Core recovery, while moving, defeated
or offline. Conversion releases existing held cargo rather than deleting it.

This is an explicit gameplay approximation: conversion is available wherever
parked, without workbench installation. The 42 mm speed module must be online
(UC §5.7.1). It installs a
600-HP Heavy (existing damage preserved), 300 heat limit, 100/s cooling, a
100-heat 42 mm launch, and the Hero's configured weapon speed/rate within host
caps. Initial ammunition remains zero. Buy 42 mm ammunition through the existing
controls: one shell for 10 gold at a service zone, or ten for 150 gold remotely
with six-second delivery; the team cap is 100. Direct hits use the native
200-HP damage table. Table 5-8 suppression applies, so an idle, overfired,
defeated or disconnected Heavy deals no 42 mm damage.
Adaptive accuracy statistics continue to count only 17 mm launches/hits.

The swap is immediate, with collision geometry rebuilt and placement revision
incremented so prediction does not interpolate between shapes. Source arm meshes
are removed; the Unit remains a physical object. There is no reverse conversion.
Starting a new round retains the chosen Hero shape but clears installation,
ammunition and unlock history; use the same button after unlocking again.
