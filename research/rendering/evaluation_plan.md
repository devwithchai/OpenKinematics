# OpenKinematics — Rendering Engine Evaluation Plan

**Document Type:** Engineering Research Plan
**Status:** Active
**Precedes:** ADR-0001-rendering-engine.md
**Related:** comparison_checklist.md, notes.md, references.md

---

## 1. Purpose

This document defines the scope, methodology, and exit criteria for evaluating a
replacement rendering engine for OpenKinematics' visualization layer.

It exists to answer one question, precisely:

> **Which rendering engine — pygfx or PyVista — provides the strongest
> foundation for OpenKinematics' visualization architecture over the next
> several major versions?**

It does **not** exist to answer "how do we integrate a new renderer into
OpenKinematics." That is a separate design phase, scoped to begin only after
this evaluation concludes with a decision recorded in ADR-0001.

---

## 2. Background

OpenKinematics v0.2.0 shipped a complete Matplotlib-based visualization
system: `plot_2d.py`, `plot_3d.py`, `workspace.py`, and `animate.py`, unified
under the `Robot` facade (`Robot.plot()`, `Robot.plot_workspace()`,
`Robot.animate()`). The release met its own goals — legend support, camera
presets, equal-aspect rendering, workspace sampling, trajectory overlays, and
GIF export — and is fully tested (156 passing tests at time of writing).

During that work, a limitation became clear that no amount of additional
Matplotlib engineering can resolve.

---

## 3. Why Matplotlib Is Being Replaced

This is an architectural decision, not a bug report. Specifically:

- **The redraw model is wrong for robotics animation.** Matplotlib's 3D
  backend has no persistent scene graph. `animate.py` works by calling
  `ax.clear()` and fully re-plotting every frame (see `animation_controller`
  pattern in `visualization/animate.py`). This is adequate for short
  trajectories at low frame rates, but it is not how a real-time robotics
  visualizer should be built — there is no notion of a link's transform being
  *updated*, only of a scene being *rebuilt*.
- **No real materials or lighting.** `plot_3d.py`'s coordinate frames, links,
  and joints are all flat-shaded line/marker primitives. Matplotlib's 3D
  engine is a 2D renderer with a projected-3D illusion; it has no lighting
  model, no shading, no depth-correct transparency.
- **Ceiling, not a defect.** Every issue above is a property of the rendering
  backend itself, not of how `plot_3d.py` or `styles.py` were written. No
  refactor of the existing visualization layer closes this gap.
- **Target bar.** The intended visual and interactive quality bar is
  professional robotics tooling — RoboAnalyzer, RViz, MATLAB Robotics
  Toolbox, Isaac Sim (at educational scale) — not scientific-plotting output.

**Decision already made (v0.2.0 Design Spec, Section 5.6 precedent, extended
here):** the next visualization backend will **replace** Matplotlib entirely.
No multi-backend support is planned. This evaluation exists to select that
one replacement deliberately, rather than by default or convenience.

---

## 4. Evaluation Goals

Ranked by how directly they affect the v0.3.0 architecture decision:

1. **Scene graph fit.** Does the engine's transform/hierarchy model map
   naturally onto a DH kinematic chain (each frame's transform relative to
   its parent), or does it fight that model?
2. **Animation architecture.** Can joint motion be expressed as a transform
   *update* on existing nodes, rather than a full scene rebuild per frame?
3. **Visual quality ceiling.** Lighting, materials, shading, anti-aliasing —
   does the engine clear the bar that Matplotlib structurally cannot?
4. **Developer experience.** How much scaffolding (camera, controls,
   lighting, materials) is provided versus hand-built? How readable is the
   resulting code, given OpenKinematics' educational-clarity priority?
5. **Integration friction.** How directly does `forward_kinematics()` output
   (a 4×4 NumPy transform) map onto the engine's node/transform API?
6. **Joint-type expressiveness.** Can the engine cleanly distinguish revolute
   vs. prismatic joints geometrically (the specific gap `plot_2d.py`'s marker
   workaround was papering over for SCARA)?
7. **Camera and interaction.** Orbit/pan/zoom quality and setup cost, evaluated
   against the existing `VIEW_PRESETS` abstraction in `styles.py`.
8. **Documentation and community.** Maturity of docs, responsiveness of
   maintainers/community, likelihood of getting unblocked when stuck.
9. **Long-term maintainability and reversibility.** Cost of depending on this
   engine for years; cost of migrating away from it later if needed.
10. **CI and packaging friendliness.** Headless rendering support, dependency
    weight, platform compatibility (Windows, per current CI matrix).

---

## 5. Candidate Engines

| Engine | Nature | Why It's a Candidate | Known Trade-off |
|---|---|---|---|
| **pygfx** | GPU-based scene-graph renderer, built on `wgpu-py` | Modern rendering architecture, active development, explicit scene graph (`WorldObject` hierarchy) that may map cleanly onto a DH chain | Pre-1.0; API surface and stability not yet guaranteed |
| **PyVista** | High-level Python wrapper over VTK | Mature, batteries-included, large user base, strong documentation and mesh support | Heavier dependency (VTK); scene-graph model less explicit than pygfx's |

No other engines are in scope for this evaluation round. Community
suggestions received after the v0.2.0 announcement (e.g. VPython) were
evaluated informally and did not align with the long-term vision; that
reasoning is logged in `notes.md`, not repeated here.

---

## 6. Scope

- Build one isolated proof-of-concept per candidate engine under
  `prototypes/{pygfx_poc, pyvista_poc}/`.
- Each prototype must render all three current OpenKinematics robot types:
  Planar, SCARA, and Articulated.
- Each prototype must demonstrate: static rendering, camera interaction,
  lighting/materials, and trajectory animation.
- Each prototype must be evaluated against the same fixed criteria in
  `comparison_checklist.md`.
- Findings, decision, and rationale are recorded in `ADR-0001-rendering-engine.md`.
- pygfx is built first (higher-risk candidate, evaluated first to fail fast
  if unsuitable); PyVista follows using the same phase structure.

---

## 7. Out of Scope

- **No changes to `open_kinematics/`, `pyproject.toml`, or any production
  code.** Prototypes may import `open_kinematics` as a read-only dependency
  (from Phase 1A onward) but must not modify it.
- **No replacement of the existing Matplotlib visualization layer.** It
  remains the shipped v0.2.0 implementation until a v0.3.0 design spec
  explicitly supersedes it.
- **No final v0.3.0 visualization architecture design.** This evaluation
  produces an engine *selection*, not a module design. Architecture design is
  a distinct phase that begins after ADR-0001 is finalized.
- **No dynamics, physics, or collision detection.** Out of scope for
  OpenKinematics generally (per the original Blueprint) and irrelevant to a
  rendering-engine choice.
- **No GUI application framework decision** (e.g. Qt integration) beyond
  whatever minimal windowing backend is needed to run each POC.
- **No packaging or PyPI distribution decisions** for the eventual chosen
  engine.

---

## 8. Project Structure

```
OpenKinematics/
├── prototypes/
│   ├── pygfx_poc/
│   │   ├── main.py
│   │   ├── scene_builder.py
│   │   ├── camera.py
│   │   ├── robot_visual.py
│   │   ├── animation.py
│   │   └── assets/
│   └── pyvista_poc/
│       └── (mirrors pygfx_poc structure once Phase 0 begins for PyVista)
└── research/
    └── rendering/
        ├── evaluation_plan.md          # this document
        ├── comparison_checklist.md     # objective scoring, filled in per phase
        ├── ADR-0001-rendering-engine.md
        ├── notes.md                    # running working notes, dated entries
        └── references.md               # links, docs, community sources consulted
```

Prototype code is exploratory architecture: not intended for direct reuse,
but its structural lessons (scene organization, transform-update patterns,
camera abstraction) are expected to inform the real v0.3.0 design.

---

## 9. Development Phases

Each phase has a single objective. A phase is not considered complete until
its deliverables exist and its exit checkpoint is met — later phases are not
started early, even if it seems faster to combine them, because isolating
failure domains is the entire point of this structure.

### Phase 0 — Primitive Scene

**Objective:** Prove the rendering pipeline itself works, with zero
robotics or OpenKinematics involvement.

**Deliverables:**
- Working window + render loop (no crash on open/close)
- Perspective camera with orbit/pan/zoom controls
- Directional + ambient lighting
- Ground-plane grid
- Cube, sphere, and cylinder primitives with distinct materials, at known
  world-space coordinates

**Exit checkpoint:** A single running scene contains all of the above,
simultaneously, and is visually and interactively correct. No
`open_kinematics` import exists anywhere in this phase's code.

### Phase 1A — OpenKinematics Integration Validation

**Objective:** Prove the prototype can consume OpenKinematics' data model
correctly, with zero rendering involved.

**Deliverables:**
- Editable install of `open_kinematics` inside the shared development
  environment, confirmed importable from `prototypes/`
- Script instantiating `PlanarRobot`, `ScaraRobot`, and `ArticulatedRobot`
- Printed/inspected `forward_kinematics(joint_values, return_all=True)`
  output for each, cross-checked against known values from the existing
  test suite (e.g. `test_articulated_robot.py`, `test_scara_robot.py`)

**Exit checkpoint:** FK output for all three robot types is confirmed
correct with no rendering code written yet.

### Phase 1B — Progressive Articulated Robot Rendering

**Objective:** Build up rendering of the articulated robot in strictly
ordered, individually-verifiable increments, so any transform error can be
localized immediately.

**Deliverables, in order:**
1. Origin frame rendered (identity transform, no FK involved)
2. Base frame rendered (first FK-derived transform)
3. End-effector frame rendered (final FK-derived transform)
4. All intermediate coordinate frames rendered
5. Links rendered (connecting frame origins)
6. Joints rendered (revolute markers at each frame)
7. Complete static articulated robot, matching a known configuration from
   `test_plot_3d.py`

**Exit checkpoint:** Complete robot renders correctly at a joint
configuration whose expected geometry is already known from existing tests.

### Phase 2 — Animation

**Objective:** Evaluate the engine's animation architecture using
transform updates rather than scene rebuilds.

**Deliverables:**
- Trajectory playback reusing an existing trajectory fixture (e.g. from
  `test_animate.py`)
- Confirmed transform-update pattern: node geometry built once, only local
  transforms change per frame
- Frame-rate / smoothness observations logged in `notes.md`

**Exit checkpoint:** A trajectory plays back smoothly with no visible
per-frame rebuild cost or artifacts.

### Phase 3 — SCARA

**Objective:** Stress-test joint-type expressiveness — the specific gap
Matplotlib could not close cleanly (`plot_2d.py`'s marker-shape workaround
for `["revolute", "revolute", "prismatic", "revolute"]`).

**Deliverables:**
- SCARA robot rendered with geometrically distinct revolute joints (hinge
  representation) and prismatic joint (rail + sliding collar representation)
- At least one animated prismatic motion (matching
  `test_scara_robot.py`'s `test_fk_prismatic_motion` configuration)

**Exit checkpoint:** A viewer can distinguish joint types from geometry
alone, without relying on color or a legend.

### Phase 4 — Planar

**Objective:** Confirm the engine handles the simplest case without
unnecessary friction, since this mainly validates API ergonomics rather than
rendering capability.

**Deliverables:**
- Planar (2R) robot rendered correctly in a flat (Z=0) 3D scene
- Confirmed this required no special-casing beyond what Phases 1B–3 already
  established

**Exit checkpoint:** Planar case completed with meaningfully less new code
than Phase 3, confirming architectural reuse across robot types.

### Phase 5 — Evaluation

**Objective:** Convert hands-on experience into a defensible, documented
engineering decision.

**Deliverables:**
- `comparison_checklist.md` fully scored for both engines
- `ADR-0001-rendering-engine.md` completed: decision, rejected alternative,
  accepted risks, reversibility assessment, lessons learned
- Recommendation for the v0.3.0 visualization architecture design phase
  (not the design itself)

**Exit checkpoint:** ADR-0001 is committed with a clear, single decision. No
open questions about *which* engine remain — only *how to integrate it*
remains, and that is explicitly deferred to the next phase.

---

## 10. Assumptions

- The shared development environment (used for both `open_kinematics` and
  the prototypes) can host either candidate's dependencies without a fatal
  version conflict with existing pins (NumPy ≥1.24, Matplotlib ≥3.7).
- The chosen engine will fully replace Matplotlib in a future v0.3.0; no
  dual-backend support is planned.
- Both candidates can run headless or near-headless well enough for
  eventual CI consideration, though CI integration itself is out of scope
  for this evaluation.
- The visualization layer will remain architecturally isolated from
  `math/`, `solvers/`, and `robots/`, per the existing dependency rule —
  this evaluation does not challenge that boundary.
- Development and evaluation are done by a single contributor; the process
  is scoped accordingly (two prototypes, not an exhaustive market survey).

---

## 11. Risks

| Risk | Impact | Mitigation |
|---|---|---|
| pygfx (pre-1.0) API changes mid-evaluation | Prototype code breaks, wastes time | Pin pygfx version at evaluation start; note the pinned version in `notes.md` |
| Shared dev environment produces a dependency conflict | Debugging time lost distinguishing env issues from code issues | Snapshot `pip freeze` before installing either engine; documented in `notes.md` |
| Build-order bias (pygfx built first) | pygfx may appear more polished simply from more iteration time/familiarity | Fixed, written checklist scored identically for both; PyVista gets the same phase structure, not a shortened one |
| Windowing/GPU backend issues on the development machine (Windows) | Phase 0 stalls before any evaluation begins | Verify backend installation instructions per engine before writing scene code |
| Evaluation scope creep into premature integration work | Delays a decision; blurs prototype vs. production boundary | Out-of-scope section enforced; no `open_kinematics/` edits permitted before ADR-0001 is finalized |
| Time cost of two full POCs, as a single-contributor hobby project | Evaluation phase runs long | Phases are intentionally small and independently checkpointed, so partial progress is never wasted |

---

## 12. Success Criteria

The evaluation process (not either individual engine) is successful if:

- Both prototypes reach Phase 5 with every checklist criterion scored from
  direct, hands-on evidence — not assumption or documentation alone.
- The final decision in ADR-0001 is traceable to specific scored criteria
  and specific implementation experience, not general impression.
- A future contributor reading only `ADR-0001-rendering-engine.md` can
  understand why the losing candidate was rejected without needing to run
  either prototype themselves.

---

## 13. Exit Criteria

This evaluation phase is considered complete, and OpenKinematics may begin
v0.3.0 architecture design, when:

- [ ] `comparison_checklist.md` is fully scored for both pygfx and PyVista
- [ ] `ADR-0001-rendering-engine.md` is committed with a final decision,
      accepted risks, rejected alternative, and reversibility assessment
- [ ] Both prototype directories remain in the repository as reference
      material (not deleted), clearly marked as non-production code
- [ ] No changes have been made to `open_kinematics/` or `pyproject.toml`
      during the evaluation
- [ ] A short summary of the decision is ready to be announced alongside the
      next public update on the project

---

*— End of Evaluation Plan —*