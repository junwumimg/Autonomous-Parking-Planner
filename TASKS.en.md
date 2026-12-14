# Fourteen-day roadmap · December 2026

**English** · [简体中文](TASKS.md) · [Project home](README.md)

Dates are targets. Check off an item when its acceptance evidence is recorded in the [development log](DEVELOPMENT.en.md).

- [x] D1 Dec 14 · Audit the project, establish the Git baseline, run four entry points and compare 28 results with BFS references.
- [ ] D2 Dec 15 · The model and static checks are extracted. Add a regression for a collision between clear endpoints.
- [ ] D3 Dec 16 · Verify forward and reverse primitives, state indexing and parent chains. Replay each primitive and check pose and direction.
- [ ] D4 Dec 17 · Check an initial Euclidean-guided Hybrid A* on open space, detours, occupied goals and budget exhaustion.
- [ ] D5 Dec 18 · Implement or adapt Reeds–Shepp with license review. Test endpoints, symmetry, reverse motion and curvature limits.
- [ ] D6 Dec 19 · Integrate analytic connections and a 2D obstacle cost map. Measure expansions and time, checking every segment.
- [ ] D7 Dec 20 · Evaluate perpendicular, parallel and angled bays. Keep narrow-bay failures and export paths and gear changes.
- [ ] D8 Dec 21 · Limit speeds by curvature, acceleration and braking. Stop at shifts and the goal.
- [ ] D9 Dec 22 · Test bidirectional Pure Pursuit on arcs and shifts. Keep lookahead within the current gear segment.
- [ ] D10 Dec 23 · Test speed PID, saturation, anti-windup, stopping error and overshoot.
- [ ] D11 Dec 24 · Recheck the full executed footprint in closed loop. Record containment, heading, final speed and timeout reasons.
- [ ] D12 Dec 25 · Disable Reeds–Shepp, obstacle guidance and shift penalties individually under equal budgets. Record seeds, perturbed starts, versions, trials and failures.
- [ ] D13 Dec 26 · Compare success, median and P95 latency, expansions, length, shifts and tracking error. Generate the GIF from measured traces and update both guides and interview notes.
- [ ] D14 Dec 27 · Reproduce tests and three scenarios in a clean environment. Verify provenance, licensing, CI and release notes. Prepare v1.0.0 after acceptance and confirm before release.

Use the point-robot baseline for grid correctness. Hold geometry, collision rules, tolerances and budgets constant for parking ablations. Change one factor at a time.

- [x] Dec 14 · Construct and replay nine graded cases. Compare geometric and measured difficulty on D12.

## Extensions · Dec 14

- [x] B1/B2 on six controls and three dense lots, checking every grid step.
- [x] B3–B6 weighted Hybrid A* on two nine-map suites with independent replay. Preserve budget failures and early missed collisions.
- [x] Cross-check A* against Dijkstra on regular and irregular streets for distance, time and closure scenarios.
- [ ] Compare shorter fallback steps and Reeds–Shepp on parallel_medium_filled under a fixed budget.
- [ ] Connect city routes to parking entrances and corridor routes to local starting poses. Validate both handoffs.
- [ ] Add multiple seeds, dynamic updates and continuous swept-footprint checks.
