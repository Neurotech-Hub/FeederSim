# Gate A: analytic load transmission

## Result

**Sphere stage: passed.**
- The pinch solver reproduces the analytic frictionless wedge to within 0.00005% at 1 mN, 100 mN and 1.180 N, with and without gravity.
- At 1.180 N the ceiling reaction is 10.1501 N against 10.1501 N analytic. The load is amplified 8.605 times, which equals 1/sin 6.673°, so the reactions do not echo the actuator force.
- All controls pass.

**Fragment stage: passed with the LCP contact solver (third review, one rerun).**
- **Solver.** Every pinch solve in Gate A now uses `src/core/pinch/lcp.ts`, a frictional contact LCP solved by pivoting, instead of the penalty Newton in `solve.ts`. `solve.ts` is unchanged and still byte-identical to `8e4f99c`.
- **Ownership.** A cluster stays with the solver while it has a load path or touches the actuator, now or 8 steps ahead. Only clusters with neither are released to Rapier.
- **Capture.** A released fragment is captured before the actuator reaches it. Its Rapier pose is corrected along contact normals by at most min(25 µm, 0.20 × local clearance). The correction is then checked independently for penetration and against the energy ledger, and recorded.
- **All 15 fragment runs and all 12 stiffness variants pass.** The sphere stage, every control and the inertia check also pass with the new solver.
- **Outcomes.**
  - Resolved, solver-owned throughout: 24. These are the 6 blocked runs, the 6 escapable runs and the 12 variants.
  - Resolved after a release and a predictive capture: 3, the blocked-approach runs.
  - Released throughout: 0.
  - Unresolved: 0.
- **Every fragment-run solve was verified before it was applied.** None failed. At the default stiffness none left more than 0.02 µm of penetration (0.16 µm in the stiffness variants), and none was out of balance (worst 7e-14 of the largest contact force).
- **The sliding stall is fixed, not avoided.** The single yawed box was 209 of 323 steps unconverged with the penalty solver at rim speed. Every one of its 323 steps is now resolved, and so is every step of the sliding 2- and 3-fragment chains.
- **Correction to the previous report (`7234e78`).** That report said the escapable runs passed in Rapier with 40–70 µm of fragment overlap. The overlap was measured at vertices only. Measured at the edge samples as well, the pushed chains in Rapier overlapped by 102–137 µm. Those passes should not have been accepted. Under the new rule those chains are solver-owned, so Rapier no longer carries them.

**Convex-hull containment: failed. The Rapier angular-bulk branch is stopped.**
- At real fragment sizes, Rapier 0.21 convex hulls get no contact pair with a trimesh slab and fall straight through it, even under gravity alone.
- The sphere compound built from the same fragment holds.
- Debris therefore stays as sphere compounds in Rapier.

Everything below was produced by:

```
npx tsx src/cli/pinch-gate-a.ts            # gate-a.json, gate-a.log
npx tsx src/cli/pinch-hull-containment.ts  # hull-containment.json, hull-containment.log
```

The first run, before the correction, is kept as `first-run-before-correction.{json,log}`. The two attempts made after the review are kept as `frozen-geometry.{patch,json}` and `exact-features-active-set.{patch,json}`. Each patch applies to commit `8e4f99c` and is the code that produced its run. Attempt 1's patch was re-run and reproduces its log line for line. Logs are written beside the JSON but are not tracked.

## Fixture

The pinch solver sees analytic one-sided rectangles. The channel is the hybrid stage-3 channel: a 0.6 mm entrance closing to a 0.132 mm gap over 4 mm, a 6.673° wedge. The sphere tests and controls use no Rapier world. The fragment runs add a Rapier copy for released fragments, described under "Load-path ownership".

- **Actuator.** A plate on a translation driver with a mass of 0.01 kg and a constant drive force, so it is force-limited. The solver corrects it implicitly through the same driver path the drum uses.
- **Sphere.** 0.300 mm diameter and 1.1755e-8 kg, the same as stage 3.
- **Settings.** Timestep 125 µs, normal and tangential stiffness 1e8 N/m, margin 20 µm.
- **Measurements.**
  - Reactions are summed per surface from the reported contacts.
  - Force and moment balance are recomputed per body from those contacts, gravity and the inertia change. They are independent of the solver's own residual. A step counts as balanced when its imbalance is within 1e-4 of the largest contact force plus the solver's floating-point floor (16 ε × stiffness × coordinate magnitude, about 1e-9 N here).
  - Penetration is checked both from the solver's contacts and, for the sphere, from the analytic incline distance.

## Sphere tests

All sphere tests settle in 37 steps or fewer.

| Load | Ceiling, solver / analytic | Floor error | Penetration | Force balance | Moment balance |
|---|---|---|---|---|---|
| 1 mN | 8.6053 mN / 8.6053 mN | 4.7e-7 | 0.0001 µm | 9e-10 | 4e-17 |
| 100 mN | 0.86053 N / 0.86053 N | 4.7e-7 | 0.011 µm | 4e-11 | 3e-17 |
| 1.180 N | 10.1501 N / 10.1501 N | 4.7e-7 | 0.127 µm | 2e-12 | 2e-17 |

- **Gravity.** Rows are shown with gravity on. Gravity off gives the same values to the digits shown.
- **Constraint rank.** 3 with 3 active contact rows, so the system is statically determinate.
- **Direct compression.** The floor carries the load plus the weight with an error below 1e-6 at all three loads.
- **Stiffness sensitivity at 1.180 N.** With normal stiffness 1e7, 1e8 and 1e9 N/m, the ceiling reaction changes by less than 1e-6. Penetration is 1.63, 0.127 and 0.011 µm.

## Controls

All controls pass.

- **Larger gap passes.** With minimum gaps of 0.31 mm and 0.35 mm, the sphere clears the throat. Every step converges and the ceiling carries zero force.
- **Lateral escape.** Under a 0.2 mm-wide ceiling strip, the sphere is pushed sideways off the strip edge to z = 0.31 mm and then passes the throat.
- **Unload and reverse.**
  - With the clamp released, the ceiling force drops from 10.15 N to exactly 0.
  - After the actuator reverses, it separates from the sphere, and the floor carries only the weight, 1.1532e-7 N.
- **Immovable blocker.** A locked sphere reacts 1.17952 N against an applied 1.17952 N, and it is not moved.
- **Empty runs.**
  - The actuator alone travels 3.140625 mm against 3.140625 mm analytic.
  - A free-falling sphere matches semi-implicit Euler to 1e-12 m, and neither run produces any contacts.

## Fragment tests

The fragments are box-shaped convex polyhedra with half-extents of 0.09–0.15 mm and the debris density. Contacts are generated at the vertices plus 3 samples per edge. Friction is 0.5 between fragment and surface and 0.6 between fragments; these are the existing debris coefficients.

The chains are lined up along the channel with the tallest fragment in front, and the actuator pushes the last one. The single fragment is yawed 10° to force corner contact. The polyhedron inertia matches the analytic box to 4e-16.

### LCP solver with driver-contact ownership (current)

| Arrangement | Channel | Load | Outcome | Solver steps | Released steps | Ceiling / load | Solver penetration | Worst balance (F / M) | Solves by active set: warm / Lemke | Largest LCP | Mean solve |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 fragment | blocked | 0.1 N | resolved | 20 | 0 | 1.13 | 0.001 µm | 3e-16 / 3e-16 | 19 / 1 | 130 | 3.1 ms |
| 1 fragment | blocked | 1.18 N | resolved | 20 | 0 | 1.13 | 0.013 µm | 3e-16 / 3e-16 | 19 / 1 | 130 | 2.3 ms |
| 2 fragments | blocked | 0.1 N | resolved | 20 | 0 | 0.96 | <0.001 µm | 8e-16 / 4e-16 | 18 / 2 | 280 | 142 ms |
| 2 fragments | blocked | 1.18 N | resolved | 20 | 0 | 0.96 | 0.006 µm | 1e-15 / 5e-16 | 18 / 2 | 280 | 127 ms |
| 3 fragments | blocked | 0.1 N | resolved | 20 | 0 | 0.97 | <0.001 µm | 1e-15 / 4e-16 | 18 / 2 | 450 | 0.83 s |
| 3 fragments | blocked | 1.18 N | resolved | 20 | 0 | 0.97 | 0.006 µm | 2e-15 / 4e-16 | 17 / 3 | 450 | 1.68 s |
| 1 fragment | escapable | 1.18 N | resolved | 45 | 0 | – | 0 | 2e-14 / 9e-16 | 44 / 1 | 80 | 0.75 ms |
| 1 fragment | escapable, rim speed | 1.18 N | resolved | 323 | 0 | – | 0 | 2e-14 / 2e-15 | 322 / 1 | 80 | 0.37 ms |
| 2 fragments | escapable | 1.18 N | resolved | 48 | 0 | – | 0 | 3e-14 / 4e-16 | 47 / 1 | 240 | 6.0 ms |
| 2 fragments | escapable, rim speed | 1.18 N | resolved | 369 | 0 | – | 0 | 5e-14 / 5e-16 | 367 / 2 | 260 | 3.9 ms |
| 3 fragments | escapable | 1.18 N | resolved | 51 | 0 | – | 0 | 7e-14 / 2e-14 | 50 / 1 | 410 | 67 ms |
| 3 fragments | escapable, rim speed | 1.18 N | resolved | 422 | 0 | – | 0 | 4e-14 / 5e-16 | 420 / 2 | 410 | 16 ms |
| 1 fragment | blocked approach, rim speed | 1.18 N | resolved and released | 200 | 25 | 2.91 | 0.018 µm | 3e-14 / 1e-15 | 196 / 4 | 120 | 0.69 ms |
| 2 fragments | blocked approach, rim speed | 1.18 N | resolved and released | 193 | 25 | 2.02 | 0.012 µm | 2e-14 / 4e-16 | 188 / 5 | 280 | 21 ms |
| 3 fragments | blocked approach, rim speed | 1.18 N | resolved and released | 193 | 25 | 2.01 | 0.012 µm | 4e-14 / 4e-16 | 187 / 6 | 440 | 174 ms |

- **Blocked.** Every arrangement settles in the minimum 20 steps, holds the actuator at the full load and makes no crossing. All of them are flagged statically indeterminate, with constraint rank 7, 13 and 19.
  - The ceiling-to-load ratios differ from the penalty solver's (1.16–1.17, 0.95 and 0.96). Both solvers resolve the indeterminate distribution through contact compliance.
  - They resolve it differently because the LCP keeps only the corners of each coplanar footprint.
- **Escapable.** Every fragment passes the throat. The actuator is touching the chain the whole way, so all of these runs are solver-owned.
  - Rapier never carries a pushed chain, and the overlap problem in the correction above cannot occur.
  - It also means these runs no longer exercise a Rapier escape.
- **Blocked approach.** The chain starts 1 mm back from its blocked position, resting on the floor, with the actuator 0.2 mm behind it at rim speed.
  - It is released at step 1 and rests in Rapier with 0.6–0.7 µm of floor penetration.
  - At step 26 the 8-step prediction sees the actuator arrive, and every fragment is captured together. In the 1-fragment trace the actuator first touched at step 37; no correction found any penetration into the actuator, the ceiling or a side wall.
  - The chain is then driven into the wedge and settles with the actuator held. It wedges deeper than the quasi-static placement, with a ceiling-to-load ratio of 2.0–2.9.

| Capture (all at step 26) | Local clearance | Limit | Rapier penetration removed | Displacement applied | Independent check after | Energy change |
|---|---|---|---|---|---|---|
| 1 fragment | 357 µm | 25 µm | 0.59 µm (floor) | 0.61 µm | 0 | +2e-17 J (tolerance 1.7e-13 J) |
| 2 fragments | 397 µm | 25 µm | 0.64 µm (floor), 0.012 µm (fragment) | 0.67 µm | 0 | +4e-17 J (tolerance 3.7e-13 J) |
| 3 fragments | 417 µm | 25 µm | 0.66 µm (floor) | 0.70 µm | 0 | +6e-17 J (tolerance 5.7e-13 J) |

**Stiffness sensitivity at 1.18 N** (change in the ceiling reaction against the default; every variant passes, and penetration stays at or below 0.16 µm):

| Arrangement | kn = 1e7 | kn = 1e9 | kt = 1e7 | kt = 1e9 |
|---|---|---|---|---|
| 1 fragment | 17.0% | 2.3% | 4.4% | 0.8% |
| 2 fragments | 13.5% | 3.5% | 0.7% | 0.4% |
| 3 fragments | 13.7% | 4.1% | 1.2% | 0.6% |

### Load-path ownership with the penalty solver (`7234e78`, history)

The Rapier penetration and fragment-overlap columns below were measured at vertices only and understate the overlap. See the correction under "Result".

| Arrangement | Channel | Load | Outcome | Solver steps (fragment-steps) | Released steps (fragment-steps) | Unresolved | Ceiling / load | Solver penetration | Rapier penetration | Fragment overlap in Rapier | Energy excess / tolerance | Classify cost |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 fragment | blocked | 0.1 N | resolved | 20 (20) | 0 | 0 | 1.16 | 0.001 µm | – | – | – | 0.5 ms/step |
| 1 fragment | blocked | 1.18 N | resolved | 20 (20) | 0 | 0 | 1.17 | 0.014 µm | – | – | – | 0.3 ms/step |
| 2 fragments | blocked | 0.1 N | resolved | 20 (40) | 0 | 0 | 0.95 | <0.001 µm | – | – | – | 0.8 ms/step |
| 2 fragments | blocked | 1.18 N | resolved | 20 (40) | 0 | 0 | 0.95 | 0.002 µm | – | – | – | 1.0 ms/step |
| 3 fragments | blocked | 0.1 N | resolved | 20 (60) | 0 | 0 | 0.96 | <0.001 µm | – | – | – | 1.4 ms/step |
| 3 fragments | blocked | 1.18 N | resolved | 20 (60) | 0 | 0 | 0.96 | 0.002 µm | – | – | – | 1.4 ms/step |
| 1 fragment | escapable | 1.18 N | released | 0 | 45 (45) | 0 | – | – | 9.1 µm | – | −1.3e-12 / 3.4e-11 J | 0.4 ms/step |
| 1 fragment | escapable, rim speed | 1.18 N | released | 0 | 330 (330) | 0 | – | – | 36.7 µm | – | −1.3e-12 / 1.6e-12 J | 0.3 ms/step |
| 2 fragments | escapable | 1.18 N | released | 0 | 48 (96) | 0 | – | – | 60.8 µm | 47.9 µm | −1.1e-12 / 9.0e-11 J | 1.4 ms/step |
| 2 fragments | escapable, rim speed | 1.18 N | released | 0 | 373 (746) | 0 | – | – | 56.2 µm | 40.3 µm | −1.1e-12 / 3.6e-12 J | 1.2 ms/step |
| 3 fragments | escapable | 1.18 N | released | 0 | 52 (156) | 0 | – | – | 57.3 µm | 69.5 µm | −8.6e-13 / 1.8e-10 J | 3.6 ms/step |
| 3 fragments | escapable, rim speed | 1.18 N | released | 0 | 431 (1293) | 0 | – | – | 59.5 µm | 60.9 µm | −8.6e-13 / 5.9e-12 J | 3.5 ms/step |

- **Case counts.** Resolved: the 6 blocked runs above plus the 12 stiffness variants, with every solve applied after it converged, balanced and stayed under 10 µm. Released: the 6 escapable runs. Unresolved: none.
- **No mixed runs.** No fragment changed owner after its first step: there were 0 captures. The imminent-contact path test never decided a case, and no load-path test was undetermined.
- **Load-path residuals.** In the released clusters the residual is 0.36–0.63 per unit driver load, so they are far from having a path. The blocked clusters have zero residual.
- **Rapier penetration.** Its deepest point is always into the actuator plate, which Rapier drives as a kinematic body. Fragment overlap is between released fragments in Rapier.
  - Both are Rapier's own contact compliance at the Failure Mode settings. The resting penetration on a cuboid is 30–38 µm.
  - Both stay below the crossing limit, which is the fragment's smallest half extent (90–150 µm).
  - Both are well above the solver's 10 µm. See open item 2.
- **Energy.** Energy excess is the most the released fragments' kinetic plus potential energy ever rose above their energy at release plus the actuator's work on them. It stays negative throughout: Rapier only dissipates. The tolerance is 1% of the energy put in.
- **Stiffness variants.** The 12 blocked variants match the reviewed run exactly; the table is under "Blocked channel" below.

### Restored solver alone, before ownership (history)

| Arrangement | Channel | Load | Unconverged steps | Ceiling / load | Penetration | Force / moment balance | Rank (rows) | Solve cost |
|---|---|---|---|---|---|---|---|---|
| 1 fragment | blocked | 0.1 N | 0 / 20 | 1.16 | 0.001 µm | 9e-9 / 6e-9 | 7, indeterminate | 0.8 ms/step |
| 1 fragment | blocked | 1.18 N | 0 / 20 | 1.17 | 0.014 µm | 9e-9 / 8e-8 | 7, indeterminate | 0.6 ms/step |
| 2 fragments | blocked | 0.1 N | 0 / 20 | 0.95 | <0.001 µm | 7e-8 / 3e-8 | 13, indeterminate | 1.6 ms/step |
| 2 fragments | blocked | 1.18 N | 0 / 20 | 0.95 | 0.002 µm | 2e-7 / 2e-7 | 13, indeterminate | 1.2 ms/step |
| 3 fragments | blocked | 0.1 N | 0 / 20 | 0.96 | <0.001 µm | 7e-8 / 1e-8 | 19, indeterminate | 1.6 ms/step |
| 3 fragments | blocked | 1.18 N | 0 / 20 | 0.96 | 0.002 µm | 4e-9 / 1e-8 | 19, indeterminate | 1.8 ms/step |
| 1 fragment | escapable | 1.18 N | **6 / 45** | – | 0 | **8 / 6** | – | 4.0 ms/step |
| 2 fragments | escapable | 1.18 N | **33 / 48** | – | 0.32 µm | **77 / 64** | – | 14 ms/step |
| 3 fragments | escapable | 1.18 N | **24 / 31** | – | **729 µm** | **40 / 41** | – | 30 ms/step |
| 1 fragment | escapable, rim speed | 1.18 N | **209 / 323** | – | 0 | **6 / 4** | – | 7.3 ms/step |
| 2 fragments | escapable, rim speed | 1.18 N | 0 / 369 | – | 0 | **7e-2 / 4e-2** (1 step) | – | 4.0 ms/step |
| 3 fragments | escapable, rim speed | 1.18 N | **239 / 423** | – | 0.92 µm | **380 / 130** | – | 23 ms/step |

Balance is the worst step of the run, relative to the largest contact force. With the floating-point floor applied, the number of steps out of force balance equals the unconverged count in the three free-acceleration runs. In the rim-speed runs it is slightly higher: 216 against 209 for 1 fragment, 1 against 0 for 2 fragments, and 244 against 239 for 3 fragments.

**Blocked channel (0.132 mm gap).** Every arrangement jams with the actuator holding the full load, makes no crossing, and penetrates by at most 0.014 µm.
- **Why the reactions are not amplified like the sphere's.** Friction of 0.5 is far above tan 6.673° = 0.117, so the wedge self-locks.
- **Indeterminacy.** Many coplanar point contacts make the frictional distribution statically indeterminate. The solver flags this, so the reactions depend on contact compliance.
- **Stiffness sensitivity at 1.18 N** (change in the ceiling reaction against the default):

  | Arrangement | kn = 1e7 | kn = 1e9 | kt = 1e7 or 1e9 |
  |---|---|---|---|
  | 1 fragment | 22.6% | 7.7% | 0.5% at most |
  | 2 fragments | 8.3% | 1.8% | 0.7% at most |
  | 3 fragments | 8.6% | 2.5% | 1.3% at most |

  Penetration stays at or below 0.17 µm in every case.

**Escapable channel (0.40 mm gap).** All fragments pass the throat, but the solve is not trustworthy while they slide.
- **Diagnostic variant.** The free actuator accelerates to up to 220 µm per step, so I also ran a variant with the speed capped at the drum rim speed: 46 mm/s at 15 rpm on the 29 mm lever implied by the 1.18 N load, which is 5.7 µm per step.
  - It still fails for 1 fragment (209 of 323 steps unconverged) and 3 fragments (239 of 423).
  - It converges for 2 fragments, but the balance residuals reach 7e-2.
  - **Conclusion:** speed is not the main cause.
- **Diagnosis.** A Newton trace of a failing step of a single box sliding on the floor shows:
  - The residual falls from 594 N to about 9e-8 N in 5 iterations, which is roughly the friction-force level.
  - It then stalls for the remaining 35 iterations.
  - Meanwhile the active contacts flicker between 19 and 20 of the 38 generated, all of them sliding.
- **Cause.** The contact set is regenerated every iteration, but the backtracking line search judges each step on a linearised model of the previous set. With many coplanar sliding points at near-zero normal load, the true residual is non-smooth and the search accepts steps that do not reduce it.
- **Effect.** In the 3-fragment free-acceleration run, unconverged steps returned forces up to 5.6e4 N.

## Correction attempts after review

The review chose to keep the contact geometry fixed during each solve. Contacts must still be able to separate, stick or slide. Each solve must be validated for force balance, the friction cone and actual penetration. An unresolved step must never be counted as a success. Both attempts below met those reporting rules, so every unresolved step carried a status and reasons.

**Attempt 1: frozen contact geometry** (`frozen-geometry.patch`).
- Each solve freezes contact points, normals and Jacobians at a linearisation configuration. Gaps and slip follow the body motion linearly, and the line search judges steps on that frozen model.
- After each solve the contacts are regenerated from the actual geometry. The step is then checked for balance, the friction cone, tension and penetration of at most 10 µm. Failed balance re-linearises up to 6 times; a step that still fails is returned as unresolved with its reasons.

**Attempt 2: exact feature kinematics** (`exact-features-active-set.patch`), on top of attempt 1.
- The frozen items are features: which body point touches which surface plane, fragment face or sphere. They follow the bodies with exact rigid-body motion rather than linearly.
- Each Newton step predicts which contacts close or open.
- The line search may briefly raise the residual, against the worst of the last 5 iterates.

| Case | Reviewed (`8e4f99c`) | Attempt 1 | Attempt 2 |
|---|---|---|---|
| Sphere stage and all controls | pass | pass | pass |
| Blocked fragments, default stiffness | pass | pass | pass |
| 1 fragment escapable, unconverged | 6 / 45 | 11 / 45 | 8 / 45 |
| 1 fragment rim speed, unconverged | 209 / 323 | 49 / 323 | 9 / 323 |
| 2 fragments escapable, unconverged | 33 / 48 | 0 / 48 | 0 / 48 |
| 2 fragments rim speed, unconverged | 0 / 369 | 0 / 369 | 198 / 369 |
| 3 fragments escapable, unconverged | 24 / 31, 729 µm | 0 / 51 | 0 / 51 |
| 3 fragments rim speed, unconverged | 239 / 423 | 0 / 422 | 415 / 422 |
| Blocked stiffness variants passing | 12 / 12 | 7 / 12 | 7 / 12 |
| Worst blocked-variant penetration | 0.17 µm | 764 µm | 1061 µm |
| Gate A runtime | 16 s | 81 s | 446 s |

The blocked variants that fail:
- **Attempt 1.**
  - kt = 1e9: never settles for 1 or 2 fragments (2002 unresolved steps; 199 µm for 2 fragments). For 3 fragments, 173 unresolved steps and 250 µm.
  - kn = 1e7: 123 unresolved steps and 764 µm for 3 fragments, and 1 unresolved step for 2 fragments.
- **Attempt 2.**
  - kn = 1e7: 84, 122 and 12 unresolved steps for 1, 2 and 3 fragments, with penetration of 5.5, 1061 and 640 µm.
  - kt = 1e9: 32 unresolved steps for 1 fragment, and 5997 for 3 fragments.

The blocked fragments are the pinch case the solver exists for. Neither attempt is more reliable than the reviewed implementation, so both are reverted.

## Remaining failures of the restored solver alone (history)

These were the failures of the restored implementation when it was given every fragment, before ownership. They led to the second review.

1. **Single yawed box, both escapable runs (6 / 45 and 209 / 323 unconverged).**
   - Traced in detail during attempt 2. The box weighs 1.4e-8 kg and is pushed at one corner. It spins about 3e-4 rad per 125 µs step while the corner slides along the actuator.
   - Its inertia contributes about 1 N/m of stiffness per step, against 1e8 N/m for contact. Its weight-level contact forces correspond to about 1e-15 m of overlap.
   - The pivoting moves the corner off its linear prediction by \(r\theta^2/2 \approx 10^{-13}\) m within one step. So every Newton iterate lands either well inside the plate or just off it, and the solve flips between those two states.
   - This is free rigid-body dynamics, not a pinch: nothing in the channel carries load.
2. **Sliding 2- and 3-fragment chains under free acceleration (33 / 48 and 24 / 31 unconverged).**
   - The actuator accelerates freely to 83 µm per step, and the light fragments are thrown ahead of it at up to 218 µm per step.
   - In the 3-fragment run, unconverged steps were applied anyway. One fragment ends 168 mm out to the side with contact forces near 1e5 N and 729 µm of penetration. The run only counts as "finished" because the fragment left the channel.
   - The fixture applies every step's result, so this shows exactly what `index.ts` must refuse to do.
3. **3-fragment chain at rim speed (239 / 423 unconverged, 0.92 µm penetration).**
   - The same sliding stall at a capped speed. Fragments are still thrown ahead at up to 137 µm per step.
4. **2-fragment chain at rim speed (every step converged, 1 step out of balance).**
   - One converged step exceeds the balance tolerance, with a worst relative imbalance of 7e-2. This is the only failure that is not an unconverged step.

What the attempts showed:
- Attempt 1 resolved the multi-fragment sliding runs, but stiff stick (kt = 1e9) and soft normal contact (kn = 1e7) then failed in the blocked runs.
- Attempt 2 fixed the single yawed box at rim speed, but broke multi-fragment sliding at rim speed and was about 28 times slower.
- No single change has fixed both sliding and blocked behaviour. The sliding failures all involve fragments with no load path, moving at weight-level forces.

## LCP contact solver (third review)

The third review chose to keep every chain the actuator touches with the pinch solver. It also chose to replace the penalty Newton with one active-set/LCP solve, with Rapier unchanged. The implementation is `solvePinchLcp` in `src/core/pinch/lcp.ts`. It takes the same inputs and returns the same result as `solvePinch`, plus a `frame` and an `lcp` record.

**Model.**
- **Unknowns.** Each fragment has 6 degrees of freedom; the actuator has 1, with its mass.
- **Step.** Semi-implicit at the velocity level. Contact points, normals and gaps are taken at the start of the step, and the impulses make the end-of-step gap rates complementary.
- **Contacts.** Open contacts within the 20 µm margin are included, so a contact can close, stay open or separate within the step.
- **Normal contact.** Compliant with the same kn as before: at rest the penetration is f_n / kn.
- **Friction.** Coulomb over an 8-sided pyramid inscribed in the cone. Elastic stick uses kt, carried between steps, so a contact can stick, slip or separate.
- **Formulation.** The Stewart–Trinkle LCP with these two compliances. The compliances keep the stiffness variants meaningful.
- **Footprints.** Coplanar contact points of one body against one plane or body are reduced to the corners of their footprint. Against a plane the gap is linear, so the deepest point is always a corner. Penetration after the step is measured on every point, from regenerated geometry.
- **Balance check.** Forces act at the start-of-step pose, so the fixture's balance check uses that pose for these solves. Otherwise the check is unchanged and independent of the solver.

**Solving it.** The active set comes from the previous step if it still holds, and otherwise from Lemke's method. Either way, the answer is an exact solve of the true problem on that set, verified before use.
1. **Warm start.** Principal pivoting from the previous step's active set, at most 40 flips. This decided 85–99% of the solves in each run.
2. **Lemke.** Complementary pivoting on the scaled problem with a lexicographic ratio test. The tableau is rebuilt from the basis after small pivots.
   - The right-hand side carries a perturbation of 1e-10, relative to its largest entry. Contacts that rest without tangential load are otherwise degenerate and end Lemke on a ray.
   - If Lemke fails, it runs again with 1e-8 and then 1e-6 added to the unit diagonal. That only guides it to an active set.
3. **Exact re-solve.** The unperturbed, unregularized problem is solved on the active set by dense elimination with partial pivoting. Up to 200 principal pivots fix any remaining sign errors.
4. **Verification** against the original problem in physical units:
   - every impulse is non-negative and every gap rate non-negative, within 1e-7 of the largest normal impulse and the largest gap rate, which is well under a picometre per step;
   - complementarity holds within the same tolerances.
   - A solve that fails is returned as not converged, and the fixture stops the run as unresolved.

**Why the solve needs steps 2 and 3.** Relative to the inverse fragment mass, the contact compliance is about 2.5e-9, and the coplanar contacts are redundant.
- Lemke's own result is therefore only accurate to about rounding ÷ compliance, roughly 1e-6 relative. Random rank-deficient test problems confirm that scaling.
- On a failing step the re-solve on Lemke's active set gave 2e-11. This is how the solver stays exact across the 1e6 mass ratio between the actuator and the fragments.

**Ownership rule.** A cluster is solver-owned if any of these hold, now or in the configuration 8 steps ahead:
- it has a load path;
- it touches the actuator, meaning a driven contact within the 20 µm margin.

Released fragments are the ones with neither. In the prediction, a cluster moves with the actuator only if it touches the actuator now, and other fragments move at their own velocity.

**Capture correction.**
- **Limit.** min(25 µm, 0.20 g), where g is the smallest floor-to-ceiling gap of the channel over the fragment's extent along x. The 20% is an engineering heuristic, not a validated property. Every Gate A capture had a 25 µm limit.
- **Displacement.** The smallest mass-weighted displacement along contact normals, with every neighbouring contact kept from penetrating.
- **Checks after correction.** An independent check measures every contact point against every face and fragment; it must be under 10 µm. The energy ledger must not show a gain.
- **Records.** Every correction is recorded in `run.captureCorrections`.

**Development before the single rerun.** Individual cases were run from a temporary copy of the fixture and a standalone LCP probe, both deleted since. That turned up these issues, all fixed before the rerun:
- **Verification scaled with |q|.** At equilibrium q is near zero, so rounding of 1e-18 counted as failure. It now uses physical units.
- **Lemke rays on degenerate resting contacts.** Fixed by the perturbation, the tableau rebuild and the exact re-solve.
- **Hull of float32 edge samples.** Edge samples within float32 rounding of a footprint edge stayed in the hull. Which ones did changed from step to step and dropped their stored tangential springs, so the blocked box never settled: it jittered at 0.01–0.07 rad/s with the ceiling force varying ±15%. Points within that rounding of an edge now count as on it. The box then settles in 20 steps.
- **Prediction carried a cluster too early.** It carried a cluster with the actuator once any actuator contact was within the classifier's reach (31 µm), rather than the margin. A fragment 31 µm ahead was then predicted to move with the plate and was released, 11 µm before contact. It now carries only clusters touching the actuator.
- **3-fragment blocked step 1.** This is the largest problem, 450 variables. It needs the 1e-8 guide and 106 principal pivots, so the pivot limit for the re-solve is 200.

**Minimal reproducer.** Run `npx tsx src/cli/pinch-gate-a.ts`. In `gate-a.json`:
- `run.lcpMethods` counts how each run's solves found their active set;
- `run.captureCorrections` records every correction;
- `run.events` lists releases and captures;
- `run.unresolved` would hold any failing solve, with its `lcp` record.

## Load-path ownership (second review)

The second review asked for the following:
- Establish whether a compressive load path can exist between the driver and the support, including imminent contacts.
- Release unconstrained fragments to Rapier under an explicit status.
- Never apply unconverged results, and never release because of nonconvergence.
- Verify that released fragments escape cleanly.

This is implemented in `src/core/pinch/loadpath.ts` and in the fragment runs of `src/cli/pinch-gate-a.ts`. The solver itself is unchanged.

**The load-path test** (`findLoadPaths`).
- **Clusters.** Fragments are grouped into clusters by candidate contacts between them. Locked bodies count as supports, like fixed surfaces.
- **Candidate contacts.** These are contacts within the reach: the solver margin (20 µm) plus the actuator's travel over 2 steps at its current rate.
- **The question.** For each cluster, the test asks whether compressive contact forces exist that meet all of these:
  - each force is inside its friction cone;
  - every fragment is in force and moment equilibrium;
  - the actuator is resisted with unit force;
  - Σ force × gap ≤ the actuator's advance over the horizon.
- **Why that answers it.** By Farkas' lemma, the alternative is a contact-compatible motion that lets the actuator advance that far without closing a loaded chain. So a cluster without such forces cannot carry pinch load.
- **Solved as non-negative least squares.** The friction cone is an 8-sided circumscribed pyramid, which errs towards finding a path.
- **Two tests.** In this dual form friction is associative, so a contact dilates: sliding on a closed floor contact would "close" an open ceiling far above it. The test therefore runs twice:
  - with friction, over contacts within the margin;
  - without friction, over all candidates, where the gap budget is exact.
- **Two exclusions from the frictionless test.**
  - A penetrating contact counts as closed (gap 0). A negative gap would otherwise pay for every other contact.
  - An open surface contact is admitted only where its gap is planar over the reach. An edge-rounded normal far from the edge would otherwise read as a wall.
- **Undetermined tests.** If either least-squares solve stops before its optimum, the cluster stays with the solver. A numerical failure never releases a fragment.
- **Gravity and inertia are excluded.** The test is about load transmission, not weight.

**The handoff** (`ownershipRun` in the fixture).
- **Rapier world.** Released fragments run in a Rapier world with the Failure Mode integration settings and the production debris and housing materials.
  - Fixed slabs sit behind each channel face, and the actuator is a kinematic plate.
  - The fragments are cuboids with the same mass and inertia as their polyhedra.
- **Each step:**
  - Classify on the current poses.
  - Hand over any fragment whose class changed, with its pose and velocity.
  - Solve the loaded clusters with the pinch solver.
  - Step Rapier with solver-owned fragments as kinematic copies, and the plate at the solved actuator coordinate.
- **Actuator.** It keeps its float64 dynamics. Rapier's contact impulse from released fragments is applied to it one step later.
- **Rapier checks after every step:**
  - Crossing: a centroid behind a channel face, or a vertex deeper than the fragment's smallest half extent into a face, the actuator or another fragment.
  - Energy: kinetic plus potential energy against the energy at release plus the actuator's work, which is the normal impulse times the plate velocity.
  - Overlap between a released and a solver-owned fragment.

**Development before the single rerun.** The classifier was exercised on individual fragment cases from a temporary copy of the fixture, which was then deleted. That turned up the two exclusions above:
- **Penetrated contacts as budget.** Rapier left 55 µm of penetration, which let the uncapped 2- and 3-fragment chains be re-captured.
- **Edge normals.** A fragment that Rapier had tipped 11° was captured through the edge-rounded normal of the throat's start edge, 136 µm away. Moving forward, that corner would actually pass under the edge with 66 µm to spare.

Each capture led to an unresolved solve, which stopped the run as designed; nothing was applied. Gate A was then run once, in full, to produce `gate-a.json`.

**Minimal reproducer.** Run `npx tsx src/cli/pinch-gate-a.ts`. The per-run `run.events` in `gate-a.json` lists every release and capture, with the cluster's residual and which test decided it. `run.unresolved` holds the failing solve's details whenever a run stops.

## Convex-hull containment (Rapier)

- **Setup.** Each irregular debris fragment is built two ways from the same seed, exactly as `DispenserSimulation` builds it: as a Rapier convex hull, and as the default compound of separate balls.
- **Runs.** Each version is dropped onto a fixed 2 mm trimesh slab with the housing material and the Failure Mode integration settings, then pressed with up to 1 mN. That covers 3 sizes (0.3, 0.8 and 1.5 mm), 3 seeds and 5 loads.
- **Result.** Every convex hull falls through the slab, including under gravity alone. Every sphere compound holds under gravity alone, with 23–30 µm of penetration. Under added load the compounds give way at different points:
  - 0.3 mm: escapes from 1 µN.
  - 0.8 mm: escapes from 10 µN, although one of the three seeds still holds at 10 µN with 207 µm of penetration.
  - 1.5 mm: holds up to 100 µN with up to 346 µm of penetration, and escapes at 1 mN.
- **Ball loads matter too.** Ball colliders also fail under pinch-level loads. This matches the earlier contact-frequency check and is the reason the pinch solver exists.

Minimal reproducer: a 0.8 mm hull dropped onto a slab, in `hull-containment.json` under `scaleProbe`.

| Target | Real size, Failure Mode settings | Real size, Rapier defaults | 100× size |
|---|---|---|---|
| trimesh | falls through, no contact pair | falls through | holds |
| cuboid | falls through | holds | holds |

The failure depends on scale: sub-millimetre hulls get no contact at all. It is not specific to trimeshes.

## Changes made during this gate

Items 1–4 are solver changes in `src/core/pinch/solve.ts`; item 5 adds new modules. The pinch modules are new and isolated, and nothing in the existing simulation calls them.

1. **Before the first run.** Frictionless contacts no longer take the stick branch when the tangential motion is exactly zero. That branch added a tangential stiffness and counted frictionless contacts as sticking rows in the indeterminacy check.
2. **The one focused correction for the sphere stage.** In the first run, the moving controls failed to converge (`first-run-before-correction.log`). Newton stalled at about 1e-10 N, which is the stiffness times the round-off of positions a few millimetres from the origin, while the tolerance was about 2e-12 N. The fix accepts the residual at a round-off floor of 16 ε × stiffness × coordinate magnitude, which is 8e-10 N here. In the same correction, contacts between a locked body and a fixed surface, and between two locked bodies, are no longer generated. They cannot move anything, and they reported a spurious 0.7 mN on the blocker.
3. **The one focused correction for the fragment stage.** The slip-branch tangent stiffness was multiplied by the tangential stiffness one time too many, so it was 1e8 times too stiff (`g = limit / |trial|` became `limit / trialForce`). This fixed the blocked arrangements. It did not fix the stall in the escapable controls.
4. **After the first review.** Two attempts at the sliding stall were measured and reverted; see "Correction attempts after review". The solver is byte-identical to commit `8e4f99c`, including after the second review.
5. **Third review.** `solve.ts` is still unchanged. The new solver is a separate module, `src/core/pinch/lcp.ts`, and Gate A now calls it everywhere: sphere tests, controls and fragments. `src/core/pinch/capture.ts` holds the capture correction. In `loadpath.ts`, the prediction now carries only clusters that touch the actuator.

Fixture fixes in `src/cli/pinch-gate-a.ts` (none of them is a solver change):
- **Placement radius.** Sphere shapes are stored as float32, so the fixture places spheres with the stored radius. The float64 radius had left them 7 pm into the floor.
- **Chain order.** The chains originally had the tallest fragment at the back, which overlapped the converging ceiling by up to 45 µm at the start. The order is reversed, and there is now an initial-overlap check.
- **Balance floor.** The balance checks were purely relative, which failed steps whose absolute imbalance was below what float64 can resolve at these coordinates and stiffnesses. They now add the solver's own floating-point floor, and the log reports how many steps are out of balance. No case changed between pass and fail in the restored run. The only individual check that changed is moment balance in the 2-fragment rim-speed run, which now passes.

- **Ownership (second review).** The fragment runs go through the load-path ownership described above. The blocked checks add `ownedThroughout` and `noUnresolvedSolve`. The escapable checks add `noUnresolvedSolve`, `noCrossing`, `noArtificialEnergy` and `ownershipBoundary`. The sphere tests and controls are unchanged.

- **Third review.**
  - Ownership keeps driver-touching chains, and capture is bounded and checked as described under "LCP contact solver".
  - The released checks measure overlap at edge samples as well as vertices.
  - The blocked-approach runs start released, with the actuator 0.2 mm behind the chain. They add `releasedFirst`, `capturedAll` and `capturedBeforeContact`; the last now also excludes penetration into the actuator.

Regression is 12/12 after these changes. The typecheck shows only the 6 errors that existed before.

## Open items for review

1. **Cost is the main risk for Gates B–D.** The warm start is cheap, but a Lemke solve costs about the cube of the LCP size.
   - **Mean solve per step.** Under 1 ms for 1 fragment, 4–140 ms for 2 fragments and 16 ms–1.7 s for 3 fragments.
   - **Where the 3-fragment cost goes.** The blocked mean is set by 2–3 Lemke solves of the 450-variable problem, 17–34 s in total per run.
   - **Runtime.** Gate A took 265 s, against 16 s with the penalty solver.
   - **Budget.** The 125 µs timestep leaves little room. Gate C will need some of: smaller problems (4 pyramid directions instead of 8, or fewer sample points), a revised rather than tableau Lemke, and re-classifying only clusters whose contacts changed.
2. **Rapier escape is no longer exercised by the escapable runs.** Their pushed chains are solver-owned to the end. The only Rapier-held fragments in Gate A are the approach chains resting before capture, with 0.6–0.7 µm of penetration. Released-fragment escape will first be exercised again in Gate B, for example by debris that leaves the drum.
3. **The capture correction was small in every Gate A case** (0.6–0.7 µm, against a 25 µm limit). Rapier's resting penetration on a cuboid was 30–38 µm in the earlier probe, but 0.6 µm here at the same settings. The limit has therefore not yet been tested against a case near it. A capture that needs more than the limit is reported unresolved; it is never clamped.
4. **Indeterminate frictional fragment reactions** depend on contact compliance and on the footprint reduction.
   - Between kn = 1e7 and 1e8 the ceiling reaction changes by 13.5–17%.
   - The ceiling-to-load ratio also differs from the penalty solver's (1.13 against 1.16–1.17 for 1 fragment).
   - These should be reported with their sensitivity rather than treated as exact values.
5. **One-way coupling at the boundary.** A solver-owned fragment is a kinematic obstacle in Rapier: released fragments feel it, but the solver does not feel them, and their reaction reaches the actuator one step late. In Gate A no released fragment touched a solver-owned one (boundary overlap 0).
6. **The imminent-contact test still has not decided a case.** The approach captures came from the predicted actuator contact (step 26), and the predicted load path also held for 8 steps.
7. **Rapier angular-bulk branch: stopped.** Sub-millimetre convex hulls are not contained. Production debris stays as sphere compounds, and angular fragments exist only inside the pinch solver. (The Gate A mirror uses Rapier cuboids, not hulls, for the released boxes.)
8. **History.** The penalty solver's sliding stall, the two reverted correction attempts and the `7234e78` ownership run are kept above for reference.
