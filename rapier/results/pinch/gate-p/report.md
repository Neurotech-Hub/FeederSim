# Gate P: performance on the real workload

All runs are Rapier-only (`--hybrid 0`), Failure Mode unless noted, 0.5 s settle and 2.5 s dispense (3 s simulated, 8 kHz).
Headless figures come from `src/cli/architecture-benchmark.ts`. The `solo-*` runs ran one at a time; the other runs shared the machine with up to 7 jobs.
`summarize.py` prints the table for any set of JSON files.

## Result

The default configuration does not meet the target. The full 150-pellet, 100-fragment run takes 633 s headless.

Only the existing 8-sphere pellet option (`pelletCollider: "spheres-8"`) meets the target: 102.8 s headless and 116.3 s in the browser.
Its pellet containment is worse than the default, so by the plan's rule it is an option, not the default.

After review, heavy runs in Gates C and D use the 8-sphere option, and the default stays at 38 spheres.
The option is now selectable in the UI as "Pellet collider" in Advanced > Solver.

## Solo headless timings, 150 pellets and 100 fragments, seed 1

| Configuration | Colliders | Settle, s | Rotate, s | Total, s | Rotation ms/step p50 / p95 / p99 |
|---|---|---|---|---|---|
| Default, 38 spheres per pellet | 6102 | 91.6 | 540.9 | 633.0 | 23.6 / 46.1 / 48.3 |
| 8-sphere pellets | 1602 | 14.1 | 88.4 | 102.8 | 3.78 / 8.27 / 9.38 |
| Compound pellets, 38 spheres (new, experimental) | 552 | 17.1 | 108.1 | 125.6 | 3.94 / 15.8 / 16.7 |
| Compound pellets, 8 spheres (new, experimental) | 552 | 10.9 | 68.3 | 79.5 | 2.91 / 7.14 / 7.87 |

Light (15 pellets, 100 fragments): 53.0 s default, 38.8 s compound pellets. Empty: 0.6 s.
Crowned - Loose Fit, 150/100, shared machine: 261 s default, 54 s compound pellets. Both deliver one reward pellet in the cycle.

## Where the time goes

- `world.step` is 85 to 97 % of every heavy configuration. Rotation steps cost more than settling steps because the drum keeps the pile moving.
- `collectContactLoads` is the second cost: 10 % (default) to 28 % (compound pellets) of rotation.
  Each sampled step handles 460 to 1180 contact-force events and reads the manifolds of each pair.
  For a pellet against the hopper trimesh, Rapier keeps about 135 manifolds per pair, almost all empty.
  The JS binding wraps every manifold in a new object registered with a FinalizationRegistry, about 280 ns each.
  An early exit and pose caching gave identical outputs but saved only 3 %, so they were not kept.
  Reducing this further needs fewer samples or fewer tracked manifolds, both of which change outputs.
- The `sampleTorque` penetration scan is 2 to 3 %; crossings, stall checks and replay are each under 1 %.
- Drum CCD made no measurable difference.

## Fidelity of the faster options (two seeds each)

Containment comes from the independent STL audit every 10 ms. Packing is centre height above the drum pivot after settling.

| Configuration | Pellet audit max, µm | Pellet samples over 50 µm | Pellet centres inside a wall | Pellet height p50, mm | Lowest fragment after settle, mm | Reward pellets |
|---|---|---|---|---|---|---|
| Default, 38 spheres | 175, 180 | 10183, 12195 | 0, 0 | 7.83, 7.93 | −1.1, 1.9 | 1, 1 |
| 8-sphere pellets | 323, 273 | 15852, 15319 | 0, 0 | 7.64, 7.59 | 2.1, 2.1 | 1, 1 |
| Compound, 38 spheres | 620, 183 | 14443, 13381 | 35, 0 | 7.79, 7.86 | −241.6, −110.1 | 1, 1 |
| Compound, 8 spheres | 233 (seed 1) | 16644 | 0 | 7.55, 7.55 | −36.3, 2.1 | 1 |

- 8-sphere pellets pack and deliver like the default, but penetrate about 1.6 times deeper. It stays an option.
- With compound pellets, fragments fell out through the hopper wall during settling in 3 of 4 runs; per-sphere pellets had none in 4 runs.
  An escaped fragment that falls past the outlet plane is counted as a crossing.
  This is a containment regression, so compound colliders stay experimental and off by default.
- The 620 µm seed-1 compound event is a pellet pinched against the hopper at about 77° of drum rotation. It reproduces exactly on a rerun.
- Fragment containment is poor in every configuration, including the default: about 2000 audit samples per run have a fragment centre inside a wall, with up to 2.8 mm penetration.

## Mass and inertia (`mass-check.mts`)

Mass and centre of mass agree to 1e-6 between per-sphere and compound colliders.
The compound's principal moments match the analytic r³-weighted tensor of the spheres to within 7e-5.
The existing per-sphere colliders keep the correct trace but miss the principal moments by 5.1 % for 38-sphere pellets and 7.4 % for 8-sphere pellets.
The default is unchanged; this is recorded as a finding.

## Browser worker

Measured with the dev server's in-app timer, Failure Mode, seed 1.

| Workload | Worker yield | Settle, s | Dispense, s | Total, s | Headless, s |
|---|---|---|---|---|---|
| 15 pellets, 100 fragments, default | `setTimeout(0)` | 9.8 | 63.2 | 73.0 | 53.0 |
| 15 pellets, 100 fragments, default | channel message | 8.1 | 51.8 | 59.9 | 53.0 |
| 150 pellets, 100 fragments, 8-sphere | `setTimeout(0)` | 18.5 | 114.1 | 132.6 | 102.8 |
| 150 pellets, 100 fragments, 8-sphere | channel message | 15.7 | 100.6 | 116.3 | 102.8 |

- At maximum speed, the worker steps for 24 ms and then yields so pause and stop messages get through.
  Nested `setTimeout(0)` is clamped to 4 ms, so about 14 % of browser time was idle.
  The worker now yields with a `MessageChannel` message at maximum speed. Real-time mode keeps `setTimeout`.
  Pause still responds within 26 ms, and the browser results are identical before and after the change.
- The browser outcomes match headless: 0 of 1 rewards and 8 % fragments cleared on the light run, and 1 of 1 and 8 % on the heavy run.
- "Peak contact resistance" differs by definition. The UI tile is the largest absolute value over all samples, including settling and assisting torque.
  The headless summary is the largest resistance after rotation starts. That explains 30.0 against 9.0 µN·m (light) and 120.8 against 78.1 µN·m (heavy).
- The UI has no way to turn viewer snapshots off. Headless, a snapshot every 50 ms costs nothing measurable (53.1 s against 53.0 s).
- Screenshots: `browser-fm-15-default.png`, `browser-fm-150-spheres8.png`, `browser-fm-150-spheres8-channel-yield.png`.

## Not changed

Mass, friction, timestep and iterations are unchanged. The default stays at 38 spheres per pellet with one collider per sphere.
`defaultParams.pelletCollider` is now the explicit `"spheres-38"`, which the simulation already treated the same as unset; the UI selector needs a string default.
Regression suite: 12 of 12 pass. Typecheck: only the 6 errors already present in `jamming/hybrid.ts` and `loaded-hybrid-integration.ts`.
