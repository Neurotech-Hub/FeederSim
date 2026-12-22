# FeederSim engineering optimization

The work is on `engineering-optimization`, created from `pinch-mvp`. The pinch solver and Gate A results remain on `pinch-mvp` at `a1be57a`. The hybrid solver and pinch solver source files are unchanged.

At the user's request, the comparison was shortened. Simulations are limited to 120 s, and a run that reaches that limit is recorded as `>120 s`. The multi-seed, three-cycle and fill-level expansion was not run. Crowned - Tight Fit and Crowned - Tight Heavy were not run.

## Preserved workflow

- The legacy hybrid solver control is removed from the interface. Its source remains, and it stays disabled by default.
- The 38-sphere pellet representation remains the default and detailed reference. The 8-sphere representation is labelled as the fast option, with its greater wall penetration.
- Motor drive torque, contact resistance and torque-limited stall are labelled unvalidated in the interface and exported results.
- Regression: 12/12 passed. Typecheck: the same 6 errors that were present before this work.

## Baseline

Workload: 150 pellets and 100 debris fragments, 0.5 s settling, then one dispensing cycle. Pellet representation: 38 spheres. Rapier only.

| Design | Runtime |
| --- | --- |
| Failure Mode, headless | >120 s |
| Crowned - Loose Fit, headless | >120 s |
| Crowned - Loose Fit, 8-sphere fast option, browser | 45.7 s (5.9 s settling and 39.8 s dispensing) |

The browser measurement includes rendering. In the headless baseline, `world.step` accounted for 87–97% of Failure Mode step time and 70–92% of Crowned - Loose Fit step time. Contact-load collection accounted for up to 22% of rotation time on Crowned - Loose Fit. Viewer snapshot generation took 2.6 s on Failure Mode and 1.0 s on Crowned - Loose Fit.

## Performance candidates

| Candidate | Result | Decision |
| --- | --- | --- |
| 8-sphere pellets | Crowned - Loose Fit headless: 53.4 s and 55.7 s on seeds 1 and 2. Failure Mode: >120 s. On Crowned - Loose Fit seed 2, 135 pellet audit samples had a sphere centre inside solid geometry, and maximum pellet penetration was 2.1 mm. The 38-sphere reference had none. | Kept as the fast option. The default stays at 38 spheres. |
| Contact-load sampling at 200 Hz instead of 1 kHz | Delivery and penetration audit matched the 1 kHz runs. Runtime stayed above 120 s, and the timing difference varied with machine load. | Default unchanged. |
| Particle sleeping | Short test: debris crossings changed from 62 to 65 on Crowned - Loose Fit. | Not adopted. |
| Timestep 250 µs on Failure Mode | Short test: debris samples with a sphere centre inside solid geometry rose from 1659 to 4310. | Not adopted. |
| Disabling particle contact-force events | Short test: runtime 72.1 s against 73.1 s. | Not adopted. |
| Simplified collision meshes in `3d/collision` | Surface deviation from the Crowned - Loose Fit meshes reached 116 µm on the drum and 200 µm on the hopper. | Not adopted. |

## Singulation and debris metrics

Each cycle is reported as a successful dispense, a miss or a double dispense. The results also include pocket occupancy before release, dispensing efficiency and actual motor travel per successful reward.

Each debris fragment receives one outcome, reported by count and mass and by size:

- removed through a debris outlet
- contaminating the reward outlet
- retained in the hopper
- remaining near the drum–hopper interface
- numerically invalid

Interface retention means the fragment surface is within 1 mm of both the drum and the hopper, where the two surfaces face each other. A fragment is numerically invalid if a collision-sphere centre entered the drum or hopper, or if the fragment left outside every outlet opening. Invalid fragments are excluded from debris recovery. Debris clearance now counts debris that exited through the bottom of the hopper, wherever it crossed that bottom surface, including the reward outlet and places outside designated outlet openings. Successful rewards still count only pellets that left through the reward outlet.

The debris recovery column in the screening table below was calculated with the earlier definition, which counted only fragments that left through designated debris outlets. Those saved runs were not repeated.

Debris remains an irregular compound of four overlapping spheres. It does not represent angular fragments or wedging, and fragments can enter walls under load.

## Screening comparison

One seed, one cycle, 150 pellets, 100 debris fragments, 38-sphere pellets.

| Design | Single-pellet success | Debris recovery | Reward contamination | Interface retention | Invalid debris | Runtime |
| --- | --- | --- | --- | --- | --- | --- |
| Failure Mode | 1/1 | 0/100 (0.000 mg) | 3 (0.030 mg) | 10/100 (1.127 mg) | 16 (1.445 mg) | >120 s |
| Crowned - Loose Fit | 1/1 | 24/100 (3.165 mg) | 10 (0.217 mg) | 12/100 (2.218 mg) | 16 (2.471 mg) | >120 s |
| Crowned - Loose Heavy | 1/1 | 29/100 (4.844 mg) | 3 (0.123 mg) | 13/100 (1.113 mg) | 10 (0.965 mg) | >120 s |
| Crowned - Tight Fit | not run | not run | not run | not run | not run | not run |
| Crowned - Tight Heavy | not run | not run | not run | not run | not run | not run |

Pocket occupancy before release was 2 for Failure Mode and 1 for each completed crowned design. All three completed designs delivered one pellet.

Among the completed designs, Crowned - Loose Heavy had the highest debris recovery. Interface retention was similar: 10, 12 and 13 fragments. Invalid debris was 10–16 fragments, so debris outcomes remain a comparison between designs rather than a validated recovery measurement.

Run the comparison with:

```bash
npm run compare:designs -- --mode screening --out results/engineering/screening
```

Each run stops after 120 s by default. `--limit-s` changes that limit.
