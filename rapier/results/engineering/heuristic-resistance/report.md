# Heuristic debris resistance MVP

This is an uncalibrated confinement-based resistance estimate. It is optional and off by default. It does not establish real binding, crushing, or a validated jam.

The work is on `engineering-optimization`. The existing uncommitted singulation and debris metrics remain. The hybrid and pinch research code and the `pinch-mvp` branch are unchanged. Nothing was committed.

## Implementation

- `src/core/heuristic-resistance.ts` scores debris fragments from the collision spheres, using the same surface-clearance queries and opposing-surface test as interface retention.
- Each fragment has one score, `C_i = w(d_d) * w(d_h)`, with `w(d) = clamp(1 - max(0, d) / X, 0, 1)`. The default confinement threshold `X` is 25 µm. The 1 mm interface-retention metric is unchanged.
- A fragment contributes only when the local drum and hopper surfaces oppose each other.
- Overlap up to 10 µm is treated as zero clearance. Penetration beyond 10 µm, or uncertain containment, marks the fragment invalid. Invalid fragments contribute no torque and are counted separately.
- Scores refresh at 1 kHz. Fragments that leave through an outlet, are removed, or are reset are excluded. Confinement is recomputed from the current geometry and is not latched.
- The torque budget is `B = sum(C_i * F_eff * r_i)`. The trial effective force is 0.1 N when the model is enabled.
- After the motor torque is applied, and before the Rapier step, the drum receives `heuristicTorque = -clamp(I * omega_free / dt, -B, B)`, where `omega_free = omega_before + motorTorque * dt / I`.
- Motor gains, torque limit, timestep, particle motion, and particle masses are unchanged. Pellets receive no heuristic resistance.
- Torque samples and exported summaries separate the applied heuristic resistance, the budget `B`, and the inferred Rapier residual. Total resistance keeps the existing sign convention and includes the heuristic once.
- Advanced settings contain the enable checkbox, confinement threshold in µm, and effective resisting force in N. The results panel shows estimated applied resistance, budget, eligible confined fragments, invalid/unresolved candidates, the inferred Rapier residual, and peak counts. With the model enabled, the stall label reads “Modeled stalls”.

## Query performance

The first enabled Crowned - Loose Fit trial took 109.7 s, compared with 23.1 s with the model off. Most of that time was surface containment and the 10 mm nearest-surface search.

The query path now:

- reuses a fragment result only while its movement cannot change its eligibility or its invalid status;
- reuses a containment result while the sphere centre has moved less than its distance to the surface;
- follows the containment ray cell by cell, with the same result as the existing parity test on 41,940 points for each of Crowned - Loose Fit and Failure Mode;
- skips the 10 mm nearest-surface search when the sphere centre is outside the solid.

On Crowned - Loose Fit, the optimized run matched the earlier enabled run in motor torque, heuristic resistance, budget, confined-fragment count, invalid-candidate count, final angle, and debris outcomes. Across 2,500 rotation samples, eligible counts, invalid counts, budget, and drum angle matched an evaluation with caching disabled.

On Failure Mode, across 10,000 rotation samples, eligible counts, invalid counts, budget, and drum angle matched the uncached evaluation. In 80 samples, the descriptive reason or list membership of a zero-score clear fragment differed because a reused clear fragment retained its earlier description. Those fragments contribute no torque, and the eligible and invalid counts matched.

An earlier cache version treated a missing clearance as permanently far away. Its enabled Crowned - Loose Fit run reported zero heuristic resistance. That cache condition was corrected before the results below.

## Deterministic controls

All seven controls passed:

1. Empty drum with no debris: budget 0, applied torque 0, and unchanged angle.
2. Fragment near only one surface: budget 0 and no eligible fragment.
3. Fragment near opposing surfaces: score 0.9208, budget 658.29 µN·m, and braking torque opposing positive angular velocity.
4. Two eligible fragments: budget 1316.57 µN·m, equal to the sum of their contributions. A one-sphere fragment and a four-sphere fragment had the same score, 0.920751.
5. Embedded fragment: invalid, with budget 0.
6. Separation removed the budget. The brake opposed motion and motor drive around zero speed, and did not reverse or accelerate the predicted motion. Motor reversal updated the applied brake.
7. Disabled model and zero force matched baseline physics.

Regression checks passed 12/12. Typecheck has the same 6 errors in the hybrid files that were present before this work.

## Light matched trials

Each trial used seed 1, 15 pellets with the 38-sphere collider, 100 debris fragments, 0.5 s settling, and one dispense. The limit was 120 s.

Torque peaks in the table come from the timeline samples during rotation. The state peaks include settling and every physics step.

| Quantity | Failure Mode, off | Failure Mode, on | Crowned - Loose Fit, off | Crowned - Loose Fit, on |
| --- | ---: | ---: | ---: | ---: |
| Runtime | 62.2 s | 64.6 s | 22.7 s | 22.5 s |
| Runtime change | | +3.9% | | −0.9% |
| Confinement query time | | 1.22 s | | 0.73 s |
| Peak motor torque | 826.0 µN·m | 2045.1 µN·m | 455.0 µN·m | 1911.3 µN·m |
| Peak total resistance, timeline | 9.0 µN·m | 2148.4 µN·m | 18.0 µN·m | 2066.2 µN·m |
| Peak applied heuristic resistance, timeline | 0 | 2147.1 µN·m | 0 | 2050.2 µN·m |
| Peak budget, timeline | 0 | 2147.1 µN·m | 0 | 2050.2 µN·m |
| Peak budget, including settling | | 4203.4 µN·m | | 10384.9 µN·m |
| Peak Rapier residual, timeline | 9.0 µN·m | 3.8 µN·m | 18.0 µN·m | 23.2 µN·m |
| Peak Rapier residual, all steps | | 30.0 µN·m | | 60.6 µN·m |
| Peak eligible confined fragments, timeline | | 3 | | 3 |
| Peak eligible confined fragments, including settling | | 6 | | 16 |
| Peak confinement score | | 1 | | 1 |
| Peak invalid/unresolved candidates | | 94 | | 60 |
| Invalid/unresolved candidates at finish | | 91 | | 38 |
| Final angle | 179.997° | 179.999° | 179.997° | 179.998° |
| Stalls | 0 | 0 | 0 | 0 |
| Single-pellet success | 0/1 | 0/1 | 0/1 | 0/1 |
| Debris cleared through the bottom of the hopper | 8 | 9 | 62 | 62 |

Debris outcomes:

| Outcome | Failure Mode, off | Failure Mode, on | Crowned - Loose Fit, off | Crowned - Loose Fit, on |
| --- | ---: | ---: | ---: | ---: |
| Exited through the bottom of the hopper outside the reward outlet | 3 | 5 | 46 | 44 |
| Exited through the bottom of the hopper at the reward outlet | 5 | 4 | 16 | 18 |
| Remaining near the drum–hopper interface | 11 | 14 | 23 | 17 |
| Retained in the hopper | 73 | 67 | 5 | 6 |
| Numerically invalid | 8 | 10 | 10 | 15 |

The added runtime stayed below the 10% target on both designs. The Crowned - Loose Fit difference is within timing variation.

With the model enabled, peak motor torque rose from 826.0 to 2045.1 µN·m on Failure Mode and from 455.0 to 1911.3 µN·m on Crowned - Loose Fit. Both remain below the motor torque limit of 34,300 µN·m. The drum reached about 180° in every run, and no stall occurred. A result without a stall does not validate the estimate.

The applied heuristic resistance accounts for nearly all of the increase in total resistance. The inferred Rapier residual remained of the same order as the resistance with the model off during rotation.

Invalid or unresolved candidates were numerous: up to 94 of 100 fragments on Failure Mode and 60 of 100 on Crowned - Loose Fit. Their omitted resistance is unknown, so the estimated torque can leave out resistance from embedded fragments.

Single-pellet delivery was 0/1 in all four runs. Debris clearance changed from 8 to 9 fragments on Failure Mode and stayed at 62 on Crowned - Loose Fit. These single-seed outcomes do not establish a design ranking.

## Heavier interval

The 150-pellet, 100-fragment interval was skipped. Earlier headless baseline runs at that workload exceeded 120 s for both Failure Mode and Crowned - Loose Fit, so another run would be recorded as `>120 s` and would not provide a completed comparison.

## Browser check

On Crowned - Loose Fit with 15 pellets, 100 debris fragments, and one dispense, the Advanced controls showed the option unchecked by default, a confinement threshold of 25 µm, and an effective resisting force of 0.1 N.

With the option enabled, the results showed the estimated applied resistance, budget, eligible confined fragments, invalid/unresolved candidates, inferred Rapier residual, and peak counts, with the uncalibrated label. After settling, the peak confined-fragment count was 16 and the peak invalid-candidate count was 60. The finished debris outcomes matched the headless enabled run: 44, 18, 17, 6, and 15, with 62 fragments cleared. The stall label read “Modeled stalls”.

Turning the option off hid the experimental results section and restored the label “Motor stalls”. The page was reloaded afterward, which restored the default settings.

## Invalid-candidate audit

The enabled runs were audited every 0.01 s, giving 294 audit samples per design. Each run used seed 1, 15 pellets with the 38-sphere collider, 100 debris fragments, 0.5 s settling, and one dispense. Both runs finished within 120 s: Crowned - Loose Fit in 27.2 s and Failure Mode in 72.2 s.

An observation is one invalid fragment at one audit sample. A fragment counts as embedded in solid geometry when at least one of its collision-sphere centres lies inside the drum or hopper solid. Surface penetration means the collision-sphere surface overlaps a surface while every sphere centre remains outside the solid. Penetration depth is the largest overlap of any collision sphere of the fragment with the drum or hopper.

| Quantity | Crowned - Loose Fit | Failure Mode |
| --- | ---: | ---: |
| Invalid observations, whole run | 13,262 | 24,863 |
| Sphere centre inside solid | 2,038 (15.4%) | 1,545 (6.2%) |
| Surface penetration with every sphere centre outside | 11,224 (84.6%) | 23,318 (93.8%) |
| Uncertain containment | 0 | 0 |
| Unique invalid fragments | 78 | 99 |
| Unique fragments with a sphere centre inside solid at some sample | 36 | 15 |
| Unique fragments with surface penetration only | 42 | 84 |
| Invalid fragments at finish | 38 | 91 |
| Sphere centre inside solid at finish | 7 | 7 |
| Surface penetration with every sphere centre outside at finish | 31 | 84 |

Most invalid observations are surface penetration beyond the 10 µm tolerance while the sphere centres remain outside the solid. A minority have a sphere centre inside solid geometry. No observation had uncertain containment.

Penetration distribution over the whole run, in µm:

| Penetration depth | Crowned - Loose Fit | Failure Mode |
| --- | ---: | ---: |
| At or below 10 µm | 15 | 2 |
| 10–20 µm | 351 (2.6%) | 1,148 (4.6%) |
| 20–50 µm | 2,494 | 9,785 |
| 50–100 µm | 5,298 | 8,767 |
| 100–250 µm | 3,541 | 3,793 |
| 250–500 µm | 1,138 | 1,342 |
| 500–1000 µm | 396 | 11 |
| Above 1000 µm | 29 | 15 |
| Minimum | 0 | 4.5 |
| 25th percentile | 51.8 | 39.3 |
| Median | 75.8 | 53.7 |
| 75th percentile | 159.8 | 84.0 |
| 95th percentile | 431.0 | 261.3 |
| Maximum | 6113.4 | 4350.4 |

| Subset | Crowned - Loose Fit median / 95th percentile | Failure Mode median / 95th percentile |
| --- | ---: | ---: |
| Sphere centre inside solid | 379.1 / 697.4 µm | 274.9 / 478.0 µm |
| Sphere centres outside solid | 68.1 / 234.1 µm | 52.0 / 156.3 µm |

Only a small share of invalid observations lies just above the tolerance, in the 10–20 µm band. The deepest penetration was mostly against the hopper: 12,859 of 13,262 observations on Crowned - Loose Fit and 24,319 of 24,863 on Failure Mode.

During rotation, Crowned - Loose Fit had 11,324 invalid observations, of which 1,893 had a sphere centre inside solid, with median penetration 80.2 µm and 95th percentile 431.5 µm. Failure Mode had 22,749, of which 1,494 had a sphere centre inside solid, with median penetration 55.1 µm and 95th percentile 265.5 µm.

At the final state, penetration ranged from 18.1 to 686.3 µm on Crowned - Loose Fit, with median 87.4 µm. On Failure Mode it ranged from 15.6 to 478.4 µm, with median 59.9 µm.

A few invalid observations had current penetration at or below 10 µm: 15 of 13,262 on Crowned - Loose Fit and 2 of 24,863 on Failure Mode. Their stored reason was “surface penetration exceeds 10 µm”. The audit measured geometry after the physics step, while the invalid status was assigned before that step, and confinement refreshes at 1 kHz. These observations are listed separately from the bins above 10 µm.

No penetration correction solver was added.

## Cumulative resistance metrics

Resistance statistics are accumulated on every physics step during rotation. They use the total inferred resistance, which includes the applied heuristic resistance when the model is enabled.

- Mean resistance during rotation.
- 95th-percentile resistance during rotation.
- Cumulative resisting work, \(W=\int \tau_{\text{resistance}}\,d\theta\), with the angle change measured along the commanded direction.
- Time spent above a resistance threshold. The threshold defaults to 100 µN·m and can be changed under Advanced settings as “Resistance threshold for time above threshold, µN·m”.
- Cumulative confined-fragment exposure: the integral of the number of eligible confined fragments over rotation time, in fragment·s. It is available when the experimental debris resistance is enabled.

The metrics appear in the live results, the run summary, and exported summaries.

| Quantity | Failure Mode, off | Failure Mode, on | Crowned - Loose Fit, off | Crowned - Loose Fit, on |
| --- | ---: | ---: | ---: | ---: |
| Runtime | 57.7 s | 59.5 s | 20.2 s | 19.8 s |
| Mean resistance during rotation | 1.09 µN·m | 403.48 µN·m | 4.16 µN·m | 105.89 µN·m |
| 95th-percentile resistance | 2.64 µN·m | 1436.94 µN·m | 6.61 µN·m | 724.16 µN·m |
| Cumulative resisting work | 3.77 µJ | 1418.20 µJ | 15.70 µJ | 286.54 µJ |
| Time above 100 µN·m | 0 s | 1.059 s | 0 s | 0.293 s |
| Cumulative confined-fragment exposure | unavailable | 1.529 fragment·s | unavailable | 0.437 fragment·s |
| Rotation duration | 2.5 s | 2.5 s | 2.5 s | 2.5 s |

With the model enabled, Failure Mode has about 3.8 times the mean resistance and about 4.9 times the resisting work of Crowned - Loose Fit. These values remain unvalidated.

In the browser, Crowned - Loose Fit with the model enabled, 15 pellets, 100 debris fragments, and one dispense displayed mean resistance 105.9 µN·m, 95th-percentile resistance 724.2 µN·m, cumulative resisting work 286.54 µJ, time above 100 µN·m of 0.293 s of 2.500 s, and confined-fragment exposure 0.437 fragment·s. The run summary contained the same cumulative values. The page was reloaded afterward, restoring the default settings.

The deterministic controls passed 7/7 after these additions.

## Hopper body type and contact frequency

In Rapier-only runs, the hopper is a fixed body. Rapier 0.21.0 stores a contact natural frequency of 120 Hz, which applies to contacts between moving bodies, including the drum and particles. Contacts with the fixed hopper use the separate static contact frequency of 60 Hz.

The recommended configuration, a stationary kinematic hopper with a contact frequency of 8 kHz, was not active. One matched comparison was run on Crowned - Loose Fit. Both runs used the experimental debris resistance, seed 1, 15 pellets with the 38-sphere collider, 100 debris fragments, 0.5 s settling, and one dispense. The hybrid solver stayed off. The comparison changed the hopper body to stationary kinematic, position-based, using the same body-type change that the hybrid setup applies, and set the contact frequency to 8000 Hz. The hopper did not move in either run. The heuristic, the 10 µm tolerance, material properties, and solver architecture were unchanged. The 8 kHz contact frequency also applies to contacts with the drum and between particles.

Runtime excludes the penetration audit. Both runs finished within 120 s.

| Quantity | Fixed hopper, 120 Hz | Stationary kinematic hopper, 8 kHz |
| --- | ---: | ---: |
| Simulation runtime, excluding audit | 24.3 s | 19.8 s |
| Wall time including audit | 44.3 s | 28.5 s |
| Final drum angle | 180.0° | 0.0° |
| Peak eligible confined fragments | 16 | 32 |
| Mean eligible confined fragments | 0.51 | 30.50 |
| Mean eligible confined fragments during rotation | 0.17 | 32.00 |
| Eligible confined fragments at finish | 0 | 32 |
| Peak invalid candidates | 60 | 6 |
| Mean invalid candidates | 44.21 | 0.07 |
| Invalid candidates at finish | 38 | 0 |
| Confined-fragment exposure | 0.437 fragment·s | 80.000 fragment·s |
| Numerically invalid debris outcomes | 15 | 0 |
| Debris cleared through the bottom of the hopper | 62 | 27 |
| Mean resistance during rotation | 105.9 µN·m | 7692.7 µN·m |

Penetration of all debris fragments with positive overlap, sampled every 0.01 s:

| Penetration depth | Fixed hopper, 120 Hz | Stationary kinematic hopper, 8 kHz |
| --- | ---: | ---: |
| Observations | 13,726 | 20,885 |
| Above 0 and up to 10 µm | 453 | 20,865 |
| 10–20 µm | 366 | 2 |
| 20–50 µm | 2,495 | 1 |
| 50–100 µm | 5,299 | 0 |
| 100–250 µm | 3,541 | 3 |
| 250–500 µm | 1,138 | 2 |
| 500–1000 µm | 400 | 8 |
| Above 1000 µm | 34 | 4 |
| Median | 72.9 µm | 0.011 µm |
| 95th percentile | 430.1 µm | 0.403 µm |
| Maximum | 6113.4 µm | 1834.1 µm |
| Sphere centre inside solid | 2,047 | 14 |

At the finish, the fixed hopper had 38 debris fragments with positive overlap, median 87.4 µm and maximum 686.3 µm. The kinematic hopper had 73 fragments with positive overlap, all at or below 10 µm, with median 0.011 µm and maximum 1.12 µm.

The kinematic hopper reduced penetration and invalid candidates substantially. The drum stayed at about 0° throughout the commanded rotation, and the eligible confined-fragment count stayed at 32 during rotation. Debris clearance fell from 62 to 27. This comparison does not support adopting the kinematic configuration for design comparison while the drum fails to rotate.

Penetration of invalid-candidate observations:

| Penetration depth | Fixed hopper, 120 Hz | Stationary kinematic hopper, 8 kHz |
| --- | ---: | ---: |
| Observations | 13,262 | 22 |
| Up to 10 µm | 15 | 9 |
| 10–20 µm | 351 | 1 |
| 20–50 µm | 2,494 | 0 |
| 50–100 µm | 5,298 | 0 |
| 100–250 µm | 3,541 | 3 |
| 250–500 µm | 1,138 | 2 |
| 500–1000 µm | 396 | 5 |
| Above 1000 µm | 29 | 2 |
| Median | 75.8 µm | 111.0 µm |
| 95th percentile | 431.0 µm | 1549.8 µm |
| Maximum | 6113.4 µm | 1834.1 µm |

## Final invalid candidates and numerically invalid debris outcomes

These counts use different definitions.

The final invalid-candidate count is the number of debris fragments that the confinement model marks invalid at the end of the run. A fragment is invalid when a collision-sphere surface penetrates the drum or hopper by more than 10 µm, or when containment is uncertain. Fragments that have exited are excluded.

The numerically invalid debris outcome counts fragments that remain in the dispenser and had a collision-sphere centre inside the drum or hopper solid at one of the geometry samples, which occur every 0.05 s. That entry is retained for the rest of the run. A fragment that left the dispenser without crossing the bottom of the hopper is also numerically invalid. A fragment that crossed the bottom of the hopper is counted as cleared, even if its centre had entered solid geometry earlier.

| | Crowned - Loose Fit, fixed hopper | Failure Mode, fixed hopper |
| --- | ---: | ---: |
| Final invalid candidates | 38 | 91 |
| Numerically invalid debris outcomes | 15 | 10 |
| Fragments in both counts | 15 | 10 |
| Final invalid candidates classified as remaining near the interface | 17 | 14 |
| Final invalid candidates classified as retained in the hopper | 6 | 67 |
| Final invalid candidates with a sphere centre inside solid at finish | 7 | 7 |
| Fragments whose sphere centre entered solid geometry at some sample | 38 | 15 |
| Of those, fragments that later exited through the bottom and counted as cleared | 23 | 5 |

On both designs, every numerically invalid debris outcome was also a final invalid candidate, and each was caused by a sphere centre inside the hopper. The remaining final invalid candidates had surface penetration beyond 10 µm while remaining classified as near the interface or retained in the hopper. Surface overlap beyond 10 µm does not by itself make a debris outcome numerically invalid.

## Stationary kinematic hopper at 8 kHz with zero effective resisting force

The Crowned - Loose Fit run with the stationary kinematic hopper at 8 kHz was repeated with the effective resisting force set to 0 N. The experimental debris resistance remained enabled so that confinement was still measured. With zero force, the earlier implementation skipped confinement evaluation. It now evaluates confinement whenever the experimental model is enabled. The torque budget is proportional to the effective force, so zero force applies no additional resistance. The peak applied heuristic resistance in this run was 0.

The other settings matched the previous kinematic run: seed 1, 15 pellets with the 38-sphere collider, 100 debris fragments, 0.5 s settling, one dispense, and the hybrid solver off. The original fixed-hopper run and the kinematic run at 0.1 N were repeated so that all three use the new debris classification. Their physical results matched the earlier runs.

Debris that entered the drum or hopper solid before reaching an outlet, and then crossed the bottom of the hopper, is now classified as uncertain clearance. It is excluded from debris clearance.

| Quantity | Original: fixed hopper, 120 Hz, 0.1 N | Kinematic hopper, 8 kHz, 0.1 N | Kinematic hopper, 8 kHz, 0 N |
| --- | ---: | ---: | ---: |
| Simulation runtime, excluding audit | 20.8 s | 20.3 s | 26.5 s |
| Final drum angle | 180.0° | 0.0° | 180.0° |
| Stalls | 0 | 1 | 0 |
| Single-pellet success | 0/1 | 0/1 | 0/1 |
| Peak applied heuristic resistance | 2050.2 µN·m | 8256.8 µN·m | 0 |
| Mean resistance during rotation | 105.9 µN·m | 7692.7 µN·m | 11.4 µN·m |
| Peak eligible confined fragments | 16 | 32 | 31 |
| Mean eligible confined fragments | 0.51 | 30.50 | 22.50 |
| Eligible confined fragments at finish | 0 | 32 | 20 |
| Confined-fragment exposure | 0.437 fragment·s | 80.000 fragment·s | 57.842 fragment·s |
| Peak invalid candidates | 60 | 6 | 4 |
| Mean invalid candidates | 44.21 | 0.07 | 1.55 |
| Invalid candidates at finish | 38 | 0 | 0 |
| Exited through the bottom, outside the reward outlet | 25 | 17 | 22 |
| Exited through the bottom at the reward outlet | 14 | 5 | 18 |
| Uncertain clearance | 23 | 5 | 5 |
| Remaining near the drum–hopper interface | 17 | 54 | 34 |
| Retained in the hopper | 6 | 19 | 21 |
| Numerically invalid | 15 | 0 | 0 |
| Debris clearance, excluding uncertain clearance | 39 | 22 | 40 |
| Crossed the bottom, including uncertain clearance | 62 | 27 | 45 |

With zero effective force, the drum completed the 180° rotation and no stall occurred. Confinement measurements remained available: the peak eligible count was 31, and confined-fragment exposure was 57.842 fragment·s.

Penetration of all debris fragments with positive overlap, sampled every 0.01 s:

| Penetration depth | Original: fixed hopper, 120 Hz, 0.1 N | Kinematic hopper, 8 kHz, 0.1 N | Kinematic hopper, 8 kHz, 0 N |
| --- | ---: | ---: | ---: |
| Observations | 13,726 | 20,885 | 17,473 |
| Above 0 and up to 10 µm | 453 | 20,865 | 17,008 |
| 10–20 µm | 366 | 2 | 100 |
| 20–50 µm | 2,495 | 1 | 152 |
| 50–100 µm | 5,299 | 0 | 133 |
| 100–250 µm | 3,541 | 3 | 66 |
| 250–500 µm | 1,138 | 2 | 1 |
| 500–1000 µm | 400 | 8 | 8 |
| Above 1000 µm | 34 | 4 | 5 |
| Median | 72.9 µm | 0.011 µm | 0.014 µm |
| 95th percentile | 430.1 µm | 0.403 µm | 1.856 µm |
| Maximum | 6113.4 µm | 1834.1 µm | 2285.8 µm |
| Sphere centre inside solid | 2,047 | 14 | 15 |
| Observations above 10 µm | 13,273 | 20 | 465 |

At the finish, the zero-force kinematic run had 53 fragments with positive overlap. All were at or below 10 µm, with median 0.017 µm and maximum 2.94 µm. None had a sphere centre inside solid geometry.

The containment improvement persisted with zero force. Compared with the original fixed hopper, observations above 10 µm fell from 13,273 to 465, and observations with a sphere centre inside solid fell from 2,047 to 15. The zero-force run had more overlap above 10 µm than the kinematic run at 0.1 N, which had 20 such observations.

Single-pellet success was 0/1 in all three runs. Unambiguous debris clearance was 39 fragments with the original fixed hopper and 40 with the zero-force kinematic hopper. Including uncertain clearance, 62 fragments crossed the bottom with the original fixed hopper and 45 with the zero-force kinematic hopper.

In the browser, the original fixed-hopper configuration with 100 debris fragments showed 23 fragments as uncertain clearance and a debris clearance of 39, matching the headless run. The page was reloaded afterward to restore the default settings.

The deterministic controls passed 7/7, including the check that zero force matches baseline physics. Regression checks passed 12/12.

## Failure Mode with the stationary kinematic hopper, 8 kHz, and zero heuristic force

One matched Failure Mode run used the stationary kinematic hopper, an 8 kHz contact frequency, and zero heuristic force. It used seed 1, 15 pellets with the 38-sphere collider, 100 debris fragments, 0.5 s settling, and one dispense. The baseline is the existing fixed-hopper Failure Mode run with the experimental resistance enabled at 0.1 N.

| Quantity | Baseline: fixed hopper, 120 Hz, 0.1 N | Kinematic hopper, 8 kHz, 0 N |
| --- | ---: | ---: |
| Simulation runtime | 57.1 s, excluding audit | 74.8 s, excluding audit |
| Final drum angle | 180.0° | 180.0° |
| Stalls | 0 | 0 |
| Single-pellet success | 0/1 | 0/1 |
| Peak eligible confined fragments | 6 | 15 |
| Invalid candidates at finish | 91 | 5 |
| Confined-fragment exposure | 1.529 fragment·s | 25.947 fragment·s |
| Normalized confined-fragment exposure | 0.0061 | 0.1038 |
| Uncertain clearance | 5 | 0 |
| Numerically invalid debris | 10 | 0 |
| Debris clearance, excluding uncertain clearance | 4 | 2 |
| Median penetration | 51.6 µm | 0.008 µm |
| 95th-percentile penetration | 255.1 µm | 0.944 µm |
| Maximum penetration | 4350.4 µm | 87.4 µm |
| Observations above 10 µm | 24,864 | 625 |
| Observations with a sphere centre inside solid | 1,545 | 0 |

Penetration distribution of debris observations with positive overlap:

| Penetration depth | Baseline: fixed hopper, 120 Hz, 0.1 N | Kinematic hopper, 8 kHz, 0 N |
| --- | ---: | ---: |
| Observations | 26,654 | 27,529 |
| Above 0 and up to 10 µm | 1,790 | 26,904 |
| 10–20 µm | 1,151 | 79 |
| 20–50 µm | 9,785 | 478 |
| 50–100 µm | 8,767 | 68 |
| 100–250 µm | 3,793 | 0 |
| 250–500 µm | 1,342 | 0 |
| 500–1000 µm | 11 | 0 |
| Above 1000 µm | 15 | 0 |

The drum completed its rotation, and containment improved in the same direction as on Crowned - Loose Fit. The stationary kinematic hopper with the 8 kHz contact frequency is therefore the new provisional default. The legacy configuration, a fixed hopper with a 120 Hz contact frequency, remains selectable under Advanced settings as “Hopper contact configuration”.

## Provisional default

The default configuration uses the stationary kinematic hopper and the 8 kHz contact frequency. Project bundles saved before this configuration existed keep the legacy fixed hopper.

Confinement is measured by default. Applying heuristic resistance remains optional and experimental, and is off by default. With resistance off, no additional resistance is applied.

Uncertain clearance remains a separate debris outcome and is excluded from debris clearance, including the debris-clearance timeline.

Normalized confined-fragment exposure is the confined-fragment exposure divided by the initial debris count and the rotation duration. It is the average fraction of the initial debris that was eligible as confined during rotation.

Default runs with experimental resistance off, seed 1, 15 pellets, 100 debris fragments, 0.5 s settling, and one dispense:

| Quantity | Failure Mode, provisional default | Failure Mode, legacy | Crowned - Loose Fit, provisional default | Crowned - Loose Fit, legacy |
| --- | ---: | ---: | ---: | ---: |
| Hopper | stationary kinematic | fixed | stationary kinematic | fixed |
| Contact frequency | 8 kHz | 120 Hz | 8 kHz | 120 Hz |
| Runtime | 75.0 s | 57.5 s | 26.1 s | 24.5 s |
| Final drum angle | 180.0° | 180.0° | 180.0° | 180.0° |
| Stalls | 0 | 0 | 0 | 0 |
| Single-pellet success | 0/1 | 0/1 | 0/1 | 0/1 |
| Peak applied heuristic resistance | 0 | 0 | 0 | 0 |
| Peak eligible confined fragments | 15 | 7 | 31 | 13 |
| Invalid candidates at finish | 5 | 92 | 0 | 37 |
| Confined-fragment exposure | 25.947 fragment·s | 0.949 fragment·s | 57.842 fragment·s | 0.219 fragment·s |
| Normalized confined-fragment exposure | 0.1038 | 0.0038 | 0.2314 | 0.0009 |
| Uncertain clearance | 0 | 3 | 5 | 24 |
| Numerically invalid debris | 0 | 8 | 0 | 10 |
| Debris clearance, excluding uncertain clearance | 2 | 5 | 40 | 38 |

Every run finished within 120 s. The provisional-default results match the zero-force kinematic runs in drum angle, debris outcomes, and confined-fragment exposure.

The existing confinement query optimizations remain in place.

In the browser, the hopper contact configuration defaulted to “Provisional default: stationary kinematic hopper, 8 kHz”, and “Legacy: fixed hopper, 120 Hz” was available. With experimental debris resistance off and 100 debris fragments, Crowned - Loose Fit completed at 180.0°. The confinement section showed 20 eligible confined fragments and 0 invalid candidates at the finish. Live results showed confined-fragment exposure of 57.842 fragment·s and normalized exposure of 0.2314. Debris outcomes showed 5 uncertain clearances and debris clearance of 40, and the debris clearance tile showed 40.0%. The page was reloaded afterward to restore the defaults.

The deterministic controls passed 7/7. Regression checks passed 12/12. Typecheck has the same 6 errors in the hybrid files that were present before this work.

## Files

- `controls.json` and `controls.mts`: deterministic controls
- `trial.mts`: matched trial runner with the 120 s limit
- `failure-mode-p15-spheres-38-off.json` and `failure-mode-p15-spheres-38-on.json`
- `crowned-loose-fit-p15-spheres-38-off.json` and `crowned-loose-fit-p15-spheres-38-on.json`
- `audit-invalid.mts`, `invalid-audit-crowned-loose-fit.json`, and `invalid-audit-failure-mode.json`: invalid-candidate audit
- `kinematic-hopper-comparison.mts`, `hopper-fixed-crowned-loose-fit.json`, `hopper-kinematic-crowned-loose-fit.json`, and `hopper-fixed-failure-mode.json`: hopper body comparison and invalid-count comparison
- `kinematic-hopper-zero-force.mts` and the `*-reclassified.json` files: zero-force kinematic run and runs with the uncertain-clearance classification
- `default-configuration-check.mts` and `configuration-*.json`: provisional-default and legacy configuration checks

Physics development stops here.
