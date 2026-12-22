# Drum and hopper material coefficients

These values are embedded in `rapier/src/core/params.ts` and selected independently for the drum and the hopper. The pellet–pellet coefficients remain friction 0.60 and restitution 0.30.

All contact coefficients below are effective contact-pair coefficients after Rapier's averaging operation. They are provisional. Density values come from published manufacturer data for solid material.

| Quantity | PLA, 3D printed | POM-C | Status |
| --- | ---: | ---: | --- |
| Pellet–drum friction | 0.50 | 0.40 | Provisional estimate |
| Pellet–hopper friction | 0.50 | 0.40 | Provisional estimate |
| Pellet–drum restitution | 0.30 | 0.30 | Provisional estimate |
| Pellet–hopper restitution | 0.30 | 0.30 | Provisional estimate |
| Debris–drum friction | 0.50 | 0.40 | Provisional; follows from averaging |
| Debris–hopper friction | 0.50 | 0.40 | Provisional; follows from averaging |
| Debris–drum restitution | 0.20 | 0.20 | Provisional; follows from the current debris restitution setting |
| Debris–hopper restitution | 0.20 | 0.20 | Provisional; follows from the current debris restitution setting |
| Drum density (kg/m³) | 1240 | 1410 | NatureWorks Ingeo 3D850; Ensinger TECAFORM AH natural |

## Debris restitution

The debris restitution setting of 0.20 is a debris–pellet contact-pair coefficient. The debris collider itself receives

`2 × 0.20 − 0.30 = 0.10`.

The drum and hopper colliders receive restitution 0.30 when the pellet–surface restitution is 0.30. Averaging that with the debris collider gives

`(0.10 + 0.30) / 2 = 0.20`.

Debris–surface restitution is therefore 0.20 for both PLA and POM-C. A value of 0.25 would apply only if 0.20 were the debris collider coefficient.

## Internal collider coefficients

| Internal collider coefficient | PLA | POM-C |
| --- | ---: | ---: |
| Part friction | 0.40 | 0.20 |
| Part restitution | 0.30 | 0.30 |

Pellet–POM-C friction is `(0.60 + 0.20) / 2 = 0.40`.

Debris collider friction is 0.60, so debris–PLA friction is `(0.60 + 0.40) / 2 = 0.50` and debris–POM-C friction is `(0.60 + 0.20) / 2 = 0.40`.

With nonnegative part coefficients and pellet–pellet friction held at 0.60, averaging cannot represent pellet–surface friction below 0.30.

## Suggested sensitivity ranges

These ranges are suggested sweeps, not measured confidence intervals.

| Contact pair | Friction range | Restitution range |
| --- | ---: | ---: |
| Pellet–PLA | 0.30–0.75 | 0.15–0.65 |
| Pellet–POM-C | 0.30–0.65 | 0.15–0.65 |
| Debris–PLA | 0.30–0.75 | 0.10–0.60 |
| Debris–POM-C | 0.30–0.65 | 0.10–0.60 |

## Reference conditions

The estimates assume unfilled PLA comparable to Ingeo 3D850, FDM printed at 0.20 mm layer height, as printed and unsanded. POM-C assumes Ensinger TECAFORM AH natural, CNC machined, with a target surface roughness Ra of 0.4–0.8 µm. Reference conditions are 23 ± 2°C, 45 ± 5% relative humidity, and sliding speeds of 1–10 mm/s, using the actual 20 mg sucrose pellets and their fragments.

The PLA friction coefficient is an effective isotropic coefficient intended to include some resistance from layer ridges. It cannot reproduce particles catching on individual ridges.

Lower friction does not establish lower sucrose adhesion. Electrostatic attraction, moisture-mediated adhesion, and dust compaction are not represented by these coefficients.
