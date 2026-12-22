# FED4 Rapier pellet dispenser simulator

A local web application and headless runner for the rotary pellet dispenser, built with TypeScript, Vite, Three.js, and Rapier 3D 0.21.0. It reads Hopper and Drum pairs from folders in `../3d/`. The current pair is `../3d/Crowned - Loose Fit/`. `../3d/Pellet.stl` is shared by every pair. See [../3d/README.md](../3d/README.md) for adding a pair and its settings.

The specification is [../docs/rapier-pellet-simulator-mvp.md](../docs/rapier-pellet-simulator-mvp.md).

## Run locally

```bash
cd rapier
npm install
npm run dev
```

Open the address printed by Vite. The sample drum and hopper load automatically.

Requirements: Node.js 20 or newer, and a desktop browser with WebAssembly, module Web Workers, and WebGL 2, such as current Chrome, Edge, Firefox, or Safari.

## Static deployment

```bash
npm run build
npm run preview
```

`dist/` is a static site. Asset paths are relative, and the Rapier WebAssembly module is bundled into the worker script. Copy the contents of `dist/` to GitHub Pages or another static host. No server-side computation is used.

## Headless runs

```bash
# Baseline: 15 pellets, four 180° indexes
npm run benchmark -- --case baseline --seeds 1,2,3 --out results/benchmarks/baseline

# Clean screening case: 20 pellets, ten reward cycles
npm run benchmark -- --case clean --seeds 1,2,3 --out results/benchmarks/clean

# Loaded case: 200 pellets and 100 fragments, ten reward cycles
npm run benchmark -- --case loaded --seeds 1,2,3 --out results/benchmarks/loaded

# Debris rotation: 15 pellets and 15 fragments, 60 degree rotation
npm run benchmark -- --case debrisRotation --seeds 1,2,3 --out results/benchmarks/debris-rotation

# Alternative geometry
npm run simulate -- --rotor ../3d/Drum.stl --hopper ../3d/Hopper.stl --params my-parameters.json

# Validation checks
npm run validate

# Drum-to-hopper geometric clearance through a full rotation, for every pair in ../3d
npm run check:clearance

# Empty-drum regression, particle contact checks, and contact-force event cross-check
npm run test:regression
```

`npm run build` runs the clearance check after building. Clearance results are cached by the hashes of the STL files and the pair settings, and a pair is checked again when its files change. The report is written to `results/clearance/clearance.json` and `dist/parts/clearance.json`.

Direct collision between the drum and the hopper is excluded with collision groups. Pellets and debris still collide with the drum, the hopper, and each other.

Each run writes `results.json`, `torque.csv`, and `outlet_crossings.csv`. Add `--bundle` to write a portable project bundle. Replay data is written unless `--no-replay` is set.

## Model choices

- Physics uses SI units. STL coordinates are converted from millimetres by default.
- The hopper is a triangle-mesh collider. The provisional default attaches it to a stationary kinematic body and uses an 8 kHz contact frequency. The legacy configuration, a fixed hopper with a 120 Hz contact frequency, remains selectable for comparison. The axial openings at the motor and bearing ends are closed with discs representing the motor and bearing.
- Confinement of debris between the drum and the hopper is measured by default. Applying the experimental confinement-based resistance remains optional and is off by default.
- The rotor is a dynamic rigid body attached to a fixed anchor by a revolute joint about the shaft axis. A bounded PD controller applies torque about that axis, limited by the configured motor torque.
- The default rotor collider is the original triangle mesh. Rapier's VHACD decomposition placed the pocket floor at 3.17 mm from the axis, while the CAD floor is at 2.80 mm. A compound of convex triangular prisms preserved the floor at 2.81 mm but ran about 20 times slower in a trial. Both alternatives remain selectable.
- Pellets are drawn from `3d/Pellet.stl`, a filleted cylinder 3.5 mm in diameter and 2.5 mm high with a 1 mm fillet. Each pellet is a rigid body whose collision shape is a compound of overlapping spheres following that surface. In Rapier 0.21, convex-hull pellet colliders made from the pellet STL passed through the triangle-mesh housing during tests, while sphere compounds stayed inside.
- Debris fragments are irregular compounds of four overlapping spheres, with sizes from 0.2 to 1.5 mm.
- Outlet counting uses a virtual plane at x = −10 mm. Each particle is counted once.
- Contact resistance torque is inferred from the rotor's axial angular-impulse balance and is reported separately from motor drive torque.
- Particles that leave the dispenser are shown on a display-only collection surface about 15 mm below the housing. This display does not change the simulated positions or outlet counts.

## Limitations

- **Contact frequency.** In Rapier 0.21.0 the contact frequency setting applies to contacts between moving bodies: the drum, pellets, debris and a kinematic body. Contacts with a fixed body, which includes the hopper in the legacy configuration, use a separate static frequency of 60 Hz that the JavaScript bindings do not expose. The provisional default uses a stationary kinematic hopper, so hopper contacts use the 8 kHz contact frequency. `npx tsx src/cli/contact-frequency-check.ts` reproduces the fixed-body behavior with the same loaded sphere against fixed, kinematic and locked dynamic blockers.
- **Light debris under pinch loads.** A 0.3 mm fragment weighs about 0.1 µN. Rapier holds it against loads up to about 0.1 mN at 8 kHz on a moving body, but it passes through a fixed or moving blocker at 1 mN and above, whatever the contact frequency. Rapier-only runs therefore cannot carry a wedging load through a fragment to the drum, and fragments can end up inside the hopper or drum walls. Debris counts by outlet are a ranking between designs, not a recovery measurement with an error bar.
- **Resistance heatmaps are sampled.** Contact-force events are read at `contactLoadSampleHz` (1 kHz by default) and each sample is weighted by the steps it stands for. Heatmaps and contact load points are not full-resolution impulse or peak-force measurements. Outlet crossings, stall events and motor telemetry are still evaluated every step. Set `contactLoadSampleHz: 0` and `forceCrossCheck: true` to read every step.
- **Torque is not validated.** Motor drive torque, contact resistance torque, torque-limited stall and the motor torque limit have not been compared with measurements on a printed dispenser. Fragments are rigid; crushing is not modelled.
- **Experimental solvers.** The legacy hybrid solver and the custom pinch solver are retained as research code, and development of both has stopped. The hybrid solver is no longer offered in the controls; it is disabled by default. The pinch solver and its Gate A results are archived on the `pinch-mvp` branch. Normal runs use Rapier only.
- **Debris representation.** Debris fragments are irregular compounds of four overlapping spheres. They do not represent angular fragments or the wedging of sharp edges. Under load, fragments can pass into the drum or hopper walls, and such fragments are reported as numerically invalid rather than as cleared debris.

## Project bundles

Export a project bundle from the web interface to get a ZIP containing `project.json`, the rotor and hopper STL files, an optional rotor collider mesh, parameters, the seed, the settled particle state, results, and replay data. Importing the bundle restores that experiment.
