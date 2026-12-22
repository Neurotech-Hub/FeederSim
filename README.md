# FeederSim

FeederSim is a browser-based mechanical design simulator for the FED4 rotary pellet dispenser. It uses Rapier 3D to simulate pellets and debris moving through a hopper and drum, and it reports singulation, debris clearance, and contact resistance for comparing hopper and drum designs.

The deployed simulator is available at [https://neurotech-hub.github.io/FeederSim/](https://neurotech-hub.github.io/FeederSim/).

## Run locally

Requirements: Node.js 20 or newer, and a desktop browser with WebAssembly, module Web Workers, and WebGL 2.

```bash
cd rapier
npm install
npm run dev
```

Open the address printed by Vite.

## Defaults

The simulator starts with 50 pellets and 100 debris fragments. Pellets use the 8-sphere collision shape, which runs faster than the 38-sphere shape. The 38-sphere shape remains available under Advanced as the detailed reference. The 8-sphere shape can penetrate the drum and hopper walls more than the 38-sphere shape.

The default reward cycle count is 4.

## Hopper and drum designs

Geometry lives in `3d/`. Each folder that contains `Drum.stl` and `Hopper.stl` appears in the Hopper and drum pair selector:

- Crowned - Loose Fit
- Crowned - Loose Heavy
- Crowned - Tight Fit
- Crowned - Tight Heavy
- Failure Mode

`3d/Pellet.stl` is shared by every design. See [3d/README.md](3d/README.md) for adding a pair and setting pair-specific options.

## Results

Each dispense cycle is reported as a successful dispense, a miss, or a double dispense. Singulation results also include pocket occupancy before release, dispensing efficiency, and motor travel per successful reward.

Debris clearance counts fragments that exit through the bottom of the hopper. Debris that entered solid geometry before reaching an outlet is reported separately as uncertain clearance. Successful rewards count only pellets that leave through the reward outlet.

Motor drive torque and contact resistance are unvalidated. They have not been compared with measurements on a printed dispenser.

## Deployment

Pushes to `main` build the static site and publish it to GitHub Pages through [.github/workflows/pages.yml](.github/workflows/pages.yml).

## More detail

[rapier/README.md](rapier/README.md) describes local commands, headless runs, model choices, and limitations.
