import fs from "node:fs";
import path from "node:path";
import { collisionGroups, collisionGroupsInteract } from "../core/collision-groups";
import { mergeParams } from "../core/params";
import { rotateSimulation, settleSimulation } from "../core/runner";
import { DispenserSimulation, initRapier } from "../core/simulation";
import { parseStl } from "../core/stl";
import type { SimulationParams } from "../core/types";

/**
 * Automated regression checks for every Hopper and Drum pair in ../3d:
 * - collision groups exclude direct drum-hopper collision and preserve particle interactions;
 * - an empty-drum simulation completes its rotation without stalling, lagging, or drum-hopper contact forces;
 * - a simulation with pellets and debris records contact forces between particles and both the drum and hopper;
 * - contact-force events are compared with contact-manifold impulses.
 */

const root = path.resolve(path.dirname(new URL(import.meta.url).pathname), "../..");
const partsRoot = path.resolve(root, "../3d");
const outDir = path.join(root, "results", "regression");
fs.mkdirSync(outDir, { recursive: true });

const checks: { name: string; passed: boolean; details: unknown }[] = [];
function record(name: string, passed: boolean, details: unknown) {
  checks.push({ name, passed, details });
  console.log(`${passed ? "PASS" : "FAIL"}  ${name}`);
}

function readMesh(file: string) {
  const bytes = fs.readFileSync(file);
  return parseStl(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer, path.basename(file), "mm");
}

function pairs() {
  const list: { name: string; drum: string; hopper: string; settings: Partial<SimulationParams> }[] = [];
  for (const entry of fs.readdirSync(partsRoot, { withFileTypes: true })) {
    if (!entry.isDirectory() || entry.name === "collision") continue;
    const folder = path.join(partsRoot, entry.name);
    const configPath = path.join(folder, "pair.json");
    const config = fs.existsSync(configPath) ? JSON.parse(fs.readFileSync(configPath, "utf8")) : {};
    const drum = path.join(folder, typeof config.drum === "string" ? config.drum : "Drum.stl");
    const hopper = path.join(folder, typeof config.hopper === "string" ? config.hopper : "Hopper.stl");
    if (!fs.existsSync(drum) || !fs.existsSync(hopper)) continue;
    list.push({ name: entry.name, drum, hopper, settings: config.settings ?? {} });
  }
  return list.sort((a, b) => a.name.localeCompare(b.name));
}

async function runPair(pair: ReturnType<typeof pairs>[number], pelletCount: number, debrisCount: number) {
  const params = mergeParams({ ...pair.settings, pelletCount, debrisCount, recordReplay: false, forceCrossCheck: true, contactLoadSampleHz: 0 });
  const sim = new DispenserSimulation(
    {
      rotor: readMesh(pair.drum),
      hopper: readMesh(pair.hopper),
      rotorId: `${pair.name}:drum:${pelletCount}:${debrisCount}`,
      hopperId: `${pair.name}:hopper`,
    },
    params,
  );
  await settleSimulation(sim);
  sim.startRotation(1);
  let maxLag = 0;
  let peakResistance = 0;
  while (sim.phase === "rotating" && sim.timeS < 6) {
    sim.step();
    if (sim.phase === "rotating" || sim.phase === "finished") {
      maxLag = Math.max(maxLag, Math.abs(sim.commandedAngle - sim.actualAngle) * 180 / Math.PI);
      peakResistance = Math.max(peakResistance, sim.contactResistanceTorque);
    }
  }
  const result = {
    finalAngleDeg: +((sim.actualAngle * 180) / Math.PI).toFixed(2),
    commandedAngleDeg: +((sim.commandedAngle * 180) / Math.PI).toFixed(2),
    stalls: sim.stallEvents.length,
    maxLagDeg: +maxLag.toFixed(2),
    peakResistanceMicroNm: +(peakResistance * 1e6).toFixed(1),
    maxPenetrationMm: +(sim.maxPenetrationM * 1000).toFixed(4),
    groups: {
      drum: sim.rotorColliders.map((c) => "0x" + c.collisionGroups().toString(16).padStart(8, "0")),
      hopper: sim.hopperColliders.map((c) => "0x" + c.collisionGroups().toString(16).padStart(8, "0")),
      particles: [...new Set(sim.particles.flatMap((p) => p.colliders.map((c) => "0x" + c.collisionGroups().toString(16).padStart(8, "0"))))],
    },
    forceCrossCheck: sim.forceCrossCheckReport(),
    forceEvents: {
      drumHopper: sim.forceCrossCheck.drumHopper.eventsWithForce,
      drumParticle: sim.forceCrossCheck.drumParticle.eventsWithForce,
      hopperParticle: sim.forceCrossCheck.hopperParticle.eventsWithForce,
      particleParticle: sim.forceCrossCheck.particleParticle.eventsWithForce,
    },
  };
  sim.free();
  return result;
}

await initRapier();

const interactions = {
  drumHopper: collisionGroupsInteract(collisionGroups.drum, collisionGroups.hopper),
  drumPelletOrDebris: collisionGroupsInteract(collisionGroups.drum, collisionGroups.particle),
  hopperPelletOrDebris: collisionGroupsInteract(collisionGroups.hopper, collisionGroups.particle),
  particleParticle: collisionGroupsInteract(collisionGroups.particle, collisionGroups.particle),
  drumBlocker: collisionGroupsInteract(collisionGroups.drum, collisionGroups.blocker),
  hopperBlocker: collisionGroupsInteract(collisionGroups.hopper, collisionGroups.blocker),
};
record(
  "Collision groups: drum and hopper do not collide directly; pellets and debris collide with both and with each other; blocker collides with the drum",
  !interactions.drumHopper && interactions.drumPelletOrDebris && interactions.hopperPelletOrDebris && interactions.particleParticle && interactions.drumBlocker,
  interactions,
);

const clearanceFile = path.join(root, "results", "clearance", "clearance.json");
if (fs.existsSync(clearanceFile)) {
  const clearance = JSON.parse(fs.readFileSync(clearanceFile, "utf8"));
  record(
    "Geometric clearance: every imported pair stays separated from its hopper through a full rotation",
    clearance.passed === true,
    clearance.pairs.map((p: any) => ({
      name: p.name,
      clear: p.clear,
      minimumDistanceMm: p.minimumDistanceMm,
      minimumDistanceAngleDeg: p.minimumDistanceAngleDeg,
      anglesWithIntersection: p.anglesWithIntersection,
      drumSha256: p.drumSha256,
      hopperSha256: p.hopperSha256,
    })),
  );
} else {
  record("Geometric clearance: clearance report exists", false, { expected: clearanceFile, hint: "Run npm run check:clearance" });
}

for (const pair of pairs()) {
  const empty = await runPair(pair, 0, 0);
  const emptyPassed =
    Math.abs(empty.finalAngleDeg - empty.commandedAngleDeg) < 1 &&
    empty.stalls === 0 &&
    empty.maxLagDeg < 2 &&
    empty.forceEvents.drumHopper === 0;
  record(`${pair.name}: empty drum completes the rotation without a stall, lag, or drum-hopper contact force`, emptyPassed, empty);

  const loaded = await runPair(pair, 15, 5);
  const loadedPassed = loaded.forceEvents.drumParticle > 0 && loaded.forceEvents.hopperParticle > 0 && loaded.forceEvents.drumHopper === 0;
  record(
    `${pair.name}: 15 pellets and 5 debris fragments produce contact forces with the drum and with the hopper, and none directly between drum and hopper`,
    loadedPassed,
    loaded,
  );
}

const report = {
  generated: new Date().toISOString(),
  passed: checks.every((c) => c.passed),
  forceCrossCheckNote:
    "Contact-force events report forces applied by the solver. Each event is compared with the contact-manifold impulses of the same collider pair. A nonzero event force with zero manifold impulse means the manifold impulse query did not show that force.",
  checks,
};
fs.writeFileSync(path.join(outDir, "regression.json"), JSON.stringify(report, null, 2));
console.log(`Regression report: ${path.join(outDir, "regression.json")}`);
if (!report.passed) process.exitCode = 1;
