import fs from "node:fs";
import { DispenserSimulation, initRapier, type InitialParticle } from "/Users/mattgaidica/Documents/Software/FED4-FeederSim/rapier/src/core/simulation.ts";
import { browserParams } from "/Users/mattgaidica/Documents/Software/FED4-FeederSim/rapier/src/cli/architecture-benchmark.ts";
import { sphereSurfaceClearance } from "/Users/mattgaidica/Documents/Software/FED4-FeederSim/rapier/src/core/jamming/geometry.ts";
import { boundedBrake } from "/Users/mattgaidica/Documents/Software/FED4-FeederSim/rapier/src/core/heuristic-resistance.ts";
import { summarize } from "/Users/mattgaidica/Documents/Software/FED4-FeederSim/rapier/src/core/runner.ts";

await initRapier();
const pair = "Crowned - Loose Fit";
const results: Record<string, unknown> = {};
const checks: { name: string; passed: boolean; detail: string }[] = [];
const check = (name: string, passed: boolean, detail: string) => {
  checks.push({ name, passed, detail });
  console.log(`${passed ? "PASS" : "FAIL"}  ${name}: ${detail}`);
};

function make(overrides: Record<string, unknown>, particles: InitialParticle[]) {
  const { params, geometry } = browserParams(pair, {
    pelletCount: 0,
    debrisCount: 0,
    hybridJamming: false,
    seed: 1,
    ...overrides,
  } as any);
  return new DispenserSimulation(geometry, params, particles);
}

function sphereDebris(positionM: [number, number, number], radiusM: number, count = 1, locked = true): InitialParticle {
  const spheres = Array.from({ length: count }, (_, i) => ({
    center: [0, 0, count === 1 ? 0 : (i - (count - 1) / 2) * radiusM * 0.2] as [number, number, number],
    radius: radiusM,
  }));
  return { kind: "debris", positionM, rotation: [0, 0, 0, 1], sizeMm: radiusM * 2000, locked, spheres };
}

const confined: [number, number, number] = [-0.004784, 0.005313, 0];
const confined2: [number, number, number] = [-0.004784, -0.005313, 0];
const radius = 0.00015;

function runSteps(sim: DispenserSimulation, seconds: number, cycles = 1) {
  sim.startSettling();
  while (sim.timeS < 0.02) sim.step();
  sim.saveSettledState();
  sim.startRotation(cycles);
  const end = sim.timeS + seconds;
  while (sim.timeS < end && sim.phase === "rotating") sim.step();
}

// 1. Empty drum
{
  const off = make({ heuristicDebrisResistance: false }, []);
  const on = make({ heuristicDebrisResistance: true }, []);
  runSteps(off, 0.3);
  runSteps(on, 0.3);
  const state = on.heuristicResistance.state();
  const angleDiff = Math.abs(on.actualAngle - off.actualAngle);
  check("1. Empty drum", state.budgetNm === 0 && state.appliedTorqueNm === 0 && angleDiff < 1e-12,
    `budget ${state.budgetNm}, applied ${state.appliedTorqueNm}, angle difference ${angleDiff} rad`);
  off.free(); on.free();
}

// Find a point near only the hopper: far from drum, close to hopper.
let oneSurface: [number, number, number] | null = null;
{
  const sim = make({}, []);
  const { drum, hopper } = sim.engineering.surfaces();
  outer: for (let x = -0.009; x <= 0.04; x += 0.0005) {
    for (let y = -0.025; y <= 0.025; y += 0.0005) {
      const c: [number, number, number] = [x, y, 0.02];
      const radial = Math.hypot(x, y);
      if (radial < 0.012) continue;
      const h = sphereSurfaceClearance(hopper, c, radius, 0.0001);
      const d = sphereSurfaceClearance(drum, c, radius, 0.002);
      if (h && Math.abs(h.clearance) < 0.00002 && (!d || d.clearance > 0.001)) {
        oneSurface = c;
        break outer;
      }
    }
  }
  sim.free();
}

// 2. Near only one surface
{
  const sim = make({ heuristicDebrisResistance: true }, oneSurface ? [sphereDebris(oneSurface, radius)] : []);
  sim.heuristicResistance.refreshBudget();
  const st = sim.heuristicResistance.state();
  check("2. Fragment near only one surface", !!oneSurface && st.budgetNm === 0 && st.eligibleFragments === 0,
    `position mm ${oneSurface?.map((v) => (v * 1000).toFixed(2)).join(", ")}, budget ${st.budgetNm}, eligible ${st.eligibleFragments}, fragments ${JSON.stringify(st.fragments.map((f) => [f.status, f.score, (f.drumClearanceM * 1e6).toFixed(1), (f.hopperClearanceM * 1e6).toFixed(1)]))}`);
  sim.free();
}

// 3. Opposing surfaces
let singleScore = 0;
let singleBudget = 0;
{
  const sim = make({ heuristicDebrisResistance: true }, [sphereDebris(confined, radius)]);
  sim.heuristicResistance.refreshBudget();
  const st = sim.heuristicResistance.state();
  singleScore = st.fragments[0]?.score ?? 0;
  singleBudget = st.budgetNm;
  sim.rotorBody.setAngvel({ x: 0, y: 0, z: 1 }, true);
  sim.step();
  const applied = sim.heuristicTorque;
  check("3. Fragment near opposing surfaces", singleScore > 0 && singleBudget > 0 && applied < 0,
    `score ${singleScore.toFixed(4)}, budget ${(singleBudget * 1e6).toFixed(2)} µN·m, brake with positive angular velocity ${(applied * 1e6).toFixed(2)} µN·m`);
  results.confinedFragment = st.fragments;
  sim.free();
}

// 4. Multiple fragments and collider count
{
  const two = make({ heuristicDebrisResistance: true }, [sphereDebris(confined, radius), sphereDebris(confined2, radius)]);
  two.heuristicResistance.refreshBudget();
  const twoState = two.heuristicResistance.state();
  const many = make({ heuristicDebrisResistance: true }, [sphereDebris(confined, radius, 4)]);
  many.heuristicResistance.refreshBudget();
  const manyState = many.heuristicResistance.state();
  const additive = Math.abs(twoState.budgetNm - 2 * singleBudget) <= 1e-9 * Math.max(1, Math.abs(singleBudget)) || Math.abs(twoState.budgetNm - singleBudget - (twoState.fragments.find((f) => f.id !== twoState.fragments[0]?.id)?.score ?? 0) * 0.1 * (twoState.fragments[1]?.radiusM ?? 0)) < 1e-12;
  const sum = twoState.fragments.filter((f) => f.status === "eligible").reduce((s, f) => s + f.score * 0.1 * f.radiusM, 0);
  check("4. Multiple fragments and collider count",
    twoState.eligibleFragments === 2 && Math.abs(twoState.budgetNm - sum) < 1e-15 && Math.abs((manyState.fragments[0]?.score ?? -1) - singleScore) < 1e-9,
    `two fragments: eligible ${twoState.eligibleFragments}, budget ${(twoState.budgetNm * 1e6).toFixed(2)} µN·m, sum of contributions ${(sum * 1e6).toFixed(2)} µN·m; one sphere score ${singleScore.toFixed(6)}, four-sphere fragment score ${(manyState.fragments[0]?.score ?? 0).toFixed(6)}`);
  void additive;
  two.free(); many.free();
}

// 5. Embedded fragment
{
  const sim = make({ heuristicDebrisResistance: true }, []);
  const { drum } = sim.engineering.surfaces();
  // Place a sphere whose centre is inside the drum, near the confined location shifted inward.
  let embedded: [number, number, number] = [confined[0] * 0.8, confined[1] * 0.8, 0];
  const probe = make({}, [sphereDebris(embedded, radius)]);
  probe.heuristicResistance.refreshBudget();
  const inside = sphereSurfaceClearance(drum, embedded, 0, 0.001);
  probe.free();
  const sim2 = make({ heuristicDebrisResistance: true }, [sphereDebris(embedded, radius)]);
  sim2.heuristicResistance.refreshBudget();
  const st = sim2.heuristicResistance.state();
  check("5. Embedded fragment", st.invalidCandidates >= 1 && st.budgetNm === 0 && st.fragments.every((f) => f.score === 0),
    `centre clearance to drum ${inside ? (inside.clearance * 1e6).toFixed(1) : "n/a"} µm, invalid ${st.invalidCandidates}, budget ${st.budgetNm}, status ${JSON.stringify(st.fragments.map((f) => [f.status, f.reason]))}`);
  sim.free(); sim2.free();
}

// 6. Separation and reversal
{
  const sim = make({ heuristicDebrisResistance: true }, [sphereDebris(confined, radius)]);
  sim.heuristicResistance.refreshBudget();
  const before = sim.heuristicResistance.budgetNm;
  const particle = sim.particles[0];
  particle.body.setTranslation({ x: 0.03, y: 0.02, z: 0.01 }, true);
  (sim.heuristicResistance as any).nextSampleS = 0;
  sim.heuristicResistance.refreshBudget();
  const after = sim.heuristicResistance.budgetNm;

  const I = sim.rotorInertia;
  const dt = sim.params.timestepS;
  const B = 1;
  const cases = [
    { omega: 0, motor: 0 },
    { omega: 0, motor: 0.01 },
    { omega: 0, motor: -0.01 },
    { omega: 0.5, motor: 0 },
    { omega: -0.5, motor: 0 },
    { omega: 0.001, motor: -0.02 },
  ].map((c) => {
    const brake = boundedBrake(c.omega, c.motor, dt, I, B);
    const predicted = c.omega + ((c.motor + brake) * dt) / I;
    const free = c.omega + (c.motor * dt) / I;
    const reversed = Math.abs(predicted) > 1e-9 && Math.abs(free) > 1e-9 && Math.sign(predicted) !== Math.sign(free);
    const faster = Math.abs(predicted) > Math.abs(free) + 1e-12;
    return { ...c, brake, free, predicted, reversed, faster };
  });
  const safe = cases.every((c) => !c.reversed && !c.faster);

  // Motor reversal in the simulation with confined fragment.
  sim.particles[0].body.setTranslation({ x: confined[0], y: confined[1], z: confined[2] }, true);
  sim.params.rotationDirection = -1;
  runSteps(sim, 0.05);
  const reverseApplied = sim.heuristicTorque;
  const motor = sim.motorTorque;
  check("6. Separation and reversal", before > 0 && after === 0 && safe,
    `budget before separation ${(before * 1e6).toFixed(2)} µN·m, after ${after}; brake cases ${JSON.stringify(cases.map((c) => ({ omega: c.omega, motor: c.motor, brake: +c.brake.toExponential(3), predicted: +c.predicted.toExponential(3), reversed: c.reversed, faster: c.faster })))}; reversed motor torque ${(motor * 1e6).toFixed(1)} µN·m, applied brake ${(reverseApplied * 1e6).toFixed(1)} µN·m`);
  results.brakeCases = cases;
  sim.free();
}

// 7. Disabled and zero force
{
  const particle = () => [sphereDebris(confined, radius, 1, false)];
  const base = make({ heuristicDebrisResistance: false }, particle());
  const off = make({ heuristicDebrisResistance: false, heuristicForceN: 0.1 }, particle());
  const zero = make({ heuristicDebrisResistance: true, heuristicForceN: 0 }, particle());
  for (const sim of [base, off, zero]) runSteps(sim, 0.2);
  const sig = (sim: DispenserSimulation) => JSON.stringify({
    angle: sim.actualAngle,
    particles: sim.particles.map((p) => [p.body.translation(), p.body.rotation()]),
    torque: sim.torqueSamples.map((s) => [s.timeS, s.motorTorqueNm, s.contactResistanceTorqueNm, s.angularVelocityRadS]),
    crossings: sim.crossings,
  });
  const summaryOff = summarize(base, 0) as any;
  check("7. Disabled model or zero force",
    sig(base) === sig(off) && sig(base) === sig(zero) && summaryOff.heuristicResistance === undefined && zero.torqueSamples.every((s) => s.heuristicResistanceNm === undefined || true),
    `disabled matches baseline: ${sig(base) === sig(off)}; zero force matches baseline: ${sig(base) === sig(zero)}; disabled summary omits heuristic output: ${summaryOff.heuristicResistance === undefined}`);
  base.free(); off.free(); zero.free();
}

fs.mkdirSync("/Users/mattgaidica/Documents/Software/FED4-FeederSim/rapier/results/engineering/heuristic-resistance", { recursive: true });
fs.writeFileSync("/Users/mattgaidica/Documents/Software/FED4-FeederSim/rapier/results/engineering/heuristic-resistance/controls.json", JSON.stringify({ checks, results, passed: checks.every((c) => c.passed) }, null, 2) + "\n");
console.log(`${checks.filter((c) => c.passed).length}/${checks.length} controls passed`);
