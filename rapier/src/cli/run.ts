import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { decodeBundle, encodeBundle, replayToJson } from "../core/bundle";
import { sha256Hex } from "../core/math";
import { benchmarkCases, mergeParams } from "../core/params";
import { crossingsCsv, rankRuns, runExperiment, summarize, torqueCsv } from "../core/runner";
import { type InitialParticle } from "../core/simulation";
import { parseStl } from "../core/stl";
import type { SimulationParams } from "../core/types";

function arg(name: string, fallback?: string): string | undefined {
  const index = process.argv.indexOf(`--${name}`);
  if (index >= 0 && process.argv[index + 1] && !process.argv[index + 1].startsWith("--")) return process.argv[index + 1];
  return fallback;
}
function flag(name: string) {
  return process.argv.includes(`--${name}`);
}

function readMesh(file: string, units: SimulationParams["cadUnits"]) {
  const bytes = fs.readFileSync(file);
  const buffer = bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer;
  return { bytes, mesh: parseStl(buffer, path.basename(file), units) };
}

async function main() {
  const root = path.resolve(path.dirname(new URL(import.meta.url).pathname), "../..");
  const projectRoot = path.resolve(root, "..");
  let rotorFile = path.resolve(arg("rotor", path.join(projectRoot, "3d/Drum.stl"))!);
  let hopperFile = path.resolve(arg("hopper", path.join(projectRoot, "3d/Hopper.stl"))!);
  let overrides: Partial<SimulationParams> = {};
  const bundleFile = arg("bundle");
  if (bundleFile) {
    const bundle = decodeBundle(fs.readFileSync(bundleFile));
    const directory = path.join(os.tmpdir(), `fed4-bundle-${Date.now()}`);
    fs.mkdirSync(directory, { recursive: true });
    rotorFile = path.join(directory, "rotor.stl");
    hopperFile = path.join(directory, "hopper.stl");
    fs.writeFileSync(rotorFile, bundle.rotor);
    fs.writeFileSync(hopperFile, bundle.hopper);
    overrides = bundle.params;
  }
  const caseName = arg("case");
  if (caseName) {
    const definition = benchmarkCases[caseName as keyof typeof benchmarkCases];
    if (!definition) throw new Error(`Unknown case ${caseName}. Available: ${Object.keys(benchmarkCases).join(", ")}`);
    overrides = { ...overrides, ...definition.params };
  }
  const paramsFile = arg("params");
  if (paramsFile) overrides = { ...overrides, ...JSON.parse(fs.readFileSync(paramsFile, "utf8")) };
  const numeric: (keyof SimulationParams)[] = ["pelletCount", "debrisCount", "indexes", "timestepS", "solverIterations", "torqueLimitNm", "settleTimeS", "indexAngleDeg", "pelletRingCount", "motorSpeedRpm"];
  for (const key of numeric) {
    const value = arg(key.replace(/[A-Z]/g, (c) => `-${c.toLowerCase()}`));
    if (value !== undefined) (overrides as any)[key] = Number(value);
  }
  const collider = arg("rotor-collider");
  if (collider) overrides.rotorCollider = collider as SimulationParams["rotorCollider"];
  if (flag("no-replay")) overrides.recordReplay = false;

  const seeds = (arg("seeds", arg("seed", String(overrides.seed ?? 1))) ?? "1").split(",").map(Number);
  const outDir = path.resolve(arg("out", path.join(root, "results", caseName ?? "run"))!);
  fs.mkdirSync(outDir, { recursive: true });

  const initialParticles: InitialParticle[] | undefined = undefined;

  const base = mergeParams(overrides);
  const rotor = readMesh(rotorFile, base.cadUnits);
  const hopper = readMesh(hopperFile, base.cadUnits);
  const geometry = {
    rotor: rotor.mesh,
    hopper: hopper.mesh,
    rotorId: `${path.basename(rotorFile)} sha256:${await sha256Hex(rotor.bytes)}`,
    hopperId: `${path.basename(hopperFile)} sha256:${await sha256Hex(hopper.bytes)}`,
  };
  const hardware = {
    cpu: os.cpus()[0]?.model,
    cores: os.cpus().length,
    memoryGiB: Number((os.totalmem() / 2 ** 30).toFixed(1)),
    platform: `${os.platform()} ${os.release()} ${os.arch()}`,
    node: process.version,
  };
  const runs: { name: string; summary: ReturnType<typeof summarize> }[] = [];
  for (const seed of seeds) {
    const params = mergeParams({ ...base, seed });
    const name = `seed-${seed}`;
    console.log(`Running ${caseName ?? "custom"} ${name}: ${params.pelletCount} pellets, ${params.debrisCount} debris, ${params.indexes} cycles`);
    let lastPrint = 0;
    const { sim, summary } = await runExperiment(geometry, params, {
      initialParticles,
      yieldEverySteps: 2000,
      onProgress: (info) => {
        const now = Date.now();
        if (now - lastPrint > 5000) {
          lastPrint = now;
          console.log(`  ${info.phase}: simulated ${info.timeS.toFixed(2)} s`);
        }
      },
    });
    const directory = path.join(outDir, name);
    fs.mkdirSync(directory, { recursive: true });
    const withHardware = { ...summary, hardware, case: caseName ?? "custom", initialConditions: "seeded placement" };
    fs.writeFileSync(path.join(directory, "results.json"), JSON.stringify(withHardware, null, 2));
    fs.writeFileSync(path.join(directory, "torque.csv"), torqueCsv(sim));
    fs.writeFileSync(path.join(directory, "outlet_crossings.csv"), crossingsCsv(sim));
    if (params.recordReplay) fs.writeFileSync(path.join(directory, "replay.json"), JSON.stringify(replayToJson(sim.replay)));
    if (flag("bundle")) {
      fs.writeFileSync(
        path.join(directory, "project.zip"),
        encodeBundle({
          params,
          geometry: { rotorFile: "geometry/rotor.stl", hopperFile: "geometry/hopper.stl", cadUnits: params.cadUnits },
          rotor: rotor.bytes,
          hopper: hopper.bytes,
          results: withHardware,
          replay: params.recordReplay ? replayToJson(sim.replay) : undefined,
        }),
      );
    }
    runs.push({ name, summary: withHardware });
    console.log(
      `  wall ${summary.timing.wallTimeS.toFixed(1)} s, simulated ${summary.timing.simulatedTimeS.toFixed(2)} s, ` +
        `${summary.timing.iterationsPerSecond.toFixed(0)} steps/s, single ${summary.results.singlePelletRewards}, missed ${summary.results.missedRewards}, ` +
        `multiple ${summary.results.multiplePelletCycles}, stalls ${summary.results.stalledCycles}, peak resistance ${(summary.torque.peakContactResistanceTorqueNm * 1e6).toFixed(1)} µN·m, ` +
        `max penetration ${summary.results.maxPenetrationMm.toFixed(4)} mm, balance error ${summary.massBalance.balanceErrorMg.toExponential(2)} mg`,
    );
    sim.free();
  }
  const ranking = rankRuns(runs);
  fs.writeFileSync(path.join(outDir, "batch.json"), JSON.stringify({ hardware, ranking, runs: runs.map((r) => ({ name: r.name, summary: r.summary })) }, null, 2));
  console.log(`Results written to ${outDir}`);
}

main().catch((error) => {
  console.error(error);
  process.exit(1);
});
