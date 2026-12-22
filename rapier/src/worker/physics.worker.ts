import { decodeBundle, encodeBundle, replayToJson } from "../core/bundle";
import { sha256Hex } from "../core/math";
import { mergeParams, benchmarkCases } from "../core/params";
import { crossingsCsv, rankRuns, rotateSimulation, runExperiment, settleSimulation, summarize, torqueCsv } from "../core/runner";
import { DispenserSimulation, initRapier, type InitialParticle, type SimulationGeometry } from "../core/simulation";
import { parseStl } from "../core/stl";
import type { SimulationParams } from "../core/types";
import { singulationSummary } from "../core/engineering";

function debrisOutcomeSummary(simulation: DispenserSimulation) {
  const { fragments, ...rest } = simulation.engineering.debrisOutcomes();
  void fragments;
  return rest;
}

const post = (message: unknown, transfer: Transferable[] = []) => (self as unknown as Worker).postMessage(message, transfer);

let rotorBytes: Uint8Array | null = null;
let hopperBytes: Uint8Array | null = null;
let rotorColliderBytes: Uint8Array | null = null;
let params: SimulationParams = mergeParams();
let sim: DispenserSimulation | null = null;
let geometry: SimulationGeometry | null = null;
let running = false;
let paused = true;
let speedMode: "realtime" | "max" = "max";
let stopRequested = false;
let initialParticles: InitialParticle[] | undefined;
let lastSummary: unknown = null;
let lastSnapshotSent = 0;

// Yield to queued messages between maximum-speed step chunks. Nested setTimeout(0) is clamped to 4 ms;
// a channel message is not. Real-time mode keeps setTimeout so the loop does not spin.
const yieldChannel = new MessageChannel();
let yieldResolve: (() => void) | null = null;
yieldChannel.port1.onmessage = () => {
  const resolve = yieldResolve;
  yieldResolve = null;
  resolve?.();
};
const yieldToMessages = () => new Promise<void>((resolve) => {
  yieldResolve = resolve;
  yieldChannel.port2.postMessage(null);
});

async function loadGeometry() {
  if (!rotorBytes || !hopperBytes) throw new Error("Upload both the rotor and hopper STL files.");
  const toBuffer = (bytes: Uint8Array) => bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer;
  geometry = {
    rotor: parseStl(toBuffer(rotorBytes), "rotor.stl", params.cadUnits),
    hopper: parseStl(toBuffer(hopperBytes), "hopper.stl", params.cadUnits),
    rotorId: await sha256Hex(rotorBytes),
    hopperId: await sha256Hex(hopperBytes),
    rotorColliderMesh: rotorColliderBytes ? parseStl(toBuffer(rotorColliderBytes), "rotor-collider.stl", params.cadUnits) : null,
  };
}

function particlePayload() {
  return sim?.particleDescriptions() ?? [];
}

function torqueTimeline<T extends { motorTorqueNm: number; contactResistanceTorqueNm: number; rotorAngleDeg: number; commandedAngleDeg: number; angularVelocityRadS: number }>(samples: T[]): T[] {
  const limit = 2400;
  if (samples.length <= limit) return samples.slice();
  const buckets = Math.floor(limit / 4);
  const size = samples.length / buckets;
  const out: T[] = [];
  for (let b = 0; b < buckets; b++) {
    const start = Math.floor(b * size);
    const end = Math.min(samples.length, Math.max(start + 1, Math.floor((b + 1) * size)));
    const chosen = new Set<number>([start, end - 1]);
    let maxContact = start;
    let minContact = start;
    let maxMotor = start;
    let minMotor = start;
    let maxLag = start;
    let maxSpeed = start;
    let minSpeed = start;
    const lag = (sample: T) => Math.abs(sample.commandedAngleDeg - sample.rotorAngleDeg);
    for (let i = start; i < end; i++) {
      if (lag(samples[i]) > lag(samples[maxLag])) maxLag = i;
      if (Math.abs(samples[i].angularVelocityRadS) > Math.abs(samples[maxSpeed].angularVelocityRadS)) maxSpeed = i;
      if (Math.abs(samples[i].angularVelocityRadS) < Math.abs(samples[minSpeed].angularVelocityRadS)) minSpeed = i;
      if (samples[i].contactResistanceTorqueNm > samples[maxContact].contactResistanceTorqueNm) maxContact = i;
      if (samples[i].contactResistanceTorqueNm < samples[minContact].contactResistanceTorqueNm) minContact = i;
      if (samples[i].motorTorqueNm > samples[maxMotor].motorTorqueNm) maxMotor = i;
      if (samples[i].motorTorqueNm < samples[minMotor].motorTorqueNm) minMotor = i;
    }
    chosen.add(maxContact);
    chosen.add(minContact);
    chosen.add(maxMotor);
    chosen.add(minMotor);
    chosen.add(maxLag);
    chosen.add(maxSpeed);
    chosen.add(minSpeed);
    for (const i of [...chosen].sort((a, c) => a - c)) out.push(samples[i]);
  }
  return out;
}

function debrisExits(crossings: { id: number; kind: "pellet" | "debris"; timeS: number; rotorAngleDeg: number; outlet: string }[], uncertain: Set<number>) {
  const seen = new Set<number>();
  const exits: { timeS: number; rotorAngleDeg: number }[] = [];
  for (const crossing of crossings) {
    // Debris that crosses the bottom outlet plane counts as cleared, wherever it crosses that plane.
    // Debris that entered solid geometry before reaching an outlet is uncertain clearance and is excluded.
    if (crossing.kind !== "debris" || seen.has(crossing.id) || uncertain.has(crossing.id)) continue;
    seen.add(crossing.id);
    exits.push({ timeS: crossing.timeS, rotorAngleDeg: crossing.rotorAngleDeg });
  }
  return exits;
}

function sendSnapshot(force = false) {
  if (!sim) return;
  const now = performance.now();
  if (!force && now - lastSnapshotSent < 50) return;
  lastSnapshotSent = now;
  const snap = sim.snapshot();
  const cycles = sim.phase === "rotating" || sim.phase === "finished" ? sim.cycleResults() : [];
  const current = sim;
  post(
    {
      type: "snapshot",
      snapshot: snap,
      paused,
      crossings: sim.crossings.length,
      outletCounts: sim.outletCounts(),
      cycles,
      stalls: sim.stallEvents.length,
      stallEvents: sim.stallEvents.map((event) => ({ ...event })),
      torque: torqueTimeline(sim.torqueSamples),
      debrisTotal: sim.particles.filter((particle) => particle.info.kind === "debris").length,
      debrisExits: debrisExits(
        sim.crossings,
        new Set(
          current.crossings
            .filter((crossing) => {
              if (crossing.kind !== "debris") return false;
              const entered = current.engineering.penetratedIds.get(crossing.id);
              return entered !== undefined && entered.timeS <= crossing.timeS + 1e-9;
            })
            .map((crossing) => crossing.id),
        ),
      ),
      singulation: cycles.length ? singulationSummary(sim, sim.engineering) : null,
      debrisOutcomes: sim.phase === "finished" && sim.particles.some((p) => p.info.kind === "debris") ? debrisOutcomeSummary(sim) : null,
      maxPenetrationMm: sim.maxPenetrationM * 1000,
      contactLoads: sim.contactLoads.slice(-300),
      frictionHeatmap: sim.frictionHeatmap(),
      stallActive: sim.stallEvents.length > 0,
      obstruction: sim.obstructionReport(),
      hybridEnabled: sim.hybrid !== null,
      kineticEnergy: sim.kineticEnergy(),
    },
    [snap.particles.buffer],
  );
}

async function buildSimulation() {
  await initRapier();
  await loadGeometry();
  sim?.free();
  sim = new DispenserSimulation(geometry!, params, initialParticles);
  lastSummary = null;
  post({
    type: "loaded",
    particles: particlePayload(),
    inspection: sim.inspection,
    collision: { mode: sim.rotorCollision.mode, parts: sim.rotorCollision.partCount, note: sim.rotorCollision.note, partsVertices: sim.rotorCollision.displayParts.map((p) => Array.from(p)) },
    warnings: sim.placementWarnings,
    rotorMesh: { vertices: geometry!.rotor.vertices, indices: geometry!.rotor.indices },
    hopperMesh: { vertices: geometry!.hopper.vertices, indices: geometry!.hopper.indices },
    counts: sim.bodyCounts(),
  });
  sendSnapshot(true);
}

async function loop() {
  if (running) return;
  running = true;
  let last = performance.now();
  let accumulator = 0;
  while (!paused && sim && !stopRequested) {
    const now = performance.now();
    const elapsed = (now - last) / 1000;
    last = now;
    const dt = params.timestepS;
    let steps = 0;
    if (speedMode === "realtime") {
      accumulator += Math.min(elapsed, 0.1);
      while (accumulator >= dt && steps < 400) {
        advanceOne();
        accumulator -= dt;
        steps++;
      }
    } else {
      const budgetEnd = performance.now() + 24;
      while (performance.now() < budgetEnd && !paused) {
        advanceOne();
        steps++;
      }
    }
    sendSnapshot();
    if (speedMode === "realtime") await new Promise((resolve) => setTimeout(resolve, 0));
    else await yieldToMessages();
    if (sim.phase === "finished") {
      paused = true;
      finishSummary();
    }
    if (sim.phase === "settled" && settlingRequested) {
      settlingRequested = false;
      paused = true;
      post({ type: "status", message: "Pellets settled. The settled state is saved for reuse." });
    }
  }
  running = false;
  sendSnapshot(true);
}

let settlingRequested = false;
let settleTarget = 0;

function advanceOne() {
  if (!sim) return;
  if (sim.phase === "settling") {
    sim.step();
    const done = sim.timeS >= settleTarget || (params.settleUntilRest && sim.timeS > 0.2 && sim.maxParticleSpeed() < 1e-4);
    if (done) sim.saveSettledState();
    return;
  }
  if (sim.phase === "rotating") sim.step();
  else paused = true;
}

function finishSummary() {
  if (!sim) return;
  lastSummary = summarize(sim, 0);
  post({ type: "summary", summary: lastSummary });
}

async function runBatch(request: { cases: string[]; seeds: number[]; overrides?: Partial<SimulationParams>; geometries?: { name: string; rotor: Uint8Array; hopper: Uint8Array }[] }) {
  await initRapier();
  stopRequested = false;
  const geometries = request.geometries?.length
    ? request.geometries
    : rotorBytes && hopperBytes
      ? [{ name: "current", rotor: rotorBytes, hopper: hopperBytes }]
      : [];
  if (!geometries.length) throw new Error("Load geometry before running a batch.");
  const runs: { name: string; summary: ReturnType<typeof summarize> }[] = [];
  const total = geometries.length * request.cases.length * request.seeds.length;
  let done = 0;
  for (const item of geometries) {
    const toBuffer = (bytes: Uint8Array) => bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer;
    const geom: SimulationGeometry = {
      rotor: parseStl(toBuffer(item.rotor), "rotor.stl", params.cadUnits),
      hopper: parseStl(toBuffer(item.hopper), "hopper.stl", params.cadUnits),
      rotorId: await sha256Hex(item.rotor),
      hopperId: await sha256Hex(item.hopper),
    };
    for (const caseName of request.cases) {
      const definition = benchmarkCases[caseName as keyof typeof benchmarkCases];
      for (const seed of request.seeds) {
        if (stopRequested) break;
        const runParams = mergeParams({ ...params, ...(definition?.params ?? {}), ...request.overrides, seed, recordReplay: false });
        const name = `${item.name} / ${caseName} / seed ${seed}`;
        post({ type: "batchProgress", message: `Running ${name}`, done, total });
        const result = await runExperiment(geom, runParams, {
          shouldStop: () => stopRequested,
          yieldEverySteps: 200,
          onProgress: (info) => {
            post({ type: "batchProgress", message: `${name}: ${info.phase} ${info.timeS.toFixed(2)} s`, done, total });
          },
        });
        runs.push({ name, summary: result.summary });
        result.sim.free();
        done++;
        post({ type: "batchProgress", message: `Finished ${name}`, done, total, runs: runs.map((r) => ({ name: r.name, summary: r.summary })), ranking: rankRuns(runs) });
        await new Promise((resolve) => setTimeout(resolve, 0));
      }
    }
  }
  post({ type: "batchDone", runs: runs.map((r) => ({ name: r.name, summary: r.summary })), ranking: rankRuns(runs) });
}

self.onmessage = async (event: MessageEvent) => {
  const message = event.data;
  try {
    switch (message.type) {
      case "init": {
        await initRapier();
        post({ type: "ready", rapier: "0.21.0" });
        break;
      }
      case "geometry": {
        if (message.rotor) rotorBytes = new Uint8Array(message.rotor);
        if (message.hopper) hopperBytes = new Uint8Array(message.hopper);
        if (message.rotorCollider !== undefined) rotorColliderBytes = message.rotorCollider ? new Uint8Array(message.rotorCollider) : null;
        if (message.params) params = mergeParams({ ...params, ...message.params });
        if (rotorBytes && hopperBytes) await buildSimulation();
        break;
      }
      case "params": {
        params = mergeParams({ ...params, ...message.params });
        if (sim && message.params && typeof message.params.recordReplay === "boolean") {
          sim.params.recordReplay = params.recordReplay;
        }
        if (message.rebuild && rotorBytes && hopperBytes) {
          paused = true;
          await buildSimulation();
        }
        break;
      }
      case "recordReplay": {
        params.recordReplay = Boolean(message.enabled);
        if (sim) sim.params.recordReplay = params.recordReplay;
        break;
      }
      case "settle": {
        if (!sim) await buildSimulation();
        if (!sim) break;
        if (sim.phase !== "initial") {
          await buildSimulation();
        }
        sim!.startSettling();
        settleTarget = params.settleTimeS;
        settlingRequested = true;
        paused = false;
        void loop();
        break;
      }
      case "play": {
        paused = false;
        if (sim && (sim.phase === "settled" || sim.phase === "finished") && message.continuous) {
          if (sim.phase === "finished") sim.restoreSettledState();
          sim.startRotation(message.cycles ?? params.indexes);
        }
        void loop();
        break;
      }
      case "pause":
        paused = true;
        sendSnapshot(true);
        break;
      case "step": {
        if (!sim) break;
        paused = true;
        if (sim.phase === "initial" || sim.phase === "settled") {
          if (sim.phase === "initial") sim.startSettling();
          else sim.startRotation(params.indexes);
        }
        sim.step();
        if (sim.phase === "settling" && sim.timeS >= params.settleTimeS) sim.saveSettledState();
        sendSnapshot(true);
        break;
      }
      case "dispenseOnce": {
        if (!sim) break;
        if (sim.phase === "initial") {
          post({ type: "status", message: "Settle the pellets before dispensing." });
          break;
        }
        if (sim.phase === "finished" || sim.phase === "settled") {
          if (sim.phase === "finished" && !sim.restoreSettledState()) break;
          sim.startRotation(1);
        } else if (sim.phase === "rotating") {
          sim.startRotation(Math.max(1, sim.cycleResults().length + 1));
        }
        paused = false;
        void loop();
        break;
      }
      case "continuous": {
        if (!sim) break;
        if (sim.phase === "initial") {
          post({ type: "status", message: "Settle the pellets before dispensing." });
          break;
        }
        if (sim.phase === "finished") sim.restoreSettledState();
        if (sim.phase !== "rotating") sim.startRotation(message.cycles ?? params.indexes);
        paused = false;
        void loop();
        break;
      }
      case "reset": {
        paused = true;
        if (sim && message.toSettled && sim.restoreSettledState()) {
          sendSnapshot(true);
          post({ type: "status", message: "Restored the saved settled state." });
        } else {
          initialParticles = message.clearInitial ? undefined : initialParticles;
          await buildSimulation();
        }
        break;
      }
      case "speed":
        speedMode = message.mode;
        break;
      case "restoreSettled": {
        if (message.state?.particles && sim) {
          (sim as any).settledParticleState = message.state.particles;
          sim.restoreSettledState();
          sendSnapshot(true);
        }
        break;
      }
      case "exportBundle": {
        if (!rotorBytes || !hopperBytes) throw new Error("No geometry to export.");
        const settledState = sim && (sim as any).settledParticleState ? { particles: (sim as any).settledParticleState } : undefined;
        const bytes = encodeBundle({
          params,
          geometry: { rotorFile: "geometry/rotor.stl", hopperFile: "geometry/hopper.stl", cadUnits: params.cadUnits },
          rotor: rotorBytes,
          hopper: hopperBytes,
          rotorCollider: rotorColliderBytes ?? undefined,
          settledState,
          results: sim ? summarize(sim, 0) : undefined,
          replay: sim && message.includeReplay ? replayToJson(sim.replay) : undefined,
        });
        post({ type: "bundle", bytes }, [bytes.buffer]);
        break;
      }
      case "importBundle": {
        const bundle = decodeBundle(new Uint8Array(message.bytes));
        rotorBytes = bundle.rotor;
        hopperBytes = bundle.hopper;
        rotorColliderBytes = bundle.rotorCollider ?? null;
        // Bundles saved before the hopper configuration existed used the fixed hopper and 120 Hz.
        params = bundle.params.hopperConfiguration ? bundle.params : { ...bundle.params, hopperConfiguration: "legacy", contactNaturalFrequency: bundle.params.contactNaturalFrequency ?? 120 };
        initialParticles = undefined;
        await buildSimulation();
        if (bundle.settledState && (bundle.settledState as any).particles && sim) {
          (sim as any).settledParticleState = (bundle.settledState as any).particles;
          sim.restoreSettledState();
        }
        post({
          type: "bundleImported",
          params,
          results: bundle.results,
          replay: bundle.replay,
          particles: particlePayload(),
        });
        sendSnapshot(true);
        break;
      }
      case "exportCsv": {
        if (!sim) break;
        post({ type: "csv", torque: torqueCsv(sim), crossings: crossingsCsv(sim), results: summarize(sim, 0), replay: replayToJson(sim.replay) });
        break;
      }
      case "replay": {
        if (!sim) break;
        post({ type: "replayData", replay: replayToJson(sim.replay), particles: particlePayload() });
        break;
      }
      case "batch":
        paused = true;
        await runBatch(message);
        break;
      case "stopBatch":
        stopRequested = true;
        break;
      default:
        break;
    }
  } catch (error) {
    post({ type: "error", message: error instanceof Error ? error.message : String(error) });
  }
};

void settleSimulation;
void rotateSimulation;
