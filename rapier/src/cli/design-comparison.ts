/**
 * Comparative design evaluation with Rapier only.
 * Every design receives the same particle counts, material parameters, motor command and seed.
 *
 *   npx tsx src/cli/design-comparison.ts --mode screening --out results/engineering/screening
 *   npx tsx src/cli/design-comparison.ts --mode expanded --designs "Crowned - Loose Fit" --out results/engineering/expanded
 *
 * Screening: seed 1, one cycle, 150 pellets and 100 debris fragments.
 * Expanded: seeds 1-3, three consecutive cycles, and 15, 50 and 150 pellets, each with 100 debris fragments.
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { DispenserSimulation, initRapier } from "../core/simulation";
import { summarize } from "../core/runner";
import { browserParams } from "./architecture-benchmark";
import type { SimulationParams } from "../core/types";

const ALL_DESIGNS = ["Failure Mode", "Crowned - Loose Fit", "Crowned - Loose Heavy", "Crowned - Tight Fit", "Crowned - Tight Heavy"];

function arg(name: string, fallback: string) {
  const i = process.argv.indexOf(`--${name}`);
  return i >= 0 ? process.argv[i + 1] : fallback;
}

interface Row {
  design: string;
  pellets: number;
  debris: number;
  seed: number;
  cycles: number;
  pelletCollider: string;
  timestepS: number;
  wallTimeS: number;
  /** True when the run was stopped at the wall-clock limit. Its outcomes are incomplete. */
  exceededLimit: boolean;
  runtime: string;
  singlePelletSuccess: string;
  dispensingEfficiency: number | null;
  misses: number;
  doubleDispenses: number;
  pocketOccupancy: (number | null)[];
  motorTravelDegPerSuccessfulReward: number | null;
  debrisRecovery: string;
  debrisRecoveryMassMg: number;
  rewardContamination: number;
  rewardContaminationMassMg: number;
  interfaceRetention: number;
  interfaceRetentionMassMg: number;
  retainedInHopper: number;
  invalidDebris: number;
  invalidDebrisMassMg: number;
  debrisBySize: unknown;
}

function table(rows: Row[], designs: string[]): string {
  const lines = [
    "| Design | Fill, pellets | Seeds | Single-pellet success | Debris recovery | Reward contamination | Interface retention | Invalid debris | Runtime |",
    "| --- | --- | --- | --- | --- | --- | --- | --- | --- |",
  ];
  const fills = [...new Set(rows.map((r) => r.pellets))].sort((a, b) => a - b);
  for (const design of designs) {
    for (const fill of fills) {
      const group = rows.filter((r) => r.design === design && r.pellets === fill);
      if (!group.length) continue;
      if (group.some((r) => r.exceededLimit)) {
        lines.push(`| ${design} | ${fill} | ${group.map((r) => r.seed).join(", ")} | incomplete | incomplete | incomplete | incomplete | incomplete | >${group[0].runtime.replace(">", "").replace(" s", "")} s |`);
        continue;
      }
      const sum = (f: (r: Row) => number) => group.reduce((s, r) => s + f(r), 0);
      const attempted = sum((r) => r.cycles);
      const success = group.reduce((s, r) => s + Number(r.singlePelletSuccess.split("/")[0]), 0);
      const debris = sum((r) => r.debris);
      const pct = (n: number, d: number) => (d ? `${((100 * n) / d).toFixed(1)}%` : "—");
      const recovery = sum((r) => Number(r.debrisRecovery.split("/")[0]));
      lines.push(
        `| ${design} | ${fill} | ${group.map((r) => r.seed).join(", ")} | ${success}/${attempted} (${pct(success, attempted)}) | ${recovery}/${debris} (${pct(recovery, debris)}) | ${sum((r) => r.rewardContamination)} | ${sum((r) => r.interfaceRetention)}/${debris} (${pct(sum((r) => r.interfaceRetention), debris)}) | ${sum((r) => r.invalidDebris)} | ${group.length === 1 ? group[0].runtime : `${sum((r) => r.wallTimeS).toFixed(1)} s`} |`,
      );
    }
  }
  return lines.join("\n") + "\n";
}

async function main() {
  await initRapier();
  const mode = arg("mode", "screening");
  const designs = arg("designs", ALL_DESIGNS.join(";")).split(";").map((s) => s.trim()).filter(Boolean);
  const out = path.resolve(arg("out", `results/engineering/${mode}`));
  const pelletCollider = arg("pellet-collider", "spheres-38") as SimulationParams["pelletCollider"];
  const seeds = mode === "expanded" ? arg("seeds", "1,2,3").split(",").map(Number) : [Number(arg("seeds", "1"))];
  const fills = mode === "expanded" ? arg("fills", "15,50,150").split(",").map(Number) : [Number(arg("fills", "150"))];
  const cycles = mode === "expanded" ? Number(arg("cycles", "3")) : Number(arg("cycles", "1"));
  const debris = Number(arg("debris", "100"));
  // Stop each simulation at this wall-clock limit and record its runtime as exceeding the limit.
  const limitS = Number(arg("limit-s", "120"));
  fs.mkdirSync(out, { recursive: true });
  const rows: Row[] = [];
  const rowsFile = path.join(out, "runs.json");
  if (fs.existsSync(rowsFile) && arg("resume", "1") === "1") rows.push(...(JSON.parse(fs.readFileSync(rowsFile, "utf8")) as Row[]));

  for (const design of designs) {
    for (const pellets of fills) {
      for (const seed of seeds) {
        if (rows.some((r) => r.design === design && r.pellets === pellets && r.seed === seed && r.cycles === cycles && r.pelletCollider === pelletCollider)) continue;
        const { params, geometry } = browserParams(design, {
          pelletCount: pellets,
          debrisCount: debris,
          seed,
          settleTimeS: 0.5,
          hybridJamming: false,
          pelletCollider,
          indexes: cycles,
        });
        const started = performance.now();
        const overLimit = () => (performance.now() - started) / 1000 > limitS;
        const sim = new DispenserSimulation(geometry, params);
        sim.startSettling();
        while (sim.timeS < params.settleTimeS - 1e-12 && !overLimit()) sim.step();
        sim.saveSettledState();
        sim.startRotation(cycles);
        while (sim.phase === "rotating" && !overLimit()) sim.step();
        const wallTimeS = (performance.now() - started) / 1000;
        const exceededLimit = sim.phase !== "finished" && wallTimeS > limitS;
        const summary = summarize(sim, wallTimeS);
        const d = summary.debrisOutcomes;
        const s = summary.singulation;
        const row: Row = {
          design,
          pellets,
          debris,
          seed,
          cycles: s.attemptedCycles,
          pelletCollider: pelletCollider ?? "spheres-38",
          timestepS: params.timestepS,
          wallTimeS,
          exceededLimit,
          runtime: exceededLimit ? `>${limitS} s` : `${wallTimeS.toFixed(1)} s`,
          singlePelletSuccess: exceededLimit ? "incomplete" : `${s.successfulDispenses}/${s.attemptedCycles}`,
          dispensingEfficiency: s.dispensingEfficiency,
          misses: s.misses,
          doubleDispenses: s.doubleDispenses,
          pocketOccupancy: s.cycles.map((c) => c.pocketOccupancy),
          motorTravelDegPerSuccessfulReward: s.motorTravelDegPerSuccessfulReward,
          debrisRecovery: `${d.cleared.count}/${d.total.count}`,
          debrisRecoveryMassMg: d.cleared.massMg,
          rewardContamination: d.outcomes.rewardOutlet.count,
          rewardContaminationMassMg: d.outcomes.rewardOutlet.massMg,
          interfaceRetention: d.outcomes.interface.count,
          interfaceRetentionMassMg: d.outcomes.interface.massMg,
          retainedInHopper: d.outcomes.hopper.count,
          invalidDebris: d.outcomes.invalid.count,
          invalidDebrisMassMg: d.outcomes.invalid.massMg,
          debrisBySize: d.bySize,
        };
        rows.push(row);
        const slug = design.toLowerCase().replace(/[^a-z0-9]+/g, "-");
        fs.writeFileSync(
          path.join(out, `${slug}-p${pellets}-s${seed}-c${cycles}-${row.pelletCollider}.json`),
          JSON.stringify({ generated: new Date().toISOString(), row, singulation: s, debrisOutcomes: d, outletCounts: summary.outletCounts, massBalance: summary.massBalance, cycles: summary.cycles }, null, 2) + "\n",
        );
        fs.writeFileSync(rowsFile, JSON.stringify(rows, null, 2) + "\n");
        const tableDesigns = [...ALL_DESIGNS, ...rows.map((r) => r.design)].filter((d, i, all) => all.indexOf(d) === i && rows.some((r) => r.design === d));
        fs.writeFileSync(path.join(out, "comparison.md"), `# Design comparison (${mode})\n\nPellet collider: ${pelletCollider}. Debris fragments per run: ${debris}. Consecutive cycles per run: ${cycles}.\n\n${table(rows, tableDesigns)}`);
        console.log(`${design} pellets ${pellets} seed ${seed}: success ${row.singlePelletSuccess}, recovery ${row.debrisRecovery}, contamination ${row.rewardContamination}, interface ${row.interfaceRetention}, invalid ${row.invalidDebris}, runtime ${row.runtime}`);
        sim.free();
      }
    }
  }
  console.log(table(rows, [...ALL_DESIGNS, ...rows.map((r) => r.design)].filter((d, i, all) => all.indexOf(d) === i && rows.some((r) => r.design === d))));
}

void main();
