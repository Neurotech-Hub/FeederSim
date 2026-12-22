/**
 * Per-step timing of DispenserSimulation.step(). Attach an instance to
 * `sim.profiler` to record; the simulation does no timing when it is null.
 */
export const stepPhases = ["command", "jamCapture", "worldStep", "jamResolve", "crossings", "stall", "contactLoads", "torqueSample", "replay"] as const;
export type StepPhase = (typeof stepPhases)[number];

export interface PhaseStats {
  totalMs: number;
  meanMs: number;
  p50Ms: number;
  p95Ms: number;
  p99Ms: number;
  maxMs: number;
}

function stats(values: number[]): PhaseStats {
  if (!values.length) return { totalMs: 0, meanMs: 0, p50Ms: 0, p95Ms: 0, p99Ms: 0, maxMs: 0 };
  const sorted = [...values].sort((a, b) => a - b);
  const at = (q: number) => sorted[Math.min(sorted.length - 1, Math.floor(q * sorted.length))];
  const total = values.reduce((sum, v) => sum + v, 0);
  return { totalMs: total, meanMs: total / values.length, p50Ms: at(0.5), p95Ms: at(0.95), p99Ms: at(0.99), maxMs: sorted[sorted.length - 1] };
}

export class StepProfiler {
  private current = new Map<StepPhase, number>();
  private steps: { label: string; phases: Map<StepPhase, number>; totalMs: number }[] = [];
  private counters = new Map<string, number>();
  label = "default";

  add(phase: StepPhase, ms: number) {
    this.current.set(phase, (this.current.get(phase) ?? 0) + ms);
  }

  count(name: string, n = 1) {
    const key = `${this.label}:${name}`;
    this.counters.set(key, (this.counters.get(key) ?? 0) + n);
  }

  endStep(totalMs: number) {
    this.steps.push({ label: this.label, phases: this.current, totalMs });
    this.current = new Map();
  }

  report(label: string) {
    const steps = this.steps.filter((s) => s.label === label);
    const phases: Record<string, PhaseStats> = {};
    for (const phase of stepPhases) {
      const values = steps.map((s) => s.phases.get(phase) ?? 0);
      if (values.some((v) => v > 0)) phases[phase] = stats(values);
    }
    const counters: Record<string, number> = {};
    for (const [key, value] of this.counters) if (key.startsWith(`${label}:`)) counters[key.slice(label.length + 1)] = value;
    return { steps: steps.length, step: stats(steps.map((s) => s.totalMs)), phases, counters };
  }
}
