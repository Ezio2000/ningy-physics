import { SystemScheduler } from "@ningy/physics-ecs";
/** Checkpoints are ordered by the operations in a fixed tick. Integration strategies may sample forces more than once. */
export const simulationStages = [
  "configuration",
  "commands",
  "before-step",
  "before-substep",
  "force-evaluation",
  "velocity-integration",
  "motion",
  "bounds",
  "collision",
  "islands",
  "constraints",
  "after-substep",
  "sleep",
  "synchronization",
  "after-step",
  "events",
] as const;
export type Stage = (typeof simulationStages)[number];
export interface StageSystem {
  readonly name: string;
  readonly stage: Stage;
  readonly before?: readonly string[];
  readonly after?: readonly string[];
  step(dt: number): void;
}
const begin = (stage: Stage) => "@begin/" + stage,
  end = (stage: Stage) => "@end/" + stage;
/** Each checkpoint is a barrier in the same DAG. Cross-checkpoint dependencies must agree with the simulation order. */
export class SimulationPipeline {
  private readonly entries = new Map<string, StageSystem>();
  private order: Map<Stage, readonly StageSystem[]> | undefined;
  private serial = 0;
  register(system: StageSystem): () => void {
    if (!system.name || system.name.startsWith("@") || this.entries.has(system.name))
      throw new Error("Invalid or duplicate stage system");
    return this.insert(system);
  }
  listen(stage: Stage, fn: (dt: number) => void): () => void {
    return this.insert({ name: "@listener/" + this.serial++, stage, step: fn });
  }
  private insert(s: StageSystem): () => void {
    if (!simulationStages.includes(s.stage)) throw new RangeError("Unknown simulation stage");
    const system: StageSystem = {
      name: s.name,
      stage: s.stage,
      before: [...(s.before ?? [])],
      after: [...(s.after ?? [])],
      step: (dt) => s.step(dt),
    };
    this.entries.set(system.name, system);
    this.order = undefined;
    return () => {
      if (this.entries.get(system.name) === system) {
        this.entries.delete(system.name);
        this.order = undefined;
      }
    };
  }
  validate(): void {
    if (this.order) return;
    const plan = new Map<Stage, StageSystem[]>();
    if (this.entries.size) {
      const graph = new SystemScheduler<void>();
      const noop = () => {};
      for (const [i, stage] of simulationStages.entries()) {
        plan.set(stage, []);
        graph.register({
          name: begin(stage),
          after: i ? [end(simulationStages[i - 1]!)] : [],
          run: noop,
        });
        graph.register({ name: end(stage), after: [begin(stage)], run: noop });
      }
      for (const s of this.entries.values())
        graph.register({
          name: s.name,
          after: [begin(s.stage), ...(s.after ?? [])],
          before: [end(s.stage), ...(s.before ?? [])],
          run: noop,
        });
      for (const name of graph.sequence()) {
        const s = this.entries.get(name);
        if (s) plan.get(s.stage)!.push(s);
      }
    }
    this.order = plan;
  }
  sequence(): readonly string[] {
    this.validate();
    return [...this.order!.values()].flatMap((v) => v.map((x) => x.name));
  }
  run(stage: Stage, dt: number): void {
    this.validate();
    const items = this.order!.get(stage);
    if (items) for (const s of items) s.step(dt);
  }
}
export interface StepTimings {
  readonly total: number;
  readonly stages: Readonly<Partial<Record<Stage, number>>>;
}
/** All durations use the caller's monotonic clock and include asynchronous waits at their actual work stage. */
export class StageTimer {
  private current: Stage | undefined;
  private last = 0;
  private start = 0;
  private table: Partial<Record<Stage, number>> = {};
  latest: StepTimings = { total: 0, stages: {} };
  constructor(
    private readonly clock: () => number,
    private readonly report?: (sample: StepTimings) => void,
  ) {}
  begin(): void {
    this.current = undefined;
    this.table = {};
    this.last = this.start = this.clock();
  }
  enter(stage: Stage): void {
    const now = this.clock();
    this.close(now);
    this.current = stage;
  }
  finish(): void {
    const now = this.clock();
    this.close(now);
    this.current = undefined;
    this.latest = { total: now - this.start, stages: Object.freeze(this.table) };
    this.report?.(this.latest);
  }
  private close(now: number): void {
    if (!Number.isFinite(now) || now < this.last)
      throw new RangeError("Timing clock must be finite and monotonic");
    if (this.current) this.table[this.current] = (this.table[this.current] ?? 0) + now - this.last;
    this.last = now;
  }
}
