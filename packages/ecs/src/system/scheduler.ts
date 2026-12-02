import { PriorityQueue } from "@ningy/physics-core";
export interface System<C> {
  readonly name: string;
  readonly before?: readonly string[];
  readonly after?: readonly string[];
  run(context: C): void;
}
/** Stable topological ordering. Missing dependencies and cycles fail before any system executes. */
export class SystemScheduler<C> {
  private readonly entries = new Map<string, System<C>>();
  private order: readonly System<C>[] | undefined;
  private running = false;
  register(system: System<C>): void {
    if (this.running) throw new Error("Cannot modify a running schedule");
    if (!system.name || this.entries.has(system.name))
      throw new Error("Duplicate or empty system name");
    this.entries.set(system.name, {
      name: system.name,
      before: [...(system.before ?? [])],
      after: [...(system.after ?? [])],
      run: (context) => system.run(context),
    });
    this.order = undefined;
  }
  remove(name: string): void {
    if (this.running) throw new Error("Cannot modify a running schedule");
    if (!this.entries.delete(name)) throw new RangeError("Unknown system " + name);
    this.order = undefined;
  }
  sequence(): readonly string[] {
    return this.compile().map((s) => s.name);
  }
  run(context: C): void {
    if (this.running) throw new Error("System schedule already running");
    const order = this.compile();
    this.running = true;
    try {
      for (const system of order) system.run(context);
    } finally {
      this.running = false;
    }
  }
  private compile(): readonly System<C>[] {
    if (this.order) return this.order;
    const systems = [...this.entries.values()],
      ids = new Map(systems.map((s, i) => [s.name, i])),
      edges = systems.map(() => new Set<number>()),
      degree = new Uint32Array(systems.length);
    const link = (from: string, to: string) => {
      const a = ids.get(from),
        b = ids.get(to);
      if (a === undefined || b === undefined)
        throw new RangeError("Unknown dependency in " + from + " → " + to);
      if (!edges[a]!.has(b)) {
        edges[a]!.add(b);
        degree[b] = degree[b]! + 1;
      }
    };
    systems.forEach((s) => {
      for (const from of s.after ?? []) link(from, s.name);
      for (const to of s.before ?? []) link(s.name, to);
    });
    const ready = new PriorityQueue<number>();
    degree.forEach((d, i) => {
      if (d === 0) ready.enqueue(i, i);
    });
    const ordered: System<C>[] = [];
    while (ready.size) {
      const i = ready.dequeue();
      ordered.push(systems[i]!);
      for (const j of edges[i]!) {
        degree[j] = degree[j]! - 1;
        if (!degree[j]) ready.enqueue(j, j);
      }
    }
    if (ordered.length !== systems.length)
      throw new Error(
        "Cyclic system dependencies: " +
          systems
            .filter((_, i) => degree[i])
            .map((s) => s.name)
            .join(", "),
      );
    this.order = ordered;
    return ordered;
  }
}
export class SystemGroup<C> implements System<C> {
  readonly systems = new SystemScheduler<C>();
  constructor(readonly name: string) {}
  run(context: C): void {
    this.systems.run(context);
  }
}
