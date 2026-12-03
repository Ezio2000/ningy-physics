import { ContractError, PriorityQueue } from "@ningy/physics-core";

/**
 * Directed acyclic graph of named nodes with "runs before" edges.
 *
 * `sort` is Kahn's algorithm with a priority queue keyed by insertion order,
 * so among nodes whose dependencies are satisfied the earliest-added runs
 * first. The order is therefore deterministic and matches insertion order
 * whenever the constraints allow.
 */
export class DependencyGraph<T> {
  private readonly nodes = new Map<string, { value: T; order: number }>();
  private readonly edges: [string, string][] = [];
  private nextOrder = 0;

  get size(): number {
    return this.nodes.size;
  }

  has(name: string): boolean {
    return this.nodes.has(name);
  }

  addNode(name: string, value: T): void {
    if (this.nodes.has(name)) throw new ContractError(`Duplicate node "${name}"`);
    this.nodes.set(name, { value, order: this.nextOrder++ });
  }

  removeNode(name: string): boolean {
    if (!this.nodes.delete(name)) return false;
    for (let i = this.edges.length - 1; i >= 0; i--) {
      const [from, to] = this.edges[i]!;
      if (from === name || to === name) this.edges.splice(i, 1);
    }
    return true;
  }

  /** Requires `before` to precede `after`. Both nodes must exist when sorting. */
  addEdge(before: string, after: string): void {
    this.edges.push([before, after]);
  }

  /** Values in a valid topological order. Throws on unknown names or cycles. */
  sort(): T[] {
    const inDegree = new Map<string, number>();
    const successors = new Map<string, string[]>();
    for (const name of this.nodes.keys()) {
      inDegree.set(name, 0);
      successors.set(name, []);
    }
    for (const [before, after] of this.edges) {
      if (!this.nodes.has(before) || !this.nodes.has(after)) {
        const missing = this.nodes.has(before) ? after : before;
        throw new ContractError(`Ordering constraint references unknown node "${missing}"`);
      }
      successors.get(before)!.push(after);
      inDegree.set(after, inDegree.get(after)! + 1);
    }
    const ready = new PriorityQueue<string>();
    for (const [name, degree] of inDegree) {
      if (degree === 0) ready.push(name, this.nodes.get(name)!.order);
    }
    const result: T[] = [];
    while (ready.size > 0) {
      const name = ready.pop()!;
      result.push(this.nodes.get(name)!.value);
      for (const next of successors.get(name)!) {
        const degree = inDegree.get(next)! - 1;
        inDegree.set(next, degree);
        if (degree === 0) ready.push(next, this.nodes.get(next)!.order);
      }
    }
    if (result.length !== this.nodes.size) {
      const cyclic = [...inDegree].filter(([, degree]) => degree > 0).map(([name]) => name);
      throw new ContractError(`Ordering cycle among: ${cyclic.join(", ")}`);
    }
    return result;
  }
}
