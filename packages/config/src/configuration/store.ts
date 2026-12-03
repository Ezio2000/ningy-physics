import {
  aggregateError,
  copyStateValue,
  hasOwnKey,
  integer,
  stateArray,
  stateRecord,
  type StateValue,
} from "@ningy/physics-core";
import { Configuration } from "./configuration.js";
import type {
  ParameterDomain,
  Patch,
  Schema,
  Scope,
  UpdatePolicy,
  Values,
} from "../schema/parameter.js";
export interface ScopeDefinition {
  readonly id: string;
  readonly level: Scope;
  readonly domain: ParameterDomain;
  readonly parent?: string;
}
export interface ScopedEdit<S extends Schema> {
  readonly scope: string;
  readonly set?: Patch<S>;
  readonly reset?: readonly (keyof S & string)[];
}
interface Edit<S extends Schema> {
  scope: string;
  set: Patch<S>;
  reset: string[];
}
interface Pending<S extends Schema> {
  sequence: number;
  policy: UpdatePolicy;
  edits: Edit<S>[];
}
interface Node<S extends Schema> {
  description: ScopeDefinition;
  requested: Configuration<S>;
  applied: Configuration<S>;
}
export interface PreparedChange {
  commit(): void;
  rollback(): void;
}
export type PrepareChange<S extends Schema> = (
  previous: Values<S>,
  next: Values<S>,
) => PreparedChange;
export interface ParameterChange {
  readonly sequence: number;
  readonly policy: UpdatePolicy;
  readonly scopes: readonly string[];
  readonly keys: readonly string[];
}
const rank: Record<UpdatePolicy, number> = { immediate: 0, "next-step": 1, rebuild: 2, restart: 3 };
const levels: Scope[] = ["engine", "preset", "world", "system", "group", "object"];
const domains: ParameterDomain[] = [
  "engine",
  "world",
  "system",
  "body",
  "collider",
  "material",
  "constraint",
  "joint",
  "island",
  "particle-group",
  "soft-body",
  "fluid-group",
  "vehicle",
  "character",
  "compute-backend",
];
/** Typed, named scope tree with atomic requested/applied transactions and explicit simulation boundaries. */
export class ConfigurationStore<S extends Schema> {
  private nodes = new Map<string, Node<S>>();
  private pending: Pending<S>[] = [];
  private sequence = 0;
  private committed = 0;
  get committedTransactions(): number {
    return this.committed;
  }
  private busy = false;
  private flushing = false;
  private readonly listeners = new Set<(change: ParameterChange) => void>();
  private readonly hooks = new Map<string, Set<PrepareChange<S>>>();
  private changes: ParameterChange[] = [];
  constructor(
    readonly schema: S,
    readonly historyLimit = 128,
  ) {
    integer(historyLimit, 0, 1e6, "configuration history size");
  }
  define(d: ScopeDefinition): void {
    if (!d.id || this.nodes.has(d.id) || !levels.includes(d.level) || !domains.includes(d.domain))
      throw new RangeError("Invalid configuration scope");
    const parent = d.parent === undefined ? undefined : this.require(d.parent);
    const create = (base: Configuration<S> | undefined) =>
      base ? base.child(d.level) : new Configuration(this.schema, d.level);
    this.nodes.set(d.id, {
      description: Object.freeze({ ...d }),
      requested: create(parent?.requested),
      applied: create(parent?.applied),
    });
  }
  remove(id: string): void {
    this.require(id);
    for (const n of this.nodes.values())
      if (n.description.parent === id) throw new Error("Scope still has children");
    if (this.pending.some((p) => p.edits.some((e) => e.scope === id)))
      throw new Error("Scope has pending updates");
    this.nodes.delete(id);
    this.hooks.delete(id);
  }
  private require(id: string) {
    const node = this.nodes.get(id);
    if (!node) throw new RangeError("Unknown configuration scope " + id);
    return node;
  }
  requested(id: string): Values<S> {
    return this.require(id).requested.resolve();
  }
  applied(id: string): Values<S> {
    return this.require(id).applied.resolve();
  }
  overrides(id: string): Readonly<Patch<S>> {
    return this.require(id).requested.snapshot().overrides;
  }
  get waiting(): number {
    return this.pending.length;
  }
  get history(): readonly ParameterChange[] {
    return [...this.changes];
  }
  subscribe(fn: (change: ParameterChange) => void): () => void {
    this.listeners.add(fn);
    return () => {
      this.listeners.delete(fn);
    };
  }
  prepare(id: string, hook: PrepareChange<S>): () => void {
    this.require(id);
    let set = this.hooks.get(id);
    if (!set) {
      set = new Set();
      this.hooks.set(id, set);
    }
    set.add(hook);
    return () => {
      set.delete(hook);
    };
  }
  private validate(edit: ScopedEdit<S>, enforce = true): Edit<S> {
    const n = this.require(edit.scope),
      set = n.requested.validate(edit.set ?? {}),
      reset = [...(edit.reset ?? [])];
    for (const key of [...Object.keys(set), ...reset]) {
      if (!hasOwnKey(this.schema, key)) throw new RangeError("Unknown parameter " + key);
      const p = this.schema[key]!;
      if (p.scopes && !p.scopes.includes(n.description.level))
        throw new RangeError("Parameter is not valid in this scope");
      if (p.domains && !p.domains.includes(n.description.domain))
        throw new RangeError("Parameter is not valid for this domain");
      if (enforce && p.mutability === "read-only")
        throw new RangeError("Read-only parameter " + key);
    }
    return { scope: edit.scope, set, reset };
  }
  private policy(edits: Edit<S>[]): UpdatePolicy {
    let result: UpdatePolicy = "immediate";
    for (const e of edits)
      for (const k of [...Object.keys(e.set), ...e.reset]) {
        const p = this.schema[k]!,
          policy = p.mutability === "initialization" ? "restart" : (p.updatePolicy ?? "immediate");
        if (rank[policy] > rank[result]) result = policy;
      }
    return result;
  }
  private drafts(edits: Edit<S>[], view: "requested" | "applied"): Map<string, Patch<S>> {
    const m = new Map<string, Patch<S>>();
    for (const e of edits) {
      const patch = m.get(e.scope) ?? { ...this.require(e.scope)[view].snapshot().overrides };
      for (const k of e.reset) delete patch[k];
      Object.assign(patch, e.set);
      m.set(e.scope, patch);
    }
    return m;
  }
  private related(a: string, b: string): boolean {
    const ancestor = (p: string, c: string) => {
      let node: ScopeDefinition | undefined = this.require(c).description;
      while (node) {
        if (node.id === p) return true;
        node = node.parent ? this.require(node.parent).description : undefined;
      }
      return false;
    };
    return ancestor(a, b) || ancestor(b, a);
  }
  private conflicts(a: Pending<S>, b: Pending<S>): boolean {
    for (const x of a.edits)
      for (const y of b.edits)
        if (this.related(x.scope, y.scope)) {
          const keys = new Set([...Object.keys(x.set), ...x.reset]);
          if ([...Object.keys(y.set), ...y.reset].some((k) => keys.has(k))) return true;
        }
    return false;
  }
  /** A batch takes effect as a unit at its strongest policy. Unrelated pending updates can commit independently. */
  transaction(edits: readonly ScopedEdit<S>[]): number {
    if (!edits.length) throw new RangeError("Empty configuration transaction");
    const saved = edits.map((e) => this.validate(e)),
      policy = this.policy(saved),
      drafts = this.drafts(saved, "requested");
    const sequence = ++this.sequence;
    for (const [id, p] of drafts) this.require(id).requested.replace(p);
    this.pending.push({ sequence, policy, edits: saved });
    if (!this.busy && !this.flushing) this.boundary("immediate");
    return sequence;
  }
  update(id: string, patch: Patch<S>): number {
    return this.transaction([{ scope: id, set: patch }]);
  }
  reset(id: string, ...keys: (keyof S & string)[]): number {
    return this.transaction([
      { scope: id, reset: keys.length ? keys : Object.keys(this.overrides(id)) },
    ]);
  }
  beginStep(): void {
    if (this.busy) throw new Error("Configuration step already active");
    this.boundary("rebuild");
    this.busy = true;
  }
  endStep(): void {
    if (!this.busy) throw new Error("No configuration step is active");
    this.busy = false;
    this.boundary("immediate");
  }
  boundary(policy: UpdatePolicy): void {
    if (this.busy) throw new Error("Apply configuration at an idle boundary");
    if (!hasOwnKey(rank, policy)) throw new RangeError("Unknown update policy");
    if (this.flushing) throw new Error("Reentrant configuration boundary");
    this.flushing = true;
    try {
      const older: Pending<S>[] = [];
      for (let at = 0; at < this.pending.length;) {
        const p = this.pending[at]!;
        if (rank[p.policy] > rank[policy] || older.some((q) => this.conflicts(q, p))) {
          older.push(p);
          at++;
          continue;
        }
        this.apply(p);
        this.committed++;
        this.pending.splice(at, 1);
        const change = Object.freeze({
          sequence: p.sequence,
          policy: p.policy,
          scopes: Object.freeze([...new Set(p.edits.map((e) => e.scope))]),
          keys: Object.freeze([
            ...new Set(p.edits.flatMap((e) => [...Object.keys(e.set), ...e.reset])),
          ]),
        });
        if (this.historyLimit) {
          this.changes.push(change);
          if (this.changes.length > this.historyLimit) this.changes.shift();
        }
        for (const fn of [...this.listeners]) fn(change);
      }
    } finally {
      this.flushing = false;
    }
  }
  private apply(p: Pending<S>): void {
    const drafts = this.drafts(p.edits, "applied"),
      old = new Map<string, Readonly<Patch<S>>>(),
      prepared: PreparedChange[] = [];
    // Build effective values for every watched descendant before switching any live resource.
    const next = (id: string): Values<S> => {
      const node = this.require(id),
        parent = node.description.parent;
      const defaults = parent
        ? next(parent)
        : Object.fromEntries(Object.entries(this.schema).map(([k, v]) => [k, v.defaultValue]));
      return Object.freeze({
        ...defaults,
        ...(drafts.get(id) ?? node.applied.snapshot().overrides),
      }) as Values<S>;
    };
    try {
      for (const [id, hooks] of this.hooks) {
        if (![...drafts.keys()].some((k) => this.related(k, id))) continue;
        const before = this.applied(id),
          after = next(id);
        if (Object.keys(after).every((k) => before[k] === after[k])) continue;
        for (const f of hooks) prepared.push(f(before, after));
      }
      for (const [id, v] of drafts) {
        const c = this.require(id).applied;
        old.set(id, c.snapshot().overrides);
        c.replace(v);
      }
      for (const h of prepared) h.commit();
    } catch (error) {
      const errors: unknown[] = [];
      for (const [id, v] of old) this.require(id).applied.replace(v);
      for (let i = prepared.length - 1; i >= 0; i--)
        try {
          prepared[i]!.rollback();
        } catch (e) {
          errors.push(e);
        }
      if (errors.length)
        throw aggregateError([error, ...errors], "Configuration rollback failed", {
          cause: error,
        });
      throw error;
    }
  }
  snapshot(): StateValue {
    return copyStateValue({
      version: 1,
      sequence: this.sequence,
      committed: this.committed,
      scopes: [...this.nodes.values()].map((n) => ({
        ...n.description,
        requested: n.requested.snapshot().overrides,
        applied: n.applied.snapshot().overrides,
      })),
      pending: this.pending,
    });
  }
  restore(input: unknown): void {
    if (this.busy || this.flushing) throw new Error("Restore configuration at an idle boundary");
    const s = stateRecord(input);
    if (s.version !== 1 || typeof s.sequence !== "number")
      throw new TypeError("Invalid configuration store snapshot");
    const candidate = new ConfigurationStore(this.schema, this.historyLimit);
    candidate.sequence = integer(s.sequence, 0, Number.MAX_SAFE_INTEGER, "configuration sequence");
    for (const raw of stateArray(s.scopes)) {
      const v = stateRecord(raw);
      if (
        typeof v.id !== "string" ||
        typeof v.level !== "string" ||
        typeof v.domain !== "string" ||
        (v.parent !== undefined && typeof v.parent !== "string")
      )
        throw new TypeError("Invalid saved configuration scope");
      candidate.define({
        id: v.id,
        level: v.level as Scope,
        domain: v.domain as ParameterDomain,
        ...(typeof v.parent === "string" ? { parent: v.parent } : {}),
      });
      const n = candidate.require(v.id);
      n.requested.replace(
        candidate.validate({ scope: v.id, set: v.requested as Patch<S> }, false).set,
      );
      n.applied.replace(candidate.validate({ scope: v.id, set: v.applied as Patch<S> }, false).set);
    }
    candidate.committed =
      s.committed === undefined
        ? candidate.sequence - stateArray(s.pending).length
        : integer(
            typeof s.committed === "number" ? s.committed : NaN,
            0,
            candidate.sequence,
            "committed transactions",
          );
    let previous = 0;
    for (const raw of stateArray(s.pending)) {
      const t = stateRecord(raw);
      if (
        typeof t.sequence !== "number" ||
        t.sequence <= previous ||
        t.sequence > candidate.sequence ||
        !Number.isSafeInteger(t.sequence)
      )
        throw new RangeError("Invalid pending sequence");
      previous = t.sequence;
      const edits = stateArray(t.edits).map((raw) => {
        const e = stateRecord(raw);
        if (
          typeof e.scope !== "string" ||
          !Array.isArray(e.reset) ||
          e.reset.some((k) => typeof k !== "string")
        )
          throw new TypeError("Invalid staged edit");
        return candidate.validate({
          scope: e.scope,
          set: e.set as Patch<S>,
          reset: e.reset as string[],
        });
      });
      const policy = candidate.policy(edits);
      if (!edits.length || policy !== t.policy) throw new RangeError("Invalid pending policy");
      candidate.pending.push({ sequence: previous, policy, edits });
    }
    const expected = new Map<string, Record<string, unknown>>();
    for (const [id, node] of candidate.nodes)
      expected.set(id, { ...node.applied.snapshot().overrides });
    for (const t of candidate.pending)
      for (const e of t.edits) {
        const layer = expected.get(e.scope)!;
        for (const k of e.reset) delete layer[k];
        Object.assign(layer, e.set);
      }
    for (const [id, node] of candidate.nodes)
      if (!sameParameterValue(expected.get(id), node.requested.snapshot().overrides))
        throw new RangeError("Requested overrides disagree with pending transactions");
    // Restore rebinds resource hooks as a single installation, just like a multi-scope transaction.
    const prepared: PreparedChange[] = [];
    try {
      for (const [id, hooks] of this.hooks) {
        const before = this.applied(id),
          after = candidate.applied(id);
        for (const f of hooks) prepared.push(f(before, after));
      }
      for (const h of prepared) h.commit();
    } catch (error) {
      const failures: unknown[] = [];
      for (const h of prepared.reverse())
        try {
          h.rollback();
        } catch (e) {
          failures.push(e);
        }
      if (failures.length)
        throw aggregateError([error, ...failures], "Configuration restore rollback failed", {
          cause: error,
        });
      throw error;
    }
    this.nodes = candidate.nodes;
    this.pending = candidate.pending;
    this.sequence = candidate.sequence;
    this.committed = candidate.committed;
    this.changes = [];
  }
}

/** Structural equality for immutable schema values and preset descriptions. */
export function sameParameterValue(a: unknown, b: unknown): boolean {
  if (Object.is(a, b)) return true;
  if (
    typeof a !== "object" ||
    !a ||
    typeof b !== "object" ||
    !b ||
    Array.isArray(a) !== Array.isArray(b)
  )
    return false;
  const x = a as Record<string, unknown>,
    y = b as Record<string, unknown>,
    keys = Object.keys(x);
  return (
    keys.length === Object.keys(y).length &&
    keys.every((k) => hasOwnKey(y, k) && sameParameterValue(x[k], y[k]))
  );
}
