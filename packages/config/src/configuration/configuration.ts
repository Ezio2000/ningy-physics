import { hasOwnKey } from "@ningy/physics-core";
import type { Patch, Schema, Scope, Values } from "../schema/parameter.js";

export interface ConfigurationSnapshot<S extends Schema> {
  readonly version: 1;
  readonly scope: Scope;
  readonly overrides: Readonly<Patch<S>>;
}
const scopes: readonly Scope[] = ["engine", "preset", "world", "system", "group", "object"];

function record(value: unknown): value is Record<string, unknown> {
  if (typeof value !== "object" || value === null) return false;
  const prototype = Object.getPrototypeOf(value) as object | null;
  return prototype === null || Object.getPrototypeOf(prototype) === null;
}

/** A versioned configuration layer. Effective values keep their identity until an ancestor or this layer changes. */
export class Configuration<S extends Schema> {
  readonly schema: S;
  private local: Readonly<Patch<S>> = Object.freeze({});
  private cached: Values<S> | undefined;
  private inherited: Values<S> | undefined;
  private counter = 0;
  private readonly listeners = new Set<(snapshot: ConfigurationSnapshot<S>) => void>();

  constructor(
    schema: S,
    readonly scope: Scope = "engine",
    private readonly parent?: Configuration<S>,
  ) {
    if (
      !scopes.includes(scope) ||
      (parent && scopes.indexOf(scope) <= scopes.indexOf(parent.scope))
    )
      throw new Error("Invalid configuration hierarchy");
    this.schema = parent ? parent.schema : Object.freeze({ ...schema });
  }

  child(scope: Scope): Configuration<S> {
    return new Configuration(this.schema, scope, this);
  }
  get version(): number {
    this.resolve();
    return this.counter;
  }

  resolve(): Values<S> {
    const inherited = this.parent?.resolve();
    if (!this.cached || this.inherited !== inherited) {
      const defaults =
        inherited ??
        Object.fromEntries(Object.entries(this.schema).map(([k, p]) => [k, p.defaultValue]));
      this.cached = Object.freeze({ ...defaults, ...this.local }) as Values<S>;
      this.inherited = inherited;
      this.counter++;
    }
    return this.cached;
  }
  get<K extends keyof S>(key: K): Values<S>[K] {
    return this.resolve()[key];
  }
  update(patch: Patch<S>): void {
    this.commit({ ...this.local, ...this.validate(patch) });
  }
  /** Edits a private copy. A thrown callback or invalid value leaves this layer unchanged. */
  transaction(edit: (draft: Patch<S>) => void): void {
    const draft = { ...this.local };
    edit(draft);
    this.replace(draft);
  }
  replace(patch: Patch<S>): void {
    this.commit(this.validate(patch));
  }
  reset(...keys: (keyof S & string)[]): void {
    if (!keys.length) {
      this.commit({});
      return;
    }
    const draft = { ...this.local };
    for (const key of keys) {
      if (!hasOwnKey(this.schema, key)) throw new Error("Unknown parameter " + key);
      delete draft[key];
    }
    this.commit(draft);
  }
  snapshot(): ConfigurationSnapshot<S> {
    return Object.freeze({ version: 1, scope: this.scope, overrides: this.local });
  }
  restore(snapshot: unknown): void {
    if (!record(snapshot) || snapshot.version !== 1 || snapshot.scope !== this.scope)
      throw new TypeError("Incompatible configuration snapshot");
    this.commit(this.validate(snapshot.overrides));
  }
  /** Subscribe to local commits. Descendant caches refresh on their next read. */
  subscribe(listener: (snapshot: ConfigurationSnapshot<S>) => void): () => void {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }
  validate(input: unknown): Patch<S> {
    if (!record(input)) throw new TypeError("Expected a parameter object");
    const validated: Record<string, unknown> = Object.create(null);
    for (const [key, value] of Object.entries(input)) {
      if (!hasOwnKey(this.schema, key)) throw new Error("Unknown parameter " + key);
      const parameter = this.schema[key]!;
      if (parameter.scopes && !parameter.scopes.includes(this.scope))
        throw new Error(key + " cannot be set on " + this.scope);
      validated[key] = parameter.parse(value);
    }
    return validated as Patch<S>;
  }
  private commit(patch: Patch<S>): void {
    this.local = Object.freeze(patch);
    this.cached = undefined;
    if (this.listeners.size) {
      const snapshot = this.snapshot();
      for (const listener of this.listeners) listener(snapshot);
    }
  }
}
