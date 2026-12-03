import { completeMetadata } from "./metadata.js";
import { integer } from "@ningy/physics-core";
import type { Parameter, ParameterDomain, Schema } from "./parameter.js";
export interface RegisteredParameter {
  readonly id: string;
  readonly name: string;
  readonly category: string;
  readonly version: number;
  readonly domains: readonly ParameterDomain[];
  readonly parameter: Parameter<unknown>;
}
/** Module-owned schemas, registered under qualified ids for tools and extension-defined parameters. */
export class ParameterRegistry {
  private readonly items = new Map<string, RegisteredParameter>();
  private readonly modules = new Set<string>();
  private revision = 0;
  get version() {
    return this.revision;
  }
  register(namespace: string, schema: Schema, domains: readonly ParameterDomain[] = []): void {
    if (!/^[a-z][a-z0-9.-]*$/i.test(namespace) || this.modules.has(namespace))
      throw new RangeError("Invalid or duplicate parameter namespace");
    const additions: RegisteredParameter[] = [];
    for (const [key, p] of Object.entries(schema)) {
      const id = p.id ?? namespace + "." + key;
      if (!id || this.items.has(id) || additions.some((e) => e.id === id))
        throw new RangeError("Duplicate parameter id " + id);
      if (p.step !== undefined && (!(p.step > 0) || !Number.isFinite(p.step)))
        throw new RangeError("Invalid parameter step");
      for (const range of [p.recommendedRange, p.displayRange])
        if (
          range &&
          (!Number.isFinite(range[0]) || !Number.isFinite(range[1]) || range[0] > range[1])
        )
          throw new RangeError("Invalid display or recommended range");
      additions.push(
        Object.freeze({
          id,
          name: p.name ?? key,
          category: p.category ?? namespace,
          version: integer(p.version ?? 1, 1, 0x7fffffff, "parameter version"),
          domains: Object.freeze([...(p.domains ?? domains)]),
          parameter:
            Object.isFrozen(p) && p.unit !== undefined && p.scopes && p.mutability && p.updatePolicy
              ? p
              : Object.freeze(completeMetadata(p)),
        }),
      );
    }
    if (!additions.length) throw new RangeError("Empty parameter schema");
    for (const e of additions) this.items.set(e.id, e);
    this.modules.add(namespace);
    this.revision++;
  }
  get(id: string): RegisteredParameter {
    const p = this.items.get(id);
    if (!p) throw new RangeError("Unknown parameter " + id);
    return p;
  }
  entries(domain?: ParameterDomain): readonly RegisteredParameter[] {
    return [...this.items.values()].filter(
      (e) => !domain || !e.domains.length || e.domains.includes(domain),
    );
  }
  schema(): Schema {
    return Object.freeze(Object.fromEntries([...this.items].map(([id, e]) => [id, e.parameter])));
  }
}
