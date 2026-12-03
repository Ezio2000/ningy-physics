import { copyStateValue, stateArray, stateRecord, type StateValue } from "@ningy/physics-core";
import type { Patch, Schema } from "../schema/parameter.js";
import { Configuration } from "../configuration/configuration.js";

/** Named, immutable patches. Composition is left-to-right, with later keys overriding earlier ones. */
export class PresetRegistry<S extends Schema> {
  private readonly presets = new Map<string, Readonly<Patch<S>>>();
  private readonly validator: Configuration<S>;
  constructor(schema: S) {
    this.validator = new Configuration(schema, "preset");
  }
  register(name: string, values: Patch<S>, ...parents: string[]): void {
    if (!name || this.presets.has(name)) throw new Error("Duplicate or empty preset name");
    this.validator.replace({ ...this.compose(...parents), ...values });
    this.presets.set(name, this.validator.snapshot().overrides);
  }
  names(): readonly string[] {
    return [...this.presets.keys()];
  }
  snapshot(): StateValue {
    return copyStateValue({
      version: 1,
      presets: [...this.presets].map(([name, values]) => ({ name, values })),
    });
  }
  restore(input: unknown): void {
    const s = stateRecord(input);
    if (s.version !== 1) throw new RangeError("Unsupported preset archive");
    const next = new Map<string, Readonly<Patch<S>>>();
    for (const e of stateArray(s.presets)) {
      const p = stateRecord(e);
      if (typeof p.name !== "string" || !p.name || next.has(p.name))
        throw new RangeError("Invalid preset name");
      next.set(p.name, Object.freeze(this.validator.validate(p.values)));
    }
    this.presets.clear();
    for (const [k, v] of next) this.presets.set(k, v);
  }
  compose(...names: string[]): Patch<S> {
    const combined: Patch<S> = {};
    for (const name of names) {
      const patch = this.presets.get(name);
      if (!patch) throw new RangeError("Unknown preset " + name);
      Object.assign(combined, patch);
    }
    return combined;
  }
}
