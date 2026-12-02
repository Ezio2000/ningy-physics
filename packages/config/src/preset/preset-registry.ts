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
