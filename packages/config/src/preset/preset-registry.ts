import { ContractError, ValidationError } from "@ningy/physics-core";
import type { ParameterValue } from "../schema/parameter-type.js";

/** Values per schema id and parameter key. */
export type ConfigurationPatch = Readonly<Record<string, Readonly<Record<string, ParameterValue>>>>;

/**
 * Named, composable set of overrides. `extends` lists presets applied first
 * (left to right); this preset's own values win over inherited ones.
 */
export interface Preset {
  readonly name: string;
  readonly description?: string;
  readonly extends?: readonly string[];
  readonly values: ConfigurationPatch;
}

/** Prototype-style preset catalogue with inheritance and composition. */
export class PresetRegistry {
  private readonly presets = new Map<string, Preset>();

  register(preset: Preset): this {
    if (this.presets.has(preset.name)) {
      throw new ContractError(`Preset "${preset.name}" is already registered`);
    }
    this.presets.set(preset.name, preset);
    return this;
  }

  has(name: string): boolean {
    return this.presets.has(name);
  }

  get(name: string): Preset | undefined {
    return this.presets.get(name);
  }

  list(): readonly Preset[] {
    return [...this.presets.values()];
  }

  /**
   * Flattens `names` (applied left to right, each after its own `extends`
   * chain) into one patch. Throws `ValidationError` for unknown names and
   * `ContractError` for inheritance cycles.
   */
  compose(names: readonly string[]): ConfigurationPatch {
    const result: Record<string, Record<string, ParameterValue>> = {};
    const visiting = new Set<string>();
    const visit = (name: string): void => {
      const preset = this.presets.get(name);
      if (preset === undefined) throw new ValidationError("preset", `unknown preset "${name}"`);
      if (visiting.has(name)) throw new ContractError(`Preset inheritance cycle at "${name}"`);
      visiting.add(name);
      for (const parent of preset.extends ?? []) visit(parent);
      visiting.delete(name);
      for (const [schema, values] of Object.entries(preset.values)) {
        Object.assign((result[schema] ??= {}), values);
      }
    };
    for (const name of names) visit(name);
    return result;
  }
}
