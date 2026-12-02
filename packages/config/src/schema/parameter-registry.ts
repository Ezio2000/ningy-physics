import { ContractError, ValidationError } from "@ningy/physics-core";
import type { ParameterSchema } from "./parameter-schema.js";
import type { ParameterDefinition } from "./parameter-type.js";

/** Fully qualified parameter for tooling: `"<schema>.<key>"`. */
export interface ParameterDescriptor {
  readonly id: string;
  readonly schema: string;
  readonly key: string;
  readonly definition: ParameterDefinition;
}

/**
 * Catalogue of the schemas known to a configuration. Tools (such as the
 * parameter lab) enumerate it to build editors; stores use it to validate
 * imported documents.
 */
export class ParameterRegistry {
  private readonly schemas = new Map<string, ParameterSchema>();

  register(schema: ParameterSchema): this {
    const existing = this.schemas.get(schema.id);
    if (existing !== undefined && existing !== schema) {
      throw new ContractError(`A different schema "${schema.id}" is already registered`);
    }
    this.schemas.set(schema.id, schema);
    return this;
  }

  has(id: string): boolean {
    return this.schemas.has(id);
  }

  get(id: string): ParameterSchema | undefined {
    return this.schemas.get(id);
  }

  require(id: string, path = id): ParameterSchema {
    const schema = this.schemas.get(id);
    if (schema === undefined) throw new ValidationError(path, `unknown schema "${id}"`);
    return schema;
  }

  list(): readonly ParameterSchema[] {
    return [...this.schemas.values()];
  }

  /** Every parameter of every schema, optionally filtered by a case-insensitive search term. */
  describe(search = ""): ParameterDescriptor[] {
    const term = search.toLowerCase();
    const result: ParameterDescriptor[] = [];
    for (const schema of this.schemas.values()) {
      for (const [key, definition] of Object.entries(schema.parameters)) {
        const id = `${schema.id}.${key}`;
        const haystack = `${id} ${definition.name ?? ""} ${definition.category ?? ""} ${definition.description}`;
        if (term === "" || haystack.toLowerCase().includes(term)) {
          result.push({ id, schema: schema.id, key, definition });
        }
      }
    }
    return result;
  }
}
