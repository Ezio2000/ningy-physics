import { copyStateValue, type StateValue } from "@ningy/physics-core";
/** Immutable physical geometry can be mounted on any number of bodies. The construction parameters are portable. */
export class RegisteredShape<G> {
  readonly kind = "registered";
  private readonly source: StateValue;
  constructor(
    readonly type: string,
    readonly geometry: G,
    parameters: StateValue,
  ) {
    this.source = copyStateValue(parameters);
    Object.freeze(this);
  }
  get parameters(): StateValue {
    return copyStateValue(this.source);
  }
}
export interface ShapeFactory<P, G> {
  readonly name: string;
  create(parameters: P): RegisteredShape<G>;
}
/** Compile a domain-specific, serializable shape into ordinary collision geometry once per asset. */
export class ShapeRegistry<G> {
  fork(): ShapeRegistry<G> {
    const copy = new ShapeRegistry<G>();
    copy.factories = new Map(this.factories);
    return copy;
  }
  private factories = new Map<string, (s: unknown) => RegisteredShape<G>>();
  register<P, S extends G>(
    name: string,
    read: (s: unknown) => P,
    build: (parameters: P) => S,
  ): ShapeFactory<P, S> {
    if (!/^[A-Za-z][A-Za-z0-9_.-]*$/.test(name) || this.factories.has(name))
      throw new RangeError("Invalid or duplicate shape type");
    const create = (data: unknown) => {
      const source = copyStateValue(data),
        geometry = build(read(source));
      return new RegisteredShape(name, geometry, source);
    };
    this.factories.set(name, create);
    return Object.freeze({ name, create });
  }
  create(name: string, parameters: unknown): RegisteredShape<G> {
    const make = this.factories.get(name);
    if (!make) throw new RangeError("Unknown shape type " + name);
    return make(parameters);
  }
}
