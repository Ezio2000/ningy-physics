import { copyStateValue, stateArray, type StateValue, type ValueCodec } from "@ningy/physics-core";
/** A resource key carries its value type and can be used independently in different worlds. */
export class ResourceKey<T> {
  declare private readonly valueType: T;
  constructor(
    readonly name: string,
    readonly codec?: ValueCodec<T>,
  ) {
    if (!name) throw new RangeError("Empty resource name");
  }
}
export class WorldResources {
  private readonly names = new Map<string, ResourceKey<unknown>>();
  private values = new Map<ResourceKey<unknown>, unknown>();
  declare<T>(key: ResourceKey<T>): void {
    const other = this.names.get(key.name);
    if (other && other !== key) throw new Error("Duplicate resource name " + key.name);
    this.names.set(key.name, key);
  }
  set<T>(key: ResourceKey<T>, value: NoInfer<T>): void {
    this.declare(key);
    this.values.set(key, value);
  }
  has<T>(key: ResourceKey<T>): boolean {
    return this.values.has(key);
  }
  get<T>(key: ResourceKey<T>): T {
    if (!this.values.has(key)) throw new Error("Missing world resource " + key.name);
    return this.values.get(key) as T;
  }
  delete<T>(key: ResourceKey<T>): boolean {
    return this.values.delete(key);
  }
  captureState(): StateValue {
    return [...this.values].map(([key, v]) => [
      key.name,
      copyStateValue(key.codec ? key.codec.encode(v) : v),
    ]);
  }
  restore(input: StateValue): void {
    const next = new Map<ResourceKey<unknown>, unknown>();
    for (const entry of stateArray(input)) {
      const pair = stateArray(entry);
      if (pair.length !== 2 || typeof pair[0] !== "string")
        throw new TypeError("Invalid resource entry");
      const key = this.names.get(pair[0]);
      if (!key || next.has(key)) throw new Error("Unregistered or duplicate resource " + pair[0]);
      const raw = copyStateValue(pair[1]);
      next.set(key, key.codec ? key.codec.decode(raw) : raw);
    }
    this.values = next;
  }
}
