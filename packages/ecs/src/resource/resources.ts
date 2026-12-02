/** A resource key carries its value type and may be used independently in multiple worlds. */
export class ResourceKey<T> {
  declare private readonly valueType: T;
  constructor(readonly name: string) {
    if (!name) throw new RangeError("Empty resource name");
  }
}
export class WorldResources {
  private readonly values = new Map<ResourceKey<unknown>, unknown>();
  set<T>(key: ResourceKey<T>, value: NoInfer<T>): void {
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
}
