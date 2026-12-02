/** Typed key of a world-scoped singleton value. */
export interface ResourceKey<T> {
  readonly name: string;
  /** Phantom member carrying the value type; never set at runtime. */
  readonly value?: T;
}

export function defineResource<T>(name: string): ResourceKey<T> {
  return { name };
}

/**
 * World-scoped singletons (time, configuration, shared caches). Keys are
 * object identities, so equally named keys from different modules never
 * collide, and every dependency on a resource is visible at the call site.
 */
export class Resources {
  private readonly values = new Map<ResourceKey<unknown>, unknown>();

  insert<T>(key: ResourceKey<T>, value: T): void {
    this.values.set(key, value);
  }

  has(key: ResourceKey<unknown>): boolean {
    return this.values.has(key);
  }

  get<T>(key: ResourceKey<T>): T | undefined {
    return this.values.get(key) as T | undefined;
  }

  /** Value of a resource that must exist; throws `RangeError` otherwise. */
  require<T>(key: ResourceKey<T>): T {
    if (!this.values.has(key)) throw new RangeError(`Missing resource "${key.name}"`);
    return this.values.get(key) as T;
  }

  remove(key: ResourceKey<unknown>): boolean {
    return this.values.delete(key);
  }
}
