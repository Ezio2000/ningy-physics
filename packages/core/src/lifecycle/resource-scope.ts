import { aggregateError } from "../assertion/aggregate-error.js";

export interface Disposable {
  dispose(): void;
}
/** Owns resources in acquisition order and releases all of them in reverse order. */
export class ResourceScope implements Disposable {
  private readonly owned: Disposable[] = [];
  private closed = false;
  get isDisposed(): boolean {
    return this.closed;
  }
  own<T extends Disposable>(resource: T): T {
    if (this.closed) throw new Error("Resource scope disposed");
    this.owned.push(resource);
    return resource;
  }
  dispose(): void {
    if (this.closed) return;
    this.closed = true;
    const errors: unknown[] = [];
    while (this.owned.length)
      try {
        this.owned.pop()!.dispose();
      } catch (e) {
        errors.push(e);
      }
    if (errors.length) throw aggregateError(errors, "Resource disposal failed");
  }
}
