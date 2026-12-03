/**
 * Owner of resources whose lifetime ends explicitly. After `dispose()` every
 * other member of the object may throw; `dispose()` itself is idempotent.
 */
export interface Disposable {
  readonly isDisposed: boolean;
  dispose(): void;
}
