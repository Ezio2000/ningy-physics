/**
 * Raised when engine code or a caller breaks a documented precondition or
 * invariant. It signals a programming error, never a recoverable condition.
 */
export class ContractError extends Error {
  override readonly name = "ContractError";
}

/**
 * Raised when data crossing a trust boundary (public API arguments, files,
 * deserialized snapshots, configuration) is rejected. `path` locates the
 * offending value inside the input.
 */
export class ValidationError extends Error {
  override readonly name = "ValidationError";

  constructor(
    readonly path: string,
    message: string,
  ) {
    super(path === "" ? message : `${path}: ${message}`);
  }
}

/** Fails fast with a {@link ContractError} when `condition` is falsy. */
export function assert(condition: unknown, message: string): asserts condition {
  if (!condition) throw new ContractError(message);
}

/** Marks a branch the type system proves unreachable, e.g. an exhaustive switch. */
export function unreachable(value: never, message = "Unreachable branch"): never {
  throw new ContractError(`${message}: ${String(value)}`);
}
