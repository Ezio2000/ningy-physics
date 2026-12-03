interface ErrorGroup extends Error {
  readonly errors: readonly unknown[];
  readonly cause?: unknown;
}

declare const AggregateError: new (errors: readonly unknown[], message: string) => ErrorGroup;

/** Preserves each failure in delivery order, including on embedded ES2019 hosts. */
export function aggregateError(
  errors: readonly unknown[],
  message: string,
  options?: { readonly cause: unknown },
): ErrorGroup {
  const failure =
    typeof AggregateError === "function"
      ? new AggregateError(errors, message)
      : (Object.defineProperties(new Error(message), {
          name: { value: "AggregateError", configurable: true, writable: true },
          errors: { value: [...errors], configurable: true, writable: true },
        }) as ErrorGroup);
  if (options)
    Object.defineProperty(failure, "cause", {
      value: options.cause,
      configurable: true,
      writable: true,
    });
  return failure;
}
