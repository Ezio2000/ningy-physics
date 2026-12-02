import { ValidationError } from "@ningy/physics-core";

/** Validates a finite number at a system boundary (descriptors, setters). */
export function requireFinite(value: unknown, path: string): number {
  if (typeof value !== "number" || !Number.isFinite(value)) {
    throw new ValidationError(path, `expected a finite number, got ${String(value)}`);
  }
  return value;
}
