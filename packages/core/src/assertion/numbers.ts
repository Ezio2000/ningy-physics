/** Check a finite scalar at a public API boundary and retain its value. */
export function finite(value: number, name: string): number {
  if (!Number.isFinite(value)) throw new RangeError(name + " must be finite");
  return value;
}
export function positive(value: number, name: string): number {
  if (!(value > 0) || !Number.isFinite(value))
    throw new RangeError(name + " must be finite and positive");
  return value;
}
export function nonnegative(value: number, name: string): number {
  if (!(value >= 0) || !Number.isFinite(value))
    throw new RangeError(name + " must be finite and nonnegative");
  return value;
}
export function integer(value: number, min: number, max: number, name: string): number {
  if (!Number.isSafeInteger(value) || value < min || value > max)
    throw new RangeError(name + " is outside its integer range");
  return value;
}
