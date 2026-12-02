import type { Metadata, Scope } from "./parameter.js";
const allScopes: readonly Scope[] = Object.freeze([
  "engine",
  "preset",
  "world",
  "system",
  "group",
  "object",
]);
export function completeMetadata<T extends Metadata>(m: T) {
  return {
    ...m,
    unit: m.unit ?? "1",
    mutability: m.mutability ?? "runtime",
    updatePolicy:
      m.mutability === "initialization" ? ("restart" as const) : (m.updatePolicy ?? "immediate"),
    scopes: m.scopes
      ? Object.isFrozen(m.scopes)
        ? m.scopes
        : Object.freeze([...m.scopes])
      : allScopes,
  };
}
type Limits = readonly [number, number];
function ownedRange(range: Limits, min: number, max: number, label: string): Limits {
  const [a, b] = range;
  if (!Number.isFinite(a) || !Number.isFinite(b) || a > b || a < min || b > max)
    throw new RangeError("Invalid " + label + " range");
  return Object.freeze([a, b] as const);
}
/** Author-supplied tuning ranges take precedence. The generic starting scale uses the authored default. */
export function numericGuide(
  value: number,
  min: number,
  max: number,
  kind: "integer" | "float",
  meta: Metadata,
) {
  const clamp = (v: number) => Math.max(min, Math.min(max, v)),
    integer = kind === "integer";
  const magnitude = Math.abs(value) || 1;
  let low = clamp(value >= 0 ? value / 2 : value * 2),
    high = clamp(value >= 0 ? value * 2 : value / 2);
  if (value === 0) {
    low = 0;
    high = 0;
  }
  if (integer) {
    low = clamp(Math.floor(low));
    high = clamp(Math.ceil(high));
  }
  const recommended = ownedRange(meta.recommendedRange ?? [low, high], min, max, "recommended");
  // Finite editorial bounds keep a slider usable even for unbounded physical coefficients.
  low = clamp(min < 0 ? -magnitude * 4 : 0);
  high = clamp(max > 0 ? magnitude * 4 : 0);
  low = Math.min(low, recommended[0]);
  high = Math.max(high, recommended[1]);
  const display = ownedRange(meta.displayRange ?? [low, high], min, max, "display");
  const span = display[1] / 2 - display[0] / 2;
  const step =
    meta.step ??
    (integer
      ? 1
      : span > 0
        ? Math.max(Number.MIN_VALUE, 10 ** Math.floor(Math.log10(span) - 1.7))
        : 1);
  if (!Number.isFinite(step) || step <= 0 || (integer && !Number.isInteger(step)))
    throw new RangeError("Invalid numerical step");
  return { recommendedRange: recommended, displayRange: display, step };
}
