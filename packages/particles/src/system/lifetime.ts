import { positive } from "@ningy/physics-core";
import type { Parameter } from "@ningy/physics-config";
export type ParticleLifetime = number | "unlimited";
export const particleLifetime: Parameter<ParticleLifetime> = {
  type: "duration",
  unit: "s",
  description: "Lifetime of newly created particles",
  defaultValue: "unlimited",
  parse(value) {
    if (value === "unlimited" || value === Infinity) return "unlimited";
    if (typeof value !== "number") throw new TypeError("Expected seconds or unlimited");
    return positive(value, "particle lifetime");
  },
};
export function lifetimeSeconds(
  local: ParticleLifetime | undefined,
  base: ParticleLifetime,
): number {
  const v = local === undefined ? base : particleLifetime.parse(local);
  return v === "unlimited" ? Infinity : v;
}
