import type { ContactFields } from "@ningy/physics-constraints";
import type { SolverSettings } from "./settings.js";

/** Both dimensions prepare restitution targets before applying any cached impulses. */
export function prepareImpulses(
  c: ContactFields,
  i: number,
  normalSpeed: number,
  settings: SolverSettings,
  ratio: number,
  dt: number,
  gap = 0,
): void {
  const nx = c.nx[i]!,
    ny = c.ny[i]!,
    nz = c.nz[i]!,
    factor = settings.warmStarting && c.normalMass[i] !== 0 ? settings.warmStartFactor * ratio : 0;
  c.targetVelocity[i] =
    settings.restitutionModel === "newton" && normalSpeed < -settings.restitutionThreshold
      ? -normalSpeed * c.restitution[i]!
      : 0;
  if (!settings.splitImpulse)
    c.targetVelocity[i] = Math.max(
      c.targetVelocity[i]!,
      Math.min(
        settings.maximumBiasVelocity,
        (settings.baumgarteFactor * Math.max(0, c.depth[i]! - settings.penetrationSlop)) / dt,
      ),
    );
  if (gap > 1e-10) c.targetVelocity[i] = -gap / dt;
  const leak = c.tx[i]! * nx + c.ty[i]! * ny + c.tz[i]! * nz;
  c.normalImpulse[i] = factor * c.normalImpulse[i]!;
  c.tx[i] = factor * (c.tx[i]! - leak * nx);
  c.ty[i] = factor * (c.ty[i]! - leak * ny);
  c.tz[i] = factor * (c.tz[i]! - leak * nz);
}
