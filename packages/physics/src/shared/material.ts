/**
 * Surface material values, spread into collider descriptors of either
 * dimension. In 2D, density is per unit area (kg/m²); in 3D per unit
 * volume (kg/m³).
 */
export interface Material {
  readonly density?: number;
  readonly friction?: number;
  readonly restitution?: number;
}

/** Material factory: returns a frozen copy, so presets can be shared safely. */
export function material(values: Material): Readonly<Material> {
  return Object.freeze({ ...values });
}
