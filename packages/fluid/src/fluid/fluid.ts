import { copyStateValue, stateRecord, type StateValue } from "@ningy/physics-core";
import { Configuration, type Patch } from "@ningy/physics-config";
import { checkVector, type Vector3 } from "@ningy/physics-math";
import type { ParticleId, ParticleSystem3D } from "@ningy/physics-particles";
import { fluidParameters } from "./parameters.js";
import { FluidNeighborhood } from "./neighborhood.js";
import { accumulateFluidForces } from "../sph/forces.js";
import { projectDensity } from "../pbf/project.js";
import { fluidCurl } from "../vorticity/confinement.js";
export interface FluidSample {
  readonly density: number;
  readonly volumeFraction: number;
  readonly velocity: Vector3;
  readonly contributors: readonly { readonly particle: ParticleId; readonly weight: number }[];
}
/** Attaches SPH forces and PBF density constraints to one particle group. */
export class Fluid3D {
  readonly configuration = new Configuration(fluidParameters, "group");
  readonly name: string;
  private readonly neighbors = new FluidNeighborhood();
  readonly boundaries = this.neighbors.walls;
  private readonly detach: () => void;
  constructor(
    readonly particles: ParticleSystem3D,
    options: Patch<typeof fluidParameters> = {},
    name?: string,
  ) {
    this.name = particles.stageName("fluid/", name);
    this.configuration.update(options);
    let settings = this.configuration.resolve();
    this.detach = particles.addStage({
      resource: { name: this.name, value: this },
      archive: {
        kind: "fluid",
        capture: () =>
          copyStateValue({
            name: this.name,
            configuration: this.configuration.snapshot(),
            boundaries: this.boundaries.capture(),
          }),
      },
      forces: () => {
        settings = this.configuration.resolve();
        accumulateFluidForces(particles, this.neighbors, settings);
      },
      project: (_, h) => {
        if (this.boundaries.size) this.boundaries.advance(h);
        if (settings.method === "pbf") projectDensity(particles, this.neighbors, settings, h);
        if (this.boundaries.size) this.boundaries.project(particles, settings.boundaryFriction);
      },
    });
  }
  static fromSnapshot(particles: ParticleSystem3D, state: StateValue): Fluid3D {
    const raw = stateRecord(state),
      isConfig = raw.scope === "group" && raw.version === 1;
    if (!isConfig && typeof raw.name !== "string") throw new TypeError("Invalid saved fluid group");
    const fluid = new Fluid3D(particles, {}, isConfig ? undefined : (raw.name as string));
    try {
      fluid.configuration.restore(isConfig ? raw : raw.configuration);
      if (!isConfig) fluid.boundaries.restore(raw.boundaries);
      return fluid;
    } catch (error) {
      fluid.dispose();
      throw error;
    }
  }
  densities(): Float64Array {
    this.neighbors.evaluate(this.particles, this.configuration.resolve(), false);
    return this.neighbors.scratch.fields.density.slice(0, this.particles.size);
  }
  vorticity(): Vector3[] {
    this.neighbors.evaluate(this.particles, this.configuration.resolve(), false);
    fluidCurl(this.particles, this.neighbors, 0);
    const f = this.neighbors.scratch.fields;
    return Array.from({ length: this.particles.size }, (_, i) => [f.wx[i]!, f.wy[i]!, f.wz[i]!]);
  }
  /** Interpolate a batch using one spatial hash. Normalized mass weights give equal-and-opposite buoyancy reactions. */
  sample(points: readonly Vector3[]): FluidSample[] {
    for (const p of points) checkVector(p, 3, "sample point");
    const s = this.configuration.resolve(),
      neighbors = this.neighbors,
      p = this.particles,
      f = p.data.fields;
    neighbors.prepare(p, s);
    return points.map((point) => {
      const contributions: { particle: ParticleId; weight: number }[] = [];
      let density = 0,
        x = 0,
        y = 0,
        z = 0;
      neighbors.grid.near(...point, (row, r2) => {
        const value = f.mass[row]! * neighbors.kernel.value(r2);
        density += value;
        x += value * f.vx[row]!;
        y += value * f.vy[row]!;
        z += value * f.vz[row]!;
        contributions.push({ particle: p.at(p.index.keyAt(row))!, weight: value });
      });
      if (density > 0) {
        for (const c of contributions) c.weight /= density;
        x /= density;
        y /= density;
        z /= density;
      }
      return {
        density,
        volumeFraction: Math.min(1, density / s.restDensity),
        velocity: [x, y, z],
        contributors: contributions,
      };
    });
  }
  dispose(): void {
    this.detach();
  }
}
