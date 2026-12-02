import { Configuration, type Patch } from "@ningy/physics-config";
import type { ParticleSystem3D } from "@ningy/physics-particles";
import { fluidParameters } from "./parameters.js";
import { FluidNeighborhood } from "./neighborhood.js";
import { accumulateFluidForces } from "../sph/forces.js";
import { projectDensity } from "../pbf/project.js";

/** Attaches fluid forces and density constraints to all particles of one material group. */
export class Fluid3D {
  readonly configuration = new Configuration(fluidParameters, "group");
  private readonly neighbors = new FluidNeighborhood();
  private readonly detach: () => void;
  constructor(
    readonly particles: ParticleSystem3D,
    options: Patch<typeof fluidParameters> = {},
  ) {
    this.configuration.update(options);
    let settings = this.configuration.resolve();
    this.detach = particles.addStage({
      forces: () => {
        settings = this.configuration.resolve();
        accumulateFluidForces(particles, this.neighbors, settings);
      },
      project: (_, h) => {
        if (settings.method === "pbf") projectDensity(particles, this.neighbors, settings, h);
      },
    });
  }
  /** Caller-owned density sample indexed by current dense particle row, in kg/m³. */
  densities(): Float64Array {
    const s = this.configuration.resolve();
    this.neighbors.evaluate(this.particles, s.smoothingRadius, s.restDensity, false);
    return this.neighbors.scratch.fields.density.slice(0, this.particles.size);
  }
  dispose(): void {
    this.detach();
  }
}
